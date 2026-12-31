/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/* OpenVMS binding for FreeBSD's VMBus child probe and StorVSC attach. */
#include "vms_children.h"
#include "vms_boot.h"

#ifndef VMBUS_KERNEL
#error The controller owns nonpaged channel memory
#endif

/* FreeBSD's default is 64 Hyper-V frames in each direction. */
#define STOR_RING_BYTES (64U * VMBUS_PAGE_SIZE)

static bool
bus_ready(struct vmbus_transport *t)
{
	return (t != NULL && t->owner != NULL && t->owner->arg == t &&
	    t->owner->post != NULL && t->owner->receive != NULL &&
	    t->owner->signal != NULL && !t->unloading);
}

static int
open_primary(struct vms_children *children, struct vmbus_transport *t)
{
	struct vmbus_inventory *inv = &children->devices;
	struct vmbus_channel *chan = &children->channel;
	struct storvsc_softc *stor = &children->storage;
	const struct vmbus_child *child;
	struct vmbus_chan_br br;
	unsigned i;
	int error;

	if (!inv->complete || t->owner->primary != chan ||
	    chan->ch_vmbus != t->owner || chan->ch_subidx != 0)
		return (ENXIO);
	for (i = 0; i < inv->count; i++)
		if (inv->child[i].id == chan->ch_id)
			break;
	if (i == inv->count)
		return (EIO);
	child = &inv->child[i];
	if (memcmp(&child->type, &gStorVscDeviceType, sizeof(child->type)) ||
	    memcmp(&child->type, &chan->ch_guid_type, sizeof(child->type)) ||
	    memcmp(&child->instance, &chan->ch_guid_inst, sizeof(child->instance)))
		return (ENXIO);

	/* An earlier CLOSE or GPADL disconnect may have failed. Only
	 * open_br may clear the rings, after teardown succeeds. */
	if ((chan->ch_opened || chan->ch_bufring_gpadl != 0) &&
	    vmbus_chan_close_direct(chan))
		return (EISCONN);
	error = hyperv_dma_rings(&children->rings, STOR_RING_BYTES, &br);
	if (error)
		return (error);

	chan->ch_vcpuid = 0;
	chan->ch_signal_error = 0;
	stor->hs_chan = chan;
	stor->hs_wait = vmbus_transport_wait;
	stor->hs_wait_io = vmbus_transport_wait_io;
	stor->hs_wait_arg = chan;
	HV_TRACE(CHANNEL, chan->ch_id, children->rings.page_count, 0);
	error = hv_storvsc_connect_vsp(stor, &br);
	HV_TRACE(VSTOR, error, stor->vmstor_proto_version, stor->hs_props.max_transfer_bytes);
	if (error)
		return (error);
	children->attached = child;
	return (0);
}

int
vms_children_attach(struct vms_children *children, struct vmbus_transport *t)
{
	struct vmbus_inventory *inv;
	struct vmbus_channel *chan;
	int error;

	if (children == NULL || !bus_ready(t))
		return (EINVAL);
	inv = &children->devices;
	chan = &children->channel;
	if (inv->complete || chan->ch_vmbus != NULL || children->rings.vaddr != NULL)
		return (EBUSY);

	/* A completed bus scan can legitimately contain no storage devices. */
	error = vmbus_enumerate(t->owner, &gStorVscDeviceType, chan, inv);
	HV_TRACE(OFFERS, error, inv->count, chan->ch_id);
	if (error)
		return (error == ENOENT && inv->complete ? 0 : error);
	error = hyperv_dma_alloc(&children->rings, 2 * STOR_RING_BYTES);
	if (error)
		return (error);
	return (open_primary(children, t));
}

int
vms_children_reconnect(struct vms_children *children, struct vmbus_transport *t)
{
	struct storvsc_softc *stor;

	if (children == NULL)
		return (EINVAL);
	stor = &children->storage;
	children->attached = NULL;
	stor->vmstor_proto_version = VMSTOR_INVALID_PROTOCOL_VERSION;
	if (!bus_ready(t) || stor->hs_chan != &children->channel ||
	    children->rings.vaddr == NULL)
		return (ENXIO);
	if (t->owner->pending.bus != NULL || stor->hs_cancelled != NULL)
		return (EBUSY);
	/* Keep hs_xactid across every attempt, including failed negotiations. */
	return (open_primary(children, t));
}

int
vms_children_detach(struct vms_children *children)
{
	struct vmbus_channel *chan;
	uint64_t last_id;

	if (children == NULL)
		return (EINVAL);
	chan = &children->channel;
	children->attached = NULL;
	children->storage.vmstor_proto_version = VMSTOR_INVALID_PROTOCOL_VERSION;
	/* Leave the control transport live until the host releases the GPADL.
	 * A prior close may have succeeded while the disconnect timed out. */
	if (chan->ch_vmbus != NULL) {
		if ((chan->ch_opened || chan->ch_bufring_gpadl != 0) &&
		    vmbus_chan_close_direct(chan))
			return (EISCONN);
		if (vmbus_chan_free(chan))
			return (EISCONN);
	}
	if (children->rings.vaddr != NULL)
		hyperv_dma_free(&children->rings);
	last_id = children->storage.hs_xactid;
	memset(&children->storage, 0, sizeof(children->storage));
	children->storage.hs_xactid = last_id;
	children->storage.vmstor_proto_version = VMSTOR_INVALID_PROTOCOL_VERSION;
	children->devices.complete = false;
	children->devices.count = children->devices.subchannels = 0;
	return (0);
}
