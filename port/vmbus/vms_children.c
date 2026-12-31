/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/* OpenVMS binding for FreeBSD's VMBus child probe and StorVSC attach. */
#include "vms_children.h"

#ifndef VMBUS_KERNEL
#error The controller owns nonpaged channel memory
#endif

/* FreeBSD's default is 64 Hyper-V frames in each direction. */
#define STOR_RING_BYTES (64U * VMBUS_PAGE_SIZE)

int
vms_children_attach(struct vms_children *children, struct vmbus_transport *t)
{
	struct vmbus_inventory *inv;
	struct vmbus_channel *chan;
	struct storvsc_softc *stor;
	struct vmbus_chan_br br;
	unsigned i;
	int error;

	if (children == NULL || t == NULL || t->owner == NULL ||
	    t->owner->arg != t || t->owner->signal == NULL || t->unloading)
		return (EINVAL);
	inv = &children->devices;
	chan = &children->channel;
	stor = &children->storage;
	if (inv->complete || chan->ch_vmbus != NULL || children->rings.vaddr != NULL)
		return (EBUSY);

	/* A completed bus scan can legitimately contain no storage devices. */
	error = vmbus_enumerate(t->owner, &gStorVscDeviceType, chan, inv);
	if (error)
		return (error == ENOENT && inv->complete ? 0 : error);
	for (i = 0; i < inv->count; i++)
		if (inv->child[i].id == chan->ch_id)
			break;
	if (i == inv->count || t->owner->primary != chan)
		return (EIO);

	error = hyperv_dma_alloc(&children->rings, 2 * STOR_RING_BYTES);
	if (error)
		return (error);
	error = hyperv_dma_rings(&children->rings, STOR_RING_BYTES, &br);
	if (error)
		return (error);

	chan->ch_vcpuid = 0;
	stor->hs_chan = chan;
	stor->hs_wait = vmbus_transport_wait;
	stor->hs_wait_io = vmbus_transport_wait_io;
	stor->hs_wait_arg = chan;
	error = hv_storvsc_connect_vsp(stor, &br);
	if (error)
		return (error);
	children->attached = &inv->child[i];
	return (0);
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
