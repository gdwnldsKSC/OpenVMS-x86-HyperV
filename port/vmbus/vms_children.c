/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/* OpenVMS binding for FreeBSD's VMBus child probe and StorVSC attach. */
#include "vms_children.h"
#include "vms_boot.h"
#ifdef HV_BOOT_CONTACT
#include "scsi_all.h"
#endif

#if !defined(VMBUS_KERNEL) && !(defined(VMBUS_USER_TEST) && defined(HV_BOOT_CONTACT))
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
#ifdef HV_BOOT_CONTACT
	HV_TRACE(NOTIFY, chan->ch_has_mnf, chan->ch_id, chan->ch_vcpuid);
#endif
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
#ifdef HV_BOOT_CONTACT
	{
		unsigned i, storage = 0;

		for (i = 0; i < inv->count; ++i)
			if (!memcmp(&inv->child[i].type, &gStorVscDeviceType,
			    sizeof(gStorVscDeviceType)))
				storage++;
		HV_TRACE(INVENTORY, inv->complete ? 0 : error, inv->count, storage);
		HV_TRACE(SELECTION, inv->complete, inv->subchannels, chan->ch_id);
		HV_TRACE(STREAM, t->offer_frames, t->offer_bytes, t->reply_polls);
	}
#else
	HV_TRACE(OFFERS, error, inv->count, chan->ch_id);
#endif
	if (error)
		return (error == ENOENT && inv->complete ? 0 : error);
	error = hyperv_dma_alloc(&children->rings, 2 * STOR_RING_BYTES);
	if (error)
		return (error);
	return (open_primary(children, t));
}

#ifdef HV_BOOT_CONTACT
/* Keep the single boot fork bounded even on a densely populated bus. */
#define BOOT_LUN_LIMIT 8

static bool
boot_stopped(const struct storvsc_softc *stor, int error)
{
	return (stor->vmstor_proto_version <= 0 || error == EISCONN ||
	    error == ETIMEDOUT || error == ECANCELED || error == EINTR);
}

/* Report only the command and status codes. A current UNIT ATTENTION
 * permits one capacity retry. Never retry a read or an ambiguous transfer. */
static bool
boot_status(unsigned lun, unsigned op, int error, const struct storvsc_result *r)
{
	const uint8_t *s = r->sense;
	unsigned code, key;
	bool fixed;

	HV_TRACE(SCSI_CMD, lun, op, error);
	if (!error)
		return (false);
	HV_TRACE(SENSE, r->vstor_status, r->srb_status, r->scsi_status);
	if (r->scsi_status != SCSI_STATUS_CHECK_COND || r->sense_len < 8)
		return (false);
	code = s[0] & SSD_ERRCODE;
	fixed = code == SSD_CURRENT_ERROR;
	if (fixed ? (r->sense_len < 14 || s[7] < 6) : code != SSD_DESC_CURRENT_ERROR)
		return (false);
	key = s[fixed ? 2 : 1] & 15;
	HV_TRACE(SCSI_SENSE, key, s[fixed ? 12 : 2], s[fixed ? 13 : 3]);
	return (key == 6);
}

/* Round a caller's 512-byte LBN range out to whole native sectors.
 * The diagnostic has exactly one DMA page and sends one READ(10). */
int
hv_boot_range(const struct storvsc_lun *dev, uint64_t lbn, unsigned length,
    struct hv_boot_range *range)
{
	unsigned size = dev->block_size, ratio, skip, blocks;
	uint64_t first;

	if ((size != 512 && size != 2048 && size != 4096) ||
	    !length || length > VMBUS_PAGE_SIZE || length % 512)
		return (EINVAL);
	ratio = size / 512;
	first = lbn / ratio;
	skip = (lbn % ratio) * 512;
	if (length > VMBUS_PAGE_SIZE - skip)
		return (EINVAL);
	blocks = (skip + length + size - 1) / size;
	if (first >= dev->blocks || blocks > dev->blocks - first ||
	    first > UINT32_MAX || blocks - 1 > UINT32_MAX - first)
		return (ERANGE);
	if (range) {
		range->lba = first;
		range->blocks = blocks;
		range->skip = skip;
	}
	return (0);
}

static int
boot_lun(struct vms_children *children, struct storvsc_io *io, unsigned lun,
    unsigned *reads, bool *found_pvd, bool *partial)
{
	struct storvsc_softc *stor = &children->storage;
	struct vmbus_transport *t = children->channel.ch_vmbus->arg;
	struct hv_boot_read *read = &children->read;
	struct storvsc_lun dev = { 0 };
	struct hv_boot_range range = { 0, 1, 0 };
	unsigned attempt;
	bool dvd, check_pvd, pvd;
	int error;

	dev.lun = lun;
	io->length = SHORT_INQUIRY_LENGTH;
	memset(io->data, 0, io->length);
	error = hv_storvsc_inquiry(stor, &dev, io);
	boot_status(lun, INQUIRY, error, &io->result);
	if (error)
		return (error);
	if (read->expected.blocks && dev.type != read->expected.type)
		return (EIO);
	if (dev.type != 0 && dev.type != 5)
		return (0);

	io->length = VMBUS_PAGE_SIZE;
	for (attempt = 0; attempt < 2; ++attempt) {
		memset(io->data, 0, io->length);
		error = hv_storvsc_read_capacity(stor, &dev, io);
		if (!boot_status(lun, READ_CAPACITY, error, &io->result) ||
		    error != EIO || boot_stopped(stor, error))
			break;
	}
	if (error == EOPNOTSUPP && !boot_stopped(stor, error)) {
		memset(io->data, 0, io->length);
		error = hv_storvsc_read_capacity_16(stor, &dev, io);
		boot_status(lun, SERVICE_ACTION_IN, error, &io->result);
	}
	HV_TRACE(LUN, lun + 1, dev.type, dev.block_size);
	if (error)
		return (error);
	if (read->expected.blocks && (dev.block_size != read->expected.block_size ||
	    dev.blocks != read->expected.blocks))
		return (EIO);
	dvd = dev.type == 5;
	if (dvd ? (dev.block_size != 2048 || dev.blocks <= 16) :
	    (dev.block_size != 512 && dev.block_size != 4096))
		return (EOPNOTSUPP);
	if (read->expected.blocks) {
		if (hv_boot_range(&dev, read->lbn, read->length, &range))
			return (EINVAL);
		HV_TRACE(RANGE, lun + 1, range.blocks, range.skip);
	} else if (dvd)
		range.lba = 16;
	io->length = range.blocks * dev.block_size;
	memset(io->data, 0, io->length);
	HV_TRACE(READ, lun + 1, range.lba, io->length);
	vmbus_read_begin(t, dvd);
	error = hv_storvsc_read_10(stor, &dev, io, range.lba, range.blocks);
	if (!error && io->result.transferred != io->length)
		error = EIO;
	/* Only a local optical wait expiry after the disk's full transfer
	 * qualifies. A host error or topology notification invalidates it. */
	if (vmbus_read_end(t, error) && partial && dvd && lun == 1 &&
	    !stor->hs_rescan && !children->sampled[0].type && children->sampled[0].blocks)
		*partial = true;
	if (error)
		boot_status(lun, READ_10, error, &io->result);
	check_pvd = dvd && range.lba <= 16 && 16 - range.lba < range.blocks;
	pvd = !error && check_pvd &&
	    !memcmp(io->data + (16 - range.lba) * dev.block_size, "\001CD001\001", 7);
	HV_TRACE(RESULT, error, io->result.transferred, pvd);
	if (read->expected.blocks) {
		if (error || (check_pvd && !pvd) || stor->hs_rescan)
			return (error ? error : EIO);
		/* Stage only the requested bytes before the GPADL is released. */
		memcpy(read->data, io->data + range.skip, read->length);
		read->bytes = read->length;
		return (0);
	}
	if (!error)
		(*reads)++;
	if (pvd)
		*found_pvd = true;
	/* Keep the physical LUN number. Never renumber sparse or unsupported
	 * addresses to fit the configured units. Discard the inquiry strings. */
	if (!error && lun < HV_BOOT_SLOTS && (!dvd || pvd)) {
		struct storvsc_lun *sample = &children->sampled[lun];

		sample->lun = lun;
		sample->type = dev.type;
		sample->block_size = dev.block_size;
		sample->blocks = dev.blocks;
	}
	return (error);
}

/* First adapter, path and target. Reuse one resident frame until teardown.
 * A valid empty report issues no INQUIRY. A rejected report can fall back
 * to the first eight addresses without starting the full disk worker. */
int
vms_boot_scsi(struct vms_children *children, bool *partial)
{
	struct storvsc_lun zero = { 0 };
	struct storvsc_io io = { 0 };
	struct storvsc_softc *stor = &children->storage;
	uint64_t mask, bits;
	unsigned lun, listed = 0, tried = 0, reads = 0;
	bool fallback, pvd = false;
	int error, first = 0;

	*partial = false;
	error = hyperv_dma_alloc(&children->probe, VMBUS_PAGE_SIZE);
	if (!error)
		error = hyperv_dma_io(&children->probe, 0, VMBUS_PAGE_SIZE, &io);
	HV_TRACE(PROBE_PAGE, error, children->probe.page_count, 0);
	if (children->read.expected.blocks) {
		const struct storvsc_lun *dev = &children->read.expected;

		if (error)
			return (error);
		if (dev->port || dev->path_id || dev->target_id || dev->lun >= HV_BOOT_SLOTS ||
		    memcmp(&children->instance, &children->attached->instance, sizeof(children->instance)))
			return (EIO);
		return (boot_lun(children, &io, dev->lun, &reads, &pvd, NULL));
	}
	children->instance = children->attached->instance;
	if (error)
		goto done;
	memset(io.data, 0xff, STORVSC_REPORT_LUNS_BYTES);
	error = hv_storvsc_report_luns(stor, &zero, &io, &mask);
	boot_status(0, REPORT_LUNS, error, &io.result);
	fallback = !boot_stopped(stor, error) &&
	    (error == EIO || error == EOPNOTSUPP || error == ENXIO);
	for (bits = mask; bits; bits &= bits - 1)
		listed++;
	HV_TRACE(REPORT, error, listed, fallback);
	if (fallback)
		mask = (1U << BOOT_LUN_LIMIT) - 1;
	else if (error)
		goto done;
	for (lun = 0; lun < STORVSC_LUNS_PER_TARGET && tried < BOOT_LUN_LIMIT; ++lun) {
		if (!(mask & ((uint64_t)1 << lun)))
			continue;
		tried++;
		error = boot_lun(children, &io, lun, &reads, &pvd, first || fallback ? NULL : partial);
		if (boot_stopped(stor, error))
			goto done;
		if (error && !first && !(fallback && error == ENXIO))
			first = error;
	}
	error = first;
done:
	HV_TRACE(SCSI_DONE, error, reads, pvd);
	return (error);
}
#endif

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
#ifdef HV_BOOT_CONTACT
	if (children->probe.vaddr != NULL)
		hyperv_dma_free(&children->probe);
#endif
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
