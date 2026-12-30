/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/* One boot-time scan. The executive creates and links the unit slots.
 * Never acquire the I/O database mutex or edit its lists at fork IPL. */
#include "vms_disk.h"
#include <dcdef.h>
#include <devdef.h>
#include <ssdef.h>

#define UNIT_PRESENT 1U
#define LUN_PRESENT  2U
#define INQUIRY_BYTES 36U

static bool
available(const struct hv_disks *set, const UCB *ucb, unsigned number)
{
	return (ucb->ucb$w_unit == number && ucb->ucb$w_size >= sizeof(struct hv_unit) &&
	    ucb->ucb$l_ddb == set->ddb && ucb->ucb$l_crb == set->crb &&
	    !ucb->ucb$v_power && !ucb->ucb$v_tim && !ucb->ucb$v_online &&
	    !ucb->ucb$v_valid && !(ucb->ucb$l_devchar & (DEV$M_MNT | DEV$M_AVL)));
}

static void
offline(UCB *ucb)
{
	ucb->ucb$v_online = 0;
	ucb->ucb$v_valid = 0;
	ucb->ucb$l_devchar &= ~DEV$M_AVL;
}

/* An empty drive retains its identity, but has no addressable sectors. */
static void
geometry(struct hv_unit *unit)
{
	UCB *ucb = (UCB *)unit;
	uint64_t cylinders;
	unsigned side;

	if (!unit->lun->blocks) {
		unit->disk.ucb$q_maxblock_64 = 0;
		ucb->ucb$b_sectors = ucb->ucb$b_tracks = ucb->ucb$w_cylinders = 0;
		return;
	}
	unit->disk.ucb$q_maxblock_64 =
	    unit->lun->blocks * (unit->lun->block_size / VMS_BLOCK);
	/* Virtual 512-byte sectors, with a bounded packed CHS address. */
	side = unit->disk.ucb$q_maxblock_64 <= 65535ULL * 64 * 64 ? 64 : 255;
	cylinders = 1 + (unit->disk.ucb$q_maxblock_64 - 1) / (side * side);
	ucb->ucb$b_sectors = side;
	ucb->ucb$b_tracks = side;
	ucb->ucb$w_cylinders = cylinders > 65535 ? 65535 : cylinders;
}

/* Only the serialized worker changes the medium of a bound drive.
 * A request queued before release must not touch a later volume. */
void
hv_disk_release(struct hv_unit *unit)
{
	((UCB *)unit)->ucb$v_valid = 0;
	atomic_store_rel_32(&unit->generation, unit->generation + 1);
}

static void
invalidate(struct hv_unit *unit)
{
	hv_disk_release(unit);
	unit->lun->blocks = unit->lun->block_size = 0;
	geometry(unit);
}

/* The fork and the unit-init callback can arrive in either order. Only
 * the second arrival may bind the disk. The binding is permanent. */
static void
arrive(struct hv_disks *set, struct hv_slot *slot, unsigned flag)
{
	struct hv_unit *unit;
	UCB *ucb;
	uint32_t old;

	mb();
	old = __ATOMIC_OR_LONG(&slot->state, flag);
	if (old != (flag == UNIT_PRESENT ? LUN_PRESENT : UNIT_PRESENT))
		return;
	mb();
	unit = slot->unit;
	ucb = (UCB *)unit;
	/* Recheck the original unit after the asynchronous scan. A later
	 * valid delivery can retry without replaying discovery. */
	if (!atomic_load_acq_32(&set->enabled) ||
	    !available(set, ucb, 1 + (slot - set->slot)) ||
	    ucb->ucb$b_devclass != DC$_MISC) {
		vmbus_clear_bits(&slot->state, UNIT_PRESENT);
		return;
	}
	unit->lun = &slot->lun;
	unit->disk.ucb$l_maxbcnt = set->max_transfer;
	unit->generation = 0;
	geometry(unit);
	ucb->ucb$w_devbufsiz = VMS_BLOCK;
	ucb->ucb$b_devtype = DT$_GENERIC_DK;
	ucb->ucb$l_devchar |= DEV$M_RND | DEV$M_DIR | DEV$M_FOD |
	    DEV$M_SHR | DEV$M_IDV;
	/* Advertise output only for direct-access disks. Preserve any
	 * existing software write lock set during configuration. */
	if (unit->lun->type == 0)
		ucb->ucb$l_devchar |= DEV$M_ODV;
	else {
		ucb->ucb$l_devchar &= ~DEV$M_ODV;
		ucb->ucb$l_devchar |= DEV$M_SWL;
	}
	ucb->ucb$b_devclass = DC$_DISK;
	ucb->ucb$l_devchar |= DEV$M_AVL;
	mb();
	ucb->ucb$v_online = 1;
	/* A late unit can race a channel failure on another CPU. */
	mb();
	if (!atomic_load_acq_32(&set->enabled))
		offline(ucb);
}

/* Called during serialized configuration, never with a borrowed UCB. */
int
hv_disk_unit(struct hv_disks *set, UCB *ucb)
{
	struct hv_slot *slot;
	struct hv_unit *unit = (struct hv_unit *)ucb;
	unsigned n = ucb->ucb$w_unit;

	if (!n || n >= HV_UNITS || ucb->ucb$w_size < sizeof(*unit))
		return (SS$_DEVOFFLINE);
	slot = &set->slot[n - 1];
	if (ucb->ucb$v_online || (slot->unit == unit && unit->lun != NULL))
		return (hv_qio_target(ucb) == set ? SS$_NORMAL : SS$_DEVOFFLINE);
	if (!available(set, ucb, n))
		return (SS$_DEVOFFLINE);
	if (slot->unit == NULL) {
		ucb->ucb$b_devclass = DC$_MISC;
		unit->lun = NULL;
		slot->unit = unit;
	} else if (slot->unit != unit)
		return (SS$_DEVOFFLINE);
	arrive(set, slot, UNIT_PRESENT);
	return (SS$_NORMAL);
}

/* Accept current fixed and descriptor headers. Deferred errors describe
 * an earlier command and must not be used to classify this one. */
static bool
current(const struct storvsc_result *r)
{
	unsigned code = r->sense[0] & 0x7f;

	return (r->scsi_status == 2 && r->sense_len >= 8 &&
	    (code == 0x72 || (code == 0x70 && r->sense_len >= 14 && r->sense[7] >= 6)));
}

static bool
sense_is(const struct storvsc_result *r, unsigned key, int asc, int ascq)
{
	const uint8_t *s = r->sense;
	bool fixed = (s[0] & 0x7f) == 0x70;

	return (current(r) && (s[fixed ? 2 : 1] & 15) == key &&
	    (asc < 0 || s[fixed ? 12 : 2] == asc) &&
	    (ascq < 0 || s[fixed ? 13 : 3] == ascq));
}

/* Only a matched CHECK CONDITION lacking usable autosense needs a
 * follow-up. Keep the original status and byte count. The failed command
 * has completed, so the same resident page can carry the sense data. */
static int
resolve_sense(struct storvsc_softc *stor, const struct storvsc_lun *dev,
    const struct hyperv_dma *dma, struct storvsc_result *r, int error)
{
	struct storvsc_io io = { 0 };
	int ret;

	if (error != EIO || r->scsi_status != 2 || current(r) ||
	    (r->sense_len && ((r->sense[0] & 0x7f) == 0x71 ||
	    (r->sense[0] & 0x7f) == 0x73)) ||
	    stor->vmstor_proto_version == VMSTOR_INVALID_PROTOCOL_VERSION)
		return (error);
	ret = hyperv_dma_io(dma, 0, STORVSC_REQUEST_SENSE_BYTES, &io);
	if (ret)
		return (ret);
	memset(io.data, 0, io.length);
	ret = hv_storvsc_request_sense(stor, dev, &io);
	if (ret)
		return (ret);
	r->sense_len = io.result.transferred;
	memcpy(r->sense, io.data, r->sense_len);
	return (error);
}

/* Readiness, medium change, reset and capacity change all make the
 * cached geometry unsafe. Never replay a read, write or synchronization. */
static bool
attention(const struct storvsc_result *r)
{
	return (sense_is(r, 6, 0x28, -1) || sense_is(r, 6, 0x29, -1) ||
	    sense_is(r, 6, 0x2a, 9));
}

static bool
unready(const struct storvsc_result *r)
{
	return (sense_is(r, 2, 0x3a, -1) || sense_is(r, 2, 0x04, -1) || attention(r));
}

/* Leave an invalidated primary and its DMA mapping resident. The
 * host might still be using it. Media changes invalidate only that LUN
 * because we cannot safely reuse the original capacity for new media. */
static int
completion_error(struct hv_disks *set, struct hv_unit *unit,
    const struct storvsc_result *result, int error)
{
	unsigned i;

	if (error == EISCONN ||
	    set->storage->vmstor_proto_version == VMSTOR_INVALID_PROTOCOL_VERSION) {
		atomic_store_rel_32(&set->enabled, 0);
		mb();
		for (i = 0; i < HV_DISKS; i++) {
			struct hv_slot *slot = &set->slot[i];

			if (slot->unit && slot->unit->lun == &slot->lun)
				offline((UCB *)slot->unit);
		}
	} else if (sense_is(result, 7, 0x27, -1)) {
		/* Current DATA PROTECT, all write-protection qualifiers. */
		((UCB *)unit)->ucb$l_devchar |= DEV$M_SWL;
		return (SS$_WRITLCK);
	} else if (error == ENXIO || sense_is(result, 5, 0x25, 0)) {
		offline((UCB *)unit);
		return (SS$_DEVOFFLINE);
	} else if (unready(result) || sense_is(result, 0, 0, 0) ||
	    (result->scsi_status == 2 && !current(result))) {
		/* A cleared or missing sense record cannot exclude a change. */
		invalidate(unit);
		return (error == ETIMEDOUT ? SS$_TIMEOUT : SS$_MEDOFL);
	}
	return (error == ETIMEDOUT ? SS$_TIMEOUT : SS$_DRVERR);
}

int
hv_disk_error(struct hv_disks *set, struct hv_unit *unit,
    struct storvsc_result *result, int error)
{
	error = resolve_sense(set->storage, unit->lun, &set->data, result, error);
	return (completion_error(set, unit, result, error));
}

/* Revalidate into a private copy of the geometry. Allow one restart
 * after UNIT ATTENTION only during discovery or an explicit PACKACK
 * of an invalid volume. Never absorb a change on a valid volume. */
static int
read_media(struct storvsc_softc *stor, struct storvsc_lun *dev,
    const struct hyperv_dma *dma, struct storvsc_io *io, bool retry)
{
	int error;

	for (;;) {
		error = hv_storvsc_test_unit_ready(stor, dev, &io->result);
		if (!error) {
			memset(io->data, 0, INQUIRY_BYTES);
			error = hv_storvsc_read_capacity(stor, dev, io);
			if (error == EOPNOTSUPP &&
			    stor->vmstor_proto_version != VMSTOR_INVALID_PROTOCOL_VERSION) {
				/* An all-ones last LBA includes exactly 2^32 blocks. */
				memset(io->data, 0, INQUIRY_BYTES);
				error = hv_storvsc_read_capacity_16(stor, dev, io);
			}
		}
		error = resolve_sense(stor, dev, dma, &io->result, error);
		if (error != EIO || stor->vmstor_proto_version == VMSTOR_INVALID_PROTOCOL_VERSION)
			return (error);
		if (sense_is(&io->result, 5, 0x20, 0) ||
		    sense_is(&io->result, 5, 0x24, 0) ||
		    (!io->result.scsi_status &&
		    SRB_STATUS(io->result.srb_status) == SRB_STATUS_INVALID_REQUEST))
			return (EOPNOTSUPP);
		if (!retry || !attention(&io->result))
			return (error);
		retry = false;
	}
}

static bool
supported(const struct hv_disks *set, const struct storvsc_lun *dev)
{
	/* Reserve the high range of P3 used for sign-extended 32-bit LBNs. */
	return (dev->blocks && dev->block_size <= set->max_transfer &&
	    (dev->block_size == 512 || dev->block_size == 2048 || dev->block_size == 4096) &&
	    dev->blocks <= (UINT64_MAX - INT32_MAX) / (dev->block_size / VMS_BLOCK));
}

int
hv_disk_packack(struct hv_disks *set, struct hv_unit *unit)
{
	UCB *ucb = (UCB *)unit;
	struct storvsc_lun dev = *unit->lun;
	struct storvsc_io io = { 0 };
	bool valid = ucb->ucb$v_valid;
	int error, status;

	/* Replacing a volume requires the old mount to be released. */
	if (!valid && (ucb->ucb$l_devchar & DEV$M_MNT))
		return (SS$_VOLINV);
	error = hyperv_dma_io(&set->data, 0, INQUIRY_BYTES, &io);
	if (error)
		return (SS$_DRVERR);
	error = read_media(set->storage, &dev, &set->data, &io, !valid);
	if (error) {
		status = completion_error(set, unit, &io.result, error);
		if (ucb->ucb$v_online && unit->lun->blocks)
			invalidate(unit);
		return (status);
	}
	if (!supported(set, &dev) || (valid && (dev.blocks != unit->lun->blocks ||
	    dev.block_size != unit->lun->block_size))) {
		invalidate(unit);
		return (SS$_MEDOFL);
	}
	if (!valid) {
		unit->lun->blocks = dev.blocks;
		unit->lun->block_size = dev.block_size;
		geometry(unit);
		atomic_store_rel_32(&unit->generation, unit->generation + 1);
		ucb->ucb$v_valid = 1;
	}
	return (SS$_NORMAL);
}

static int
probe_one(struct hv_disks *set, struct storvsc_softc *stor, struct storvsc_io *io)
{
	struct storvsc_lun dev = { 0 };
	int error;

	/* As in FreeBSD create_storvsc_request, the first adapter and its
	 * registered SCSI bus supply port and path zero. Walk sparse targets. */
	dev.target_id = set->next / HV_LUNS;
	dev.lun = set->next % HV_LUNS;
	memset(io->data, 0, INQUIRY_BYTES);
	error = hv_storvsc_inquiry(stor, &dev, io);
	error = resolve_sense(stor, &dev, &set->probe, &io->result, error);
	if (error == ENXIO || (error == EIO && sense_is(&io->result, 5, 0x25, 0)))
		return (0);
	if (error)
		return (error);
	if (dev.type != 0 && dev.type != 5) {
		set->unsupported++;
		return (0);
	}
	error = read_media(stor, &dev, &set->probe, io, true);
	if (stor->vmstor_proto_version == VMSTOR_INVALID_PROTOCOL_VERSION)
		return (error ? error : EIO);
	/* A device may disappear between INQUIRY and the next command. */
	if (error == ENXIO || (error == EIO && sense_is(&io->result, 5, 0x25, 0)))
		return (0);
	if (error == EIO && unready(&io->result)) {
		/* Bind the drive even if it cannot currently supply geometry. */
		dev.blocks = dev.block_size = 0;
		set->empty++;
	} else if (error == EOPNOTSUPP || (!error && !supported(set, &dev))) {
		set->unsupported++;
		return (0);
	} else if (error)
		return (error);
	set->slot[set->next].lun = dev;
	set->slot[set->next].present = true;
	set->found++;
	return (0);
}

/* Process at most one batch per fork. The probe page is reused only after
 * a matching completion. No UCB is published until the last address. */
int
hv_disk_scan(struct hv_disks *set, struct storvsc_softc *stor)
{
	struct storvsc_io io = { 0 };
	unsigned i;
	int error;

	if (set->next >= HV_DISKS)
		return (EBUSY);
	if (!set->next) {
		error = hyperv_dma_alloc(&set->probe, VMBUS_PAGE_SIZE);
		if (error)
			return (error);
		set->max_transfer = stor->hs_props.max_transfer_bytes;
		if (set->max_transfer > HV_MAX_IO)
			set->max_transfer = HV_MAX_IO;
		set->max_transfer &= ~(VMS_BLOCK - 1);
	}
	error = hyperv_dma_io(&set->probe, 0, INQUIRY_BYTES, &io);
	if (error)
		return (error);
	for (i = 0; i < HV_SCAN_BATCH && set->next < HV_DISKS; i++, set->next++) {
		error = probe_one(set, stor, &io);
		if (error)
			return (error);
	}
	if (set->next == HV_DISKS) {
		hyperv_dma_free(&set->probe);
		if (!set->found)
			return (0);
		/* One primary channel, one outstanding command. Allow one
		 * extra frame for the two edges of an unaligned request. */
		error = hyperv_dma_alloc(&set->data, HV_MAX_IO + VMBUS_PAGE_SIZE);
		if (error)
			return (error);
		set->storage = stor;
		atomic_store_rel_32(&set->enabled, 1);
		for (i = 0; i < HV_DISKS; i++)
			if (set->slot[i].present)
				arrive(set, &set->slot[i], LUN_PRESENT);
	}
	return (0);
}

/* Only after channel close and GPADL teardown. Keep the executive's
 * existing slots on a retry, discarding the uncommitted scan results. */
void
hv_disk_abort(struct hv_disks *set)
{
	unsigned i;

	atomic_store_rel_32(&set->enabled, 0);
	if (set->data.vaddr)
		hyperv_dma_free(&set->data);
	set->storage = NULL;
	if (set->probe.vaddr)
		hyperv_dma_free(&set->probe);
	for (i = 0; i < set->next; i++) {
		set->slot[i].present = false;
		memset(&set->slot[i].lun, 0, sizeof(set->slot[i].lun));
	}
	set->next = set->found = set->unsupported = set->empty = 0;
}
