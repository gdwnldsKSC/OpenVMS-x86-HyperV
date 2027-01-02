/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/* Boot-time discovery and notification-driven rescans. The executive creates and links the unit slots.
 * Never acquire the I/O database mutex or edit its lists at fork IPL. */
#include "vms_disk.h"
#include "vms_boot.h"
#ifdef HV_BOOT_CONTACT
#include "vms_children.h"
#include <spldef.h>
#endif
#include "scsi_all.h"
#include <dcdef.h>
#include <devdef.h>
#include <ssdef.h>

#define UNIT_PRESENT 1U
#define LUN_PRESENT  2U
#define UNIT_BINDING 4U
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

static void
describe(struct hv_disks *set, struct hv_slot *slot)
{
	struct hv_unit *unit = slot->unit;
	UCB *ucb = (UCB *)unit;

	if (unit->lun == NULL) {
		unit->generation = 0;
		unit->lun = &slot->lun;
	}
	unit->disk.ucb$l_maxbcnt = set->max_transfer;
	geometry(unit);
	ucb->ucb$w_devbufsiz = VMS_BLOCK;
	ucb->ucb$b_devtype = DT$_GENERIC_DK;
	ucb->ucb$l_devchar |= DEV$M_RND | DEV$M_DIR | DEV$M_FOD |
	    DEV$M_SHR | DEV$M_IDV;
#ifdef HV_BOOT_DIAG
	ucb->ucb$l_devchar &= ~DEV$M_ODV;
	ucb->ucb$l_devchar |= DEV$M_SWL;
#else
	/* Advertise output only for direct-access disks. Preserve any
	 * existing software write lock set during configuration. */
	if (unit->lun->type == 0) {
		if (slot->optical_lock)
			ucb->ucb$l_devchar &= ~DEV$M_SWL;
		slot->optical_lock = false;
		ucb->ucb$l_devchar |= DEV$M_ODV;
	} else {
		if (!(ucb->ucb$l_devchar & DEV$M_SWL))
			slot->optical_lock = true;
		ucb->ucb$l_devchar &= ~DEV$M_ODV;
		ucb->ucb$l_devchar |= DEV$M_SWL;
	}
#endif
	ucb->ucb$b_devclass = DC$_DISK;
}

static void
publish(struct hv_disks *set, struct hv_slot *slot)
{
	UCB *ucb = (UCB *)slot->unit;

	describe(set, slot);
	ucb->ucb$l_devchar |= DEV$M_AVL;
	mb();
	ucb->ucb$v_online = 1;
	/* A late unit can race a channel failure on another CPU. */
	mb();
	if (!atomic_load_acq_32(&set->enabled))
		offline(ucb);
}

/* The executive can deliver a new UCB before or after the scan.
 * Only the second arrival publishes the disk. */
static void
arrive(struct hv_disks *set, struct hv_slot *slot, unsigned flag)
{
	struct hv_unit *unit;
	UCB *ucb;
	uint32_t old;

	mb();
	old = __ATOMIC_OR_LONG(&slot->state, flag);
	if ((old & (UNIT_PRESENT | LUN_PRESENT)) !=
	    (flag == UNIT_PRESENT ? LUN_PRESENT : UNIT_PRESENT))
		return;
	mb();
	unit = slot->unit;
	ucb = (UCB *)unit;
#ifdef HV_BOOT_CONTACT
	/* A late unit sees only the geometry from the completed probe. */
	if (set->storage || set->cpu || atomic_load_acq_32(&set->enabled) ||
	    !slot->present || unit == NULL || unit->lun != NULL)
		return;
	if (!available(set, ucb, 1 + (slot - set->slot)) ||
	    ucb->ucb$b_devclass != DC$_MISC || ucb->ucb$b_flck != SPL$C_IOLOCK8) {
		/* Permit the same UCB to retry after a transient power or timer flag. */
		vmbus_clear_bits(&slot->state, UNIT_PRESENT);
		return;
	}
	describe(set, slot);
	HV_TRACE(NATIVE_DISK, ucb->ucb$w_unit, unit->lun->type, unit->lun->block_size);
	HV_TRACE(NATIVE_FLAGS, !ucb->ucb$v_online && !ucb->ucb$v_valid,
	    !!(ucb->ucb$l_devchar & DEV$M_SWL), !!(ucb->ucb$l_devchar & DEV$M_AVL));
#else
	/* Preserve a late UCB for the next inventory while offline. */
	if (!atomic_load_acq_32(&set->enabled))
		return;
	if (!available(set, ucb, 1 + (slot - set->slot)) ||
	    ucb->ucb$b_devclass != DC$_MISC) {
		vmbus_clear_bits(&slot->state, UNIT_PRESENT);
		return;
	}
	publish(set, slot);
#endif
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
#ifdef HV_BOOT_CONTACT
	if (n > HV_BOOT_SLOTS || !available(set, ucb, n) ||
	    ucb->ucb$b_flck != SPL$C_IOLOCK8)
		return (SS$_DEVOFFLINE);
	if (slot->unit == unit && unit->lun != NULL)
		return (unit->lun == &slot->lun && slot->present &&
		    ucb->ucb$b_devclass == DC$_DISK &&
		    (ucb->ucb$l_devchar & (DEV$M_SWL | DEV$M_ODV)) == DEV$M_SWL ?
		    SS$_NORMAL : SS$_DEVOFFLINE);
	if (ucb->ucb$b_devclass != DC$_MISC)
		return (SS$_DEVOFFLINE);
#else
	if (ucb->ucb$v_online || (slot->unit == unit && unit->lun != NULL))
		return (hv_qio_target(ucb) == set ? SS$_NORMAL : SS$_DEVOFFLINE);
	if (!available(set, ucb, n))
		return (SS$_DEVOFFLINE);
#endif
	if (slot->unit == NULL) {
		ucb->ucb$b_devclass = DC$_MISC;
		unit->lun = NULL;
		slot->unit = unit;
	} else if (slot->unit != unit)
		return (SS$_DEVOFFLINE);
	__ATOMIC_OR_LONG(&slot->state, UNIT_BINDING);
	arrive(set, slot, UNIT_PRESENT);
	vmbus_clear_bits(&slot->state, UNIT_BINDING);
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
	if (ret) {
		r->reset = io.result.reset;
		return (ret);
	}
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

/* Retire every volume once per outage. Keep the UCB, fork and DMA
 * mappings resident. No queued IRP may follow a recovered address. */
void
hv_disk_shutdown(struct hv_disks *set)
{
	unsigned i;

	if (!atomic_load_acq_32(&set->enabled))
		return;
	atomic_store_rel_32(&set->enabled, 0);
	mb();
	for (i = 0; i < HV_DISKS; i++) {
		struct hv_slot *slot = &set->slot[i];

		vmbus_clear_bits(&slot->state, LUN_PRESENT);
		slot->present = false;
		if (slot->unit && slot->unit->lun == &slot->lun) {
			offline((UCB *)slot->unit);
			invalidate(slot->unit);
		}
	}
}

static int
completion_error(struct hv_disks *set, struct hv_unit *unit,
    const struct storvsc_result *result, int error)
{
	if (error == EISCONN ||
	    set->storage->vmstor_proto_version == VMSTOR_INVALID_PROTOCOL_VERSION) {
		hv_disk_shutdown(set);
	} else if (result->reset || error == EINTR || error == ECANCELED) {
		/* A reset can change readiness or media. Keep other LUNs live.
		 * A pre-submit cancellation has no outstanding command. */
		if (result->reset)
			invalidate(unit);
		if (error == EINTR)
			return (SS$_CANCEL);
		if (error == ECANCELED)
			return (SS$_ABORT);
	} else if (sense_is(result, 7, 0x27, -1)) {
		/* Current DATA PROTECT, all write-protection qualifiers. */
		((UCB *)unit)->ucb$l_devchar |= DEV$M_SWL;
		return (SS$_WRITLCK);
	} else if (error == ENXIO || sense_is(result, 5, 0x25, 0)) {
		invalidate(unit);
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

static bool
unsupported_command(const struct storvsc_result *r)
{
	return (sense_is(r, 5, 0x20, 0) || sense_is(r, 5, 0x24, 0) ||
	    (!r->scsi_status && SRB_STATUS(r->srb_status) == SRB_STATUS_INVALID_REQUEST));
}

/* Use the existing probe or bounce mapping. Only a conclusive rejection
 * or a valid page with no usable ID permits a weaker identification. */
static int
read_id(struct storvsc_softc *stor, struct storvsc_lun *dev,
    const struct hyperv_dma *dma, uint8_t page)
{
	struct storvsc_io io = { 0 };
	int error;

	error = hyperv_dma_io(dma, 0, STORVSC_VPD_BYTES, &io);
	if (error)
		return (error);
	memset(io.data, 0, io.length);
	error = hv_storvsc_vpd(stor, dev, &io, page, &dev->id);
	error = resolve_sense(stor, dev, dma, &io.result, error);
	if (stor->vmstor_proto_version == VMSTOR_INVALID_PROTOCOL_VERSION)
		return (error ? error : EIO);
	if (error == EIO && sense_is(&io.result, 5, 0x25, 0))
		return (ENXIO);
	if (error == EIO && unsupported_command(&io.result))
		return (EOPNOTSUPP);
	return (error);
}

static bool
same_id(const struct storvsc_id *a, const struct storvsc_id *b)
{
	return (a->type == b->type && a->length == b->length &&
	    !memcmp(a->value, b->value, a->length));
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
		if (unsupported_command(&io->result))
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

#ifdef HV_BOOT_CONTACT
/* Commit the geometry only after the probe has released all ownership.
 * The UCB and LUN can arrive in either order, as on the normal path. */
void
hv_disk_snapshot(struct hv_disks *set, const struct storvsc_lun *sampled)
{
	unsigned i, count = 0, bound = 0;

	if (set->storage || set->cpu || atomic_load_acq_32(&set->enabled))
		return;
	set->max_transfer = VMBUS_PAGE_SIZE;
	for (i = 0; i < HV_BOOT_SLOTS; ++i) {
		struct hv_slot *slot = &set->slot[i];
		const struct storvsc_lun *dev = &sampled[i];

		if (slot->present || dev->port || dev->path_id || dev->target_id ||
		    dev->lun != i || !supported(set, dev))
			continue;
		if (!(dev->type == 0 && dev->block_size != 2048) &&
		    !(dev->type == 5 && dev->block_size == 2048 && dev->blocks > 16))
			continue;
		slot->lun = *dev;
		slot->present = true;
		count++;
		arrive(set, slot, LUN_PRESENT);
		if (slot->unit && slot->unit->lun == &slot->lun)
			bound++;
	}
	HV_TRACE(NATIVE_SCAN, count, HV_BOOT_SLOTS, bound);
}
#endif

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
		if (ucb->ucb$v_online && unit->lun->blocks && error != EINTR && error != ECANCELED)
			invalidate(unit);
		return (status);
	}
	if (!supported(set, &dev) || (valid && (dev.blocks != unit->lun->blocks ||
	    dev.block_size != unit->lun->block_size))) {
		invalidate(unit);
		return (SS$_MEDOFL);
	}
	/* A host can replace a disk between enumeration and PACKACK.
	 * Recheck the original source and let only a full scan rebind it. */
	if (unit->lun->id.length) {
		error = read_id(set->storage, &dev, &set->data,
		    unit->lun->id.type == SVPD_UNIT_SERIAL_NUMBER ?
		    SVPD_UNIT_SERIAL_NUMBER : SVPD_DEVICE_ID);
		if (error == EISCONN ||
		    set->storage->vmstor_proto_version == VMSTOR_INVALID_PROTOCOL_VERSION) {
			hv_disk_shutdown(set);
			return (error == ETIMEDOUT ? SS$_TIMEOUT : SS$_DRVERR);
		}
		if (error || !same_id(&unit->lun->id, &dev.id)) {
			invalidate(unit);
			if (error == EINTR || error == ECANCELED)
				return (error == EINTR ? SS$_CANCEL : SS$_ABORT);
			set->storage->hs_rescan = 1;
			return (error == ETIMEDOUT ? SS$_TIMEOUT : SS$_MEDOFL);
		}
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
probe_one(struct hv_disks *set, struct storvsc_softc *stor, struct storvsc_io *io,
    const struct hyperv_dma *dma)
{
	struct hv_slot *slot = &set->slot[set->next];
	struct storvsc_lun dev = { 0 };
	int error;

	slot->detected = slot->uncertain = false;
	/* As in FreeBSD create_storvsc_request, the first adapter and its
	 * registered SCSI bus supply port and path zero. Walk sparse targets. */
	dev.target_id = set->next / HV_LUNS;
	dev.lun = set->next % HV_LUNS;
	memset(io->data, 0, INQUIRY_BYTES);
	error = hv_storvsc_inquiry(stor, &dev, io);
	error = resolve_sense(stor, &dev, dma, &io->result, error);
	if (error == ENXIO || (error == EIO && sense_is(&io->result, 5, 0x25, 0)))
		return (0);
	if (error)
		return (error);
	if (dev.type != 0 && dev.type != 5) {
		set->unsupported++;
		return (0);
	}
	error = read_id(stor, &dev, dma, SVPD_DEVICE_ID);
	if (error == EOPNOTSUPP && stor->vmstor_proto_version != VMSTOR_INVALID_PROTOCOL_VERSION)
		error = read_id(stor, &dev, dma, SVPD_UNIT_SERIAL_NUMBER);
	if (error == EISCONN || stor->vmstor_proto_version == VMSTOR_INVALID_PROTOCOL_VERSION)
		return (error ? error : EIO);
	if (error == ENXIO)
		return (0);
	if (error && error != EOPNOTSUPP) {
		/* Bad or incomplete VPD is not proof of removal. Isolate this
		 * address on both boot and rescan, preserving any prior ID. */
		slot->uncertain = true;
		return (0);
	}
	/* Do not consume UNIT ATTENTION on behalf of a bound volume. */
	error = read_media(stor, &dev, dma, io, !slot->present);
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
#ifdef HV_BOOT_DIAG
	/* One first-attach probe per readable LUN. Only the PVD signature
	 * is examined. Never print payloads or reuse a lost transfer. */
	if (set->storage == NULL) {
		unsigned n = set->next + 1;

		HV_TRACE(LUN, n, dev.type, dev.block_size);
		if (dev.blocks) {
			struct storvsc_io read = { 0 };
			bool dvd = dev.type == 5 && dev.block_size == 2048 && dev.blocks > 16;
			unsigned lba = dvd ? 16 : 0;
			bool pvd = false;

			error = hyperv_dma_io(dma, 0, dev.block_size, &read);
			if (error)
				return (error);
			memset(read.data, 0, read.length);
			HV_TRACE(READ, n, lba, read.length);
			error = hv_storvsc_read_10(stor, &dev, &read, lba, 1);
			if (!error && dvd)
				pvd = read.data[0] == 1 && read.data[1] == 'C' &&
				    read.data[2] == 'D' && read.data[3] == '0' &&
				    read.data[4] == '0' && read.data[5] == '1' && read.data[6] == 1;
			HV_TRACE(RESULT, error, read.result.transferred, pvd);
			if (error) {
				HV_TRACE(SENSE, read.result.vstor_status, read.result.srb_status,
				    read.result.scsi_status);
				if (error == EISCONN ||
				    stor->vmstor_proto_version == VMSTOR_INVALID_PROTOCOL_VERSION)
					return (error);
				slot->uncertain = true;
				return (0);
			}
		}
	}
#endif
	slot->candidate = dev;
	slot->detected = true;
	set->found++;
	return (0);
}

static bool
same_drive(const struct storvsc_lun *a, const struct storvsc_lun *b)
{
	return (same_id(&a->id, &b->id) && a->type == b->type &&
	    a->removable == b->removable &&
	    !memcmp(a->vendor, b->vendor, sizeof(a->vendor)) &&
	    !memcmp(a->product, b->product, sizeof(a->product)) &&
	    !memcmp(a->revision, b->revision, sizeof(a->revision)));
}

/* The slot and its fork stay at the same address even after removal.
 * An outstanding IRP still owns that fork and must complete exactly once.
 * Never reset a bound unit's generation or silently replace a mount. */
static bool
reconcile(struct hv_disks *set, struct hv_slot *slot)
{
	struct hv_unit *unit;
	struct storvsc_lun *dev = &slot->candidate;
	UCB *ucb;
	unsigned n = 1 + (slot - set->slot);

	/* Close the late-unit handshake before changing its source. A unit
	 * already consuming it at power IPL finishes before the next fork. */
	if (vmbus_clear_bits(&slot->state, LUN_PRESENT) & UNIT_BINDING)
		return (false);
	mb();
	unit = slot->unit;
	if (unit == NULL || unit->lun != &slot->lun) {
		slot->present = slot->detected;
		if (slot->present) {
			slot->lun = *dev;
			arrive(set, slot, LUN_PRESENT);
		}
		return (true);
	}

	ucb = (UCB *)unit;
	if (ucb->ucb$w_unit != n || ucb->ucb$w_size < sizeof(*unit) ||
	    ucb->ucb$l_ddb != set->ddb || ucb->ucb$l_crb != set->crb ||
	    ucb->ucb$b_devclass != DC$_DISK)
		return (true);
	if (slot->uncertain) {
		/* An inconclusive probe cannot confirm removal or identity. */
		invalidate(unit);
		return (true);
	}
	if (slot->detected && slot->present && ucb->ucb$v_online &&
	    same_drive(&slot->lun, dev)) {
		if (slot->lun.blocks != dev->blocks || slot->lun.block_size != dev->block_size) {
			invalidate(unit);
			if (!(ucb->ucb$l_devchar & DEV$M_MNT)) {
				slot->lun = *dev;
				geometry(unit);
			}
		}
		return (true);
	}
	if (slot->present || ucb->ucb$v_online) {
		invalidate(unit);
		offline(ucb);
		slot->present = false;
	}
	if (slot->detected && available(set, ucb, n)) {
		slot->lun = *dev;
		slot->present = true;
		publish(set, slot);
	}
	return (true);
}

/* Query the target through LUN zero even if no drive occupies that slot.
 * Fall back to sequential INQUIRY on this target only. A missing or
 * untrusted transport completion forbids reuse of the mapped buffer. */
static int
report_luns(struct hv_disks *set, struct storvsc_softc *stor,
    const struct hyperv_dma *dma, bool *changed)
{
	struct storvsc_lun dev = { 0 };
	struct storvsc_io io = { 0 };
	int error;

	set->target_mask = UINT64_MAX;
	if (stor->hs_props.max_transfer_bytes < STORVSC_REPORT_LUNS_BYTES)
		return (0);
	error = hyperv_dma_io(dma, 0, STORVSC_REPORT_LUNS_BYTES, &io);
	if (error)
		return (error);
	dev.target_id = set->next / HV_LUNS;
	memset(io.data, 0xff, io.length);
	error = hv_storvsc_report_luns(stor, &dev, &io, &set->target_mask);
	if (!error)
		return (0);
	error = resolve_sense(stor, &dev, dma, &io.result, error);
	if (error == EISCONN || stor->vmstor_proto_version == VMSTOR_INVALID_PROTOCOL_VERSION)
		return (error);
	/* This command may have consumed a medium change on LUN zero.
	 * A successful fallback TUR must not hide it from a valid volume. */
	*changed = io.result.reset || unready(&io.result) ||
	    (io.result.scsi_status == 2 && !current(&io.result));
	set->target_mask = UINT64_MAX;
	return (0);
}

/* One target and at most HV_SCAN_BATCH actual INQUIRYs per fork.
 * The boot probe has its own page. Later scans
 * borrow the worker's idle data mapping, even on an initially empty bus.
 * Publish only after the final probe on a still-connected channel. */
int
hv_disk_scan(struct hv_disks *set, struct storvsc_softc *stor)
{
	struct storvsc_io io = { 0 };
	bool boot = set->storage == NULL;
	const struct hyperv_dma *dma = boot ? &set->probe : &set->data;
	unsigned count = 0, lun;
	bool changed = false;
	int error;

	if (set->commit == HV_DISKS)
		return (EBUSY);
	if (!set->next) {
		set->found = set->unsupported = set->empty = 0;
		if (boot) {
			error = hyperv_dma_alloc(&set->probe, VMBUS_PAGE_SIZE);
			if (error)
				return (error);
		}
		/* QUERYPROPERTIES can return a different limit on reopen. */
		set->max_transfer = stor->hs_props.max_transfer_bytes;
		if (set->max_transfer > HV_MAX_IO)
			set->max_transfer = HV_MAX_IO;
		set->max_transfer &= ~(VMS_BLOCK - 1);
		if (!set->max_transfer)
			return (EINVAL);
	}
	error = hyperv_dma_io(dma, 0, INQUIRY_BYTES, &io);
	if (error)
		return (error);
	if (set->next < HV_DISKS && set->next % HV_LUNS == 0) {
		error = report_luns(set, stor, dma, &changed);
		if (error)
			return (error);
	}
	for (lun = set->next % HV_LUNS; lun < HV_LUNS && set->next < HV_DISKS;
	    lun++, set->next++) {
		struct hv_slot *slot = &set->slot[set->next];

		if (!(set->target_mask & ((uint64_t)1 << lun))) {
			/* Reconcile omissions, including a now-empty target, only
			 * when the entire scan has finished. */
			slot->detected = slot->uncertain = false;
			continue;
		}
		if (count == HV_SCAN_BATCH)
			break;
		count++;
		error = probe_one(set, stor, &io, dma);
		if (stor->vmstor_proto_version == VMSTOR_INVALID_PROTOCOL_VERSION)
			return (error ? error : EIO);
		if (error) {
			if (error == EISCONN || (boot && error != ETIMEDOUT && error != ECANCELED))
				return (error);
			slot->uncertain = true;
		} else if (!lun && changed && slot->present && slot->detected &&
		    same_drive(&slot->lun, &slot->candidate))
			slot->uncertain = true;
	}
	if (set->next < HV_DISKS)
		return (0);
	if (boot) {
		hyperv_dma_free(&set->probe);
		error = hyperv_dma_alloc(&set->data, HV_MAX_IO + VMBUS_PAGE_SIZE);
		if (error)
			return (error);
		set->storage = stor;
	}
	/* All targets have now been probed, including after reconnect. */
	atomic_store_rel_32(&set->enabled, 1);
	while (set->commit < HV_DISKS && reconcile(set, &set->slot[set->commit]))
		set->commit++;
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
	set->next = set->commit = set->found = set->unsupported = set->empty = 0;
}
