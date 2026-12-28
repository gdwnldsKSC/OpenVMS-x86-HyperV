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

/* The fork and the unit-init callback can arrive in either order. Only
 * the second arrival may bind the disk. The scan is immutable thereafter. */
static void
arrive(struct hv_disks *set, struct hv_slot *slot, unsigned flag)
{
	struct hv_unit *unit;
	UCB *ucb;
	uint32_t old;
	uint64_t cylinders;
	unsigned side;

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
	unit->disk.ucb$q_maxblock_64 =
	    slot->lun.blocks * (slot->lun.block_size / VMS_BLOCK);
	unit->disk.ucb$l_maxbcnt = set->max_transfer;
	/* Virtual 512-byte sectors, with a bounded packed CHS address. */
	side = unit->disk.ucb$q_maxblock_64 <= 65535ULL * 64 * 64 ? 64 : 255;
	cylinders = 1 + (unit->disk.ucb$q_maxblock_64 - 1) / (side * side);
	ucb->ucb$b_sectors = side;
	ucb->ucb$b_tracks = side;
	ucb->ucb$w_cylinders = cylinders > 65535 ? 65535 : cylinders;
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

/* Only current sense describes this command. Do not classify short,
 * deferred or unknown errors as missing LUNs. */
static bool
sense_is(const struct storvsc_result *r, unsigned key, unsigned asc, int ascq)
{
	const uint8_t *s = r->sense;

	if (r->scsi_status != 2 || r->sense_len < 8)
		return (false);
	switch (s[0] & 0x7f) {
	case 0x70:
		return (r->sense_len >= 14 && s[7] >= 6 && (s[2] & 15) == key &&
		    s[12] == asc && (ascq < 0 || s[13] == ascq));
	case 0x72:
		return ((s[1] & 15) == key && s[2] == asc && (ascq < 0 || s[3] == ascq));
	default:
		return (false);
	}
}

/* Leave an invalidated primary and its DMA mapping resident. The
 * host might still be using it. Media changes invalidate only that LUN
 * because we cannot safely reuse the original capacity for new media. */
int
hv_disk_error(struct hv_disks *set, struct hv_unit *unit,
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
	} else if (error == ENXIO || sense_is(result, 2, 0x3a, 0) ||
	    sense_is(result, 6, 0x28, 0)) {
		offline((UCB *)unit);
		return (SS$_MEDOFL);
	}
	return (error == ETIMEDOUT ? SS$_TIMEOUT : SS$_DRVERR);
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
	if (error == ENXIO || (error == EIO && sense_is(&io->result, 5, 0x25, 0)))
		return (0);
	if (error)
		return (error);
	if (dev.type != 0 && dev.type != 5) {
		set->unsupported++;
		return (0);
	}
	memset(io->data, 0, INQUIRY_BYTES);
	error = hv_storvsc_read_capacity(stor, &dev, io);
	if (error == EIO && sense_is(&io->result, 2, 0x3a, 0)) {
		set->empty++;
		return (0);
	}
	if (error == EOPNOTSUPP) {
		set->unsupported++;	/* READ CAPACITY(16) required */
		return (0);
	}
	if (error)
		return (error);
	if (dev.block_size > set->max_transfer ||
	    (dev.block_size != 512 && dev.block_size != 2048 && dev.block_size != 4096)) {
		set->unsupported++;
		return (0);
	}
	set->slot[set->next].lun = dev;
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
			if (set->slot[i].lun.blocks)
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
	for (i = 0; i < set->next; i++)
		memset(&set->slot[i].lun, 0, sizeof(set->slot[i].lun));
	set->next = set->found = set->unsupported = set->empty = 0;
}
