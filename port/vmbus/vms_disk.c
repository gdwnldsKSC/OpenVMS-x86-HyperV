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
#define VMS_BLOCK 512U
#define INQUIRY_BYTES 36U

static bool
available(const struct hv_disks *set, const UCB *ucb, unsigned number)
{
	return (ucb->ucb$w_unit == number && ucb->ucb$w_size >= sizeof(struct hv_unit) &&
	    ucb->ucb$l_ddb == set->ddb && ucb->ucb$l_crb == set->crb &&
	    !ucb->ucb$v_power && !ucb->ucb$v_tim && !ucb->ucb$v_online &&
	    !ucb->ucb$v_valid && !(ucb->ucb$l_devchar & (DEV$M_MNT | DEV$M_AVL)));
}

/* The fork and the unit-init callback can arrive in either order. Only
 * the second arrival may bind the disk. The scan is immutable thereafter. */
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
	if (!available(set, ucb, 1 + (slot - set->slot)) ||
	    ucb->ucb$b_devclass != DC$_MISC) {
		vmbus_clear_bits(&slot->state, UNIT_PRESENT);
		return;
	}
	unit->lun = &slot->lun;
	unit->disk.ucb$q_maxblock_64 =
	    slot->lun.blocks * (slot->lun.block_size / VMS_BLOCK);
	unit->disk.ucb$l_maxbcnt = set->max_transfer;
	ucb->ucb$w_devbufsiz = VMS_BLOCK;
	ucb->ucb$b_devtype = DT$_GENERIC_DK;
	ucb->ucb$l_devchar &= ~DEV$M_ODV;
	ucb->ucb$l_devchar |= DEV$M_RND | DEV$M_DIR | DEV$M_FOD |
	    DEV$M_SHR | DEV$M_IDV | DEV$M_SWL;
	/* No valid volume, available device or online I/O path yet. */
	mb();
	ucb->ucb$b_devclass = DC$_DISK;
}

/* Called during serialized configuration, never with a borrowed UCB. */
int
hv_disk_unit(struct hv_disks *set, UCB *ucb)
{
	struct hv_slot *slot;
	struct hv_unit *unit = (struct hv_unit *)ucb;
	unsigned n = ucb->ucb$w_unit;

	if (!n || n >= HV_UNITS || !available(set, ucb, n))
		return (SS$_DEVOFFLINE);
	slot = &set->slot[n - 1];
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
sense_is(const struct storvsc_result *r, unsigned key, unsigned asc)
{
	const uint8_t *s = r->sense;

	if (r->scsi_status != 2 || r->sense_len < 8)
		return (false);
	switch (s[0] & 0x7f) {
	case 0x70:
		return (r->sense_len >= 14 && s[7] >= 6 && (s[2] & 15) == key &&
		    s[12] == asc && s[13] == 0);
	case 0x72:
		return ((s[1] & 15) == key && s[2] == asc && s[3] == 0);
	default:
		return (false);
	}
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
	if (error == ENXIO || (error == EIO && sense_is(&io->result, 5, 0x25)))
		return (0);
	if (error)
		return (error);
	if (dev.type != 0 && dev.type != 5) {
		set->unsupported++;
		return (0);
	}
	memset(io->data, 0, INQUIRY_BYTES);
	error = hv_storvsc_read_capacity(stor, &dev, io);
	if (error == EIO && sense_is(&io->result, 2, 0x3a)) {
		set->empty++;
		return (0);
	}
	if (error == EOPNOTSUPP) {
		set->unsupported++;	/* READ CAPACITY(16) required */
		return (0);
	}
	if (error)
		return (error);
	if (dev.block_size != 512 && dev.block_size != 2048 && dev.block_size != 4096) {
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
		if (set->max_transfer > 128 * 1024)
			set->max_transfer = 128 * 1024;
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

	if (set->probe.vaddr)
		hyperv_dma_free(&set->probe);
	for (i = 0; i < set->next; i++)
		memset(&set->slot[i].lun, 0, sizeof(set->slot[i].lun));
	set->next = set->found = set->unsupported = set->empty = 0;
}
