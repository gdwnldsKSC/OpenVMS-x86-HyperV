/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/* OpenVMS direct disk I/O. Keep host access confined to resident
 * driver memory. Only the executive handles the caller's address space. */
#include "vms_disk.h"
#ifdef HV_BOOT_CONTACT
#include "vms_boot.h"
#include "vms_children.h"
#endif
#include "hv_qio.h"
#include <devdef.h>
#include <spldef.h>
#include <dyndef.h>
#include <iobddef.h>
#include <extdef.h>
#include <irpdef.h>
#include <exe_routines.h>
#include <ioc_routines.h>
#include <iodef.h>
#include <ssdef.h>

/* The executive sorts pending IRPs by priority, FIFO within a priority.
 * Give every request on this UCB the same priority so a flush cannot
 * pass queued writes, or a later write pass the flush. */
static int
enqueue(IRP *irp, UCB *ucb)
{
	irp->irp$b_pri = 0;
	return (exe_std$qiodrvpkt(irp, ucb));
}

#define AFTER_WRITE (IO$M_FILE_FLUSH | IO$M_BARRIER)

#ifdef HV_BOOT_DIAG
/* Apply the diagnostic image's policy independently of mutable UCB
 * characteristics and before interpreting any function modifiers. */
static bool
diag_output(const IRP *irp)
{
	return (irp->irp$v_fcode == IO$_WRITELBLK || irp->irp$v_fcode == IO$_WRITEPBLK ||
	    irp->irp$v_fcode == IO$_FLUSH);
}
#endif

/* The executive can deliver extended write modifiers in the IRP status
 * bits. BARRIER shares a bit with READ_TO_EOF and is write-only here. */
static bool
flush_after(const IRP *irp)
{
	return ((irp->irp$l_func & AFTER_WRITE) != 0 ||
	    irp->irp$v_file_flush || irp->irp$v_barrier);
}

/* Revalidate the operation at fork IPL as well as in the FDT. A disk
 * can become write-locked while this request waits behind another IRP.
 * These reads and writes never retry, including with INHRETRY set. */
static int
check_function(UCB *ucb, const IRP *irp, bool *writing)
{
	unsigned func = irp->irp$l_func;

	if ((func & AFTER_WRITE) && !(func & IO$M_EXFUNC))
		return (SS$_ILLIOFUNC);
	switch (func & ~(IO$M_INHRETRY | IO$M_EXFUNC | AFTER_WRITE)) {
	case IO$_READLBLK:
	case IO$_READPBLK:
		if (func & AFTER_WRITE)
			return (SS$_ILLIOFUNC);
		*writing = false;
		break;
	case IO$_WRITELBLK:
	case IO$_WRITEPBLK:
		if (((struct hv_unit *)ucb)->lun->type != 0 ||
		    (ucb->ucb$l_devchar & (DEV$M_SWL | DEV$M_ODV)) != DEV$M_ODV)
			return (SS$_WRITLCK);
		*writing = true;
		break;
	default:
		return (SS$_ILLIOFUNC);
	}
	if (irp->irp$q_qio_p4 != 0 && irp->irp$q_qio_p4 != HV_QIO_FUA)
		return (SS$_BADPARAM);
	if (irp->irp$q_qio_p4 && ((struct hv_unit *)ucb)->lun->type != 0)
		return (SS$_ILLIOFUNC);
	return (SS$_NORMAL);
}

static int
check_address(UCB *ucb, const IRP *irp, uint64_t bytes, uint64_t *address)
{
	uint64_t blocks = ((struct hv_unit *)ucb)->disk.ucb$q_maxblock_64;
	uint64_t lbn = irp->irp$q_qio_p3;
	uint32_t cyl, track, sector;

	if (!blocks)
		return (SS$_MEDOFL);
	/* Accept sign-extended longword arguments from 32-bit callers. */
	if (lbn == (uint64_t)(int32_t)lbn)
		lbn = (uint32_t)lbn;
	if (irp->irp$v_fcode == IO$_READPBLK || irp->irp$v_fcode == IO$_WRITEPBLK) {
		cyl = lbn >> 16;
		track = (lbn >> 8) & 255;
		sector = lbn & 255;
		if (lbn > UINT32_MAX || cyl >= ucb->ucb$w_cylinders ||
		    track >= ucb->ucb$b_tracks || sector >= ucb->ucb$b_sectors)
			return (SS$_IVADDR);
		lbn = (cyl * ucb->ucb$b_tracks + track) * ucb->ucb$b_sectors + sector;
	}

	if (bytes > ((struct hv_unit *)ucb)->disk.ucb$l_maxbcnt || bytes > HV_MAX_IO)
		return (SS$_BADPARAM);
	if (lbn >= blocks || (bytes + VMS_BLOCK - 1) / VMS_BLOCK > blocks - lbn)
		return (SS$_IVADDR);
#ifdef HV_BOOT_CONTACT
	{
		int error = hv_boot_range(((struct hv_unit *)ucb)->lun, lbn, bytes, NULL);

		if (error)
			return (error == ERANGE ? SS$_IVADDR : SS$_BADPARAM);
	}
#endif
	if (address)
		*address = lbn;
	return (SS$_NORMAL);
}

#ifdef HV_BOOT_CONTACT
/* Only plain logical reads and local volume controls. Recheck the
 * operation in the fork even if a request bypassed the FDT. */
static int
boot_function(const IRP *irp)
{
	if (diag_output(irp))
		return (SS$_WRITLCK);
	if (irp->irp$l_func == IO$_PACKACK || irp->irp$l_func == IO$_AVAILABLE)
		return (SS$_NORMAL);
	if (irp->irp$l_func != IO$_READLBLK)
		return (SS$_ILLIOFUNC);
	if (irp->irp$q_qio_p4 != 0)
		return (SS$_BADPARAM);
	return (SS$_NORMAL);
}
#endif

/* Capture the medium generation before locking P1. A failed lock can
 * consume the IRP. While queued, MEDIA holds the generation and P3
 * retains the original address for validation at fork IPL. */
int
hv_qio_fdt(IRP *irp, PCB *pcb, UCB *ucb, CCB *ccb)
{
	uint64_t bytes = irp->irp$q_qio_p2;
	uint64_t lbn;
	uint32_t generation;
	bool writing;
	int status;

	/* A reconnect and PACKACK can reuse this UCB. Never stamp a
	 * request accepted against the old binding with a later generation. */
	if (ucb->ucb$w_size < sizeof(struct hv_unit))
		return (exe_std$abortio(irp, pcb, ucb, SS$_DEVOFFLINE));
	generation = atomic_load_acq_32(&((struct hv_unit *)ucb)->generation);
	if (hv_qio_target(ucb) == NULL)
		return (exe_std$abortio(irp, pcb, ucb, SS$_DEVOFFLINE));
#ifdef HV_BOOT_CONTACT
	HV_TRACE(QIO, ucb->ucb$w_unit, irp->irp$l_func, bytes);
	status = boot_function(irp);
	if (status != SS$_NORMAL)
		return (exe_std$abortio(irp, pcb, ucb, status));
#endif
#ifdef HV_BOOT_DIAG
	if (diag_output(irp))
		return (exe_std$abortio(irp, pcb, ucb, SS$_WRITLCK));
#endif
	/* No buffer to lock for a cache or volume control. */
	if (irp->irp$l_func == IO$_FLUSH || irp->irp$l_func == IO$_PACKACK ||
	    irp->irp$l_func == IO$_AVAILABLE) {
		if (irp->irp$l_func == IO$_FLUSH && ((struct hv_unit *)ucb)->lun->type != 0)
			return (exe_std$abortio(irp, pcb, ucb, SS$_ILLIOFUNC));
		irp->irp$q_media = generation;
		irp->irp$l_bcnt = 0;
		return (enqueue(irp, ucb));
	}
	status = check_function(ucb, irp, &writing);
	if (status == SS$_NORMAL)
		status = check_address(ucb, irp, bytes, &lbn);
	if (status != SS$_NORMAL)
		return (exe_std$abortio(irp, pcb, ucb, status));
	if (!bytes && writing && flush_after(irp)) {
		irp->irp$l_bcnt = 0;
		irp->irp$v_func = 0;
		irp->irp$q_media = generation;
		return (enqueue(irp, ucb));
	}
	if (!bytes) {
		irp->irp$l_iost1 = ucb->ucb$v_valid ? SS$_NORMAL : SS$_VOLINV;
		irp->irp$l_iost2 = 0;
		return (exe_std$finishio(irp, ucb));
	}
	if (writing)
		status = exe_std$writelock(irp, pcb, ucb, ccb,
		    (VOID_PQ)irp->irp$q_qio_p1, (int)bytes, NULL);
	else
		status = exe_std$readlock(irp, pcb, ucb, ccb,
		    (VOID_PQ)irp->irp$q_qio_p1, (int)bytes, NULL);
	if (status != SS$_NORMAL)
		return (status);
	/* One locked request is one executive segment. SCSI chunking is
	 * private to the worker. IOPOST uses the original and accumulated
	 * counts to decide whether to submit another segment to START. */
	irp->irp$l_abcnt = 0;
	irp->irp$l_obcnt = irp->irp$l_bcnt;
	irp->irp$q_segvbn = lbn;
	irp->irp$v_func = !writing;
	irp->irp$q_media = generation;
	return (enqueue(irp, ucb));
}

/* Wait for a matched non-IMMED completion, including after the last
 * chunk of a barrier write. Always propagate transport loss first. */
static int
flush_disk(struct hv_disks *set, struct hv_unit *unit)
{
	struct storvsc_result result;
	int error, status;

	if (unit->lun->type != 0)
		return (SS$_ILLIOFUNC);
	if (hv_rescan_needed())
		return (SS$_VOLINV);
	error = hv_storvsc_sync_cache_10(set->storage, unit->lun, &result);
	if (!error)
		return (SS$_NORMAL);
	status = hv_disk_error(set, unit, &result, error);
	return (status == SS$_DRVERR ? SS$_FLUSHFAIL : status);
}

/* The DMA offset and the disk offset advance together. Count only
 * whole blocks acknowledged by a matching, successful SCSI response. */
static int
command(struct hv_disks *set, struct hv_unit *unit, uint64_t first,
    uint32_t offset, uint32_t length, bool writing, bool fua, uint32_t *confirmed)
{
	struct storvsc_io io = { 0 };
	const struct storvsc_lun *dev = unit->lun;
	uint32_t bs = dev->block_size, blocks = length / bs;
	uint64_t lba = first + offset / bs;
	bool wide;
	int error;

	/* An intervening hint may refer to this LUN. Do not continue a
	 * split transfer or commit a staged edge write across the hint. */
	if (hv_rescan_needed())
		return (SS$_VOLINV);
	if (!blocks || length % bs || hyperv_dma_io(&set->data, offset, length, &io))
		return (SS$_DRVERR);
	/* Check the last native sector as well as the first, per chunk. */
	wide = lba > UINT32_MAX || blocks > UINT16_MAX || blocks - 1 > UINT32_MAX - lba;
	if (writing) {
		error = wide ? hv_storvsc_write_16(set->storage, dev, &io, lba, blocks, fua) :
		    hv_storvsc_write_10_fua(set->storage, dev, &io, (uint32_t)lba, blocks, fua);
		if (!io.result.scsi_status)
			*confirmed += io.result.transferred / bs * bs;
	} else
		error = wide ? hv_storvsc_read_16(set->storage, dev, &io, lba, blocks, fua) :
		    hv_storvsc_read_10_fua(set->storage, dev, &io, (uint32_t)lba, blocks, fua);
	if (error)
		return (hv_disk_error(set, unit, &io.result, error));
	return (SS$_NORMAL);
}

/* Read just the edge sectors we must preserve. A short user copy must
 * fail before the first write, even for a split transfer. */
static int
stage_write(struct hv_disks *set, struct hv_unit *unit, IRP *irp,
    uint64_t first, uint32_t skip, uint32_t end)
{
	uint32_t bytes = irp->irp$l_bcnt, bs = unit->lun->block_size;
	int copied = 0, status;

	if (skip) {
		status = command(set, unit, first, 0, bs, false, false, NULL);
		if (status != SS$_NORMAL)
			return (status);
	}
	if (skip + bytes < end && (!skip || end > bs)) {
		status = command(set, unit, first, end - bs, bs, false, false, NULL);
		if (status != SS$_NORMAL)
			return (status);
	}
	status = ioc$move_from_user((uint8_t *)set->data.vaddr + skip, bytes,
	    irp->irp$pq_extent, irp->irp$l_extent_boff, &copied);
	if (!(status & 1))
		return (status);
	return (copied == bytes ? SS$_NORMAL : SS$_DRVERR);
}

/* Serialize the full read-modify-write under the shared fork lock.
 * Exclude the leading and trailing preserved bytes from the disk IOSB. */
static int
transfer(struct hv_disks *set, struct hv_unit *unit, IRP *irp, bool writing, int *moved)
{
	uint32_t bs = unit->lun->block_size, bytes = irp->irp$l_bcnt;
	uint32_t ratio = bs / VMS_BLOCK;
	uint64_t first = irp->irp$q_media / ratio;
	uint32_t skip = (irp->irp$q_media % ratio) * VMS_BLOCK;
	uint32_t limit = set->max_transfer / bs * bs;
	uint32_t end = (skip + bytes + bs - 1) / bs * bs;
	uint32_t offset, chunk, confirmed = 0;
	bool fua = irp->irp$q_qio_p4 == HV_QIO_FUA;
	int status;

	if (!bytes || !limit || end > set->data.size || !irp->irp$pq_extent)
		return (SS$_DRVERR);
	memset(set->data.vaddr, 0, end);
	if (writing) {
		status = stage_write(set, unit, irp, first, skip, end);
		if (status != SS$_NORMAL)
			return (status);
	}
	for (offset = 0; offset < end; offset += chunk) {
		chunk = end - offset;
		if (chunk > limit)
			chunk = limit;
		status = command(set, unit, first, offset, chunk, writing, fua, &confirmed);
		if (writing && confirmed > skip)
			*moved = confirmed - skip > bytes ? bytes : confirmed - skip;
		if (status != SS$_NORMAL)
			return (status);
	}
	if (writing)
		return (SS$_NORMAL);
	status = ioc$move_to_user((uint8_t *)set->data.vaddr + skip, bytes,
	    irp->irp$pq_extent, irp->irp$l_extent_boff, moved);
	if ((unsigned)*moved > bytes) {
		*moved = 0;
		return (SS$_DRVERR);
	}
	if ((status & 1) && *moved != bytes)
		return (SS$_DRVERR);
	return (status);
}

/* Recheck the executive cancel bit before each split command and on
 * every empty-ring poll. Recovery itself is not interruptible. */
static bool
cancelled(void *arg)
{
	return (((volatile UCB *)arg)->ucb$v_cancel != 0);
}

static int
active_qio(struct hv_disks *set, struct hv_slot *slot, IRP *irp, int *moved)
{
	UCB *ucb = (UCB *)slot->unit;
	uint64_t lbn;
	bool writing;
	int status;

#ifdef HV_BOOT_DIAG
	/* A request delivered directly to START bypasses the FDT. */
	if (diag_output(irp))
		return (SS$_WRITLCK);
#endif
	if (irp->irp$l_func == IO$_FLUSH)
		status = ucb->ucb$v_valid ? flush_disk(set, slot->unit) : SS$_VOLINV;
	else if (irp->irp$l_func == IO$_PACKACK)
		status = hv_disk_packack(set, slot->unit);
	else if (irp->irp$l_func == IO$_AVAILABLE) {
		status = SS$_NORMAL;
#ifndef HV_BOOT_DIAG
		if (ucb->ucb$v_valid && slot->lun.type == 0)
			status = flush_disk(set, slot->unit);
#endif
		if (status == SS$_NORMAL)
			hv_disk_release(slot->unit);
	} else {
		status = check_function(ucb, irp, &writing);
		if (status == SS$_NORMAL && irp->irp$v_func != !writing)
			status = SS$_ILLIOFUNC;
		if (status == SS$_NORMAL && !ucb->ucb$v_valid)
			status = SS$_VOLINV;
		if (status == SS$_NORMAL)
			status = check_address(ucb, irp, irp->irp$l_bcnt, &lbn);
		if (status == SS$_NORMAL && irp->irp$l_bcnt) {
			irp->irp$q_media = lbn;
			status = transfer(set, slot->unit, irp, writing, moved);
		}
		if (status == SS$_NORMAL && writing && flush_after(irp))
			status = flush_disk(set, slot->unit);
	}
	return (status);
}

#ifdef HV_BOOT_CONTACT
/* Acknowledgment permits the test read. The new contact revalidates the
 * controller and geometry before issuing READ(10) for that LUN alone. */
static int
boot_qio(struct hv_unit *unit, IRP *irp, int *moved)
{
	UCB *ucb = (UCB *)unit;
	unsigned bytes = irp->irp$l_bcnt;
	uint64_t lbn;
	uint8_t *data;
	int status;

	status = boot_function(irp);
	if (status != SS$_NORMAL)
		return (status);
	if (irp->irp$l_func == IO$_PACKACK) {
		ucb->ucb$v_valid = 1;
		return (SS$_NORMAL);
	}
	if (irp->irp$l_func == IO$_AVAILABLE) {
		hv_disk_release(unit);
		return (SS$_NORMAL);
	}
	if (!ucb->ucb$v_valid)
		return (SS$_VOLINV);
	if (!irp->irp$v_func || !irp->irp$pq_extent)
		return (SS$_BADPARAM);
	status = check_address(ucb, irp, bytes, &lbn);
	if (status != SS$_NORMAL)
		return (status);
	if (lbn != irp->irp$q_segvbn || bytes != irp->irp$l_obcnt || irp->irp$l_abcnt)
		return (SS$_BADPARAM);
	status = hv_boot_read_block(unit, lbn, bytes, &data);
	if (status != SS$_NORMAL)
		return (status);
	if (ucb->ucb$v_cancel)
		status = SS$_CANCEL;
	else {
		status = ioc$move_to_user(data, bytes, irp->irp$pq_extent,
		    irp->irp$l_extent_boff, moved);
		if ((unsigned)*moved > bytes) {
			*moved = 0;
			status = SS$_DRVERR;
		} else if ((status & 1) && *moved != bytes)
			status = SS$_DRVERR;
	}
	hv_boot_clear_block();
	return (status);
}
#endif

/* One active IRP per UCB. All forks run with the same IOLOCK8 held, so
 * the primary ring and bounce buffer are serialized across units. */
void
hv_qio_fork(int64 fr3, int64 fr4, FKB *fork)
{
	struct hv_slot *slot = (struct hv_slot *)fork;
	UCB *ucb = (UCB *)slot->unit;
	IRP *irp = ucb->ucb$l_irp;
	struct hv_disks *set;
	bool ready;
	int status, moved = 0;

	if (irp == NULL || irp != (IRP *)(intptr_t)fr3)
		return;
	set = hv_qio_target(ucb);
	ready = set != NULL && !ucb->ucb$v_cancel && hv_qio_ready();
	if (ucb->ucb$v_cancel)
		status = SS$_CANCEL;
	else if (!ready)
		status = SS$_DEVOFFLINE;
	else if (irp->irp$q_media != atomic_load_acq_32(&slot->unit->generation))
		status = SS$_VOLINV;
#ifdef HV_BOOT_CONTACT
	else
		status = boot_qio(slot->unit, irp, &moved);
	HV_TRACE(QIO_DONE, status, moved, ucb->ucb$w_unit);
#else
	else if (hv_rescan_needed()) {
		slot->held = irp;
		return;
	} else {
		/* Only this serialized worker uses the channel. Drop the UCB
		 * reference before REQCOM can dispatch another request. */
		set->storage->hs_cancel_arg = ucb;
		set->storage->hs_cancelled = cancelled;
		status = active_qio(set, slot, irp, &moved);
		set->storage->hs_cancelled = NULL;
		set->storage->hs_cancel_arg = NULL;
	}
	if (ready)
		hv_rescan_needed();
#endif
	/* The disk IOSB has a 32-bit byte count starting at byte two.
	 * REQCOM may immediately start another IRP on this same slot. */
	ioc_std$reqcom((status & 0xffffU) | ((uint32_t)moved << 16),
	    (uint32_t)moved >> 16, ucb);
}

void
hv_qio_start(IRP *irp, UCB *ucb)
{
	/* Even offline requests finish asynchronously. REQCOM can start
	 * the next queued request before returning to this driver. */
	struct hv_disks *set = hv_disk_owner(ucb);
	FKB *fork;

#ifdef HV_BOOT_CONTACT
	HV_TRACE(START_IO, ucb->ucb$w_unit, irp->irp$l_func, irp->irp$l_bcnt);
	if (irp->irp$v_fcode == IO$_READLBLK)
		HV_TRACE(COUNTS, irp->irp$l_obcnt, irp->irp$l_abcnt, irp->irp$l_bcnt);
#endif
	if (!set || !set->cpu) {
		ioc_std$reqcom(SS$_DEVOFFLINE, 0, ucb);
		return;
	}
	fork = &set->slot[ucb->ucb$w_unit - 1].fork;
	fork->fkb$w_size = sizeof(*fork);
	fork->fkb$b_type = DYN$C_FRK;
	fork->fkb$b_flck = SPL$C_IOLOCK8;
	fork->fkb$l_fpc = hv_qio_fork;
	fork->fkb$q_fr3 = (intptr_t)irp;
	fork->fkb$q_fr4 = 0;
	mb();
	exe_std$iofork_cpu(fork, set->cpu);
}
