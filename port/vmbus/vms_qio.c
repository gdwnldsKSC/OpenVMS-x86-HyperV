/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/* OpenVMS direct disk reads. Keep host access confined to resident
 * driver memory. Only the executive handles the caller's address space. */
#include "vms_disk.h"
#include <spldef.h>
#include <dyndef.h>
#include <iobddef.h>
#include <extdef.h>
#include <irpdef.h>
#include <exe_routines.h>
#include <ioc_routines.h>
#include <iodef.h>
#include <ssdef.h>

static int
check_range(const struct hv_unit *unit, uint64_t lbn, uint64_t bytes)
{
	uint64_t blocks = unit->disk.ucb$q_maxblock_64;

	if (bytes > unit->disk.ucb$l_maxbcnt || bytes > HV_MAX_READ)
		return (SS$_BADPARAM);
	if (lbn >= blocks || bytes > (blocks - lbn) * VMS_BLOCK)
		return (SS$_IVADDR);
	return (SS$_NORMAL);
}

/* Keep the original function code through executive dispatch. Decode P3
 * once, before locking P1. A failed READLOCK can consume the IRP. */
int
hv_read_fdt(IRP *irp, PCB *pcb, UCB *ucb, CCB *ccb)
{
	uint64_t bytes = irp->irp$q_qio_p2;
	uint64_t lbn = irp->irp$q_qio_p3;
	uint32_t cyl, track, sector;
	int status;

	if (hv_read_target(ucb) == NULL)
		return (exe_std$abortio(irp, pcb, ucb, SS$_DEVOFFLINE));
	/* Queue volume state changes on the same UCB as data requests.
	 * Neither function has a process buffer or issues a host write. */
	if (irp->irp$l_func == IO$_PACKACK || irp->irp$l_func == IO$_AVAILABLE) {
		irp->irp$l_bcnt = 0;
		return (exe_std$qiodrvpkt(irp, ucb));
	}
	/* Accept sign-extended longword arguments from 32-bit callers. */
	if (lbn == (uint64_t)(int32_t)lbn)
		lbn = (uint32_t)lbn;
	/* No automatic retries, including when INHRETRY is specified. */
	switch (irp->irp$l_func & ~IO$M_INHRETRY) {
	case IO$_READLBLK:
		break;
	case IO$_READPBLK:
		cyl = lbn >> 16;
		track = (lbn >> 8) & 255;
		sector = lbn & 255;
		if (lbn > UINT32_MAX || cyl >= ucb->ucb$w_cylinders ||
		    track >= ucb->ucb$b_tracks || sector >= ucb->ucb$b_sectors)
			return (exe_std$abortio(irp, pcb, ucb, SS$_IVADDR));
		lbn = (cyl * ucb->ucb$b_tracks + track) * ucb->ucb$b_sectors + sector;
		break;
	default:
		return (exe_std$abortio(irp, pcb, ucb, SS$_ILLIOFUNC));
	}
	status = check_range((struct hv_unit *)ucb, lbn, bytes);
	if (status != SS$_NORMAL)
		return (exe_std$abortio(irp, pcb, ucb, status));
	if (!bytes) {
		irp->irp$l_iost1 = ucb->ucb$v_valid ? SS$_NORMAL : SS$_VOLINV;
		irp->irp$l_iost2 = 0;
		return (exe_std$finishio(irp, ucb));
	}
	status = exe_std$readlock(irp, pcb, ucb, ccb,
	    (VOID_PQ)irp->irp$q_qio_p1, (int)bytes, NULL);
	if (status != SS$_NORMAL)
		return (status);
	irp->irp$q_media = lbn;
	return (exe_std$qiodrvpkt(irp, ucb));
}

/* Round out to whole SCSI sectors. Split at the negotiated limit and
 * copy once, only after every command completed without a residual. */
static int
read_blocks(struct hv_disks *set, struct hv_unit *unit, IRP *irp, int *moved)
{
	struct storvsc_io io = { 0 };
	const struct storvsc_lun *dev = unit->lun;
	uint32_t bs = dev->block_size, bytes = irp->irp$l_bcnt;
	uint64_t start = irp->irp$q_media * VMS_BLOCK;
	uint32_t skip = start % bs, limit = set->max_transfer / bs * bs;
	uint32_t end = (skip + bytes + bs - 1) / bs * bs;
	uint32_t offset, chunk;
	int error, status;

	if (!bytes || !limit || end > set->read.size || !irp->irp$pq_extent)
		return (SS$_DRVERR);
	memset(set->read.vaddr, 0, end);
	for (offset = 0; offset < end; offset += chunk) {
		chunk = end - offset;
		if (chunk > limit)
			chunk = limit;
		if (hyperv_dma_io(&set->read, offset, chunk, &io))
			return (SS$_DRVERR);
		error = hv_storvsc_read_10(set->storage, dev, &io,
		    (uint32_t)((start - skip + offset) / bs), chunk / bs);
		if (error)
			return (hv_disk_error(set, unit, &io.result, error));
	}
	status = ioc$move_to_user((uint8_t *)set->read.vaddr + skip, bytes,
	    irp->irp$pq_extent, irp->irp$l_extent_boff, moved);
	if ((unsigned)*moved > bytes) {
		*moved = 0;
		return (SS$_DRVERR);
	}
	if ((status & 1) && *moved != bytes)
		return (SS$_DRVERR);
	return (status);
}

/* One active IRP per UCB. All forks run with the same IOLOCK8 held, so
 * the primary ring and bounce buffer are serialized across units. */
void
hv_read_fork(int64 fr3, int64 fr4, FKB *fork)
{
	struct hv_slot *slot = (struct hv_slot *)fork;
	UCB *ucb = (UCB *)slot->unit;
	IRP *irp = ucb->ucb$l_irp;
	struct hv_disks *set;
	int status, moved = 0;

	if (irp == NULL || irp != (IRP *)(intptr_t)fr3)
		return;
	set = hv_read_target(ucb);
	if (ucb->ucb$v_cancel)
		status = SS$_CANCEL;
	else if (set == NULL || !hv_read_ready())
		status = SS$_DEVOFFLINE;
	else if (irp->irp$l_func == IO$_PACKACK || irp->irp$l_func == IO$_AVAILABLE) {
		ucb->ucb$v_valid = irp->irp$l_func == IO$_PACKACK;
		status = SS$_NORMAL;
	} else if ((irp->irp$l_func & ~IO$M_INHRETRY) != IO$_READLBLK &&
	    (irp->irp$l_func & ~IO$M_INHRETRY) != IO$_READPBLK)
		status = SS$_ILLIOFUNC;
	else if (!ucb->ucb$v_valid)
		status = SS$_VOLINV;
	else {
		status = check_range(slot->unit, irp->irp$q_media, irp->irp$l_bcnt);
		if (status == SS$_NORMAL)
			status = read_blocks(set, slot->unit, irp, &moved);
	}
	/* The disk IOSB has a 32-bit byte count starting at byte two.
	 * REQCOM may immediately start another IRP on this same slot. */
	ioc_std$reqcom((status & 0xffffU) | ((uint32_t)moved << 16),
	    (uint32_t)moved >> 16, ucb);
}

void
hv_read_start(IRP *irp, UCB *ucb)
{
	/* Even offline requests finish asynchronously. REQCOM can start
	 * the next queued request before returning to this driver. */
	struct hv_disks *set = hv_disk_owner(ucb);
	FKB *fork;

	if (!set || !set->cpu) {
		ioc_std$reqcom(SS$_DEVOFFLINE, 0, ucb);
		return;
	}
	fork = &set->slot[ucb->ucb$w_unit - 1].fork;
	fork->fkb$w_size = sizeof(*fork);
	fork->fkb$b_type = DYN$C_FRK;
	fork->fkb$b_flck = SPL$C_IOLOCK8;
	fork->fkb$l_fpc = hv_read_fork;
	fork->fkb$q_fr3 = (intptr_t)irp;
	fork->fkb$q_fr4 = 0;
	mb();
	exe_std$iofork_cpu(fork, set->cpu);
}
