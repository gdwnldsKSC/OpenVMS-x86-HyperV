/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/* Exercise both table entries with real IRP and UCB layouts. These
 * stand-ins never lock process memory or queue work to the executive. */
#include "vms_disk.h"
#include <ddtdef.h>
#include <devdef.h>
#include <fdtdef.h>
#include <iobddef.h>
#include <extdef.h>
#include <irpdef.h>
#include <exe_routines.h>
#include <ioc_routines.h>
#include <iodef.h>
#include <spldef.h>
#include <ssdef.h>
#include <stdio.h>
#include <stdlib.h>

#ifndef VMBUS_PRIVATE_ISR
#error Process-private QIO test only
#endif

#define CHECK(e) do { if (!(e)) { \
	fprintf(stderr, "QIO line %d failed  %s\n", __LINE__, #e); \
	exit(EXIT_FAILURE); \
} } while (0)

extern int EXE$ILLIOFUNC(IRP *, PCB *, UCB *, CCB *);
extern DDT driver$ddt;
extern FDT driver$fdt;
void read_expect(unsigned, unsigned, uint32_t, uint32_t, int);
void read_done(unsigned);

#define PREFIX 37
#define P1 0x100000025ULL

static unsigned cpu_cookie;
struct exchange {
	IRP irp;
	UCB *ucb;
	FKB *pending;
	unsigned locks, starts, copies, completions;
	uint32_t status, count;
	bool short_copy, fail_lock, deferred;
	uint8_t buf[PREFIX + HV_MAX_READ + 1];
};

static struct exchange primary, queued;
static struct exchange *active = &primary;
#define q (*active)

CPU *
vms_test_cpu(void)
{
	return ((CPU *)&cpu_cookie);
}

int
exe_std$abortio(IRP *i, PCB *p, UCB *u, int status)
{
	CHECK(i == &q.irp && u == q.ucb && !q.completions++ && !q.starts);
	q.status = status;
	return (SS$_FDT_COMPL);
}

int
exe_std$finishio(IRP *i, UCB *u)
{
	CHECK(i == &q.irp && u == q.ucb && !q.completions++ && !q.starts);
	CHECK(!q.locks && !i->irp$l_iost2);
	q.status = i->irp$l_iost1;
	return (SS$_FDT_COMPL);
}

int
exe_std$readlock(IRP *i, PCB *p, UCB *u, CCB *c, VOID_PQ buf, int size, void (*err)())
{
	CHECK(i == &q.irp && u == q.ucb && !q.locks++ && !err);
	CHECK((uint64_t)buf == P1 && size == i->irp$q_qio_p2 && size > 0);
	if (q.fail_lock) {
		int status = exe_std$abortio(i, p, u, SS$_ACCVIO);

		memset(i, 0xa5, sizeof(*i));
		return (status);
	}
	i->irp$pq_extent = (EXT_PQ)q.buf;
	i->irp$l_extent_boff = PREFIX;
	i->irp$l_bcnt = size;
	return (SS$_NORMAL);
}

int
exe_std$qiodrvpkt(IRP *i, UCB *u)
{
	CHECK(i == &q.irp && u == q.ucb && !q.starts++);
	CHECK(q.locks == (i->irp$l_bcnt != 0));
	CHECK(!q.completions && !u->ucb$l_irp);
	u->ucb$l_irp = i;
	if (!q.deferred)
		driver$ddt.ddt$ps_start_2(i, u);
	return (SS$_FDT_COMPL);
}

void
exe_std$iofork_cpu(FKB *f, CPU *cpu)
{
	CHECK(q.starts == 1 && !q.pending && cpu == vms_test_cpu());
	CHECK(f->fkb$b_flck == SPL$C_IOLOCK8 && f->fkb$w_size == sizeof(*f));
	CHECK(f->fkb$l_fpc && !q.completions);
	q.pending = f;
}

int
ioc$move_data(VOID_PQ buf, int size, EXT_PQ ext, int offset, uint64 to, int *moved)
{
	CHECK(!q.copies++ && !q.pending && !q.completions && q.locks == 1);
	CHECK(to == TO_USER_BUFFER && ext == (EXT_PQ)q.buf && offset == PREFIX);
	CHECK(size == q.irp.irp$l_bcnt && size <= HV_MAX_READ);
	*moved = q.short_copy ? size - 1 : size;
	memcpy(q.buf + offset, (void *)buf, *moved);
	return (SS$_NORMAL);
}

void
ioc_std$reqcom(int lo, int hi, UCB *u)
{
	CHECK(u == q.ucb && u->ucb$l_irp == &q.irp && !q.completions++);
	CHECK(q.starts == 1 && !q.pending && !(hi & 0xffff0000U));
	q.status = lo & 65535;
	q.count = ((unsigned)lo >> 16) | ((unsigned)hi << 16);
	u->ucb$l_irp = NULL;
}

static void
prepare(struct hv_unit *unit, unsigned func, uint64_t bytes, uint64_t p3)
{
	memset(&q, 0, sizeof(q));
	memset(q.buf, 0xcc, sizeof(q.buf));
	q.ucb = (UCB *)unit;
	q.irp.irp$l_func = func;
	q.irp.irp$q_qio_p1 = P1;
	q.irp.irp$q_qio_p2 = bytes;
	q.irp.irp$q_qio_p3 = p3;
}

static void
issue(void)
{
	unsigned code = q.irp.irp$v_fcode;

	CHECK(driver$fdt.fdt$ps_func_rtn[code](&q.irp, NULL, q.ucb, NULL) == SS$_FDT_COMPL);
}

static void
service(void)
{
	FKB *f = q.pending;

	CHECK(f && !q.completions && !q.copies);
	q.pending = NULL;
	f->fkb$l_fpc(f->fkb$q_fr3, f->fkb$q_fr4, f);
}

static void
verify(unsigned status, unsigned bytes, uint64_t lbn, unsigned calls)
{
	const struct storvsc_lun *lun = ((struct hv_unit *)q.ucb)->lun;
	unsigned i;

	read_done(calls);
	CHECK(!q.pending && q.completions == 1 && !q.ucb->ucb$l_irp);
	CHECK(q.status == status && q.count == bytes && q.copies == (bytes != 0));
	for (i = 0; i < sizeof(q.buf); i++) {
		uint8_t expected = 0xcc;

		if (i >= PREFIX && i < PREFIX + bytes) {
			uint64_t pos = lbn * 512 + i - PREFIX;

			expected = (uint8_t)(lun->target_id * 71 + lun->lun * 13 + (pos >> 9) + pos);
		}
		CHECK(q.buf[i] == expected);
	}
}

static void
reject(struct hv_unit *unit, unsigned func, uint64_t bytes, uint64_t p3, unsigned status)
{
	prepare(unit, func, bytes, p3);
	issue();
	CHECK(!q.locks && !q.starts);
	verify(status, 0, 0, 0);
}

static void
set_volume(struct hv_unit *unit, unsigned function)
{
	prepare(unit, function, 0, 0);
	issue();
	CHECK(!q.locks);
	service();
	verify(SS$_NORMAL, 0, 0, 0);
	CHECK(q.ucb->ucb$v_valid == (function == IO$_PACKACK));
	CHECK(!(q.ucb->ucb$l_devchar & (DEV$M_ODV | DEV$M_MNT)));
}

static void
read_ok(struct hv_unit *unit, unsigned func, unsigned bytes, uint64_t p3,
    uint64_t lbn, uint32_t first, uint32_t blocks, unsigned calls)
{
	const struct storvsc_lun *lun = unit->lun;

	prepare(unit, func, bytes, p3);
	read_expect(lun->target_id, lun->lun, first, blocks, 0);
	issue();
	CHECK(q.irp.irp$q_media == lbn);
	service();
	verify(SS$_NORMAL, bytes, lbn, calls);
}

void
test_qio(struct hv_unit *units, unsigned *vp, bool quiet)
{
	struct hv_unit *disk = &units[1], *dvd = &units[5], *large = &units[128];
	uint64_t mask = (1ULL << IO$_READLBLK) | (1ULL << IO$_READPBLK);
	UCB *u = (UCB *)disk;
	uint64_t controls = (1ULL << IO$_PACKACK) | (1ULL << IO$_AVAILABLE);
	unsigned i;

	CHECK(driver$ddt.ddt$ps_start_2 == hv_read_start);
	CHECK(driver$fdt.fdt$ps_func_rtn[IO$_READLBLK] == hv_read_fdt);
	CHECK(driver$fdt.fdt$ps_func_rtn[IO$_READPBLK] == hv_read_fdt);
	CHECK(!(driver$fdt.fdt$q_buffered & mask) && (driver$fdt.fdt$q_ok64bit & mask) == mask);
	CHECK(driver$fdt.fdt$ps_func_rtn[IO$_PACKACK] == hv_read_fdt);
	CHECK(driver$fdt.fdt$ps_func_rtn[IO$_AVAILABLE] == hv_read_fdt);
	for (i = 0; i < 64; i++)
		if (!(((mask | controls) >> i) & 1))
			CHECK(driver$fdt.fdt$ps_func_rtn[i] == EXE$ILLIOFUNC);
	CHECK(u->ucb$b_sectors == 64 && u->ucb$b_tracks == 64 && u->ucb$w_cylinders == 1);
	reject(&units[0], IO$_READLBLK, 512, 0, SS$_DEVOFFLINE);
	reject(&units[2], IO$_READPBLK, 512, 0, SS$_DEVOFFLINE);
	reject(disk, IO$_READLBLK | 0x40, 512, 0, SS$_ILLIOFUNC);
	reject(disk, IO$_READLBLK, HV_MAX_READ + 1, 0, SS$_BADPARAM);
	reject(disk, IO$_READLBLK, 0x100000001ULL, 0, SS$_BADPARAM);
	reject(disk, IO$_READLBLK, 1, 4096, SS$_IVADDR);
	reject(disk, IO$_READLBLK, 513, 4095, SS$_IVADDR);
	reject(disk, IO$_READPBLK, 1, 64, SS$_IVADDR);
	reject(disk, IO$_READPBLK, 1, 64 << 8, SS$_IVADDR);
	reject(disk, IO$_READPBLK, 1, 1 << 16, SS$_IVADDR);
	reject(disk, IO$_READPBLK, 1, 1ULL << 32, SS$_IVADDR);
	reject(disk, IO$_READLBLK | IO$M_DATACHECK, 1, 0, SS$_ILLIOFUNC);
	reject(disk, IO$_READPBLK | IO$M_INHSEEK, 1, 0, SS$_ILLIOFUNC);
	prepare(disk, IO$_READLBLK, 512, 0);
	issue();
	service();
	verify(SS$_VOLINV, 0, 0, 0);
	set_volume(disk, IO$_PACKACK);
	set_volume(dvd, IO$_PACKACK);
	set_volume(large, IO$_PACKACK);
	set_volume(disk, IO$_AVAILABLE);
	prepare(disk, IO$_READPBLK, 512, 0);
	issue();
	service();
	verify(SS$_VOLINV, 0, 0, 0);
	set_volume(disk, IO$_PACKACK);
	reject(dvd, IO$_READLBLK, 0, 0, SS$_NORMAL);
	prepare(disk, IO$_READLBLK, 512, 0);
	q.fail_lock = true;
	issue();
	CHECK(q.locks == 1 && !q.starts && q.irp.irp$q_media == 0xa5a5a5a5a5a5a5a5ULL);
	verify(SS$_ACCVIO, 0, 0, 0);
	if (!quiet)
		puts("PASS  direct disk FDT, address and size limits, zero length and lock failure");

	read_ok(disk, IO$_READLBLK | IO$M_INHRETRY, 1, 0, 0, 0, 1, 1);
	read_ok(disk, IO$_READLBLK, 512, 4095, 4095, 4095, 1, 1);
	read_ok(disk, IO$_READPBLK, 513, 0x0203, 131, 131, 2, 1);
	read_ok(dvd, IO$_READPBLK, 1025, 0x0103, 67, 16, 2, 1);
	read_ok(dvd, IO$_READLBLK, 65536, 3, 3, 0, 33, 1);
	read_ok(large, IO$_READPBLK, 1, 0x010203, 65538, 8192, 1, 1);
	read_ok(large, IO$_READLBLK, 1, 0xffffffff80000000ULL, 0x80000000, 0x10000000, 1, 1);
	read_ok(large, IO$_READLBLK, 512, 0x17fffffffULL, 0x17fffffffULL, 0x2fffffff, 1, 1);
	read_ok(large, IO$_READLBLK, HV_MAX_READ, 7, 7, 0, 33, 2);
	if (!quiet)
		puts("PASS  READLBLK and READPBLK data, 512/2048/4096 sectors and split 128 KiB IOSB");

	/* The start path must also reject an unexpected function even
	 * when a packet arrives without going through the read FDT. */
	prepare(disk, IO$_WRITELBLK, 512, 0);
	q.irp.irp$l_bcnt = 512;
	q.ucb->ucb$l_irp = &q.irp;
	q.starts = 1;
	driver$ddt.ddt$ps_start_2(&q.irp, q.ucb);
	service();
	verify(SS$_ILLIOFUNC, 0, 0, 0);
	prepare(disk, IO$_READPBLK, 512, 0);
	issue();
	u->ucb$v_cancel = 1;
	service();
	u->ucb$v_cancel = 0;
	verify(SS$_CANCEL, 0, 0, 0);
	prepare(disk, IO$_READLBLK, 512, 0);
	issue();
	*vp = 1;
	service();
	*vp = 0;
	verify(SS$_DEVOFFLINE, 0, 0, 0);
	prepare(disk, IO$_READLBLK, 512, 0);
	issue();
	u->ucb$v_power = 1;
	service();
	u->ucb$v_power = 0;
	verify(SS$_DEVOFFLINE, 0, 0, 0);
	prepare(disk, IO$_READLBLK, 65538, 0);
	q.short_copy = true;
	read_expect(0, 0, 0, 129, 0);
	issue();
	service();
	verify(SS$_DRVERR, 65537, 0, 1);
	prepare(large, IO$_READLBLK, HV_MAX_READ, 7);
	read_expect(1, 63, 0, 33, 1);
	issue();
	service();
	verify(SS$_DRVERR, 0, 0, 2);
	read_ok(disk, IO$_READLBLK, 1, 7, 7, 7, 1, 1);
	prepare(dvd, IO$_READPBLK, 512, 0);
	read_expect(0, 4, 0, 1, 3);
	issue();
	service();
	verify(SS$_MEDOFL, 0, 0, 1);
	CHECK(!q.ucb->ucb$v_online && !q.ucb->ucb$v_valid && u->ucb$v_online);
	reject(dvd, IO$_PACKACK, 0, 0, SS$_DEVOFFLINE);
	if (!quiet)
		puts("PASS  PACKACK, AVAILABLE, volume validity and optical media removal");

	/* A second unit has an accepted IRP when the first loses the channel. */
	active = &queued;
	prepare(large, IO$_READLBLK, 512, 0);
	q.deferred = true;
	issue();
	CHECK(q.starts && !q.pending && !q.completions);
	active = &primary;
	prepare(disk, IO$_READLBLK, 512, 0);
	read_expect(0, 0, 0, 1, 2);
	issue();
	service();
	verify(SS$_DRVERR, 0, 0, 1);
	CHECK(!u->ucb$v_online && !(u->ucb$l_devchar & DEV$M_AVL));
	CHECK(!u->ucb$v_valid);
	active = &queued;
	driver$ddt.ddt$ps_start_2(&q.irp, q.ucb);
	service();
	verify(SS$_DEVOFFLINE, 0, 0, 0);
	active = &primary;
	reject(large, IO$_READPBLK, 512, 0, SS$_DEVOFFLINE);
	if (!quiet)
		puts("PASS  cancellation, VP and power checks, short copy, SCSI error and lost completion");
}
