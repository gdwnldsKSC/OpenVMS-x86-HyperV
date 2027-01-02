/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/* Exercise the disk table entries with real IRP and UCB layouts. These
 * stand-ins never lock process memory or queue work to the executive. */
#include "vms_disk.h"
#include "hv_qio.h"
#include "disk_test.h"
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
#ifdef HV_BOOT_CONTACT
void check_contact_copy(void);
#endif

#define PREFIX 37
#define P1 0x100000025ULL

static unsigned cpu_cookie;
struct exchange {
	IRP irp;
	UCB *ucb;
	FKB *pending;
	unsigned locks, starts, copies, completions;
	uint32_t status, count;
	uint64_t media_before_reqcom;
	bool short_copy, fail_lock, locked, deferred, writing;
	uint8_t buf[PREFIX + HV_MAX_IO + 1];
};

static struct exchange primary, queued;
static struct exchange *waiting[2];
static unsigned waiting_count;
static bool hold_queue;
static struct exchange *active = &primary;
#define q (*active)

/* The peer has queued a good completion for the first split write. */
void
disk_cancel_active(void)
{
	CHECK(q.ucb->ucb$l_irp == &q.irp && !q.completions);
	q.ucb->ucb$v_cancel = 1;
}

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

static int
lock_buffer(IRP *i, PCB *p, UCB *u, CCB *c, VOID_PQ buf, int size, void (*err)())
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
	/* A reused IRP need not supply clean disk segment accounting.
	 * READLOCK and WRITELOCK only establish the current transfer. */
	i->irp$l_abcnt = 1024;
	i->irp$l_obcnt = size + 2048;
	i->irp$q_segvbn = UINT64_MAX;
	q.locked = true;
	return (SS$_NORMAL);
}

int
exe_std$readlock(IRP *i, PCB *p, UCB *u, CCB *c, VOID_PQ buf, int size, void (*err)())
{
	CHECK(!q.writing);
	return (lock_buffer(i, p, u, c, buf, size, err));
}

int
exe_std$writelock(IRP *i, PCB *p, UCB *u, CCB *c, VOID_PQ buf, int size, void (*err)())
{
	CHECK(q.writing);
	return (lock_buffer(i, p, u, c, buf, size, err));
}

int
exe_std$qiodrvpkt(IRP *i, UCB *u)
{
	CHECK(i == &q.irp && u == q.ucb && !q.starts++);
	CHECK(q.locks == (i->irp$l_bcnt != 0));
	CHECK(!q.locks || i->irp$v_func == !q.writing);
	CHECK(!q.completions && !u->ucb$l_irp);
	if (q.locked) {
		uint64_t lbn = i->irp$q_qio_p3;

		/* Logical P3 can be a sign-extended longword. Physical P3
		 * packs cylinder, track and sector into its low 32 bits. */
		if (lbn >= 0xffffffff80000000ULL)
			lbn &= UINT32_MAX;
		if (i->irp$v_fcode == IO$_READPBLK || i->irp$v_fcode == IO$_WRITEPBLK) {
			unsigned tracks = u->ucb$b_tracks, sectors = u->ucb$b_sectors;

			lbn = (lbn >> 16) * tracks * sectors +
			    ((lbn >> 8) & 255) * sectors + (lbn & 255);
		}
		CHECK(!i->irp$l_abcnt);
		CHECK(i->irp$l_obcnt == i->irp$q_qio_p2 && i->irp$l_bcnt == i->irp$l_obcnt);
		CHECK(i->irp$q_segvbn == lbn);
	}
	if (hold_queue) {
		/* Model a busy unit's priority queue, FIFO for ties. */
		unsigned pos = waiting_count;

		CHECK(waiting_count < 2);
		while (pos && i->irp$b_pri > waiting[pos - 1]->irp.irp$b_pri) {
			waiting[pos] = waiting[pos - 1];
			pos--;
		}
		waiting[pos] = active;
		waiting_count++;
		return (SS$_FDT_COMPL);
	}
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
#ifdef HV_BOOT_CONTACT
	check_contact_copy();
#endif
	CHECK(!q.copies++ && !q.pending && !q.completions && q.locks == 1);
	CHECK(to == (q.writing ? FROM_USER_BUFFER : TO_USER_BUFFER));
	CHECK(ext == (EXT_PQ)q.buf && offset == PREFIX);
	CHECK(size == q.irp.irp$l_bcnt && size <= HV_MAX_IO);
	*moved = q.short_copy ? size - 1 : size;
	if (q.writing)
		memcpy((void *)buf, q.buf + offset, *moved);
	else
		memcpy(q.buf + offset, (void *)buf, *moved);
	return (SS$_NORMAL);
}

void
ioc_std$reqcom(int lo, int hi, UCB *u)
{
	IRP *i = &q.irp;

	CHECK(u == q.ucb && u->ucb$l_irp == &q.irp && !q.completions++);
	CHECK(q.starts == 1 && !q.pending && !(hi & 0xffff0000U));
	/* The two IOSB longwords replace the driver's MEDIA value. */
	q.media_before_reqcom = i->irp$q_media;
	i->irp$l_iost1 = lo;
	i->irp$l_iost2 = hi;
	CHECK(i->irp$q_media == (((uint64_t)(uint32_t)hi << 32) | (uint32_t)lo));
	q.status = i->irp$q_media & 65535;
	q.count = (uint32_t)(i->irp$q_media >> 16);
	if (q.locked) {
		/* A successful single segment must close the original request.
		 * An error ends it with only the bytes already transferred. */
		CHECK(q.count <= i->irp$l_bcnt && i->irp$l_bcnt == i->irp$l_obcnt);
		if (q.status & 1)
			CHECK(q.count == i->irp$l_obcnt);
		else {
			CHECK(i->irp$l_abcnt <= i->irp$l_obcnt - q.count);
			q.count += i->irp$l_abcnt;
		}
	}
	u->ucb$l_irp = NULL;
}

static void
prepare(struct hv_unit *unit, unsigned func, uint64_t bytes, uint64_t p3)
{
	memset(&q, 0, sizeof(q));
	memset(q.buf, 0xcc, sizeof(q.buf));
	q.ucb = (UCB *)unit;
	q.irp.irp$l_func = func;
	q.writing = q.irp.irp$v_fcode == IO$_WRITELBLK || q.irp.irp$v_fcode == IO$_WRITEPBLK;
	q.irp.irp$q_qio_p1 = P1;
	q.irp.irp$q_qio_p2 = bytes;
	q.irp.irp$q_qio_p3 = p3;
}

static void
issue(void)
{
	unsigned code = q.irp.irp$v_fcode;

	CHECK(driver$fdt.fdt$ps_func_rtn[code](&q.irp, NULL, q.ucb, NULL) == SS$_FDT_COMPL);
	if (q.fail_lock) {
		unsigned i;

		/* An unsuccessful lock consumed and poisoned the IRP. */
		for (i = 0; i < sizeof(q.irp); ++i)
			CHECK(((const uint8_t *)&q.irp)[i] == 0xa5);
	}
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

	disk_done(calls);
	CHECK(!q.pending && q.completions == 1 && !q.ucb->ucb$l_irp);
	CHECK(q.status == status && q.count == bytes && q.copies == (bytes != 0));
	for (i = 0; i < sizeof(q.buf); i++) {
		uint8_t expected = 0xcc;

		if (i >= PREFIX && i < PREFIX + bytes) {
			uint64_t pos = (lbn & 255) * 512 + i - PREFIX;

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
#ifdef HV_BOOT_DIAG
	bool flush = false;
#else
	bool flush = function == IO$_AVAILABLE && ((UCB *)unit)->ucb$v_valid &&
	    unit->lun->type == 0;
#endif

	unsigned calls = flush;

	prepare(unit, function, 0, 0);
#ifndef HV_BOOT_CONTACT
	if (function == IO$_PACKACK) {
		const struct storvsc_lun *dev = unit->lun;

		disk_expect_tur(dev->target_id, dev->lun, DISK_OK);
		disk_expect_capacity(dev->target_id, dev->lun, dev->blocks, dev->block_size, DISK_OK);
		calls = dev->blocks > UINT32_MAX ? 3 : 2;
	}
#endif
	if (flush)
		disk_expect_flush(unit->lun->target_id, unit->lun->lun, DISK_OK);
	issue();
	CHECK(!q.locks);
	service();
	verify(SS$_NORMAL, 0, 0, calls);
	CHECK(q.ucb->ucb$v_valid == (function == IO$_PACKACK));
	CHECK(!(q.ucb->ucb$l_devchar & DEV$M_MNT));
#ifdef HV_BOOT_DIAG
	CHECK((q.ucb->ucb$l_devchar & (DEV$M_SWL | DEV$M_ODV)) == DEV$M_SWL);
#else
	CHECK(!!(q.ucb->ucb$l_devchar & DEV$M_ODV) == (unit->lun->type == 0));
#endif
}

#ifdef HV_BOOT_CONTACT
/* The simulated contact must receive the exact logical range of the
 * current IRP, including offsets within a native DVD sector. */
void
check_contact_read(unsigned lun, uint64_t lbn, unsigned length)
{
	CHECK(q.locked && !q.writing && !q.copies && !q.completions);
	CHECK(q.ucb->ucb$l_irp == &q.irp && q.ucb->ucb$w_unit == lun + 1);
	CHECK(q.irp.irp$q_segvbn == lbn && q.irp.irp$l_bcnt == length);
}

/* Drive the real FDT, START and CPU fork for both executive disk units. */
void
test_contact_qio(struct hv_unit *units, const unsigned *contacts, bool fail)
{
	static const struct {
		unsigned unit;
		uint64_t lbn;
		unsigned bytes;
	} ranges[] = {
		{ 1, 0, 512 }, { 1, 1, 1024 }, { 1, 17, 4096 },
		{ 1, UINT32_MAX, 512 },	/* last READ(10) sector */
		{ 2, 64, 2048 }, { 2, 67, 1024 },	/* cross a DVD sector boundary */
		{ 2, 65, 3584 },	/* offset plus length exactly one page */
		{ 2, 4088, 4096 }, { 2, 4095, 512 }
	};
	struct hv_disks *set = hv_qio_target((UCB *)&units[1]);
	unsigned n, i, expected = 1;

	CHECK(set && set->cpu == vms_test_cpu() && set->enabled && !set->storage);
	CHECK(hv_qio_target((UCB *)&units[2]) == set && hv_qio_ready());
	CHECK(driver$ddt.ddt$ps_start_2 == hv_qio_start);
	CHECK(driver$fdt.fdt$ps_func_rtn[IO$_READLBLK] == hv_qio_fdt);
	CHECK(!((driver$fdt.fdt$q_buffered >> IO$_READLBLK) & 1));
	CHECK((driver$fdt.fdt$q_ok64bit >> IO$_READLBLK) & 1);
	reject(&units[0], IO$_READLBLK, 512, 0, SS$_DEVOFFLINE);
	for (n = 1; n <= 2; ++n) {
		struct hv_unit *dev = &units[n];
		UCB *u = (UCB *)dev;
		unsigned bytes = n == 1 ? 512 : 2048;
		unsigned lbn = n == 1 ? 0 : 64;

		prepare(dev, IO$_READLBLK, bytes, lbn);
		issue();
		service();
		verify(SS$_VOLINV, 0, 0, 0);
		set_volume(dev, IO$_PACKACK);
		reject(dev, IO$_READPBLK, bytes, 0, SS$_ILLIOFUNC);
		reject(dev, IO$_READLBLK | IO$M_INHRETRY, bytes, lbn, SS$_ILLIOFUNC);
		reject(dev, IO$_WRITELBLK, bytes, lbn, SS$_WRITLCK);
		reject(dev, IO$_WRITEPBLK, bytes, 0, SS$_WRITLCK);
		reject(dev, IO$_FLUSH, 0, 0, SS$_WRITLCK);
		reject(dev, IO$_READLBLK, 0, lbn, SS$_BADPARAM);
		reject(dev, IO$_READLBLK, 513, lbn, SS$_BADPARAM);
		reject(dev, IO$_READLBLK, 4608, lbn, SS$_BADPARAM);
		reject(dev, IO$_READLBLK, 0x100000200ULL, lbn, SS$_BADPARAM);
		if (n == 1) {
			/* Both requests fit the disk but exceed READ(10). */
			reject(dev, IO$_READLBLK, 512, 0x100000000ULL, SS$_IVADDR);
			reject(dev, IO$_READLBLK, 1024, UINT32_MAX, SS$_IVADDR);
		} else {
			reject(dev, IO$_READLBLK, 4096, 65, SS$_BADPARAM);
			reject(dev, IO$_READLBLK, 3072, 67, SS$_BADPARAM);
			reject(dev, IO$_READLBLK, 512, 4096, SS$_IVADDR);
			reject(dev, IO$_READLBLK, 1024, 4095, SS$_IVADDR);
		}
		prepare(dev, IO$_READLBLK, bytes, lbn);
		q.irp.irp$q_qio_p4 = HV_QIO_FUA;
		issue();
		CHECK(!q.locks && !q.starts);
		verify(SS$_BADPARAM, 0, 0, 0);

		prepare(dev, IO$_READLBLK, bytes, lbn);
		issue();
		u->ucb$v_cancel = 1;
		service();
		u->ucb$v_cancel = 0;
		verify(SS$_CANCEL, 0, 0, 0);

		for (i = 0; i < sizeof(ranges) / sizeof(ranges[0]); ++i) {
			if (ranges[i].unit != n)
				continue;
			prepare(dev, IO$_READLBLK, ranges[i].bytes, ranges[i].lbn);
			issue();
			CHECK(q.locks == 1 && q.starts == 1 && *contacts == expected);
			service();
			expected++;
			CHECK(*contacts == expected);
			if (fail) {
				verify(SS$_DRVERR, 0, 0, 0);
				CHECK(!set->enabled && !hv_qio_ready());
				reject(&units[1], IO$_READLBLK, 512, 0, SS$_DEVOFFLINE);
				reject(&units[2], IO$_READLBLK, 2048, 64, SS$_DEVOFFLINE);
				CHECK(*contacts == expected);
				puts("PASS  failed read contact or cleanup blocks both units without a copy");
				return;
			}
			verify(SS$_NORMAL, ranges[i].bytes, ranges[i].lbn, 0);
			CHECK(u->ucb$v_valid && hv_qio_ready());
		}
		set_volume(dev, IO$_AVAILABLE);
		CHECK(*contacts == expected && hv_qio_target(u) == set);
	}
	CHECK(*contacts == 1 + sizeof(ranges) / sizeof(ranges[0]));
	puts("PASS  local PACKACK and AVAILABLE, disk and DVD reads through page and READ(10) limits");
}
#endif

static void
read_ok(struct hv_unit *unit, unsigned func, unsigned bytes, uint64_t p3,
    uint64_t lbn, uint64_t first, uint32_t blocks, unsigned calls)
{
	const struct storvsc_lun *lun = unit->lun;

	prepare(unit, func, bytes, p3);
	disk_expect(lun->target_id, lun->lun, false, first, blocks, DISK_OK);
	issue();
	CHECK(q.irp.irp$q_media == unit->generation);
	service();
	CHECK(q.media_before_reqcom == lbn);
	verify(SS$_NORMAL, bytes, lbn, calls);
}

void
hot_read(struct hv_unit *dev, bool ack)
{
	CHECK(dev->lun && dev->lun->blocks == 4096 && dev->lun->block_size == 512);
	if (ack)
		set_volume(dev, IO$_PACKACK);
	read_ok(dev, IO$_READLBLK, 512, 0, 0, 0, 1, 1);
}

#ifdef HV_BOOT_DIAG
void
test_diag_qio(struct hv_unit *units)
{
	struct hv_unit *disk = &units[1];
	UCB *u = (UCB *)disk;
	unsigned saved = u->ucb$l_devchar;
	unsigned functions[] = { IO$_WRITELBLK, IO$_WRITEPBLK, IO$_FLUSH };
	unsigned i, bytes;

	hot_read(disk, true);
	read_ok(disk, IO$_READPBLK, 512, 1, 1, 1, 1, 1);
	/* Simulate a changed UCB and a caller bypassing the FDT. Both
	 * paths must reject output before a copy or a storage command. */
	u->ucb$l_devchar = (saved & ~DEV$M_SWL) | DEV$M_ODV;
	for (i = 0; i < sizeof(functions) / sizeof(functions[0]); i++) {
		bytes = functions[i] == IO$_FLUSH ? 0 : 512;
		reject(disk, functions[i], bytes, 0, SS$_WRITLCK);
		prepare(disk, functions[i], bytes, 0);
		q.irp.irp$q_media = disk->generation;
		q.irp.irp$l_bcnt = bytes;
		q.irp.irp$pq_extent = (EXT_PQ)q.buf;
		q.irp.irp$l_extent_boff = PREFIX;
		q.locks = bytes != 0;
		u->ucb$l_irp = &q.irp;
		q.starts = 1;
		driver$ddt.ddt$ps_start_2(&q.irp, u);
		service();
		verify(SS$_WRITLCK, 0, 0, 0);
	}
	reject(disk, IO$_WRITELBLK | IO$M_EXFUNC | IO$M_BARRIER, 0, 0, SS$_WRITLCK);
	u->ucb$l_devchar = saved;
	CHECK(u->ucb$v_valid);
	set_volume(disk, IO$_AVAILABLE);
	puts("PASS  diagnostic PACKACK, reads, FDT and START write protection, release without flush");
}
#endif

/* The drive changed without sending a notification. The confirmation
 * must fail even with the same capacity and an already valid volume. */
void
hot_different(struct hv_unit *dev)
{
	const struct storvsc_lun *lun = dev->lun;

	CHECK(((UCB *)dev)->ucb$v_valid);
	prepare(dev, IO$_PACKACK, 0, 0);
	disk_expect_tur(lun->target_id, lun->lun, DISK_OK);
	disk_expect_capacity(lun->target_id, lun->lun, lun->blocks, lun->block_size, DISK_OK);
	issue();
	service();
	verify(SS$_MEDOFL, 0, 0, 2);
}

void
hot_park(struct hv_unit *dev)
{
	prepare(dev, IO$_READLBLK, 512, 0);
	issue();
	service();
	CHECK(q.locks == 1 && !q.completions && !q.copies && !q.pending);
}

void
hot_resume(void)
{
	disk_expect(0, 0, false, 0, 1, DISK_OK);
	service();
	verify(SS$_NORMAL, 512, 0, 1);
}

void
hot_failed(void)
{
	/* A rescan parked this IRP before losing the primary. */
	service();
	verify(SS$_DEVOFFLINE, 0, 0, 0);
}

void
hot_offline(struct hv_unit *dev)
{
	reject(dev, IO$_READLBLK, 512, 0, SS$_DEVOFFLINE);
}

/* Keep one locked write queued across a resize or a remove/add cycle.
 * Even when the new medium accepts the same LBN, the old IRP must fail
 * before any user copy or storage request. */
void
hot_hold(struct hv_unit *dev)
{
	CHECK(active == &primary && !hold_queue && !waiting_count);
	active = &queued;
	hold_queue = true;
	prepare(dev, IO$_WRITELBLK, 512, 0);
	issue();
	hold_queue = false;
	CHECK(waiting_count == 1 && waiting[0] == &queued && q.locks == 1);
	CHECK(!q.pending && !q.completions && q.irp.irp$q_media == dev->generation);
	active = &primary;
}

void
hot_stale(void)
{
	CHECK(active == &primary && waiting_count == 1 && waiting[0] == &queued);
	active = waiting[0];
	waiting[0] = NULL;
	waiting_count = 0;
	CHECK(q.ucb->ucb$v_online && q.ucb->ucb$v_valid && !q.ucb->ucb$l_irp);
	CHECK(q.irp.irp$q_media != ((struct hv_unit *)q.ucb)->generation);
	q.ucb->ucb$l_irp = &q.irp;
	driver$ddt.ddt$ps_start_2(&q.irp, q.ucb);
	service();
	verify(SS$_VOLINV, 0, 0, 0);
	active = &primary;
}

static uint8_t
payload(unsigned i)
{
	return ((uint8_t)(0x59 + i * 7 + (i >> 9)));
}

/* Keep the expected image independent of the driver's frame list.
 * Check both the bytes on the simulated disk and the unchanged P1. */
static void
write_case(struct hv_unit *unit, unsigned func, uint64_t p3, uint64_t lbn,
    unsigned bytes, enum disk_reply reply, unsigned status, unsigned completed)
{
	const struct storvsc_lun *dev = unit->lun;
	unsigned bs = dev->block_size, ratio = bs / 512;
	unsigned skip = (lbn % ratio) * 512;
	uint64_t first = lbn / ratio, last = (lbn + (bytes - 1) / 512) / ratio;
	unsigned blocks = last - first + 1, length = blocks * bs, i;
	unsigned calls = length > HV_MAX_IO ? 2 : 1;
	unsigned changed = reply == DISK_STALE ? bytes : completed;
	uint8_t *media = disk_image(first, length);

	for (i = 0; i < length; i++)
		media[i] = (uint8_t)(i * 3 + (i >> 8) + 0xd9);
	prepare(unit, func, bytes, p3);
	for (i = 0; i < bytes; i++)
		q.buf[PREFIX + i] = payload(i);
	if (skip) {
		disk_expect(dev->target_id, dev->lun, false, first, 1, DISK_OK);
		calls++;
	}
	if ((skip + bytes) % bs && (!skip || first != last)) {
		disk_expect(dev->target_id, dev->lun, false, last, 1, DISK_OK);
		calls++;
	}
	disk_expect(dev->target_id, dev->lun, true, first, blocks, reply);
	issue();
	CHECK(q.irp.irp$q_media == unit->generation);
	service();
	CHECK(q.media_before_reqcom == lbn);
	disk_done(calls);
	CHECK(q.completions == 1 && q.copies == 1 && q.status == status && q.count == completed);
	for (i = 0; i < sizeof(q.buf); i++)
		CHECK(q.buf[i] == (i >= PREFIX && i < PREFIX + bytes ? payload(i - PREFIX) : 0xcc));
	for (i = 0; i < length; i++) {
		uint8_t expected = (uint8_t)(i * 3 + (i >> 8) + 0xd9);

		if (i >= skip && i < skip + changed)
			expected = payload(i - skip);
		CHECK(media[i] == expected);
	}
	if (status == SS$_NORMAL) {
		prepare(unit, IO$_READLBLK, bytes, lbn);
		disk_expect(dev->target_id, dev->lun, false, first, blocks, DISK_OK);
		issue();
		service();
		disk_done(length > HV_MAX_IO ? 2 : 1);
		CHECK(q.completions == 1 && q.status == SS$_NORMAL && q.count == bytes);
		for (i = 0; i < bytes; i++)
			CHECK(q.buf[PREFIX + i] == payload(i));
	}
	disk_image(0, 0);
}

static void
test_writes(struct hv_unit *disk, struct hv_unit *large, struct hv_unit *dvd, bool quiet)
{
	UCB *u = (UCB *)disk;

	reject(dvd, IO$_WRITELBLK, 512, 0, SS$_WRITLCK);
	reject(dvd, IO$_WRITEPBLK, 512, 0, SS$_WRITLCK);
	reject(disk, IO$_WRITELBLK | IO$M_ERASE, 512, 0, SS$_ILLIOFUNC);
	reject(disk, IO$_WRITEPBLK | IO$M_DATACHECK, 512, 0, SS$_ILLIOFUNC);
	reject(disk, IO$_WRITEPBLK, 1, 0x40, SS$_IVADDR);
	reject(disk, IO$_WRITELBLK, 513, 4095, SS$_IVADDR);
	reject(disk, IO$_WRITELBLK, HV_MAX_IO + 1, 0, SS$_BADPARAM);
	reject(disk, IO$_WRITELBLK, 0, 0, SS$_NORMAL);
	set_volume(disk, IO$_AVAILABLE);
	prepare(disk, IO$_WRITEPBLK, 512, 0);
	issue();
	service();
	verify(SS$_VOLINV, 0, 0, 0);
	set_volume(disk, IO$_PACKACK);
	prepare(disk, IO$_WRITELBLK, 512, 0);
	q.fail_lock = true;
	issue();
	CHECK(q.locks == 1 && !q.starts && q.irp.irp$q_media == 0xa5a5a5a5a5a5a5a5ULL);
	verify(SS$_ACCVIO, 0, 0, 0);
	prepare(disk, IO$_WRITEPBLK, 512, 0);
	issue();
	u->ucb$l_devchar |= DEV$M_SWL;
	service();
	verify(SS$_WRITLCK, 0, 0, 0);
	reject(disk, IO$_WRITEPBLK, 512, 0, SS$_WRITLCK);
	u->ucb$l_devchar &= ~DEV$M_SWL;
	prepare(disk, IO$_WRITELBLK, 512, 0);
	issue();
	u->ucb$v_cancel = 1;
	service();
	u->ucb$v_cancel = 0;
	verify(SS$_CANCEL, 0, 0, 0);
	if (!quiet)
		puts("PASS  write dispatch, volume validity, optical and software locks, cancellation and bounds");

	write_case(disk, IO$_WRITELBLK | IO$M_INHRETRY, 4095, 4095, 512, DISK_OK, SS$_NORMAL, 512);
	write_case(disk, IO$_WRITEPBLK, 0x0203, 131, 513, DISK_OK, SS$_NORMAL, 513);
	write_case(large, IO$_WRITEPBLK, 0x010203, 65538, 1, DISK_OK, SS$_NORMAL, 1);
	write_case(large, IO$_WRITELBLK, 0x17fffffffULL, 0x17fffffffULL, 512, DISK_OK, SS$_NORMAL, 512);
	write_case(large, IO$_WRITELBLK, 7, 7, HV_MAX_IO, DISK_OK, SS$_NORMAL, HV_MAX_IO);
	if (!quiet)
		puts("PASS  WRITELBLK and WRITEPBLK readback, preserved sector edges and split 128 KiB writes");

	/* A failed trailing pre-read or incomplete source copy must issue no write. */
	prepare(large, IO$_WRITELBLK, 1024, 7);
	disk_expect(1, 63, false, 0, 1, DISK_OK);
	disk_expect(1, 63, false, 1, 1, DISK_ERROR);
	issue();
	service();
	verify(SS$_DRVERR, 0, 0, 2);
	prepare(disk, IO$_WRITEPBLK, 512, 0);
	q.short_copy = true;
	issue();
	service();
	disk_done(0);
	CHECK(q.copies == 1 && q.completions == 1 && q.status == SS$_DRVERR && !q.count);
	write_case(disk, IO$_WRITELBLK, 1, 1, 1536, DISK_SHORT, SS$_DRVERR, 1024);
	write_case(large, IO$_WRITELBLK, 7, 7, HV_MAX_IO, DISK_ERROR, SS$_DRVERR, 127488);
	write_case(large, IO$_WRITELBLK, 8, 8, 4096, DISK_PROTECTED, SS$_WRITLCK, 0);
	reject(large, IO$_WRITEPBLK, 512, 0, SS$_WRITLCK);
	read_ok(large, IO$_READLBLK, 512, 8, 8, 1, 1, 1);
	if (!quiet)
		puts("PASS  failed edge read, short source copy, partial write counts and DATA PROTECT");
}

static void
flush_case(struct hv_unit *unit, enum disk_reply reply, unsigned status)
{
	prepare(unit, IO$_FLUSH, 0, 0);
	disk_expect_flush(unit->lun->target_id, unit->lun->lun, reply);
	if (reply == DISK_TIMEOUT)
		disk_expect_reset(unit->lun->target_id, unit->lun->lun, DISK_OK);
	issue();
	CHECK(!q.locks && q.pending);
	service();
	verify(status, 0, 0, reply == DISK_TIMEOUT ? 2 : 1);
}

void
test_reopened(struct hv_unit *dev)
{
	CHECK(!((UCB *)dev)->ucb$v_valid && dev->disk.ucb$l_maxbcnt == 8192);
	reject(dev, IO$_READLBLK, 8193, 0, SS$_BADPARAM);
	prepare(dev, IO$_WRITELBLK, 512, 0);
	issue();
	service();
	verify(SS$_VOLINV, 0, 0, 0);
	hot_read(dev, true);
	write_case(dev, IO$_WRITELBLK, 0, 0, 8192, DISK_OK, SS$_NORMAL, 8192);
	flush_case(dev, DISK_OK, SS$_NORMAL);
}

static void packack(struct hv_unit *, unsigned, unsigned);

static void
recover_volume(struct hv_unit *unit, uint64_t blocks, unsigned sector)
{
	const struct storvsc_lun *dev = unit->lun;
	UCB *u = (UCB *)unit;

	CHECK(u->ucb$v_online && !u->ucb$v_valid && !unit->disk.ucb$q_maxblock_64);
	CHECK(!dev->blocks && !dev->block_size);
	reject(unit, IO$_READLBLK, 512, 0, SS$_MEDOFL);
	disk_expect_tur(dev->target_id, dev->lun, DISK_OK);
	disk_expect_capacity(dev->target_id, dev->lun, blocks, sector, DISK_OK);
	packack(unit, SS$_NORMAL, 2);
	CHECK(dev->blocks == blocks && dev->block_size == sector);
}

/* Queue two requests while the device is busy. A high priority flush
 * must wait for the earlier write. A later write must wait for a flush. */
static void
queue_pair(struct hv_unit *unit, bool flush_first, const uint8_t *stable)
{
	unsigned n;
	uint8_t pattern = flush_first ? 0x79 : 0x23;

	hold_queue = true;
	for (n = 0; n < 2; n++) {
		bool flush = n == 0 ? flush_first : !flush_first;

		active = n ? &queued : &primary;
		prepare(unit, flush ? IO$_FLUSH : IO$_WRITELBLK, flush ? 0 : 512, 0);
		q.irp.irp$b_pri = n ? 15 : 1;
		if (!flush)
			memset(q.buf + PREFIX, pattern, 512);
		issue();
		CHECK(!q.pending && !q.completions);
	}
	hold_queue = false;
	CHECK(waiting_count == 2 && waiting[0] == &primary && waiting[1] == &queued);
	for (n = 0; n < waiting_count; n++) {
		active = waiting[n];
		if (q.writing)
			disk_expect(0, 0, true, 0, 1, DISK_OK);
		else
			disk_expect_flush(0, 0, DISK_OK);
		q.ucb->ucb$l_irp = &q.irp;
		driver$ddt.ddt$ps_start_2(&q.irp, q.ucb);
		service();
		disk_done(1);
		CHECK(q.completions == 1 && q.status == SS$_NORMAL);
		CHECK(q.count == (q.writing ? 512 : 0));
		if (!flush_first && !n)
			CHECK(stable[0] == 0);
		else
			CHECK(stable[0] == 0x23);
	}
	waiting_count = 0;
	active = &primary;
}

/* A forced write commits only its own blocks. A write barrier covers
 * earlier cached data as well, including when a QIO spans two CDBs. */
static void
test_cache(struct hv_unit *disk, struct hv_unit *large, struct hv_unit *dvd, bool quiet)
{
	const uint8_t *stable;
	UCB *u = (UCB *)disk;
	unsigned i;

	reject(dvd, IO$_FLUSH, 0, 0, SS$_ILLIOFUNC);
	reject(disk, IO$_FLUSH | IO$M_DATACHECK, 0, 0, SS$_ILLIOFUNC);
	reject(disk, IO$_READLBLK | IO$M_EXFUNC | IO$M_BARRIER, 512, 0, SS$_ILLIOFUNC);
	prepare(dvd, IO$_READPBLK, 512, 0);
	q.irp.irp$q_qio_p4 = HV_QIO_FUA;
	issue();
	verify(SS$_ILLIOFUNC, 0, 0, 0);
	prepare(disk, IO$_WRITELBLK, 512, 0);
	q.irp.irp$q_qio_p4 = 0x100000001ULL;
	issue();
	verify(SS$_BADPARAM, 0, 0, 0);

	stable = disk_cache(0, 0, 1024);
	queue_pair(disk, false, stable);
	queue_pair(disk, true, stable);
	prepare(disk, IO$_WRITEPBLK, 512, 1);
	q.irp.irp$q_qio_p4 = HV_QIO_FUA;
	memset(q.buf + PREFIX, 0xb7, 512);
	disk_expect_fua(0, 0, true, 1, 1, DISK_OK);
	issue();
	service();
	disk_done(1);
	CHECK(q.status == SS$_NORMAL && q.count == 512);
	for (i = 0; i < 512; i++)
		CHECK(stable[i] == 0x23 && stable[i + 512] == 0xb7);
	flush_case(large, DISK_OK, SS$_NORMAL);
	CHECK(stable[0] == 0x23);
	flush_case(disk, DISK_ERROR, SS$_FLUSHFAIL);
	flush_case(disk, DISK_TIMEOUT, SS$_TIMEOUT);
	recover_volume(disk, 4096, 512);
	flush_case(disk, DISK_UNSUPPORTED, SS$_FLUSHFAIL);
	CHECK(stable[0] == 0x23);
	u->ucb$l_devchar |= DEV$M_SWL;
	flush_case(disk, DISK_OK, SS$_NORMAL);
	u->ucb$l_devchar &= ~DEV$M_SWL;
	for (i = 0; i < 512; i++)
		CHECK(stable[i] == 0x79 && stable[i + 512] == 0xb7);
	if (!quiet)
		puts("PASS  FIFO ordering, per-LUN flush, FUA isolation and sync errors");

	stable = disk_cache(1, 63, 33 * 4096);
	prepare(large, IO$_WRITELBLK, HV_MAX_IO, 7);
	q.irp.irp$q_qio_p4 = HV_QIO_FUA;
	for (i = 0; i < HV_MAX_IO; i++)
		q.buf[PREFIX + i] = payload(i);
	disk_expect(1, 63, false, 0, 1, DISK_OK);
	disk_expect(1, 63, false, 32, 1, DISK_OK);
	disk_expect_fua(1, 63, true, 0, 33, DISK_OK);
	issue();
	service();
	disk_done(4);
	CHECK(q.count == HV_MAX_IO && q.status == SS$_NORMAL);
	for (i = 0; i < 33 * 4096; i++)
		CHECK(stable[i] == (i >= 3584 && i < 3584 + HV_MAX_IO ? payload(i - 3584) : 0));
	prepare(large, IO$_READPBLK, HV_MAX_IO, 7);
	q.irp.irp$q_qio_p4 = HV_QIO_FUA;
	disk_expect_fua(1, 63, false, 0, 33, DISK_OK);
	issue();
	service();
	disk_done(2);
	CHECK(q.count == HV_MAX_IO && q.status == SS$_NORMAL);
	for (i = 0; i < HV_MAX_IO; i++)
		CHECK(q.buf[PREFIX + i] == payload(i));
	prepare(large, IO$_WRITELBLK, 4096, 0);
	q.irp.irp$q_qio_p4 = HV_QIO_FUA;
	disk_expect_fua(1, 63, true, 0, 1, DISK_UNSUPPORTED);
	issue();
	service();
	disk_done(1);
	CHECK(q.completions == 1 && q.status == SS$_DRVERR && !q.count && !stable[0]);
	if (!quiet)
		puts("PASS  FUA on every split read and write, ordinary edge reads and no fallback");

	prepare(large, IO$_WRITELBLK | IO$M_EXFUNC | IO$M_BARRIER, HV_MAX_IO, 7);
	disk_expect(1, 63, false, 0, 1, DISK_OK);
	disk_expect(1, 63, false, 32, 1, DISK_OK);
	disk_expect(1, 63, true, 0, 33, DISK_OK);
	disk_expect_flush(1, 63, DISK_OK);
	issue();
	service();
	disk_done(5);
	CHECK(q.completions == 1 && q.count == HV_MAX_IO && q.status == SS$_NORMAL);
	CHECK(stable[3584] == 0xcc && stable[3584 + HV_MAX_IO - 1] == 0xcc);
	stable = disk_cache(0, 0, 512);
	prepare(disk, IO$_WRITEPBLK | IO$M_EXFUNC | IO$M_FILE_FLUSH, 512, 0);
	disk_expect(0, 0, true, 0, 1, DISK_OK);
	disk_expect_flush(0, 0, DISK_ERROR);
	issue();
	service();
	disk_done(2);
	CHECK(q.completions == 1 && q.count == 512 && q.status == SS$_FLUSHFAIL && !stable[0]);
	prepare(disk, IO$_WRITELBLK, 0, 0);
	q.irp.irp$v_barrier = 1;
	disk_expect_flush(0, 0, DISK_OK);
	issue();
	service();
	verify(SS$_NORMAL, 0, 0, 1);
	CHECK(stable[0] == 0xcc);
	prepare(disk, IO$_WRITELBLK, 512, 0);
	q.irp.irp$v_file_flush = 1;
	disk_expect(0, 0, true, 0, 1, DISK_ERROR);
	issue();
	service();
	disk_done(1);
	CHECK(q.completions == 1 && q.status == SS$_DRVERR && !q.count);
	disk_image(0, 0);
	if (!quiet)
		puts("PASS  post-write barriers, zero-byte synchronization and failed flush byte counts");

	prepare(disk, IO$_FLUSH, 0, 0);
	issue();
	u->ucb$v_cancel = 1;
	service();
	u->ucb$v_cancel = 0;
	verify(SS$_CANCEL, 0, 0, 0);
	prepare(disk, IO$_AVAILABLE, 0, 0);
	disk_expect_flush(0, 0, DISK_ERROR);
	issue();
	service();
	verify(SS$_FLUSHFAIL, 0, 0, 1);
	CHECK(u->ucb$v_valid);
	set_volume(disk, IO$_AVAILABLE);
	prepare(disk, IO$_FLUSH, 0, 0);
	issue();
	service();
	verify(SS$_VOLINV, 0, 0, 0);
	set_volume(disk, IO$_PACKACK);
	set_volume(dvd, IO$_AVAILABLE);
	set_volume(dvd, IO$_PACKACK);
	if (!quiet)
		puts("PASS  flush cancellation, volume release and optical exclusion");
}

void
test_sense_loss(struct hv_unit *units)
{
	set_volume(&units[1], IO$_PACKACK);
	prepare(&units[1], IO$_READLBLK, 512, 0);
	disk_expect(0, 0, false, 0, 1, DISK_NO_SENSE);
	disk_expect_sense(0, 0, DISK_STALE);
	issue();
	service();
	verify(SS$_DRVERR, 0, 0, 2);
	CHECK(!((UCB *)&units[1])->ucb$v_online && !((UCB *)&units[8])->ucb$v_online);
	reject(&units[8], IO$_PACKACK, 0, 0, SS$_DEVOFFLINE);
	reject(&units[128], IO$_WRITELBLK, 512, 0, SS$_DEVOFFLINE);
}

void
test_flush_loss(struct hv_unit *units)
{
	set_volume(&units[1], IO$_PACKACK);
	flush_case(&units[1], DISK_STALE, SS$_FLUSHFAIL);
	CHECK(!((UCB *)&units[1])->ucb$v_online && !((UCB *)&units[128])->ucb$v_online);
	reject(&units[1], IO$_FLUSH, 0, 0, SS$_DEVOFFLINE);
	reject(&units[128], IO$_WRITELBLK, 512, 0, SS$_DEVOFFLINE);
}

static void
test_wide(struct hv_unit *units, bool quiet)
{
	struct hv_unit *disk = &units[9], *fourk = &units[11];
	struct hv_unit *exact = &units[14], *huge = &units[15];
	const uint64_t high = 0x100000000ULL, end = 0x0800000000000800ULL;
	const uint64_t split = high * 8 - 256 + 7;
	unsigned i;

	set_volume(disk, IO$_PACKACK);
	set_volume(fourk, IO$_PACKACK);
	set_volume(exact, IO$_PACKACK);
	set_volume(huge, IO$_PACKACK);

	/* Exactly 2^32 sectors needs RC16, but the final sector fits RW10. */
	read_ok(exact, IO$_READLBLK, 512, UINT32_MAX, UINT32_MAX, UINT32_MAX, 1, 1);
	write_case(exact, IO$_WRITELBLK, UINT32_MAX, UINT32_MAX, 512, DISK_OK, SS$_NORMAL, 512);
	reject(exact, IO$_READLBLK, 512, high, SS$_IVADDR);
	reject(exact, IO$_WRITELBLK, 513, UINT32_MAX, SS$_IVADDR);
	read_ok(disk, IO$_READLBLK, 1024, UINT32_MAX, UINT32_MAX, UINT32_MAX, 2, 1);
	write_case(disk, IO$_WRITELBLK, UINT32_MAX, UINT32_MAX, 513, DISK_OK, SS$_NORMAL, 513);
	write_case(disk, IO$_WRITELBLK, high, high, 1024, DISK_SHORT, SS$_DRVERR, 512);
	reject(disk, IO$_READPBLK, 512, high, SS$_IVADDR);
	reject(disk, IO$_WRITELBLK, 513, 0x100001233ULL, SS$_IVADDR);
	if (!quiet)
		puts("PASS  final 10-byte LBA, crossing READ(16) and WRITE(16), short write and bounds");

	/* First edge below the boundary, second edge above it. A split
	 * transfer ends its first 128 KiB command exactly at UINT32_MAX. */
	write_case(fourk, IO$_WRITELBLK, high * 8 - 1, high * 8 - 1, 1024, DISK_OK, SS$_NORMAL, 1024);
	write_case(fourk, IO$_WRITELBLK, split, split, HV_MAX_IO, DISK_OK, SS$_NORMAL, HV_MAX_IO);
	write_case(fourk, IO$_WRITELBLK, split, split, HV_MAX_IO, DISK_ERROR, SS$_DRVERR, HV_MAX_IO - 3584);
	/* A byte address or byte count for this LUN would overflow. */
	read_ok(huge, IO$_READLBLK, 512, 2048, 2048, 256, 1, 1);
	read_ok(huge, IO$_READLBLK, 512, end - 1, end - 1, 0x01000000000000ffULL, 1, 1);
	write_case(huge, IO$_WRITELBLK, end - 1, end - 1, 512, DISK_OK, SS$_NORMAL, 512);
	reject(huge, IO$_READLBLK, 512, end, SS$_IVADDR);
	reject(huge, IO$_WRITELBLK, 513, end - 1, SS$_IVADDR);
	if (!quiet)
		puts("PASS  4 KiB edges, mixed 10/16-byte splits, partial IOSB and 64-bit sector arithmetic");

	disk_image(high, 512);
	prepare(disk, IO$_WRITELBLK | IO$M_EXFUNC | IO$M_BARRIER, 512, high);
	q.irp.irp$q_qio_p4 = HV_QIO_FUA;
	memset(q.buf + PREFIX, 0x23, 512);
	disk_expect_fua(0, 8, true, high, 1, DISK_OK);
	disk_expect_flush(0, 8, DISK_OK);
	issue();
	service();
	disk_done(2);
	CHECK(q.completions == 1 && q.status == SS$_NORMAL && q.count == 512);
	prepare(disk, IO$_WRITELBLK, 512, high);
	q.irp.irp$q_qio_p4 = HV_QIO_FUA;
	disk_expect_fua(0, 8, true, high, 1, DISK_UNSUPPORTED);
	issue();
	service();
	disk_done(1);
	CHECK(q.completions == 1 && q.status == SS$_DRVERR && !q.count);
	prepare(disk, IO$_READLBLK, 512, high);
	q.irp.irp$q_qio_p4 = HV_QIO_FUA;
	disk_expect_fua(0, 8, false, high, 1, DISK_OK);
	issue();
	service();
	disk_done(1);
	CHECK(q.completions == 1 && q.status == SS$_NORMAL && q.count == 512);
	for (i = 0; i < 512; i++)
		CHECK(q.buf[PREFIX + i] == 0x23);
	disk_image(0, 0);
	if (!quiet)
		puts("PASS  high-LBA FUA readback, barrier flush and rejected WRITE(16) without replay");
}

static void
packack(struct hv_unit *unit, unsigned status, unsigned calls)
{
	prepare(unit, IO$_PACKACK, 0, 0);
	issue();
	service();
	verify(status, 0, 0, calls);
	CHECK(q.ucb->ucb$v_valid == (status == SS$_NORMAL));
	CHECK(q.ucb->ucb$v_online && (q.ucb->ucb$l_devchar & DEV$M_AVL));
	if (status != SS$_NORMAL) {
		CHECK(!unit->lun->blocks && !unit->lun->block_size && !unit->disk.ucb$q_maxblock_64);
		CHECK(!q.ucb->ucb$b_sectors && !q.ucb->ucb$b_tracks && !q.ucb->ucb$w_cylinders);
	}
}

void
test_recovery(struct hv_unit *units)
{
	struct hv_unit *disk = &units[1], *large = &units[128];
	UCB *a = (UCB *)disk, *b = (UCB *)large;
	uint32_t first, other;
	uint8_t *media;
	unsigned i;

	set_volume(disk, IO$_PACKACK);
	set_volume(large, IO$_PACKACK);
	first = disk->generation;
	other = large->generation;
	prepare(disk, IO$_READLBLK, 512, 0);
	disk_expect(0, 0, false, 0, 1, DISK_ABORTED);
	issue();
	service();
	verify(SS$_ABORT, 0, 0, 1);
	CHECK(a->ucb$v_valid && disk->generation == first);
	hot_read(disk, false);
	puts("PASS  host command abort completes once without a reset or user copy");

	/* Exercise the production poll loop with the caller's UCB. Neither
	 * the interrupt nor a poll expiry can consume the reset reply. */
	for (i = 0; i < 2; i++) {
		prepare(disk, IO$_READLBLK, 512, 0);
		disk_expect(0, 0, false, 0, 1, i ? DISK_TIMEOUT_WAIT : DISK_CANCEL_WAIT);
		disk_expect_reset(0, 0, DISK_OK);
		issue();
		service();
		CHECK(!!a->ucb$v_cancel == !i);
		a->ucb$v_cancel = 0;
		verify(i ? SS$_TIMEOUT : SS$_CANCEL, 0, 0, 2);
		CHECK(!a->ucb$v_valid && b->ucb$v_valid && large->generation == other);
		recover_volume(disk, 4096, 512);
		hot_read(disk, false);
	}
	puts("PASS  in-flight cancel and poll timeout, reset drain and successful revalidation");
	first = disk->generation;

	/* One write and one reset. A queued write from the previous
	 * generation cannot execute even after PACKACK succeeds. */
	hot_hold(disk);
	prepare(disk, IO$_WRITELBLK, 512, 0);
	disk_expect(0, 0, true, 0, 1, DISK_CMD_TIMEOUT);
	disk_expect_reset(0, 0, DISK_OK);
	issue();
	service();
	disk_done(2);
	CHECK(q.completions == 1 && q.copies == 1 && q.status == SS$_TIMEOUT && !q.count);
	CHECK(disk->generation != first && b->ucb$v_valid && large->generation == other);
	read_ok(large, IO$_READLBLK, 512, 0, 0, 0, 1, 1);
	recover_volume(disk, 4096, 512);
	hot_stale();
	puts("PASS  write timeout, one LUN reset, neighbor isolation and stale write rejection");

	first = disk->generation;
	prepare(large, IO$_READLBLK, 4096, 0);
	disk_expect(1, 63, false, 0, 1, DISK_ABORT_FAILED);
	disk_expect_reset(1, 63, DISK_UNSUPPORTED);
	issue();
	service();
	verify(SS$_ABORT, 0, 0, 2);
	CHECK(large->generation != other && a->ucb$v_valid && disk->generation == first);
	recover_volume(large, 0x30000000, 4096);
	read_ok(large, IO$_READLBLK, 512, 0, 0, 0, 1, 1);
	puts("PASS  failed abort and rejected reset on target one, LUN 63, followed by PACKACK");

	/* The leading 3584 bytes of the acknowledged sector range were
	 * preserved, not supplied by the user. Do not submit the tail. */
	other = large->generation;
	media = disk_image(0, 33 * 4096);
	memset(media, 0, 33 * 4096);
	prepare(large, IO$_WRITELBLK, HV_MAX_IO, 7);
	disk_expect(1, 63, false, 0, 1, DISK_OK);
	disk_expect(1, 63, false, 32, 1, DISK_OK);
	disk_expect(1, 63, true, 0, 32, DISK_CANCEL_AFTER);
	issue();
	service();
	CHECK(b->ucb$v_cancel && b->ucb$v_valid && large->generation == other);
	b->ucb$v_cancel = 0;
	disk_done(3);
	CHECK(q.completions == 1 && q.copies == 1 && q.status == SS$_CANCEL);
	CHECK(q.count == HV_MAX_IO - 3584);
	for (i = 0; i < 33 * 4096; i++)
		CHECK(media[i] == (i >= 3584 && i < HV_MAX_IO ? 0xcc : 0));
	disk_image(0, 0);
	puts("PASS  cancellation between split writes preserves only the confirmed byte count");
}

static void
test_media(struct hv_unit *units, bool quiet)
{
	struct hv_unit *disk = &units[1], *dvd = &units[5], *empty = &units[8];
	struct hv_unit *big = &units[9];
	UCB *u = (UCB *)disk;
	const struct storvsc_lun *original = dvd->lun;

	/* The empty drive from boot can accept a disc without a rescan. */
	reject(empty, IO$_READLBLK, 512, 0, SS$_MEDOFL);
	disk_expect_tur(0, 7, DISK_NO_SENSE);
	disk_expect_sense(0, 7, DISK_EMPTY);
	packack(empty, SS$_MEDOFL, 2);
	disk_expect_tur(0, 7, DISK_NOT_READY);
	packack(empty, SS$_MEDOFL, 1);
	disk_expect_tur(0, 7, DISK_CHANGE);
	disk_expect_tur(0, 7, DISK_CHANGE);
	packack(empty, SS$_MEDOFL, 2);
	disk_expect_tur(0, 7, DISK_CHANGE);
	disk_expect_tur(0, 7, DISK_OK);
	disk_expect_capacity(0, 7, 512, 2048, DISK_OK);
	packack(empty, SS$_NORMAL, 3);
	CHECK(empty->disk.ucb$q_maxblock_64 == 2048);
	read_ok(empty, IO$_READLBLK, 512, 2047, 2047, 511, 1, 1);
	reject(empty, IO$_READLBLK, 1, 2048, SS$_IVADDR);
	reject(empty, IO$_WRITELBLK, 512, 0, SS$_WRITLCK);
	if (!quiet)
		puts("PASS  empty drive insertion, becoming ready, bounded attention retry and optical lock");

	/* Replace the original disc with a larger disc on the same UCB. */
	disk_expect_tur(0, 4, DISK_OK);
	disk_expect_capacity(0, 4, 0, 0, DISK_EMPTY);
	packack(dvd, SS$_MEDOFL, 2);
	disk_expect_tur(0, 4, DISK_OK);
	disk_expect_capacity(0, 4, 2048, 2048, DISK_OK);
	packack(dvd, SS$_NORMAL, 2);
	CHECK(original == dvd->lun && dvd->disk.ucb$q_maxblock_64 == 8192);
	read_ok(dvd, IO$_READLBLK, 512, 8191, 8191, 2047, 1, 1);
	reject(dvd, IO$_READLBLK, 513, 8191, SS$_IVADDR);
	/* A valid volume must report the change even during PACKACK. */
	disk_expect_tur(0, 4, DISK_NO_SENSE);
	disk_expect_sense(0, 4, DISK_CHANGE);
	packack(dvd, SS$_MEDOFL, 2);
	((UCB *)dvd)->ucb$l_devchar |= DEV$M_MNT;
	packack(dvd, SS$_VOLINV, 0);
	((UCB *)dvd)->ucb$l_devchar &= ~DEV$M_MNT;
	disk_expect_tur(0, 4, DISK_OK);
	disk_expect_capacity(0, 4, 128, 520, DISK_OK);
	packack(dvd, SS$_MEDOFL, 2);
	disk_expect_tur(0, 4, DISK_OK);
	disk_expect_capacity(0, 4, 128, 2048, DISK_OK);
	packack(dvd, SS$_NORMAL, 2);
	CHECK(dvd->disk.ucb$q_maxblock_64 == 512 && original == dvd->lun);
	reject(dvd, IO$_READLBLK, 512, 512, SS$_IVADDR);
	if (!quiet)
		puts("PASS  replacement disc geometry, short descriptor sense and mounted volume protection");

	/* A write that waited through a resize and fresh acknowledgment
	 * must fail even when its LBN still exists on the new medium. */
	hot_hold(disk);
	flush_case(disk, DISK_RESIZED, SS$_MEDOFL);
	CHECK(!u->ucb$v_valid && !disk->disk.ucb$q_maxblock_64);
	disk_expect_tur(0, 0, DISK_OK);
	disk_expect_capacity(0, 0, 2048, 512, DISK_OK);
	packack(disk, SS$_NORMAL, 2);
	hot_stale();
	reject(disk, IO$_WRITELBLK, 1, 2048, SS$_IVADDR);
	write_case(disk, IO$_WRITELBLK, 2047, 2047, 512, DISK_OK, SS$_NORMAL, 512);
	if (!quiet)
		puts("PASS  capacity change on flush, stale queued write rejection and resized disk readback");

	/* A successful sense request may find that sense was cleared. */
	prepare(dvd, IO$_READLBLK, 512, 0);
	disk_expect(0, 4, false, 0, 1, DISK_NO_SENSE);
	disk_expect_sense(0, 4, DISK_OK);
	issue();
	service();
	verify(SS$_MEDOFL, 0, 0, 2);
	CHECK(!dvd->lun->blocks && !q.ucb->ucb$v_valid && q.ucb->ucb$v_online);

	/* A failed explicit sense command must not be issued recursively.
	 * The next PACKACK must also rediscover the 64-bit capacity. */
	prepare(big, IO$_READLBLK, 512, 0);
	disk_expect(0, 8, false, 0, 1, DISK_NO_SENSE);
	disk_expect_sense(0, 8, DISK_ERROR);
	issue();
	service();
	verify(SS$_MEDOFL, 0, 0, 2);
	CHECK(!big->lun->blocks && u->ucb$v_valid);
	disk_expect_tur(0, 8, DISK_OK);
	disk_expect_capacity(0, 8, 0x100001234ULL, 512, DISK_OK);
	packack(big, SS$_NORMAL, 3);
	prepare(big, IO$_WRITELBLK, 512, 0x100000000ULL);
	disk_expect(0, 8, true, 0x100000000ULL, 1, DISK_NO_SENSE);
	disk_expect_sense(0, 8, DISK_PROTECTED);
	issue();
	service();
	disk_done(2);
	CHECK(q.completions == 1 && q.copies == 1 && q.status == SS$_WRITLCK && !q.count);
	reject(big, IO$_WRITELBLK, 512, 0, SS$_WRITLCK);
	CHECK(((UCB *)big)->ucb$v_valid && u->ucb$v_valid);
	if (!quiet)
		puts("PASS  failed sense containment, 64-bit capacity refresh and explicit write protection");
}

void
test_qio(struct hv_unit *units, unsigned *vp, bool quiet)
{
	struct hv_unit *disk = &units[1], *dvd = &units[5], *large = &units[128];
	uint64_t mask = (1ULL << IO$_READLBLK) | (1ULL << IO$_READPBLK) |
	    (1ULL << IO$_WRITELBLK) | (1ULL << IO$_WRITEPBLK);
	UCB *u = (UCB *)disk;
	uint64_t controls = (1ULL << IO$_PACKACK) | (1ULL << IO$_AVAILABLE) | (1ULL << IO$_FLUSH);
	unsigned i;

	CHECK(driver$ddt.ddt$ps_start_2 == hv_qio_start);
	CHECK(driver$fdt.fdt$ps_func_rtn[IO$_READLBLK] == hv_qio_fdt);
	CHECK(driver$fdt.fdt$ps_func_rtn[IO$_READPBLK] == hv_qio_fdt);
	CHECK(driver$fdt.fdt$ps_func_rtn[IO$_WRITELBLK] == hv_qio_fdt);
	CHECK(driver$fdt.fdt$ps_func_rtn[IO$_WRITEPBLK] == hv_qio_fdt);
	CHECK(!(driver$fdt.fdt$q_buffered & mask) && (driver$fdt.fdt$q_ok64bit & mask) == mask);
	CHECK(driver$fdt.fdt$ps_func_rtn[IO$_PACKACK] == hv_qio_fdt);
	CHECK(driver$fdt.fdt$ps_func_rtn[IO$_AVAILABLE] == hv_qio_fdt);
	CHECK(driver$fdt.fdt$ps_func_rtn[IO$_FLUSH] == hv_qio_fdt);
	CHECK(!((driver$fdt.fdt$q_buffered >> IO$_FLUSH) & 1));
	for (i = 0; i < 64; i++)
		if (!(((mask | controls) >> i) & 1))
			CHECK(driver$fdt.fdt$ps_func_rtn[i] == EXE$ILLIOFUNC);
	CHECK(u->ucb$b_sectors == 64 && u->ucb$b_tracks == 64 && u->ucb$w_cylinders == 1);
	reject(&units[0], IO$_READLBLK, 512, 0, SS$_DEVOFFLINE);
	reject(&units[2], IO$_READPBLK, 512, 0, SS$_DEVOFFLINE);
	reject(disk, IO$_READLBLK | 0x40, 512, 0, SS$_ILLIOFUNC);
	reject(disk, IO$_READLBLK, HV_MAX_IO + 1, 0, SS$_BADPARAM);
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

	read_ok(disk, IO$_READLBLK, 512, 0, 0, 0, 1, 1);
	read_ok(dvd, IO$_READLBLK, 2048, 64, 64, 16, 1, 1);
	if (!quiet)
		puts("PASS  stale IRP counts replaced, single completion for disk and DVD reads");
	read_ok(disk, IO$_READLBLK | IO$M_INHRETRY, 1, 0, 0, 0, 1, 1);
	read_ok(disk, IO$_READLBLK, 512, 4095, 4095, 4095, 1, 1);
	read_ok(disk, IO$_READPBLK, 513, 0x0203, 131, 131, 2, 1);
	read_ok(dvd, IO$_READPBLK, 1025, 0x0103, 67, 16, 2, 1);
	read_ok(dvd, IO$_READLBLK, 65536, 3, 3, 0, 33, 1);
	read_ok(large, IO$_READPBLK, 1, 0x010203, 65538, 8192, 1, 1);
	read_ok(large, IO$_READLBLK, 1, 0xffffffff80000000ULL, 0x80000000, 0x10000000, 1, 1);
	read_ok(large, IO$_READLBLK, 512, 0x17fffffffULL, 0x17fffffffULL, 0x2fffffff, 1, 1);
	read_ok(large, IO$_READLBLK, HV_MAX_IO, 7, 7, 0, 33, 2);
	if (!quiet)
		puts("PASS  READLBLK and READPBLK data, 512/2048/4096 sectors and split 128 KiB IOSB");

	test_cache(disk, large, dvd, quiet);
	test_wide(units, quiet);
	test_writes(disk, large, dvd, quiet);

	/* Also reject unsupported functions delivered directly to START. */
	prepare(disk, IO$_WRITEVBLK, 512, 0);
	q.irp.irp$q_media = disk->generation;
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
	disk_expect(0, 0, false, 0, 129, DISK_OK);
	issue();
	service();
	verify(SS$_DRVERR, 65537, 0, 1);
	prepare(large, IO$_READLBLK, HV_MAX_IO, 7);
	disk_expect(1, 63, false, 0, 33, DISK_ERROR);
	issue();
	service();
	verify(SS$_DRVERR, 0, 0, 2);
	read_ok(disk, IO$_READLBLK, 1, 7, 7, 7, 1, 1);
	prepare(dvd, IO$_READPBLK, 512, 0);
	disk_expect(0, 4, false, 0, 1, DISK_EMPTY);
	issue();
	service();
	verify(SS$_MEDOFL, 0, 0, 1);
	CHECK(q.ucb->ucb$v_online && !q.ucb->ucb$v_valid && u->ucb$v_valid);
	CHECK(!dvd->lun->blocks && !dvd->disk.ucb$q_maxblock_64);
	reject(dvd, IO$_READPBLK, 512, 0, SS$_MEDOFL);
	if (!quiet)
		puts("PASS  PACKACK, AVAILABLE, volume validity and optical media removal");

	test_media(units, quiet);

	/* A second unit has an accepted IRP when the first loses the channel. */
	active = &queued;
	prepare(large, IO$_READLBLK, 512, 0);
	q.deferred = true;
	issue();
	CHECK(q.starts && !q.pending && !q.completions);
	active = &primary;
	if (quiet) {
		prepare(disk, IO$_READLBLK, 512, 0);
		disk_expect(0, 0, false, 0, 1, DISK_STALE);
		issue();
		service();
		verify(SS$_DRVERR, 0, 0, 1);
	} else
		write_case(disk, IO$_WRITELBLK, 0, 0, 512, DISK_STALE, SS$_DRVERR, 0);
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
