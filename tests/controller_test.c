/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/* Stand-ins live in this image only. No executive calls, real interrupts,
 * physical mappings, MSRs or host traffic. Run once for each vector path. */
#include "vms_disk.h"
#include "disk_test.h"
#ifdef HV_BOOT_CONTACT
#include "vms_children.h"
#endif
#include <devdef.h>
#include <adpdef.h>
#include <busdef.h>
#include <dcdef.h>
#include <ddtdef.h>
#include <didtdef.h>
#include <dptdef.h>
#include <fkbdef.h>
#include <hwscbdef.h>
#include <spldef.h>
#include <ssdef.h>
#include <vecdef.h>
#include <stdio.h>
#include <stdlib.h>

#ifndef VMBUS_PRIVATE_ISR
#error Requires process-private control blocks
#endif

#define CHECK(e) do { if (!(e)) { \
	fprintf(stderr, "Controller line %d failed  %s\n", __LINE__, #e); \
	exit(EXIT_FAILURE); \
} } while (0)

/* The system table builder uses these default procedure addresses.
 * No default entry should ever be called by this test. */
int EXE$ILLIOFUNC(IRP *i, PCB *p, UCB *u, CCB *c) { CHECK(0); return (0); }
int EXE_STD$INSERT_IRP(IRP **h, IRP *i) { CHECK(0); return (0); }
void IOC$RETURN(void) { CHECK(0); }
void IOC$RETURN_SUCCESS(void) { CHECK(0); }
void IOC$RETURN_UNSUPPORTED(void) { CHECK(0); }
void IOC_STD$MNTVER(void) { CHECK(0); }

extern DPT driver$dpt;
extern DDT driver$ddt;

static BUSARRAY_HEADER array;
static BUSARRAYENTRY *bae;
static DIDT slot;
static IDB idb;
static CRB crb;
static DDB ddb;
static struct hv_unit slots[HV_UNITS];
#define unit (*(UCB *)&slots[0])
static ADP adapter;
static FKB *pending;
static bool hyperv, hotplug;
static unsigned requests, queued, vp, reads;
static unsigned allocations, starts, stops, frees;

void test_vmbus_children(void);
void test_qio(struct hv_unit *, unsigned *, bool);
#ifdef HV_BOOT_DIAG
static unsigned probe_reads, mappings, probes;
static bool preflight, fail_dma, fail_map;
void test_diag_qio(struct hv_unit *);
#endif
#ifdef HV_BOOT_CONTACT
volatile unsigned int SMP$GL_ACTIVE_CPUS = 1;
static unsigned contacts, releases;
static bool contact_error, release_error, retained, short_read;
static bool partial;
void test_contact_qio(struct hv_unit *, const unsigned *, bool);
void check_contact_read(unsigned, uint64_t, unsigned);

void
check_contact_copy(void)
{
	CHECK(contacts > 1 && frees == contacts && releases == contacts);
	CHECK(!contact_error && !release_error && !retained && !short_read);
}
#endif
void test_flush_loss(struct hv_unit *);
void test_recovery(struct hv_unit *);
void test_sense_loss(struct hv_unit *);
void child_test_start(struct vmbus_transport *, unsigned, bool);
void child_test_stop(struct vmbus_transport *);
void child_test_stage(unsigned);
void child_bad_page(void);
void child_identity(unsigned, uint8_t, uint8_t, uint8_t);
void child_inventory(unsigned, enum disk_reply);
void child_stale_report(void);
void child_scanned(void);
void child_trailing_completion(void);
void child_notify(unsigned);
void child_during_io(unsigned);
void hot_read(struct hv_unit *, bool);
void hot_different(struct hv_unit *);
void hot_hold(struct hv_unit *);
void hot_stale(void);
void hot_offline(struct hv_unit *);
void hot_park(struct hv_unit *);
void hot_resume(void);
void hot_failed(void);
void test_reopened(struct hv_unit *);

bool
hyperv_identify(void)
{
	return (hyperv);
}

uint64_t
HV_VMBUS_RDMSR(uint32_t reg)
{
#ifdef HV_BOOT_DIAG
	CHECK(hyperv);
	if (preflight && reg >= MSR_HV_SINT0 && reg < MSR_HV_SINT0 + 16) {
		probe_reads++;
		return (MSR_HV_SINT_MASKED);
	}
	switch (reg) {
	case MSR_HV_SINT0 + VMBUS_SINT_MESSAGE:
		probe_reads++;
		return (MSR_HV_SINT_MASKED);
	case 0x40000000:	/* Guest OS ID */
	case MSR_HV_HYPERCALL:
	case MSR_HV_SIMP:
	case MSR_HV_SIEFP:
		probe_reads++;
		return (0);
	case MSR_HV_SCONTROL:
		probe_reads++;
		return (preflight ? MSR_HV_SCTRL_ENABLE : 0);
	}
#endif
	CHECK(hyperv && reg == MSR_HV_VP_INDEX);
	reads++;
	return (vp);
}

void
HV_VMBUS_PAUSE(void)
{
	CHECK(0);
}

int
vms_test_next_vector(BUSARRAYENTRY *entry, int *vector)
{
	CHECK(entry == bae && bae->busarray$ps_crb == NULL);
	requests++;
	*vector = 0x91;
	return (1);
}

const volatile DIDT *
vms_test_entry(unsigned n)
{
	return (n == 0x91 ? &slot : NULL);
}

void
vms_test_fork(int64 a, int64 b, FKB *fork)
{
	CHECK(pending == NULL && fork->fkb$l_fpc != NULL);
	CHECK(fork->fkb$b_flck == SPL$C_IOLOCK8 && fork->fkb$w_size == sizeof(FKB));
	queued++;
	pending = fork;
}

static void
run_fork(void)
{
	FKB *fork = pending;

	CHECK(fork != NULL);
	pending = NULL;
	fork->fkb$l_fpc((int64)0, (int64)0, fork);
}

int
vmbus_dma_alloc(struct vmbus_transport *t)
{
	CHECK(t->msg.vaddr == NULL && allocations == frees && !vp);
#ifdef HV_BOOT_DIAG
	if (fail_dma)
		return (ENOMEM);
#endif
	t->msg.vaddr = t;
	allocations++;
	return (0);
}

#ifdef HV_BOOT_DIAG
uint64_t
vms_hypercall_address(void)
{
	CHECK(preflight && allocations == frees + 1);
	return (0x2000);
}

int
vms_hypercall_gpa(uint64_t va, uint64_t *gpa)
{
	CHECK(preflight && va == 0x2000);
	mappings++;
	if (fail_map)
		return (EIO);
	*gpa = 0x4000;
	return (0);
}

int
vmbus_synic_probe(struct vmbus_transport *t, uint64_t va, uint64_t gpa)
{
	CHECK(preflight && va == 0x2000 && gpa == 0x4000);
	CHECK(t->msg.vaddr == t && !t->owner && !t->hypercall && !t->intr);
	probes++;
	return (EBUSY);	/* SCONTROL enabled on entry. */
}
#endif

#ifdef HV_BOOT_CONTACT
uint32_t
HV_VMBUS_CPUID(uint32_t leaf, uint32_t reg)
{
	CHECK(leaf == CPUID_LEAF_HV_FEATURES && !reg);
	return (HV_REF_COUNT_AVAILABLE);
}

/* The separate contact test checks the wire exchange. Here the controller
 * receives the verified samples, then one fresh contact per admitted read. */
int
vmbus_boot_contact(struct vmbus_platform *p, struct vmbus_transport *t,
    struct vmbus_softc *bus, struct vms_children *children, uint64_t va,
    uint64_t gpa, unsigned cpus)
{
	struct hv_boot_read *read = &children->read;

	CHECK(preflight && !vp && cpus == 1 && contacts == frees);
	CHECK(++contacts == allocations && mappings == contacts && probes == contacts);
	CHECK(va == 0x2000 && gpa == 0x4000 && t->msg.vaddr == t && t->polls == 32768);
	CHECK(!t->owner && !p->transport && !bus->arg && !t->intr && !t->hypercall);
	if (contacts == 1) {
		struct storvsc_lun *sample = children->sampled;

		CHECK(!read->expected.blocks && !hv_qio_ready());
		CHECK(((UCB *)&slots[1])->ucb$b_devclass == DC$_MISC);
		sample[0].lun = 0;
		sample[0].block_size = 512;
		sample[0].blocks = 0x100001234ULL;
		if (!partial) {
			sample[1].lun = 1;
			sample[1].type = 5;
			sample[1].block_size = 2048;
			sample[1].blocks = 1024;
		}
	} else {
		const struct storvsc_lun *dev = &read->expected;
		unsigned i;

		CHECK(dev->lun < HV_BOOT_SLOTS);
		if (partial)
			CHECK(contacts == 2 && !dev->lun && !read->lbn && read->length == 512);
		else
			check_contact_read(dev->lun, read->lbn, read->length);
		CHECK(!dev->port && !dev->target_id && !dev->path_id);
		CHECK(dev->type == (dev->lun ? 5 : 0));
		CHECK(dev->blocks == (dev->lun ? 1024 : 0x100001234ULL));
		CHECK(dev->block_size == (dev->lun ? 2048 : 512));
		CHECK(((UCB *)&slots[1 + dev->lun])->ucb$v_valid);
		CHECK(!read->bytes && read->length && read->length <= sizeof(read->data));
		read->bytes = read->length - short_read;
		for (i = 0; i < read->bytes; ++i)
			read->data[i] = (uint8_t)(dev->lun * 13 + read->lbn + (i >> 9) + i);
	}
	/* Neither geometry nor data may escape if the contact fails. */
	if (retained) {
		p->transport = t;
		t->owner = bus;
		return (EISCONN);
	}
	return (contact_error ? EIO : 0);
}
#endif

int
vmbus_dma_free(struct vmbus_transport *t)
{
	CHECK(t->owner == NULL && t->msg.vaddr && stops == starts);
#ifdef HV_BOOT_CONTACT
	CHECK(!retained && ++releases == contacts);
	if (contacts == 1)
		CHECK(((UCB *)&slots[1])->ucb$b_devclass == DC$_MISC && !slots[1].disk.ucb$q_maxblock_64);
	if (release_error)
		return (EIO);
#endif
	memset(t, 0, sizeof(*t));
	frees++;
	return (0);
}

int
vmbus_vms_start(struct vmbus_platform *p, struct vmbus_transport *t,
    const struct vmbus_intr_ops *ops, void *arg, uint64_t guest_id)
{
	struct vms_irq *irq = arg;

	CHECK(irq == idb.idb$ps_auxstruc && ops == &irq->ops);
	CHECK(p->transport == NULL && !guest_id && t->polls && t->msg.vaddr == t);
	p->transport = t;
	child_test_start(t, ++starts, hotplug);
	if (hotplug && starts == 4) {
		uint64_t (*call)(void *, uint64_t, uint64_t) = t->hypercall;

		/* Install the real private dispatcher before contact. Keep the
		 * peer's poll hook for management messages during this test. */
		t->hypercall = NULL;
		irq->ops.wait = NULL;
		CHECK(!vmbus_intr_setup(&p->intr, t, ops, arg));
		t->hypercall = call;
	}
	return (0);
}

int
vmbus_platform_stop(struct vmbus_platform *p)
{
	CHECK(p->transport && !p->transport->owner);
	child_test_stop(p->transport);
	p->transport = NULL;
	stops++;
	return (0);
}

static UCB *
make_disk(struct hv_unit *disk, unsigned n)
{
	UCB *u = (UCB *)disk;

	u->ucb$w_unit = n;
	u->ucb$w_size = sizeof(*disk);
	u->ucb$l_ddb = &ddb;
	u->ucb$l_crb = &crb;
	driver$dpt.dpt$ps_init_pd(&crb, &ddb, &idb, NULL, u);
	CHECK(u->ucb$b_devclass == DC$_MISC && !u->ucb$v_online);
	CHECK(u->ucb$b_flck == SPL$C_IOLOCK8);
	return (u);
}

static void
register_disk(unsigned n)
{
	UCB *u = make_disk(&slots[n], n);

	CHECK(driver$ddt.ddt$ps_unitinit_2(&idb, u) & 1);
}

#ifdef HV_BOOT_CONTACT
static void
check_snapshot(unsigned n, bool bound)
{
	struct hv_unit *disk = &slots[n];
	UCB *u = (UCB *)disk;
	const struct storvsc_lun *dev = disk->lun;

	CHECK(u->ucb$w_unit == n && u->ucb$l_crb == &crb && u->ucb$l_ddb == &ddb);
	CHECK(!!u->ucb$v_online == bound && !u->ucb$v_valid && !pending);
	CHECK(!!(u->ucb$l_devchar & DEV$M_AVL) == bound);
	CHECK(!(u->ucb$l_devchar & (DEV$M_MNT | DEV$M_ODV)));
	CHECK((hv_qio_target(u) != NULL) == bound);
	if (!bound) {
		CHECK(u->ucb$b_devclass == DC$_MISC && !dev && !disk->disk.ucb$q_maxblock_64);
		return;
	}
	CHECK(u->ucb$b_devclass == DC$_DISK && u->ucb$b_devtype == DT$_GENERIC_DK);
	CHECK((u->ucb$l_devchar & DEV$M_SWL) && u->ucb$w_devbufsiz == 512);
	CHECK(dev && dev->lun == n - 1 && !dev->target_id && !dev->path_id && !dev->port);
	CHECK(dev->type == (n == 1 ? 0 : 5) && dev->block_size == (n == 1 ? 512 : 2048));
	CHECK(disk->disk.ucb$q_maxblock_64 == (n == 1 ? 0x100001234ULL : 4096));
	CHECK(driver$ddt.ddt$ps_unitinit_2(&idb, u) & 1);
	CHECK(disk->lun == dev && u->ucb$v_online && hv_qio_target(u));
}

static void
check_partial(bool bound)
{
	struct hv_unit *disk = &slots[1];
	UCB *u = (UCB *)disk;
	struct hv_disks *set = hv_qio_target(u);
	uint8_t *data;
	unsigned i;

	/* Neither the controller nor the late DVD may route to the disk. */
	hot_offline(&slots[0]);
	hot_offline(&slots[2]);
	CHECK(!hv_disk_owner(&unit) && !hv_disk_owner((UCB *)&slots[2]));
	CHECK(contacts == 1 && releases == 1);
	if (!bound) {
		hot_offline(disk);
		CHECK(!set && !hv_disk_owner(u) && !frees && release_error);
		puts("PASS  page release failure withholds the partial disk sample");
		return;
	}
	CHECK(set && set->enabled && set->cpu && !set->storage);
	CHECK(set->slot[0].present && disk->lun == &set->slot[0].lun);
	CHECK(!set->slot[1].present && !set->slot[1].lun.blocks);
	/* Model the local PACKACK and exercise the same read as the QIO fork. */
	u->ucb$v_valid = 1;
	CHECK(hv_boot_read_block(disk, 0, 512, &data) == SS$_NORMAL && data);
	CHECK(contacts == 2 && frees == 2 && releases == 2);
	for (i = 0; i < 512; ++i)
		CHECK(data[i] == (uint8_t)i);
	hv_boot_clear_block();
	hv_disk_release(disk);
	CHECK(hv_qio_ready() && !pending && queued == 1);
	check_snapshot(1, true);
	check_snapshot(2, false);
	puts("PASS  partial discovery admits HVA1 reads and keeps HVA0 and HVA2 offline");
}

static void
test_contact_units(VEC *vec)
{
	static CRB foreign;
	static IDB other;
	static struct hv_unit duplicate;
	UCB *test;
	UCB *early = (UCB *)&slots[1];
	bool retry = getenv("HV_TEST_RETRY_UNIT") != NULL;
	bool partial_release = getenv("HV_TEST_PARTIAL_RELEASE") != NULL;
	bool bound;

	preflight = true;
	partial = partial_release || getenv("HV_TEST_PARTIAL") != NULL;
	contact_error = getenv("HV_TEST_CONTACT_ERROR") != NULL;
	release_error = partial_release || getenv("HV_TEST_RELEASE_ERROR") != NULL;
	retained = getenv("HV_TEST_RETAINED") != NULL;
	bound = !contact_error && !release_error && !retained;

	/* Measured XBUS route. No physical interrupt or vector may be taken. */
	bae->busarray$l_gsin = 5;
	bae->busarray$ps_ioapic = (void *)&adapter;
	bae->busarray$l_ivec = 0xde;
	bae->busarray$l_scb_offset = 0x15e0;
	idb.idb$l_vector = -1;
	bae->busarray$ps_crb = &foreign;
	CHECK(!(hv_ctrlinit(&idb, &ddb, &crb) & 1));
	bae->busarray$ps_crb = NULL;
	CHECK(driver$ddt.ddt$ps_ctrlinit_2(&idb, &ddb, &crb) & 1);
	CHECK(!queued && !requests && !hv_qio_ready());

	test = make_disk(&duplicate, 1);
	other = idb;
	CHECK(!(hv_unitinit(&other, test) & 1));
	test->ucb$l_crb = &foreign;
	CHECK(!(hv_unitinit(&idb, test) & 1));
	test->ucb$l_crb = &crb;
	test->ucb$l_ddb = NULL;
	CHECK(!(hv_unitinit(&idb, test) & 1));
	test->ucb$l_ddb = &ddb;
	test->ucb$w_size--;
	CHECK(!(hv_unitinit(&idb, test) & 1));
	test->ucb$w_size++;
	test->ucb$l_devchar |= DEV$M_MNT;
	CHECK(!(hv_unitinit(&idb, test) & 1));
	test->ucb$l_devchar &= ~DEV$M_MNT;
	test->ucb$b_flck = 0;
	CHECK(!(hv_unitinit(&idb, test) & 1));
	test->ucb$b_flck = SPL$C_IOLOCK8;
	CHECK(!(hv_unitinit(&idb, make_disk(&slots[3], 3)) & 1));
	CHECK(!(hv_unitinit(&idb, make_disk(&slots[HV_DISKS], HV_DISKS)) & 1));

	/* HVA1 arrives before the probe. A second UCB must never replace it. */
	register_disk(1);
	CHECK(!(hv_unitinit(&idb, test) & 1));
	CHECK(hv_unitinit(&idb, (UCB *)&slots[1]) & 1);
	check_snapshot(1, false);
	CHECK(!queued && !contacts);
	CHECK(driver$ddt.ddt$ps_unitinit_2(&idb, &unit) & 1);
	CHECK(driver$ddt.ddt$ps_unitinit_2(&idb, &unit) & 1);
	CHECK(queued == 1 && !contacts);
	if (retry)
		early->ucb$v_tim = 1;
	run_fork();
	CHECK(contacts == 1 && allocations == 1 && mappings == 1 && probes == 1);
	CHECK(releases == !retained && frees == (!retained && !release_error));
	if (retry) {
		check_snapshot(1, false);
		CHECK(!(hv_unitinit(&idb, early) & 1));
		early->ucb$v_tim = 0;
		CHECK(hv_unitinit(&idb, early) & 1);
		CHECK(contacts == 1);
	}
	check_snapshot(1, bound);
	/* HVA2 arrives after release. Only a successful scan can describe it. */
	register_disk(2);
	check_snapshot(2, bound && !partial);
	CHECK(!(hv_unitinit(&idb, test) & 1) && !duplicate.lun);
	CHECK(hv_unitinit(&idb, &unit) & 1);
	CHECK(!pending && queued == 1 && !starts && !requests && !unit.ucb$v_online);
	CHECK(!idb.idb$ps_auxstruc && !vec->vec$ps_isr_pd && !vec->vec$ps_isr_code);
	CHECK(!bae->busarray$ps_crb && !bae->busarray$v_int_enabled);
	CHECK(bae->busarray$l_ivec == 0xde && bae->busarray$l_scb_offset == 0x15e0);
	CHECK((uint32_t)idb.idb$l_vector == UINT32_MAX && hv_qio_ready() == bound);
	CHECK(!hv_qio_target(&unit));
	if (partial)
		check_partial(bound);
	else if (bound) {
		if (retry)
			puts("PASS  delayed unit retry binds the original sample without a new probe");
		else
			puts("PASS  NOVECTOR early disk and late DVD online and write locked");
		contact_error = getenv("HV_TEST_READ_ERROR") != NULL;
		release_error = getenv("HV_TEST_READ_RELEASE") != NULL;
		retained = getenv("HV_TEST_READ_RETAINED") != NULL;
		short_read = getenv("HV_TEST_SHORT_READ") != NULL;
		test_contact_qio(slots, &contacts, contact_error || release_error || retained || short_read);
		CHECK(allocations == contacts && mappings == contacts);
		CHECK(releases == contacts - retained && frees == releases - release_error);
		CHECK(!pending && queued == 1 && !starts && !requests && !unit.ucb$v_online);
		CHECK(!idb.idb$ps_auxstruc && !bae->busarray$v_int_enabled);
	} else if (retained)
		puts("PASS  retained transport prevents unit publication and reuse");
	else if (release_error)
		puts("PASS  failed page release prevents unit publication");
	else
		puts("PASS  failed contact prevents unit publication after cleanup");
}
#endif

static void
check_disks(void)
{
	unsigned n;

	for (n = 1; n < HV_UNITS; n++) {
		UCB *u = (UCB *)&slots[n];
		const struct storvsc_lun *dev = slots[n].lun;
		DT_UCB *disk = &slots[n].disk;

		CHECK(u->ucb$w_unit == n && u->ucb$l_ddb == &ddb && u->ucb$l_crb == &crb);
		CHECK(!u->ucb$v_valid && !(u->ucb$l_devchar & DEV$M_MNT));
		if (n != 1 && n != 5 && n != 8 && n != 9 && n != 11 && n != 14 && n != 15 && n != 128) {
			CHECK(!dev && u->ucb$b_devclass == DC$_MISC);
			CHECK(!u->ucb$v_online && !(u->ucb$l_devchar & DEV$M_AVL));
			continue;
		}
		CHECK(u->ucb$v_online && (u->ucb$l_devchar & DEV$M_AVL));
		CHECK(dev && dev->target_id == (n - 1) / 64 && dev->lun == (n - 1) % 64);
		CHECK(u->ucb$b_devclass == DC$_DISK && u->ucb$b_devtype == DT$_GENERIC_DK);
		CHECK(u->ucb$w_devbufsiz == 512 && disk->ucb$l_maxbcnt == 128 * 1024);
		CHECK(u->ucb$l_devchar & DEV$M_IDV);
#ifdef HV_BOOT_DIAG
		CHECK((u->ucb$l_devchar & (DEV$M_SWL | DEV$M_ODV)) == DEV$M_SWL);
#else
		CHECK((u->ucb$l_devchar & (DEV$M_SWL | DEV$M_ODV)) ==
		    (n == 5 || n == 8 ? DEV$M_SWL : DEV$M_ODV));
#endif
		CHECK(!strcmp(dev->vendor, "Msft") && !strcmp(dev->revision, "1.0"));
		if (n == 5 || n == 8) {
			CHECK(dev->type == 5 && dev->removable);
			CHECK(!strcmp(dev->product, "Virtual DVD-ROM"));
			if (n == 5) {
				CHECK(dev->block_size == 2048 && disk->ucb$q_maxblock_64 == 4096);
			} else {
				CHECK(!dev->blocks && !dev->block_size && !disk->ucb$q_maxblock_64);
				CHECK(!u->ucb$b_sectors && !u->ucb$b_tracks && !u->ucb$w_cylinders);
			}
		} else if (n == 1) {
			CHECK(!dev->type && !dev->removable && dev->block_size == 512);
			CHECK(!strcmp(dev->product, "Virtual Disk") && disk->ucb$q_maxblock_64 == 4096);
		} else if (n == 128) {
			CHECK(dev->block_size == 4096 && disk->ucb$q_maxblock_64 == 0x180000000ULL);
		} else {
			CHECK(!dev->type && !dev->removable);
			CHECK(u->ucb$b_sectors == 255 && u->ucb$b_tracks == 255);
			CHECK(u->ucb$w_cylinders == 65535);
			if (n == 9 || n == 14) {
				CHECK(dev->block_size == 512);
				CHECK(dev->blocks == (n == 9 ? 0x100001234ULL : 0x100000000ULL));
				CHECK(disk->ucb$q_maxblock_64 == dev->blocks);
			} else {
				CHECK(dev->block_size == 4096);
				CHECK(dev->blocks == (n == 11 ? 0x100000044ULL : 0x0100000000000100ULL));
				CHECK(disk->ucb$q_maxblock_64 ==
				    (n == 11 ? 0x800000220ULL : 0x0800000000000800ULL));
			}
		}
		CHECK(driver$ddt.ddt$ps_unitinit_2(&idb, u) & 1);
		CHECK(slots[n].lun == dev && !pending);
	}
}

static void
notify_bus(VEC *vec, unsigned operation)
{
	child_notify(operation);
	vec->vec$ps_isr_pd(&idb, idb.idb$l_vector);
	CHECK(pending);
}

static void
run_scan(unsigned mask)
{
	child_inventory(mask, DISK_OK);
	run_fork();	/* listed LUNs on target zero */
	run_fork();	/* empty target one */
	child_scanned();
}

static void
test_fallback(VEC *vec)
{
	struct hv_unit *first = &slots[1], *second = &slots[2];
	UCB *a = (UCB *)first, *b = (UCB *)second;
	unsigned original = first->generation, other = second->generation;
	unsigned i;

	/* A short reply on target zero lists only LUN zero. The sequential
	 * fallback must find LUN one. Target one still reports an empty list. */
	notify_bus(vec, 11);
	child_inventory(3, DISK_SHORT);
	for (i = 0; i < HV_LUNS; i += HV_SCAN_BATCH)
		run_fork();
	run_fork();
	child_scanned();
	CHECK(!pending && a->ucb$v_valid && b->ucb$v_valid);
	CHECK(first->generation == original && second->generation == other);

	/* The fallback is local to this scan. Remove LUN zero while a
	 * valid report addressed to it still lists LUN one. */
	notify_bus(vec, 11);
	run_scan(2);
	CHECK(!pending && !a->ucb$v_online && b->ucb$v_valid && second->generation == other);
	notify_bus(vec, 11);
	run_scan(3);
	hot_read(first, true);
	puts("PASS  truncated report falls back on one target, empty and missing LUN zero recovery");

	/* A change reported on LUN zero must survive a successful fallback. */
	notify_bus(vec, 11);
	child_inventory(3, DISK_CHANGE);
	for (i = 0; i < HV_LUNS; i += HV_SCAN_BATCH)
		run_fork();
	CHECK(a->ucb$v_valid);	/* do not publish a partial sweep */
	run_fork();
	child_scanned();
	CHECK(!pending && !a->ucb$v_valid && b->ucb$v_valid && second->generation == other);
	CHECK(!first->disk.ucb$q_maxblock_64);
	notify_bus(vec, 11);
	run_scan(3);
	hot_read(first, true);
	puts("PASS  REPORT LUNS media change survives fallback without invalidating neighbors");
}

static void
test_identity(VEC *vec)
{
	struct hv_unit *first = &slots[1], *second = &slots[2];
	UCB *a = (UCB *)first, *b = (UCB *)second;
	unsigned original = first->generation, other = second->generation;

	/* Swap the descriptor order and change only the target port. */
	child_identity(0, 1, 'A', 2);
	notify_bus(vec, 11);
	run_scan(3);
	CHECK(!pending && first->generation == original && a->ucb$v_valid);
	hot_read(first, false);

	/* No intervening removal, UNIT ATTENTION or geometry change.
	 * Only the last byte of the LUN's NAA designator changes. */
	hot_hold(first);
	child_identity(0, 2, 'A', 2);
	notify_bus(vec, 11);
	run_scan(3);
	CHECK(!pending && first->generation != original && a->ucb$v_online && !a->ucb$v_valid);
	CHECK(second->generation == other && b->ucb$v_valid);
	hot_read(first, true);
	hot_stale();
	puts("PASS  stable identity across port changes, NAA replacement and stale write rejection");

	/* The second disk rejects page 83. Its serial alone changes. */
	original = first->generation;
	hot_hold(second);
	child_identity(1, 0, 'C', 0);
	notify_bus(vec, 11);
	run_scan(3);
	CHECK(!pending && second->generation != other && b->ucb$v_online && !b->ucb$v_valid);
	CHECK(first->generation == original && a->ucb$v_valid);
	hot_read(second, true);
	hot_stale();
	puts("PASS  serial-only replacement at the same address and unchanged neighboring disk");

	a->ucb$l_devchar |= DEV$M_MNT;
	child_identity(0, 3, 'A', 2);
	notify_bus(vec, 11);
	run_scan(3);
	CHECK(!pending && !a->ucb$v_online && !a->ucb$v_valid && !first->disk.ucb$q_maxblock_64);
	hot_offline(first);
	a->ucb$l_devchar &= ~DEV$M_MNT;
	notify_bus(vec, 11);
	run_scan(3);
	CHECK(!pending && a->ucb$v_online && !a->ucb$v_valid);
	hot_read(first, true);

	/* No notification this time. PACKACK itself must trigger the scan. */
	child_identity(0, 4, 'A', 2);
	hot_different(first);
	CHECK(pending && !a->ucb$v_valid);
	run_scan(3);
	CHECK(!pending && a->ucb$v_online && !a->ucb$v_valid && b->ucb$v_valid);
	hot_read(first, true);
	puts("PASS  PACKACK detects an unannounced NAA change and triggers rediscovery");

	/* A truncated page is inconclusive. Do not use the serial to mask
	 * it or overwrite the known designator. Recover on a clean scan. */
	child_bad_page();
	notify_bus(vec, 11);
	run_scan(3);
	CHECK(!pending && a->ucb$v_online && !a->ucb$v_valid && b->ucb$v_valid);
	CHECK(!first->disk.ucb$q_maxblock_64 && first->lun->id.type == 3 &&
	    first->lun->id.length == 8 && first->lun->id.value[7] == 4);
	child_identity(0, 4, 'A', 2);
	notify_bus(vec, 11);
	run_scan(3);
	CHECK(!pending && a->ucb$v_online && !a->ucb$v_valid && b->ucb$v_valid);
	hot_read(first, true);
	puts("PASS  truncated VPD isolation, retained identity and recovery on rescan");

	/* The same serial cannot establish continuity if a known NAA vanishes. */
	original = first->generation;
	child_identity(0, 0, 'A', 0);
	notify_bus(vec, 11);
	run_scan(3);
	CHECK(!pending && !a->ucb$v_valid && first->generation != original && b->ucb$v_valid);
	puts("PASS  mounted replacement protection and loss of a previously known device ID");
}

static void
test_hotplug(VEC *vec)
{
	struct hv_unit *first = &slots[1], *added = &slots[2];
	UCB *a = (UCB *)first, *b = (UCB *)added;
	const struct storvsc_lun *binding;
	unsigned n, generation, before;

	hot_read(first, true);
	generation = first->generation;
	before = queued;
	notify_bus(vec, 11);
	notify_bus(vec, 11);
	CHECK(queued == before + 1 && !b->ucb$v_online);
	child_inventory(3, DISK_OK);
	run_fork();
	/* No publication halfway through a sweep. A new data request
	 * waits without a second consumer on the serialized channel. */
	CHECK(!b->ucb$v_online && !added->lun);
	CHECK(((UCB *)&slots[128])->ucb$v_online);
	hot_park(first);
	disk_done(0);
	run_fork();
	child_scanned();
	CHECK(!pending && b->ucb$v_online && !b->ucb$v_valid);
	CHECK(!((UCB *)&slots[128])->ucb$v_online && !slots[128].lun->blocks);
	CHECK(first->generation == generation && a->ucb$v_valid);
	hot_resume();
	hot_read(added, true);
	binding = added->lun;
	puts("PASS  coalesced idle interrupts, staged LUN addition and deferred disk QIO");

	/* No ISR for this hint. The command waiter owns both packets. */
	hot_hold(added);
	child_during_io(2);
	hot_read(first, false);
	CHECK(pending);
	run_scan(1);
	CHECK(!pending && !b->ucb$v_online && !b->ucb$v_valid);
	CHECK(!(b->ucb$l_devchar & DEV$M_AVL) && !added->disk.ucb$q_maxblock_64);
	CHECK(first->generation == generation && a->ucb$v_valid);
	hot_offline(added);
	notify_bus(vec, 11);
	run_scan(3);
	CHECK(!pending && added->lun == binding && b->ucb$v_online && !b->ucb$v_valid);
	hot_read(added, true);
	hot_stale();
	puts("PASS  interleaved removal, stable unit numbers and stale write rejection after re-add");

	/* A second hint during probe batches requires another full sweep.
	 * The new drive must not replace a mounted volume in the same slot. */
	b->ucb$l_devchar |= DEV$M_MNT;
	notify_bus(vec, 2);
	child_inventory(0, DISK_OK);
	run_fork();
	notify_bus(vec, 11);
	run_fork();
	child_scanned();
	CHECK(!a->ucb$v_online && !b->ucb$v_online && pending);
	run_scan(3);
	CHECK(!pending && a->ucb$v_online && !a->ucb$v_valid && !b->ucb$v_online);
	hot_read(first, true);
	b->ucb$l_devchar &= ~DEV$M_MNT;
	notify_bus(vec, 11);
	run_scan(3);
	CHECK(!pending && b->ucb$v_online && !b->ucb$v_valid);
	hot_read(added, true);
	puts("PASS  repeat scan after a mid-scan event, empty bus recovery and mounted slot protection");

	notify_bus(vec, 11);
	unit.ucb$v_power = 1;
	run_fork();
	CHECK(!pending && a->ucb$v_valid && b->ucb$v_valid);
	unit.ucb$v_power = 0;
	CHECK(driver$ddt.ddt$ps_unitinit_2(&idb, &unit) & 1);
	run_scan(3);
	CHECK(!pending && a->ucb$v_valid && b->ucb$v_valid);
	/* A burst larger than the idle receive budget must yield before
	 * the first REPORT LUNS. One interrupt suffices for all 65 hints. */
	for (n = 0; n < 65; n++)
		child_notify(11);
	vec->vec$ps_isr_pd(&idb, idb.idb$l_vector);
	run_fork();
	CHECK(pending);
	run_scan(3);
	CHECK(!pending && a->ucb$v_valid && b->ucb$v_valid);
	puts("PASS  deferred power retry, bounded notification bursts and unchanged valid volumes");
}

/* The controller fork owns both channel recovery and inventory.
 * One failed teardown and a successful retry must use the same pages. */
static void
test_reconnect(VEC *vec)
{
	struct hv_unit *first = &slots[1], *second = &slots[2];
	UCB *a = (UCB *)first, *b = (UCB *)second;
	const struct storvsc_lun *binding = first->lun;
	uint32_t generation;

	hot_read(first, true);
	generation = first->generation;
	hot_hold(first);
	b->ucb$l_devchar |= DEV$M_MNT;
	notify_bus(vec, 11);
	hot_park(second);	/* the notification is still on the ring */
	child_stale_report();
	run_fork();
	disk_done(1);
	CHECK(pending && !a->ucb$v_online && !b->ucb$v_online && !a->ucb$v_valid);
	CHECK(!first->disk.ucb$q_maxblock_64 && generation != first->generation);
	child_trace("QGSSSSOC");
	puts("PASS  stale REPORT LUNS completion stops discovery and retains DMA");

	/* The second disk is still mounted. Replace both drives during
	 * the outage and inject another hint halfway through recovery. */
	child_identity(0, 5, 'A', 2);
	child_identity(1, 0, 'D', 0);
	child_retry(OK, ACCEPT, 8192 + 255);
	run_fork();
	child_trace("QGSSSSOCCDGSSSSO");
	CHECK(!a->ucb$v_online && !b->ucb$v_online);
	child_inventory(3, DISK_OK);
	run_fork();
	CHECK(!a->ucb$v_online && !b->ucb$v_online);
	notify_bus(vec, 11);
	run_fork();
	child_scanned();
	CHECK(pending && a->ucb$v_online && !b->ucb$v_online);
	run_scan(3);
	CHECK(!pending && !b->ucb$v_online && !b->ucb$v_valid);
	CHECK(first->lun == binding && binding->id.type == 3 && binding->id.value[7] == 5);
	hot_failed();
	test_reopened(first);
	hot_stale();
	puts("PASS  replacement during reconnect, parked read, stale write and mounted disk protection");
	puts("PASS  new transfer limit, PACKACK, write, readback and flush on the reopened primary");

	b->ucb$l_devchar &= ~DEV$M_MNT;
	notify_bus(vec, 11);
	run_scan(3);
	CHECK(!pending && b->ucb$v_online && !b->ucb$v_valid);
	hot_read(second, true);

	/* A later failure with an immediately acknowledged teardown.
	 * No IRQ or QIO should be needed to reopen and remove LUN zero. */
	notify_bus(vec, 1);
	run_fork();
	child_trace("QGSSSSOCCDGSSSSOCD");
	CHECK(pending && !a->ucb$v_online && !b->ucb$v_online);
	run_fork();
	child_trace("QGSSSSOCCDGSSSSOCDGSSSSO");
	run_scan(2);
	CHECK(!pending && !a->ucb$v_online && b->ucb$v_online && !b->ucb$v_valid);
	hot_read(second, true);
	CHECK(starts == 4 && allocations == 4 && frees == 3 && stops == 3);
	puts("PASS  idle channel loss, automatic second reconnect and missing disk removal");
}

static void
test_trailing_reply(VEC *vec)
{
	unsigned i;

	notify_bus(vec, 1);
	run_fork();
	for (i = 0; i < 3; i++) {
		run_fork();	/* OPEN and negotiate */
		child_inventory(2, DISK_OK);
		child_trailing_completion();
		run_fork();
		run_fork();
		child_scanned();
		run_fork();	/* reject the extra completion */
		CHECK(!((UCB *)&slots[2])->ucb$v_online);
	}
	CHECK(!pending);
	hot_offline(&slots[2]);
	puts("PASS  extra completion after each final report cannot renew the reconnect budget");
}

static void
test_retry_limit(void)
{
	struct hv_unit *first = &slots[1];
	uint32_t generation = first->generation;

	/* Losing the correct processor or power pauses recovery without
	 * consuming a retry or touching the failed mapping. */
	vp = 1;
	run_fork();
	CHECK(!pending);
	vp = 0;
	CHECK(driver$ddt.ddt$ps_unitinit_2(&idb, &unit) & 1);
	unit.ucb$v_power = 1;
	run_fork();
	CHECK(!pending);
	unit.ucb$v_power = 0;
	child_trace("QGSSSSOC");
	CHECK(driver$ddt.ddt$ps_unitinit_2(&idb, &unit) & 1);
	CHECK(driver$ddt.ddt$ps_unitinit_2(&idb, &unit) & 1);
	child_retry(WRONG_DISCONNECT, ACCEPT, 0);
	run_fork();
	child_trace("QGSSSSOCCD");
	CHECK(pending && first->generation == generation);
	hot_offline(first);
	child_retry(OK, REJECT_END, 0);
	run_fork();
	child_trace("QGSSSSOCCDDGSSSSOCD");
	CHECK(pending && first->generation == generation);
	hot_offline(first);
	puts("PASS  VP and power deferral, rejected GPADL release and failed renegotiation");

	/* Third OPEN succeeds but discovery fails again. A new automatic
	 * budget here would loop forever against an unhealthy host. */
	child_retry(OK, ACCEPT, 0);
	run_fork();
	child_stale_report();
	run_fork();
	disk_done(1);
	child_trace("QGSSSSOCCDDGSSSSOCDGSSSSOC");
	hot_offline(first);
	CHECK(!pending && first->generation == generation);
	child_retry(OK, ACCEPT, 0);
	CHECK(driver$ddt.ddt$ps_unitinit_2(&idb, &unit) & 1);
	run_fork();
	run_scan(1);
	CHECK(!pending && !((UCB *)&slots[128])->ucb$v_online);
	hot_read(first, true);
	puts("PASS  failed recovery scan exhausts three attempts, controller unit-init restarts recovery");
}

int
main(void)
{
#ifdef HV_BOOT_CONTACT
	bool discover = false;
#else
	bool cache_loss = getenv("HV_TEST_CACHE_LOSS") != NULL;
	bool sense_loss = getenv("HV_TEST_SENSE_LOSS") != NULL;
	bool recovery = getenv("HV_TEST_RECOVERY") != NULL;
	bool discover = recovery || cache_loss || sense_loss || getenv("HV_TEST_DISCOVER") != NULL;
#endif
	VEC *vec = (VEC *)&crb.crb$l_intd[0];
	int status;
#ifndef HV_BOOT_CONTACT
	unsigned n;

	hotplug = getenv("HV_TEST_HOTPLUG") != NULL;
	if (hotplug)
		discover = true;
	if (!discover)
		test_vmbus_children();
#endif
	status = driver$init_tables();
	if (!(status & 1))
		fprintf(stderr, "Table initialization status %08x\n", status);
	CHECK(status & 1);
	CHECK(driver$dpt.dpt$w_ucbsize == sizeof(struct hv_unit));
	CHECK(driver$dpt.dpt$w_defunits == 129 && driver$dpt.dpt$w_maxunits == 129);
	CHECK(driver$dpt.dpt$il_adptype == AT$_XBUS);
	CHECK(driver$dpt.dpt$l_flags & DPT$M_NOUNLOAD);
	CHECK(driver$dpt.dpt$ps_init_pd == hv_structure);
	CHECK(driver$dpt.dpt$ps_reinit_pd == hv_reinit);
	CHECK(driver$ddt.ddt$ps_ctrlinit_2 == hv_ctrlinit);
	CHECK(driver$ddt.ddt$ps_unitinit_2 == hv_unitinit);
	unit.ucb$w_size = sizeof(slots[0]);
	hv_structure(NULL, NULL, NULL, NULL, NULL);
	driver$dpt.dpt$ps_init_pd(&crb, &ddb, &idb, NULL, &unit);
	CHECK(ddb.ddb$ps_ddt == &driver$ddt && unit.ucb$b_devclass == DC$_BUS);
	CHECK(!unit.ucb$v_online && unit.ucb$b_flck == SPL$C_IOLOCK8);
	ddb.ddb$ps_ddt = NULL;
	driver$dpt.dpt$ps_reinit_pd(&crb, &ddb, &idb, NULL, &unit);
	CHECK(ddb.ddb$ps_ddt == &driver$ddt);

	adapter.adp$l_adptype = AT$_XBUS;
	adapter.adp$ps_bus_array = &array;
	array.busarray$ps_parent_adp = &adapter;
	array.busarray$l_bus_type = BUS$_XBUS;
	array.busarray$l_bus_node_cnt = 1;
	bae = (BUSARRAYENTRY *)array.busarray$q_entry_list;
	memcpy(&bae->busarray$q_hw_id, "MSFT1000", 8);
#ifdef HV_BOOT_CONTACT
	CHECK(!discover);
	hyperv = true;
#else
	CHECK(hv_discover(bae) == ENXIO);
	hyperv = true;
	bae->busarray$q_hw_id ^= 1;
	CHECK(hv_discover(bae) == ENXIO);
	bae->busarray$q_hw_id ^= 1;
	bae->busarray$v_invalid_bae = 1;
	CHECK(hv_discover(bae) == ENXIO && !requests && !reads);
	bae->busarray$v_invalid_bae = 0;

	if (discover) {
		CHECK(!hv_discover(bae) && !hv_discover(bae) && requests == 1);
	} else {
		bae->busarray$l_ivec = 0x91;
		bae->busarray$l_scb_offset = HWSCB$Q_IO_INTERRUPT_BASE + 0x91 * DIDT$K_SIZE;
	}
	bae->busarray$ps_crb = &crb;
#endif
	crb.crb$w_size = sizeof(crb);
	idb.idb$w_size = sizeof(idb);
	idb.idb$ps_adp = &adapter;
	idb.idb$l_vector = bae->busarray$l_scb_offset;
	vec->vec$l_idb = &idb;
	slot.didt$l_scb_offset = idb.idb$l_vector;
	slot.didt$l_vec = (int)(intptr_t)vec;
	unit.ucb$l_ddb = &ddb;
	unit.ucb$l_crb = &crb;

#define CTRL() (driver$ddt.ddt$ps_ctrlinit_2(&idb, &ddb, &crb) & 1)
#define UNIT() (driver$ddt.ddt$ps_unitinit_2(&idb, &unit) & 1)
#ifdef HV_BOOT_CONTACT
	test_contact_units(vec);
	return (EXIT_SUCCESS);
#else
	CHECK(!UNIT());
#ifdef HV_BOOT_DIAG
	/* HVD4 retained the physical BAE assignment but supplied an all-ones
	 * IDB vector and an empty CRB link. Exercise those values together. */
	preflight = getenv("HV_TEST_PREFLIGHT") != NULL;
	if (preflight) {
		static CRB foreign;
		unsigned before;

		bae->busarray$l_gsin = 5;
		bae->busarray$ps_ioapic = (void *)&adapter;
		bae->busarray$l_ivec = 0xde;
		bae->busarray$l_scb_offset = 0x15e0;
		idb.idb$l_vector = -1;
		bae->busarray$ps_crb = &foreign;
		CHECK(!CTRL());
		bae->busarray$ps_crb = NULL;
		bae->busarray$v_int_enabled = 1;
		CHECK(!CTRL());
		bae->busarray$v_int_enabled = 0;
		bae->busarray$v_msi = 1;
		CHECK(!CTRL());
		bae->busarray$v_msi = 0;
		idb.idb$v_shared_int = 1;
		CHECK(!CTRL());
		idb.idb$v_shared_int = 0;
		crb.crb$v_shared_queue = 1;
		CHECK(!CTRL());
		crb.crb$v_shared_queue = 0;
		idb.idb$v_distributed_int = 1;
		CHECK(!CTRL());
		idb.idb$v_distributed_int = 0;
		idb.idb$v_vle = 1;
		CHECK(!CTRL());
		idb.idb$v_vle = 0;
		idb.idb$l_vector = 0x15d0;
		CHECK(!CTRL());
		idb.idb$l_vector = -2;
		CHECK(!CTRL());
		idb.idb$l_vector = -1;
		CHECK(CTRL() && CTRL() && !bae->busarray$ps_crb && !queued);
		idb.idb$l_vector = 0;
		CHECK(CTRL());
		idb.idb$l_vector = 0x15e0;
		CHECK(CTRL());
		idb.idb$l_vector = -1;
		bae->busarray$ps_crb = &foreign;
		CHECK(!CTRL() && !UNIT() && !queued);
		bae->busarray$ps_crb = NULL;
		unit.ucb$w_unit = 1;
		CHECK(!UNIT());
		unit.ucb$w_unit = 0;
		unit.ucb$v_online = 1;
		CHECK(!UNIT() && !queued);
		unit.ucb$v_online = 0;
		unit.ucb$l_crb = &foreign;
		CHECK(!UNIT() && !queued);
		unit.ucb$l_crb = &crb;
		CHECK(UNIT() && UNIT() && queued == 1);
		idb.idb$l_vector = -2;
		run_fork();
		CHECK(!allocations);
		idb.idb$l_vector = -1;
		CHECK(UNIT());
		bae->busarray$ps_crb = &foreign;
		run_fork();
		CHECK(!allocations);
		bae->busarray$ps_crb = NULL;
		CHECK(UNIT());
		vp = 1;
		run_fork();
		CHECK(!allocations);
		vp = 0;
		fail_dma = true;
		CHECK(UNIT());
		run_fork();
		CHECK(!allocations && !mappings && !frees);
		fail_dma = false;
		fail_map = true;
		CHECK(UNIT());
		run_fork();
		CHECK(allocations == 1 && mappings == 1 && frees == 1 && !probes);
		fail_map = false;
		CHECK(UNIT());
		bae->busarray$ps_crb = &crb;
		before = probe_reads;
		run_fork();
		CHECK(probe_reads == before + 22 && mappings == 2 && probes == 1);
		CHECK(allocations == 2 && frees == 2 && !starts && !requests);
		CHECK(UNIT() && !pending && !unit.ucb$v_online && !hv_qio_ready());
		CHECK(!idb.idb$ps_auxstruc && !vec->vec$ps_isr_pd && !vec->vec$ps_isr_code);
		CHECK(bae->busarray$ps_crb == &crb && !bae->busarray$v_int_enabled);
		CHECK((uint32_t)idb.idb$l_vector == UINT32_MAX);
		CHECK(bae->busarray$l_ivec == 0xde && bae->busarray$l_scb_offset == 0x15e0);
		puts("PASS  NOVECTOR sentinel, deferred CRB, VP guard and mapping cleanup");
		return (EXIT_SUCCESS);
	}
	/* The embedded handler can assign a physical route even before the
	 * bus entry names its CRB. Neither fact confers vector ownership. */
	{
		static CRB foreign;
		unsigned vector = bae->busarray$l_ivec, scb = bae->busarray$l_scb_offset;

		bae->busarray$l_gsin = 5;
		bae->busarray$l_ivec = 0xde;
		bae->busarray$l_scb_offset = idb.idb$l_vector = 0x15e0;
		bae->busarray$ps_crb = NULL;
		CHECK(hv_ctrlinit(&idb, &ddb, &crb) == SS$_NOSUCHDEV);
		CHECK(!bae->busarray$ps_crb);
		bae->busarray$ps_crb = &foreign;
		CHECK(hv_ctrlinit(&idb, &ddb, &crb) == SS$_NOSUCHDEV);
		CHECK(bae->busarray$ps_crb == &foreign);
		bae->busarray$ps_crb = &crb;
		CHECK(hv_ctrlinit(&idb, &ddb, &crb) == SS$_DEVOFFLINE);
		CHECK(!queued && !idb.idb$ps_auxstruc && !vec->vec$ps_isr_pd);
		CHECK(bae->busarray$l_ivec == 0xde && bae->busarray$l_scb_offset == 0x15e0);
		bae->busarray$l_gsin = 0;
		bae->busarray$l_ivec = vector;
		bae->busarray$l_scb_offset = idb.idb$l_vector = scb;
	}
	CHECK(probe_reads == 18 && reads == 3);
	puts("PASS  diagnostic CRB ownership and physical XBUS route rejection");
	idb.idb$ps_adp = NULL;
	CHECK(!CTRL());
	idb.idb$ps_adp = &adapter;
	adapter.adp$ps_bus_array = NULL;
	CHECK(!CTRL());
	adapter.adp$ps_bus_array = &array;
	bae->busarray$q_hw_id ^= 1;
	CHECK(!CTRL());
	bae->busarray$q_hw_id ^= 1;
#endif
	crb.crb$l_node = 1;
	CHECK(!CTRL());
	crb.crb$l_node = 0;
	array.busarray$l_bus_type = 0;
	CHECK(!CTRL());
	array.busarray$l_bus_type = BUS$_XBUS;
	hyperv = false;
	CHECK(!CTRL());
	hyperv = true;
	idb.idb$v_shared_int = 1;
	CHECK(!CTRL());
	idb.idb$v_shared_int = 0;
	bae->busarray$l_gsin = 1;
	CHECK(!CTRL());
	bae->busarray$l_gsin = 0;
	slot.didt$l_vec = 0;
	CHECK(!CTRL() && !idb.idb$ps_auxstruc && !vec->vec$ps_isr_pd);
	slot.didt$l_vec = (int)(intptr_t)vec;
	CHECK(CTRL() && CTRL() && vec->vec$ps_isr_pd == vms_irq_dispatch);
#ifdef HV_BOOT_DIAG
	CHECK(probe_reads == reads * 6);
	reads = 0;	/* Count worker reads separately from controller probes. */
#endif
	for (n = 1; n < HV_DISKS; n++)
		register_disk(n);
	CHECK(!queued && !pending);
	unit.ucb$w_unit = 1;
	CHECK(!UNIT());
	unit.ucb$w_unit = 0;
	unit.ucb$v_power = 1;
	CHECK(!UNIT());
	unit.ucb$v_power = 0;
	unit.ucb$v_tim = 1;
	CHECK(!UNIT());
	unit.ucb$v_tim = 0;
	CHECK(!queued && UNIT() && UNIT() && queued == 1 && !reads);
	unit.ucb$v_power = 1;
	run_fork();
	CHECK(!reads && !allocations);
	unit.ucb$v_power = 0;
	CHECK(UNIT());
	unit.ucb$l_crb = NULL;
	run_fork();
	CHECK(!reads && !allocations);
	unit.ucb$l_crb = &crb;
	CHECK(UNIT());
	vp = 1;
	run_fork();
	CHECK(reads == 1 && !allocations);
	vp = 0;
	CHECK(UNIT());
	run_fork();
	CHECK(starts == 1 && !stops && !frees);
	CHECK(UNIT());
	vp = 1;
	run_fork();
	CHECK(starts == 1 && !stops && !frees);
	child_test_stage(1);
	vp = 0;
	CHECK(UNIT());
	run_fork();
	CHECK(starts == 2 && stops == 1 && frees == 1);
	child_test_stage(2);
	CHECK(UNIT());
	run_fork();
	CHECK(starts == 3 && stops == 2 && frees == 2);
	child_test_stage(3);
	CHECK(!slots[1].lun && unit.ucb$b_devclass == DC$_BUS && !pending);
	CHECK(UNIT());
	/* Two batches for the 14 reported LUNs on target zero and one
	 * for target one. The other runs use the full sequential walk. */
	for (n = 0; n < (hotplug ? 3 : HV_DISKS / HV_SCAN_BATCH); n++) {
		CHECK(!slots[1].lun && pending);
		if (!discover && n == 1) {
			((UCB *)&slots[5])->ucb$v_power = 1;
			((UCB *)&slots[1])->ucb$l_crb = NULL;
		}
		CHECK(UNIT());	/* no duplicate fork between batches */
		run_fork();
	}
	CHECK(starts == 4 && stops == 3 && frees == 3 && !pending);
	child_test_stage(4);
	if (!discover) {
		CHECK(!slots[1].lun && !slots[5].lun);
		CHECK(!(driver$ddt.ddt$ps_unitinit_2(&idb, &slots[5]) & 1));
		((UCB *)&slots[5])->ucb$v_power = 0;
		((UCB *)&slots[1])->ucb$l_crb = &crb;
		CHECK(driver$ddt.ddt$ps_unitinit_2(&idb, &slots[1]) & 1);
		CHECK(driver$ddt.ddt$ps_unitinit_2(&idb, &slots[5]) & 1);
	} else
		CHECK(slots[1].lun && slots[5].lun);
	register_disk(HV_DISKS);	/* last slot arrives after discovery */
	check_disks();
#ifdef HV_BOOT_DIAG
	puts("PASS  diagnostic boot READ(10) on seven ready LUNs including the DVD descriptor");
	test_diag_qio(slots);
	CHECK(!pending);
	return (EXIT_SUCCESS);
#else
	if (!discover) {
		puts("PASS  rejected REPORT LUNS on both targets, 128 sequential inquiries");
		puts("PASS  sparse SCSI discovery, sense handling, probe retention and retry");
		puts("PASS  boot readiness, unit attention retry, explicit sense and empty optical UCB");
		puts("PASS  disk ownership revalidation after a controller or power change");
		puts("PASS  READ CAPACITY(16) fallback, exact boundary, unsupported command and UCB overflow");
		puts("PASS  native disk UCBs, optical write lock, late delivery and 64-bit block counts");
	}
	CHECK(CTRL() && UNIT() && !pending && !unit.ucb$v_online);
	CHECK(requests == discover && starts == 4 && allocations == 4);
	if (hotplug) {
		puts("PASS  REPORT LUNS sparse boot, 15 inquiries, long gaps and flat LUN 63");
		test_hotplug(vec);
		test_fallback(vec);
		test_identity(vec);
		test_reconnect(vec);
		test_trailing_reply(vec);
		return (EXIT_SUCCESS);
	}
	if (recovery) {
		test_recovery(slots);
		CHECK(!pending);
		return (EXIT_SUCCESS);
	}
	if (sense_loss) {
		test_sense_loss(slots);
		puts("PASS  stale REQUEST SENSE completion, retained DMA and primary shutdown");
		run_fork();	/* CLOSE still failing */
		child_trace("QGSSSSOCC");
		child_retry(WRONG_OPEN_ID, ACCEPT, 0);
		run_fork();
		child_trace("QGSSSSOCCCDGSSSSOCD");
		hot_offline(&slots[1]);
		child_retry(OK, ACCEPT, 0);
		run_fork();
		run_scan(1);
		CHECK(!pending);
		hot_read(&slots[1], true);
		puts("PASS  failed CLOSE and stale OPEN reply, fresh handle and third-attempt recovery");
		return (EXIT_SUCCESS);
	}
	if (cache_loss) {
		test_flush_loss(slots);
		puts("PASS  stale flush completion, retained DMA and primary shutdown");
		test_retry_limit();
		return (EXIT_SUCCESS);
	}
	test_qio(slots, &vp, discover);
	child_retry(OK, ACCEPT, 0);
	run_fork();
	run_scan(1);
	CHECK(!pending && !((UCB *)&slots[1])->ucb$v_valid);
	hot_read(&slots[1], true);
	if (!discover)
		puts("PASS  automatic QIO recovery without replay of the unconfirmed write");
	slot.didt$l_vec = 0;
	CHECK(!CTRL() && !UNIT());
	printf("PASS  %s vector, driver tables, fork, contact and StorVSC retry\n",
	    discover ? "preallocated" : "XBUS-assigned");
	return (EXIT_SUCCESS);
#endif
#endif /* HV_BOOT_CONTACT */
}
