/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/* Single XBUS controller, permanently resident once connected. */
#include "vms_controller.h"
#include "vms_children.h"
#include "vms_boot.h"
#include "vms_disk.h"
#include <adpdef.h>
#include <busdef.h>
#include <dcdef.h>
#ifdef HV_BOOT_CONTACT
#include <devdef.h>
#endif
#include <dyndef.h>
#include <fkbdef.h>
#include <spldef.h>
#include <ssdef.h>

#ifndef VMBUS_KERNEL
#error Build with the executive interfaces
#endif

#ifdef VMBUS_PRIVATE_ISR
#define queue_fork vms_test_fork
extern CPU *vms_test_cpu(void);
#define current_cpu() vms_test_cpu()
#else
#define queue_fork exe_std$primitive_fork
#define current_cpu() ((CPU *)find_cpu_data)
#endif
extern void queue_fork(int64, int64, FKB *);
extern uint64_t HV_VMBUS_RDMSR(uint32_t);
#ifdef HV_BOOT_CONTACT
extern volatile unsigned int SMP$GL_ACTIVE_CPUS;
#endif

/* XBUS packs the eight ACPI ID characters into a little-endian quadword. */
#define MSFT1000_ID 0x303030315446534dULL
#define CONTACT_POLLS 4096
#define RECONNECT_ATTEMPTS 3

struct hv_controller {
#ifdef HV_BOOT_DIAG
	/* The NOVECTOR binding never installs an ISR. */
	BUSARRAYENTRY *probe_bae;
	CRB *probe_crb;
	IDB *probe_idb;
	bool probed;
#endif
	struct vms_vector vector;
	struct vms_irq irq;
	struct vmbus_platform platform;
	struct vmbus_transport transport;
	struct vmbus_softc bus;
	struct vms_children children;
	struct hv_disks disks;
	bool scanning;
	DDB *ddb;
	UCB *unit;
	FKB fork, refresh;
	volatile uint32_t armed, scheduled, retry;
	bool refreshing;
	unsigned attempts;	/* Reopens since the last complete inventory. */
	volatile uint32_t busy;
	int error;
	bool ready;
};

#pragma extern_model save
#pragma extern_model strict_refdef "EXEC$NONPAGED_DATA"
struct hv_controller hv_controller;
#pragma extern_model restore

static bool
match(BUSARRAYENTRY *bae)
{
	return (bae != NULL && !bae->busarray$v_invalid_bae &&
	    bae->busarray$q_hw_id == MSFT1000_ID && hyperv_identify());
}

/* Optional adapter discovery hook, before the executive connects a CRB.
 * A normal XBUS connection already supplies a route at ctrlinit time. */
int
hv_discover(BUSARRAYENTRY *bae)
{
	if (!match(bae))
		return (ENXIO);
	return (vms_vector_alloc(&hv_controller.vector, bae));
}

#ifdef HV_BOOT_DIAG
/* Record only flags and the current VP, never page addresses. This is
 * deliberately independent of the XBUS match and never changes an MSR. */
static void
trace_host(void)
{
	uint64_t hc, sint;

	if (!hyperv_identify()) {
		HV_TRACE(HOST, 0, 0, 0);
		return;
	}
	sint = HV_VMBUS_RDMSR(MSR_HV_SINT0 + VMBUS_SINT_MESSAGE);
	HV_TRACE(HOST, 1, HV_VMBUS_RDMSR(MSR_HV_VP_INDEX),
	    (sint & MSR_HV_SINT_MASKED) != 0);
	hc = HV_VMBUS_RDMSR(MSR_HV_HYPERCALL);
	HV_TRACE(STATE, HV_VMBUS_RDMSR(0x40000000) != 0, hc & 1, (hc >> 1) & 1);
	HV_TRACE(SYNIC, HV_VMBUS_RDMSR(MSR_HV_SCONTROL) & MSR_HV_SCTRL_ENABLE,
	    HV_VMBUS_RDMSR(MSR_HV_SIMP) & MSR_HV_SIMP_ENABLE,
	    HV_VMBUS_RDMSR(MSR_HV_SIEFP) & MSR_HV_SIEFP_ENABLE);
}

static unsigned
crb_link(BUSARRAYENTRY *bae, CRB *crb)
{
	return (bae->busarray$ps_crb == NULL ? 0 : (bae->busarray$ps_crb == crb ? 1 : 2));
}
#endif

static BUSARRAYENTRY *
controller_entry(IDB *idb, CRB *crb, bool report)
{
	ADP *adp;
	BUSARRAY_HEADER *array;
	BUSARRAYENTRY *bae;
	unsigned node;
	bool valid;

	if (idb == NULL || crb == NULL)
		return (NULL);
	valid = idb->idb$w_size >= IDB$K_BASE_LENGTH && crb->crb$w_size >= CRB$K_LENGTH;
	if (report)
		HV_TRACE(BLOCKS, idb->idb$w_size, crb->crb$w_size, valid);
	if (!valid)
		return (NULL);
	adp = idb->idb$ps_adp;
	if (report)
		HV_TRACE(ADAPTER, adp != NULL, adp != NULL ? adp->adp$l_adptype : 0, AT$_XBUS);
	if (adp == NULL || adp->adp$l_adptype != AT$_XBUS)
		return (NULL);
	array = adp->adp$ps_bus_array;
	node = crb->crb$l_node;
	if (report)
		HV_TRACE(ARRAY, array != NULL, array != NULL && array->busarray$ps_parent_adp == adp,
		    array != NULL && array->busarray$l_bus_type == BUS$_XBUS);
	if (array == NULL || array->busarray$ps_parent_adp != adp ||
	    array->busarray$l_bus_type != BUS$_XBUS)
		return (NULL);
	if (report)
		HV_TRACE(INDEX, node, array->busarray$l_bus_node_cnt, node < array->busarray$l_bus_node_cnt);
	if (node >= array->busarray$l_bus_node_cnt)
		return (NULL);
	bae = (BUSARRAYENTRY *)array->busarray$q_entry_list + node;
	if (report) {
		/* The back-pointer may not yet be published. Never follow it or
		 * adopt a physical route just because the hardware ID matched. */
		HV_TRACE(ENTRY, !bae->busarray$v_invalid_bae, bae->busarray$q_hw_id == MSFT1000_ID,
		    crb_link(bae, crb));
		HV_TRACE(ROUTE, node, bae->busarray$l_ivec, bae->busarray$l_scb_offset);
		HV_TRACE(WIRING, bae->busarray$l_gsin, bae->busarray$ps_ioapic != NULL,
		    bae->busarray$v_msi || bae->busarray$v_msix);
		HV_TRACE(IRQ, bae->busarray$v_int_enabled, idb->idb$v_shared_int, idb->idb$l_vector);
	}
	if (!match(bae))
		return (NULL);
	return (bae);
}

#ifdef HV_BOOT_DIAG
/* The DVD requests NOVECTOR. An XBUS resource can still describe a physical
 * line. Never put that vector in the interrupt or SynIC setup path.
 * A missing backlink is tolerable only for the NOVECTOR diagnostics. */
static bool
probe_route(BUSARRAYENTRY *bae, IDB *idb, CRB *crb)
{
	uint32_t offset = (uint32_t)idb->idb$l_vector;
	bool offset_ok, eligible;

	/* E9.2-4 reports all ones for NOVECTOR while the BAE retains its
	 * physical SCB offset. Never use the sentinel as an interrupt route. */
#ifdef HV_BOOT_CONTACT
	/* Only the exact NOVECTOR state observed on the passive DVD. */
	offset_ok = offset == UINT32_MAX;
#else
	offset_ok = offset == UINT32_MAX || offset == 0 || offset == bae->busarray$l_scb_offset;
#endif
	eligible = bae->busarray$l_gsin != 0 && bae->busarray$ps_ioapic != NULL &&
	    !bae->busarray$v_msi && !bae->busarray$v_msix &&
	    !bae->busarray$v_int_enabled && !crb->crb$v_shared_queue &&
	    !idb->idb$v_shared_int && !idb->idb$v_distributed_int && !idb->idb$v_vle &&
	    offset_ok && crb_link(bae, crb) != 2;
	HV_TRACE(MODE, crb->crb$v_shared_queue, idb->idb$v_distributed_int, idb->idb$v_vle);
	HV_TRACE(NOVECTOR, offset == UINT32_MAX, offset_ok, eligible);
	return (eligible);
}

static bool
probe_valid(struct hv_controller *sc, IDB *idb, UCB *unit, unsigned stage)
{
	CRB *crb = sc->probe_crb;
	BUSARRAYENTRY *bae = NULL;
	bool valid;

	if (unit != NULL && unit->ucb$w_unit == 0 && !unit->ucb$v_online &&
	    !unit->ucb$v_power && !unit->ucb$v_tim && unit->ucb$l_ddb == sc->ddb &&
	    unit->ucb$l_crb == crb && idb == sc->probe_idb &&
	    (sc->unit == NULL || sc->unit == unit))
		bae = controller_entry(idb, crb, false);
	valid = bae != NULL && bae == sc->probe_bae && probe_route(bae, idb, crb);
	HV_TRACE(PREFLIGHT, stage, bae != NULL ? crb_link(bae, crb) : 3, valid);
	if (!valid) {
		HV_TRACE(UCHECK, unit != NULL, sc->unit == NULL || sc->unit == unit, idb == sc->probe_idb);
		if (unit != NULL) {
			HV_TRACE(USTATE, unit->ucb$w_unit, unit->ucb$v_online, unit->ucb$v_power);
			HV_TRACE(ULINK, unit->ucb$v_tim, unit->ucb$l_ddb == sc->ddb, unit->ucb$l_crb == crb);
		}
	}
	return (valid);
}

/* Allocate a fresh set of transport pages for each bounded transaction.
 * Channel detach, UNLOAD, register restoration and page release must all
 * finish before exposing a unit or returning any bytes to a caller. */
static int
probe_exchange(struct hv_controller *sc)
{
	struct vmbus_transport *t = &sc->transport;
	uint64_t va, gpa = 0;
	int error, release = 0, probe = 0;

	error = vmbus_dma_alloc(t);
	HV_TRACE(DMA, error, 0, 0);
	if (!error) {
		va = vms_hypercall_address();
		error = vms_hypercall_gpa(va, &gpa);
		HV_TRACE(MAPPING, error, !error && !((va | gpa) & VMBUS_PAGE_MASK), 0);
		if (!error) {
			probe = vmbus_synic_probe(t, va, gpa);
			if (probe != EBUSY)
				error = probe;
		}
#ifdef HV_BOOT_CONTACT
		if (!error) {
			sc->probed = true;	/* Never repeat boot discovery. */
			error = vmbus_boot_contact(&sc->platform, t, &sc->bus,
			    &sc->children, va, gpa, SMP$GL_ACTIVE_CPUS);
			trace_host();
		}
		if (t->owner != NULL || sc->platform.transport != NULL) {
			release = EISCONN;	/* Pages can still be visible to the host. */
		} else
#endif
		{
			release = vmbus_dma_free(t);
		}
	}
	HV_TRACE(PROBED, error, probe, release);
	/* Never reuse a transport whose cleanup failed. */
	sc->probed = sc->probed || !error || release != 0;
#ifdef HV_BOOT_CONTACT
	if (sc->children.read.expected.blocks)
		HV_TRACE(QIO_READ, error, release, sc->children.read.bytes);
#endif
	return (release ? release : error);
}

#ifdef HV_BOOT_CONTACT
void
hv_boot_clear_block(void)
{
	memset(&hv_controller.children.read, 0, sizeof(hv_controller.children.read));
}

/* Serialized by the same IOLOCK8 as the preflight and QIO forks. Keep
 * GPADL and transaction IDs across exchanges, never a live DMA mapping. */
int
hv_boot_read_block(struct hv_unit *unit, uint64_t lbn, unsigned bytes, uint8_t **data)
{
	struct hv_controller *sc = &hv_controller;
	struct hv_boot_read *read = &sc->children.read;

	*data = NULL;
	if (!hv_qio_ready() || hv_qio_target((UCB *)unit) != &sc->disks ||
	    !unit->lun->blocks || !bytes || bytes > sizeof(read->data) ||
	    !probe_valid(sc, sc->probe_idb, sc->unit, 5))
		return (SS$_DEVOFFLINE);
	hv_boot_clear_block();
	read->expected = *unit->lun;
	read->lbn = lbn;
	read->length = bytes;
	sc->transport.polls = (HV_VMBUS_CPUID(CPUID_LEAF_HV_FEATURES, 0) & HV_REF_COUNT_AVAILABLE) ?
	    32768 : CONTACT_POLLS;
	if (probe_exchange(sc) || read->bytes != bytes || !hv_qio_ready() ||
	    !probe_valid(sc, sc->probe_idb, sc->unit, 6) ||
	    hv_qio_target((UCB *)unit) != &sc->disks) {
		hv_boot_clear_block();
		hv_disk_shutdown(&sc->disks);
		return (SS$_DRVERR);
	}
	*data = read->data;
	return (SS$_NORMAL);
}
#endif

/* A single VP 0 fork exercises the actual driver mappings. DIAG stops at
 * the read-only checks. Only CONTACT may attempt a message exchange. */
void
hv_preflight(int64 fr3, int64 fr4, FKB *fork)
{
	struct hv_controller *sc = &hv_controller;
	unsigned vp, n, unmasked = 0, polling = 0, configured = 0;
	uint64_t sint;
	int error;

	if (fork != &sc->fork || sc->probe_bae == NULL || !atomic_load_acq_32(&sc->busy))
		return;
	if (!probe_valid(sc, sc->probe_idb, sc->unit, 3))
		goto out;
	vp = HV_VMBUS_RDMSR(MSR_HV_VP_INDEX);
#ifdef HV_BOOT_CONTACT
	sc->transport.polls = (HV_VMBUS_CPUID(CPUID_LEAF_HV_FEATURES, 0) & HV_REF_COUNT_AVAILABLE) ?
	    32768 : CONTACT_POLLS;
#endif
	HV_TRACE(WORK, 1, vp, sc->transport.polls);
	if (vp != 0)
		goto out;
	trace_host();
	for (n = 0; n < 16; ++n) {
		sint = HV_VMBUS_RDMSR(MSR_HV_SINT0 + n);
		if (!(sint & MSR_HV_SINT_MASKED))
			unmasked |= 1U << n;
		if (sint & MSR_HV_SINT_POLLING)
			polling |= 1U << n;
		if (sint & (MSR_HV_SINT_VECTOR_MASK | MSR_HV_SINT_AUTOEOI))
			configured |= 1U << n;
	}
	HV_TRACE(SOURCES, unmasked, polling, configured);
	error = probe_exchange(sc);
#ifdef HV_BOOT_CONTACT
	if (!error && sc->probed && !sc->children.rings.vaddr &&
	    !sc->children.probe.vaddr && !sc->children.channel.ch_vmbus &&
	    probe_valid(sc, sc->probe_idb, sc->unit, 4)) {
		sc->disks.cpu = current_cpu();
		hv_disk_snapshot(&sc->disks, sc->children.sampled);
	}
#endif
out:
	atomic_store_rel_32(&sc->busy, 0);
}
#endif

static bool
connected(struct hv_controller *sc, IDB *idb, DDB *ddb, CRB *crb)
{
	return (ddb != NULL && sc->ddb == ddb && sc->irq.crb == crb &&
	    sc->irq.idb == idb && sc->irq.allocation == &sc->vector &&
	    sc->vector.bae == controller_entry(idb, crb, false) &&
	    vms_irq_installed(&sc->irq));
}

/* Recheck after queuing. Power or the unit association may have changed
 * while this controller waited for its fork lock. */
static bool
unit_valid(struct hv_controller *sc, IDB *idb, UCB *unit)
{
	return (unit != NULL && unit->ucb$w_unit == 0 &&
	    !unit->ucb$v_power && !unit->ucb$v_tim &&
	    (sc->unit == NULL || sc->unit == unit) &&
	    connected(sc, idb, unit->ucb$l_ddb, unit->ucb$l_crb));
}

static bool
worker_ready(struct hv_controller *sc)
{
	return (sc->ready && unit_valid(sc, sc->irq.idb, sc->unit) &&
	    HV_VMBUS_RDMSR(MSR_HV_VP_INDEX) == 0);
}

/* The VMBus handler already claimed the channel event. At device IPL
 * signal the synchronous waiter and queue at most one local IOLOCK8 fork.
 * The ISR never reads the primary ring or touches a disk UCB. */
static void
schedule_rescan(struct hv_controller *sc)
{
	if (atomic_load_acq_32(&sc->armed) && !__ATOMIC_OR_LONG(&sc->scheduled, 1))
		queue_fork(0, 0, &sc->refresh);
}

void
hv_notify(void *arg)
{
	struct hv_controller *sc = &hv_controller;
	struct vms_irq *irq = arg;

	atomic_store_rel_32(&irq->wake, 1);
	if (atomic_load_acq_32(&sc->disks.enabled) &&
	    (atomic_load_acq_32(&sc->platform.intr.pending) & VMBUS_INTR_CHANNEL))
		schedule_rescan(sc);
}

/* Called only by the serialized VP 0 worker, between requests. The
 * command waiter may already have consumed the unsolicited packet.
 * Conversely a second packet may follow a completion on the same edge. */
bool
hv_rescan_needed(void)
{
	struct hv_controller *sc = &hv_controller;

	if (!atomic_load_acq_32(&sc->armed))
		return (false);
	/* A failed QIO may have closed the channel and dropped the ring
	 * pointers. Hand recovery to the same fork that owns rescans. */
	if (!atomic_load_acq_32(&sc->disks.enabled) || sc->refreshing ||
	    sc->children.storage.hs_rescan || !vmbus_rxbr_empty(&sc->children.channel.ch_rxbr)) {
		schedule_rescan(sc);
		return (true);
	}
	return (false);
}

void
hv_rescan(int64 fr3, int64 fr4, FKB *fork)
{
	struct hv_controller *sc = &hv_controller;
	struct hv_disks *set = &sc->disks;
	struct storvsc_softc *stor = &sc->children.storage;
	unsigned i;

	if (fork != &sc->refresh || !atomic_load_acq_32(&sc->scheduled))
		return;
	if (!worker_ready(sc)) {
		/* No ring access on the wrong VP or while power is changing.
		 * Re-arm the next edge and permit a unit-init retry. */
		atomic_store_rel_32(&sc->retry, 1);
		vmbus_clear_bits(&sc->platform.intr.pending, VMBUS_INTR_CHANNEL);
		goto done;
	}
	atomic_store_rel_32(&sc->retry, 0);
	vmbus_clear_bits(&sc->platform.intr.pending, VMBUS_INTR_CHANNEL);
	/* An armed controller with offline disks needs a new channel.
	 * Count a failed rescan against the same budget as a failed OPEN.
	 * Yield after negotiation before borrowing the data mapping. */
	if (!atomic_load_acq_32(&set->enabled) && !sc->refreshing) {
		sc->attempts++;
		sc->error = vms_children_reconnect(&sc->children, &sc->transport);
		HV_TRACE(RETRY, sc->attempts, sc->error, hv_boot_irqs);
		if (sc->error)
			goto failed;
		set->next = set->commit = 0;
		sc->refreshing = true;
		goto again;
	}
	sc->error = hv_storvsc_poll(stor);
	if (sc->error)
		goto failed;
	/* Idle drain is bounded. Leave a burst on the ring for another
	 * fork before posting any SCSI command that needs a completion. */
	if (!vmbus_rxbr_empty(&sc->children.channel.ch_rxbr))
		goto again;
	if (!sc->refreshing && stor->hs_rescan) {
		stor->hs_rescan = 0;
		set->next = set->commit = 0;
		sc->refreshing = true;
	}
	if (sc->refreshing) {
		sc->error = hv_disk_scan(set, stor);
		if (sc->error)
			goto failed;
		sc->refreshing = set->commit != HV_DISKS;
	}
again:
	/* Reopen the gate before rechecking. An edge arriving during a
	 * scan either enqueues this fork or is observed below. */
	atomic_store_rel_32(&sc->scheduled, 0);
	mb();
	if (hv_rescan_needed())
		return;
	/* A trailing packet or a follow-up sweep can still fail. Renew
	 * the budget only after the inventory and receive ring are idle. */
	sc->attempts = 0;
	if (atomic_load_acq_32(&sc->platform.intr.pending) & VMBUS_INTR_CHANNEL)
		schedule_rescan(sc);
	goto resume;

failed:
	hv_disk_shutdown(set);
	sc->refreshing = false;
	if (sc->attempts < RECONNECT_ATTEMPTS)
		goto again;
	/* No further interrupts or offline requests can restart the loop.
	 * A later controller unit-init can request a new bounded attempt. */
	sc->attempts = 0;
	atomic_store_rel_32(&sc->retry, 1);
done:
	atomic_store_rel_32(&sc->scheduled, 0);
	/* Unit-init may have consumed the retry while this fork was
	 * still scheduled. In that case its enqueue was coalesced. */
	mb();
	if (!atomic_load_acq_32(&sc->retry))
		schedule_rescan(sc);
resume:
	/* Re-enter START to recheck ownership, cancellation and generation.
	 * An IRP parked here has not issued a command. */
	for (i = 0; i < HV_DISKS; i++) {
		struct hv_slot *slot = &set->slot[i];
		IRP *irp = slot->held;

		if (irp) {
			slot->held = NULL;
			hv_qio_start(irp, (UCB *)slot->unit);
		}
	}
}

/* Configuration is serialized by the executive. Never request a second
 * hardware vector after connection or take over another driver's ISR. */
int
hv_ctrlinit(IDB *idb, DDB *ddb, CRB *crb)
{
	struct hv_controller *sc = &hv_controller;
	struct vms_vector *v = &sc->vector;
	BUSARRAYENTRY *bae;
	bool imported;
	int error;

	if (sc->ddb != NULL) {
#ifdef HV_BOOT_DIAG
		if (sc->probe_bae != NULL)
			return (sc->ddb == ddb && sc->probe_crb == crb && sc->probe_idb == idb &&
			    controller_entry(idb, crb, false) == sc->probe_bae &&
			    probe_route(sc->probe_bae, idb, crb) ? SS$_NORMAL : SS$_DEVOFFLINE);
#endif
		return (connected(sc, idb, ddb, crb) ? SS$_NORMAL : SS$_DEVOFFLINE);
	}
	HV_TRACE(START, idb != NULL, ddb != NULL, crb != NULL);
#ifdef HV_BOOT_DIAG
	trace_host();
#endif
	bae = controller_entry(idb, crb, true);
#ifdef HV_BOOT_DIAG
	if (bae != NULL && ddb != NULL && v->bae == NULL && probe_route(bae, idb, crb)) {
		sc->probe_bae = bae;
		sc->probe_crb = crb;
		sc->probe_idb = idb;
		sc->ddb = ddb;
#ifdef HV_BOOT_CONTACT
		sc->disks.ddb = ddb;
		sc->disks.crb = crb;
#endif
		HV_TRACE(PREFLIGHT, 1, crb_link(bae, crb), 1);
		return (SS$_NORMAL);
	}
#ifdef HV_BOOT_CONTACT
	/* A contact DVD must never fall back to the ordinary interrupt path. */
	if (bae != NULL) {
		HV_TRACE(REJECT, EBUSY, 0, 0);
		return (SS$_DEVOFFLINE);
	}
#endif
#endif
	if (bae == NULL || ddb == NULL || bae->busarray$ps_crb != crb) {
		HV_TRACE(REJECT, ENXIO, 0, 0);
		return (SS$_NOSUCHDEV);
	}
	imported = v->bae == NULL;
	if (imported) {
		v->bae = bae;
		v->route.vector = bae->busarray$l_ivec;
		v->route.scb_offset = bae->busarray$l_scb_offset;
		v->published = true;
	}
	error = v->bae != bae ? EBUSY : vms_vector_install(v, &sc->irq, crb, idb);
	HV_TRACE(BIND, 1, error, !error);
	if (error) {
		if (imported)
			memset(v, 0, sizeof(*v));
		return (SS$_DEVOFFLINE);
	}
	sc->irq.ops.notify = hv_notify;
	sc->refresh.fkb$w_size = sizeof(sc->refresh);
	sc->refresh.fkb$b_type = DYN$C_FRK;
	sc->refresh.fkb$b_flck = SPL$C_IOLOCK8;
	sc->refresh.fkb$l_fpc = hv_rescan;
	sc->disks.ddb = ddb;
	sc->disks.crb = crb;
	sc->ddb = ddb;
	return (SS$_NORMAL);
}

/* A lost response can leave the host using our pages. Do not free them
 * until UNLOAD is acknowledged and all register restores have succeeded. */
static int
rollback(struct hv_controller *sc)
{
	if (vms_children_detach(&sc->children))
		return (EISCONN);
	hv_disk_abort(&sc->disks);
	if (sc->transport.owner != NULL && vmbus_transport_disconnect(&sc->bus))
		return (EISCONN);
	if (sc->platform.transport != NULL && vmbus_platform_stop(&sc->platform))
		return (EISCONN);
	return (vmbus_dma_free(&sc->transport));
}

static int
attach(struct hv_controller *sc)
{
	int error;

	/* A primitive fork runs locally. Do not migrate or change affinity at
	 * fork IPL. Check the VP before touching even a retained connection. */
	if (!unit_valid(sc, sc->irq.idb, sc->unit)) {
		HV_TRACE(WORK, 0, 0, 0);
		return (ENXIO);
	}
	{
		uint32_t vp = HV_VMBUS_RDMSR(MSR_HV_VP_INDEX);

		HV_TRACE(WORK, 1, vp, CONTACT_POLLS);
		if (vp != 0)
			return (ENXIO);
	}
	if (sc->transport.msg.vaddr != NULL && rollback(sc))
		return (EISCONN);
	sc->transport.polls = CONTACT_POLLS;
	error = vmbus_dma_alloc(&sc->transport);
	HV_TRACE(DMA, error, 0, 0);
	if (error)
		return (error);
	/* Require an existing guest ID. Never invent a vendor identifier. */
	error = vmbus_vms_start(&sc->platform, &sc->transport, &sc->irq.ops,
	    &sc->irq, 0);
	HV_TRACE(PLATFORM, error, sc->platform.intr.vector, hv_boot_irqs);
	if (!error) {
		error = vmbus_transport_connect(&sc->bus, &sc->transport);
		HV_TRACE(BUS, error, sc->transport.version, hv_boot_irqs);
	}
	if (!error) {
		error = vms_children_attach(&sc->children, &sc->transport);
		if (error)
			HV_TRACE(ABORT, error, 0, sc->children.channel.ch_bufring_gpadl != 0);
		/* A failed channel teardown already tried to close the mapping.
		 * Retry from rollback on the next VP 0 initialization. */
		if (error == EISCONN)
			return (error);
	}
	if (error && rollback(sc))
		return (EISCONN);
	return (error);
}

void
hv_start(int64 fr3, int64 fr4, FKB *fork)
{
	struct hv_controller *sc = &hv_controller;

	if (fork != &sc->fork || !atomic_load_acq_32(&sc->busy))
		return;
	if (!sc->scanning)
		sc->error = attach(sc);
	else if (!unit_valid(sc, sc->irq.idb, sc->unit) ||
	    HV_VMBUS_RDMSR(MSR_HV_VP_INDEX) != 0)
		sc->error = ENXIO;	/* retain the connection for a VP 0 retry */

	if (!sc->error && sc->children.attached != NULL) {
		sc->disks.cpu = current_cpu();
		HV_TRACE(SCAN, sc->disks.next, sc->disks.next / HV_LUNS, hv_boot_irqs);
		sc->error = hv_disk_scan(&sc->disks, &sc->children.storage);
		if (sc->error)
			HV_TRACE(ABORT, sc->error, sc->disks.next,
			    sc->children.channel.ch_bufring_gpadl != 0);
		if (!sc->error && sc->disks.commit < HV_DISKS) {
			/* Keep ownership, yielding the fork lock between batches. */
			sc->scanning = true;
			mb();
			queue_fork(0, 0, fork);
			return;
		}
		if (sc->error && sc->error != EISCONN && rollback(sc))
			sc->error = EISCONN;
	}
	HV_TRACE(DONE, sc->error, sc->disks.found, hv_boot_irqs);
	sc->scanning = false;
	sc->ready = sc->error == 0;
	if (sc->ready && sc->children.attached) {
		vmbus_clear_bits(&sc->platform.intr.pending, VMBUS_INTR_CHANNEL);
		atomic_store_rel_32(&sc->armed, 1);
		mb();
		hv_rescan_needed();
	}
	atomic_store_rel_32(&sc->busy, 0);
}

/* Called at power IPL. The controller has no user QIOs. Keep the UCB
 * offline even after successful internal contact with the host. */
int
hv_unitinit(IDB *idb, UCB *unit)
{
	struct hv_controller *sc = &hv_controller;
	FKB *fork = &sc->fork;

#ifdef HV_BOOT_DIAG
	if (sc->probe_bae != NULL) {
#ifdef HV_BOOT_CONTACT
		/* Registration itself never owns the controller fork or starts I/O. */
		if (unit != NULL && unit->ucb$w_unit != 0) {
			int status = SS$_DEVOFFLINE;

			if (unit->ucb$w_unit <= HV_BOOT_SLOTS &&
			    idb == sc->probe_idb &&
			    controller_entry(idb, sc->probe_crb, false) == sc->probe_bae &&
			    probe_route(sc->probe_bae, idb, sc->probe_crb))
				status = hv_disk_unit(&sc->disks, unit);
			HV_TRACE(NATIVE_SLOT, unit->ucb$w_unit, status & 1, unit->ucb$w_size);
			return (status);
		}
#endif
		if (!probe_valid(sc, idb, unit, 2))
			return (SS$_DEVOFFLINE);
		if (__ATOMIC_OR_LONG(&sc->busy, 1) != 0)
			return (SS$_NORMAL);
		mb();
		if (sc->probed) {
			atomic_store_rel_32(&sc->busy, 0);
			return (SS$_NORMAL);
		}
		sc->unit = unit;
		fork->fkb$w_size = sizeof(*fork);
		fork->fkb$b_type = DYN$C_FRK;
		fork->fkb$b_flck = SPL$C_IOLOCK8;
		fork->fkb$l_fpc = hv_preflight;
		mb();
		queue_fork(0, 0, fork);
		return (SS$_NORMAL);
	}
#endif
	if (unit != NULL && unit->ucb$w_unit != 0) {
		if (unit == sc->unit || !connected(sc, idb, unit->ucb$l_ddb,
		    unit->ucb$l_crb))
			return (SS$_DEVOFFLINE);
		return (hv_disk_unit(&sc->disks, unit));
	}
	if (!unit_valid(sc, idb, unit)) {
		HV_TRACE(UNIT, 0, sc->busy, sc->ready);
		return (SS$_DEVOFFLINE);
	}
	HV_TRACE(UNIT, 1, sc->busy, sc->ready);
	if (__ATOMIC_OR_LONG(&sc->busy, 1) != 0)
		return (SS$_NORMAL);
	mb();
	if (sc->ready) {
		if (vmbus_clear_bits(&sc->retry, 1) & 1)
			schedule_rescan(sc);
		atomic_store_rel_32(&sc->busy, 0);
		return (SS$_NORMAL);
	}
	sc->unit = unit;
	fork->fkb$w_size = sizeof(*fork);
	fork->fkb$b_type = DYN$C_FRK;
	fork->fkb$b_flck = SPL$C_IOLOCK8;
	fork->fkb$l_fpc = hv_start;
	mb();
	queue_fork(0, 0, fork);
	return (SS$_NORMAL);
}

/* Keep the original binding for already queued work even if the
 * transport has failed. Never borrow a different unit's fork block. */
struct hv_disks *
hv_disk_owner(UCB *ucb)
{
	struct hv_disks *set = &hv_controller.disks;
	struct hv_slot *slot;
	unsigned n = ucb->ucb$w_unit;

	if (!n || n >= HV_UNITS || ucb->ucb$w_size < sizeof(struct hv_unit))
		return (NULL);
	slot = &set->slot[n - 1];
	if ((UCB *)slot->unit != ucb || slot->unit->lun != &slot->lun)
		return (NULL);
	return (set);
}

struct hv_disks *
hv_qio_target(UCB *ucb)
{
	struct hv_disks *set = &hv_controller.disks;

#ifdef HV_BOOT_CONTACT
	if (ucb->ucb$w_unit > HV_BOOT_SLOTS ||
	    (ucb->ucb$l_devchar & (DEV$M_AVL | DEV$M_MNT | DEV$M_SWL | DEV$M_ODV)) !=
	    (DEV$M_AVL | DEV$M_SWL))
		return (NULL);
#endif
	if (!atomic_load_acq_32(&set->enabled) ||
	    !ucb->ucb$v_online || ucb->ucb$v_power || ucb->ucb$v_tim ||
	    ucb->ucb$b_devclass != DC$_DISK || ucb->ucb$b_flck != SPL$C_IOLOCK8 ||
	    ucb->ucb$l_ddb != set->ddb || ucb->ucb$l_crb != set->crb)
		return (NULL);
	mb();
	return (hv_disk_owner(ucb));
}

/* Only the VP 0 fork may inspect or drive the active transport. */
bool
hv_qio_ready(void)
{
	struct hv_controller *sc = &hv_controller;

#ifdef HV_BOOT_CONTACT
	return (atomic_load_acq_32(&sc->disks.enabled) && sc->probed && sc->probe_bae &&
	    sc->disks.cpu == current_cpu() && SMP$GL_ACTIVE_CPUS == 1 &&
	    !sc->transport.owner && !sc->transport.msg.vaddr && !sc->platform.transport &&
	    !sc->bus.arg && !sc->bus.pending.bus && !sc->children.attached &&
	    !sc->children.rings.vaddr && !sc->children.probe.vaddr &&
	    !sc->children.channel.ch_vmbus && HV_VMBUS_RDMSR(MSR_HV_VP_INDEX) == 0);
#else
	return (sc->children.attached && sc->children.channel.ch_opened && worker_ready(sc));
#endif
}
