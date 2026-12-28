/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/* Stand-ins live in this image only. No executive calls, real interrupts,
 * physical mappings, MSRs or host traffic. Run once for each vector path. */
#include "vms_controller.h"
#include <adpdef.h>
#include <busdef.h>
#include <dcdef.h>
#include <ddtdef.h>
#include <didtdef.h>
#include <dptdef.h>
#include <fkbdef.h>
#include <hwscbdef.h>
#include <spldef.h>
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
static UCB unit;
static ADP adapter;
static FKB *pending;
static bool hyperv;
static unsigned requests, queued, vp, reads;
static unsigned allocations, starts, contacts, unloads, stops, frees;

bool
hyperv_identify(void)
{
	return (hyperv);
}

uint64_t
HV_VMBUS_RDMSR(uint32_t reg)
{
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
	t->msg.vaddr = t;
	allocations++;
	return (0);
}

int
vmbus_dma_free(struct vmbus_transport *t)
{
	CHECK(t->owner == NULL && t->msg.vaddr == t && stops == starts);
	t->msg.vaddr = NULL;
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
	starts++;
	return (0);
}

int
vmbus_platform_stop(struct vmbus_platform *p)
{
	CHECK(p->transport && !p->transport->owner);
	p->transport = NULL;
	stops++;
	return (0);
}

int
vmbus_transport_connect(struct vmbus_softc *bus, struct vmbus_transport *t)
{
	CHECK(!bus->arg && !t->owner);
	t->owner = bus;
	bus->arg = t;
	return (++contacts == 1 ? EISCONN : 0);
}

int
vmbus_transport_disconnect(struct vmbus_softc *bus)
{
	struct vmbus_transport *t = bus->arg;

	CHECK(t && t->owner == bus && !vp);
	if (++unloads == 1)
		return (EISCONN);
	t->owner = NULL;
	bus->arg = NULL;
	return (0);
}

int
main(void)
{
	bool discover = getenv("HV_TEST_DISCOVER") != NULL;
	VEC *vec = (VEC *)&crb.crb$l_intd[0];
	int status;

	status = driver$init_tables();
	if (!(status & 1))
		fprintf(stderr, "Table initialization status %08x\n", status);
	CHECK(status & 1);
	CHECK(driver$dpt.dpt$w_ucbsize == sizeof(UCB));
	CHECK(driver$dpt.dpt$w_defunits == 1 && driver$dpt.dpt$w_maxunits == 1);
	CHECK(driver$dpt.dpt$il_adptype == AT$_XBUS);
	CHECK(driver$dpt.dpt$l_flags & DPT$M_NOUNLOAD);
	CHECK(driver$dpt.dpt$ps_init_pd == hv_structure);
	CHECK(driver$dpt.dpt$ps_reinit_pd == hv_reinit);
	CHECK(driver$ddt.ddt$ps_ctrlinit_2 == hv_ctrlinit);
	CHECK(driver$ddt.ddt$ps_unitinit_2 == hv_unitinit);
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
	CHECK(!UNIT());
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
	CHECK(contacts == 1 && unloads == 1 && !stops && !frees);
	CHECK(UNIT());
	vp = 1;
	run_fork();
	CHECK(unloads == 1 && !stops && !frees);
	vp = 0;
	CHECK(UNIT());
	run_fork();
	CHECK(contacts == 2 && unloads == 2 && stops == 1 && frees == 1);
	CHECK(CTRL() && UNIT() && !pending && !unit.ucb$v_online);
	CHECK(requests == discover && starts == 2 && allocations == 2);
	slot.didt$l_vec = 0;
	CHECK(!CTRL() && !UNIT());
	printf("PASS  %s vector, driver tables, XBUS checks, fork and contact retry\n",
	    discover ? "preallocated" : "XBUS-assigned");
	return (EXIT_SUCCESS);
}
