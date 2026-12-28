/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/*
 * Fixed-input executive test with the driver ISR and a local peer.
 * Only return a condition code. Guest physical addresses stay in the kernel.
 */
#include <vms_macros.h>
#include <iobddef.h>
#include <extdef.h>
#include <ioc_routines.h>
#include <crbdef.h>
#include <idbdef.h>
#include <vecdef.h>
#include <ssdef.h>
#include <starlet.h>
#include <stdio.h>
#include <stdlib.h>
#include "vmbus_platform.h"
#include "vms_affinity.h"
#include "vms_dispatch.h"
#include "storvsc.h"

int test_vector_install(struct vms_irq *, CRB *, IDB *);
int test_vector_remove(struct vms_irq *, CRB *, IDB *);

/* All controller records in this test are private to the kernel call.
 * Nothing is connected to the VM's interrupt controller. */
struct test_irq {
	struct vms_irq irq;
	CRB crb;
	IDB idb;
	VEC *vec;
	unsigned calls;
	int status;
};

static void
deliver(struct test_irq *v)
{
	v->vec->vec$ps_isr_pd(v->vec->vec$l_idb, v->idb.idb$l_vector);
}

/* Force a detach while the dispatcher still holds the callback cookie. */
static void
try_detach(void *arg)
{
	struct test_irq *v = arg;
	struct vms_irq *irq = &v->irq;

	++v->calls;
	v->status = irq->ops.unbind(irq, irq->route.vector);
}

static int
test_route(struct test_irq *v)
{
	struct vms_irq *irq = &v->irq;
	struct vms_irq_route route = { 0x1420, 0x91 };
	unsigned vector = 0;
	IDB *idb = &v->idb;
	CRB *crb = &v->crb;
	VEC *vec;

	crb->crb$w_size = sizeof(*crb);
	idb->idb$w_size = sizeof(*idb);
	idb->idb$l_vector = route.scb_offset;
	v->vec = vec = (VEC *)&crb->crb$l_intd[0];
	vec->vec$l_idb = idb;
	/* Invalid hardware vectors must never be substituted with an SCB offset. */
	route.vector = 31;
	if (vms_irq_install(irq, crb, idb, &route) != EINVAL)
		return (EIO);
	route.vector = 255;
	if (vms_irq_install(irq, crb, idb, &route) != EINVAL)
		return (EIO);
	route.vector = 0x91;
	/* Mismatched, shared, indirect and occupied routes stay untouched. */
	route.scb_offset += 16;
	if (vms_irq_install(irq, crb, idb, &route) != EBUSY)
		return (EIO);
	route.scb_offset -= 16;
	idb->idb$v_shared_int = 1;
	if (vms_irq_install(irq, crb, idb, &route) != EBUSY)
		return (EIO);
	idb->idb$v_shared_int = 0;
	idb->idb$v_vle = 1;
	if (vms_irq_install(irq, crb, idb, &route) != EBUSY)
		return (EIO);
	idb->idb$v_vle = 0;
	idb->idb$ps_auxstruc = crb;
	if (vms_irq_install(irq, crb, idb, &route) != EBUSY ||
	    idb->idb$ps_auxstruc != crb || vec->vec$ps_isr_pd != NULL)
		return (EIO);
	idb->idb$ps_auxstruc = NULL;
	vec->vec$ps_isr_pd = vms_irq_dispatch;
	if (vms_irq_install(irq, crb, idb, &route) != EBUSY ||
	    vec->vec$ps_isr_pd != vms_irq_dispatch)
		return (EIO);
	vec->vec$ps_isr_pd = NULL;

	if (test_vector_install(irq, crb, idb) ||
	    vec->vec$ps_isr_pd != vms_irq_dispatch ||
	    vec->vec$ps_isr_code != (void *)vms_irq_dispatch ||
	    irq->ops.auto_eoi || idb->idb$ps_auxstruc != irq)
		return (EIO);
	deliver(v);
	if (irq->ops.bind(irq, try_detach, v, &vector) || vector != route.vector ||
	    irq->ops.bind(irq, try_detach, v, &vector) != EBUSY ||
	    vms_irq_remove(irq) != EBUSY)
		return (EIO);
	vec->vec$ps_isr_pd(idb, idb->idb$l_vector + 16);
	if (v->calls)
		return (EIO);
	deliver(v);
	if (v->calls != 1 || v->status != EBUSY || irq->cookie != v ||
	    irq->ops.bind(irq, try_detach, v, &vector) != EBUSY)
		return (EIO);
	deliver(v);
	if (v->calls != 1 || irq->ops.unbind(irq, vector) || irq->cookie != NULL)
		return (EIO);
	return (0);
}

/* Use the actual nonpaged request and message pages. No host can see them. */
static uint64_t
post(void *arg, uint64_t code, uint64_t input)
{
	struct vmbus_transport *t = arg;
	struct test_irq *v = (struct test_irq *)t->intr->arg;
	struct hypercall_postmsg_in *hc = t->input.vaddr;
	struct vmbus_message *msg = (struct vmbus_message *)t->msg.vaddr + 2;
	const struct vmbus_chanmsg_connect *req = (const void *)hc->hc_data;
	struct vmbus_chanmsg_connect_resp *resp = (void *)msg->msg_data;

	if (code != HYPERCALL_POST_MESSAGE || input != t->input.paddr ||
	    hc->hc_connid != 1 || hc->hc_msgtype != 1 || msg->msg_type != 0)
		return (5);
	if (req->chm_hdr.chm_type == 14 && hc->hc_dsize == 40 &&
	    req->chm_ver == VMBUS_VERSION_WIN10 &&
	    req->chm_evtflags == t->shared.paddr &&
	    req->chm_mnf1 == t->mnf1.paddr && req->chm_mnf2 == t->mnf2.paddr) {
		msg->msg_dsize = 9;
		resp->chm_hdr.chm_type = 15;
		resp->chm_done = 1;
	} else if (req->chm_hdr.chm_type == 16 && hc->hc_dsize == 8) {
		msg->msg_dsize = 8;
		resp->chm_hdr.chm_type = 17;
	} else {
		return (5);
	}
	mb();
	msg->msg_type = HYPERV_MSGTYPE_CHANNEL;
	v->irq.wake = 0;
	deliver(v);
	return (v->irq.wake && t->intr->pending == VMBUS_INTR_MESSAGE ? 0 : 5);
}

static void
no_pending(void *arg)
{
	(void)arg;
}

static int
test_contact(struct vmbus_transport *t)
{
	struct vmbus_softc bus = { 0 };
	struct vmbus_intr intr = { 0 };
	struct test_irq v = { 0 };
	struct vms_irq *irq = &v.irq;
	volatile uint32_t *flags = (volatile uint32_t *)t->event.vaddr + 129;
	int error;

	if (test_route(&v))
		return (EIO);
	error = vmbus_intr_setup(&intr, t, &irq->ops, irq);
	if (error)
		return (error);
	/* The primary channel bit and a neighbor share the same SINT2 word. */
	t->owner = &bus;
	bus.event_id = 37;
	*flags = 0x21;
	deliver(&v);
	if (*flags != 1 || intr.pending != VMBUS_INTR_CHANNEL || !irq->wake)
		error = EIO;
	vmbus_intr_wait(t, VMBUS_INTR_CHANNEL);	/* consume pending */
	if (intr.pending || !irq->wake)
		error = EIO;
	vmbus_intr_wait(t, VMBUS_INTR_CHANNEL);	/* consume the wake */
	vmbus_intr_wait(t, VMBUS_INTR_CHANNEL);	/* bounded idle wait */
	if (intr.pending || irq->wake)
		error = EIO;
	bus.event_id = 0;
	t->owner = NULL;
	*flags = 0;
	t->arg = t;
	t->polls = 4;
	t->hypercall = post;
	t->eom = no_pending;
	if (!error)
		error = vmbus_transport_connect(&bus, t);
	if (error == 0) {
		if (t->version != VMBUS_VERSION_WIN10 || vmbus_dma_free(t) != EBUSY)
			error = EIO;
		if (vmbus_transport_disconnect(&bus) != 0)
			error = EIO;
	}
	/* Only this synchronous test peer can hold a reference. */
	t->owner = NULL;
	t->arg = NULL;
	t->hypercall = NULL;
	t->eom = NULL;
	if (intr.pending != 0 || vmbus_dma_free(t) != EBUSY)
		error = EIO;
	if (vmbus_intr_teardown(&intr) || irq->handler != NULL)
		return (EIO);
	deliver(&v);
	/* A new owner must survive a stale removal attempt. */
	v.idb.idb$ps_auxstruc = &v.crb;
	if (vms_irq_remove(irq) != EBUSY || v.idb.idb$ps_auxstruc != &v.crb)
		return (EIO);
	v.idb.idb$ps_auxstruc = irq;
	if (irq->wake || test_vector_remove(irq, &v.crb, &v.idb) ||
	    v.idb.idb$ps_auxstruc != NULL ||
	    v.vec->vec$ps_isr_pd != NULL || v.vec->vec$ps_isr_code != NULL ||
	    v.vec->vec$l_idb != &v.idb)
		error = EIO;
	return (error);
}

/* Exercise both executive copy directions for direct QIO using disjoint
 * regions of our own nonpaged allocation. No caller address is mapped. */
static int
test_copy(uint8_t *base)
{
	enum { LENGTH = 128 * 1024, PREFIX = 37 };
	uint8_t *src = base + 512, *dst = base + 2 * LENGTH;
	IOBD_PQ desc = NULL;
	EXT_PQ ext = NULL;
	int status, moved = 0, offset, i;
	int error = EIO;

	for (i = 0; i < LENGTH; i++)
		src[i] = (uint8_t)(i + (i >> 9));
	memset(dst, 0xcc, LENGTH + PREFIX + 1);
	status = ioc$create_iobd(dst, LENGTH + PREFIX + 1, IOBD$M_NORESWAIT, &desc);
	if (!(status & 1))
		return (EIO);
	status = ioc$first_extent(desc, &ext, &offset);
	if (!(status & 1) || offset || !ext || ext->ext$l_length <= PREFIX)
		goto out;
	status = ioc$move_to_user(src, LENGTH, ext, PREFIX, &moved);
	if (!(status & 1) || moved != LENGTH || dst[PREFIX + LENGTH] != 0xcc)
		goto out;
	for (i = 0; i < PREFIX; i++)
		if (dst[i] != 0xcc)
			goto out;
	for (i = 0; i < LENGTH; i++)
		if (dst[PREFIX + i] != (uint8_t)(i + (i >> 9)))
			goto out;
	/* Reverse the direction into a guarded, freshly cleared system
	 * buffer. The source extent and its offset are unchanged. */
	memset(src - 1, 0x5a, LENGTH + 2);
	moved = 0;
	status = ioc$move_from_user(src, LENGTH, ext, PREFIX, &moved);
	if (!(status & 1) || moved != LENGTH || src[-1] != 0x5a || src[LENGTH] != 0x5a)
		goto out;
	for (i = 0; i < LENGTH; i++)
		if (src[i] != (uint8_t)(i + (i >> 9)) || src[i] != dst[PREFIX + i])
			goto out;
	error = 0;
out:
	ioc$release_iobd(desc);
	return (error);
}

static int
test_mapping(void)
{
	struct vmbus_transport t = { 0 };
	struct hyperv_dma ring = { 0 };
	struct vmbus_chan_br br = { 0 };
	struct storvsc_io io = { 0 };
	int status = SS$_ABORT;
	uint64_t va, gpa;
	unsigned i, j;

	if (vmbus_dma_alloc(&t) != 0)
		return (SS$_INSFMEM);
	if (t.msg.page_count != 1 || t.event.page_count != 1 ||
	    t.input.page_count != 1 || t.shared.page_count != 1 ||
	    t.mnf1.page_count != 1 || t.mnf2.page_count != 1)
		goto done;
	/* The automatic StorVSC attachment uses 64 frames in each direction. */
	if (hyperv_dma_alloc(&ring, 128 * VMBUS_PAGE_SIZE) != 0)
		goto done;
	if (hyperv_dma_rings(&ring, 64 * VMBUS_PAGE_SIZE, &br) != 0 ||
	    br.cbr_txsz != 64 * VMBUS_PAGE_SIZE || br.cbr_rxsz != br.cbr_txsz ||
	    br.cbr_page_count != 128 || br.cbr_paddr != (br.cbr_pages[0] << 12))
		goto done;
	for (i = 0; i < br.cbr_page_count; i++) {
		volatile uint8_t *p = (uint8_t *)br.cbr + i * VMBUS_PAGE_SIZE;

		if (*p != 0)
			goto done;
		*p = i + 1;
		for (j = 0; j < i; j++)
			if (br.cbr_pages[i] == br.cbr_pages[j])
				goto done;
	}
	/* Exercise the hypercall address translation on an aligned 8 KiB
	 * slice of the test allocation. No overlay is enabled. */
	va = (uint64_t)(intptr_t)ring.vaddr;
	i = (va & 8191) != 0;
	va += i * VMBUS_PAGE_SIZE;
	if (vms_hypercall_gpa(va + 1, &gpa) != EINVAL ||
	    vms_hypercall_gpa(va, &gpa) != 0 ||
	    gpa != (ring.pages[i] << VMBUS_PAGE_SHIFT))
		goto done;
	if (hyperv_dma_io(&ring, 8191, 8192, &io) != 0 ||
	    io.offset != 4095 || io.page_count != 3 || io.pages != ring.pages + 1 ||
	    io.data[1] != 3 || io.data[4097] != 4)
		goto done;
	if (test_copy(ring.vaddr))
		goto done;
	if (test_contact(&t) == 0)
		status = SS$_NORMAL;
done:
	hyperv_dma_free(&ring);
	if (vmbus_dma_free(&t) != 0 || t.input.pool != NULL || ring.pool != NULL)
		return (SS$_ABORT);
	return (status);
}

int
main(void)
{
	struct vmbus_affinity a = { 0 };
	int status, error;

	if ((vms_hypercall_address() & 8191) != 0) {
		fprintf(stderr, "Hypercall section is not page aligned\n");
		return (EXIT_FAILURE);
	}
	error = vmbus_cpu_bind(&a, 0);
	if (error) {
		if (a.active)
			vmbus_cpu_unbind(&a);
		fprintf(stderr, "CPU 0 bind failed %d\n", error);
		return (EXIT_FAILURE);
	}
	puts(hyperv_identify() ? "Hyper-V CPUID features present. Using local peer." :
	    "Hyper-V CPUID features absent. Using local peer.");
	status = sys$cmkrnl(test_mapping, 0);
	error = vmbus_cpu_check(&a);
	if (vmbus_cpu_unbind(&a) || error) {
		fprintf(stderr, "CPU affinity check or restore failed\n");
		return (EXIT_FAILURE);
	}
	if (!(status & 1)) {
		fprintf(stderr, "Kernel mapping test failed with status %08X\n", status);
		return (status);
	}
	puts("PASS  live DIDT layout, private vector grants, conflicts and reuse");
	puts("PASS  CRB dispatch, route ownership, interrupt drain and rebind");
	puts("PASS  StorVSC ring mapping with 128 distinct nonpaged frames");
	puts("PASS  executive 128 KiB IOBD copies in both directions with offset and guards");
	puts("PASS  CPU-bound kernel IOBD mapping, SINT2 loopback and release");
	return (EXIT_SUCCESS);
}
