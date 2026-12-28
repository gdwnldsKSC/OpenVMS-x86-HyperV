/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/*
 * Fixed-input executive test with a local interrupt dispatcher and peer.
 * Only return a condition code. Guest physical addresses stay in the kernel.
 */
#include <ssdef.h>
#include <starlet.h>
#include <stdio.h>
#include <stdlib.h>
#include "vmbus_platform.h"
#include "vms_affinity.h"
#include "storvsc.h"

struct local_vector {
	void (*handler)(void *);
	void *cookie;
	unsigned notifications;
};

static int
bind_local(void *arg, void (*handler)(void *), void *cookie, unsigned *vector)
{
	struct local_vector *v = arg;

	v->handler = handler;
	v->cookie = cookie;
	*vector = 0x91;	/* Test only. Nothing is installed in the OS. */
	return (0);
}

static int
unbind_local(void *arg, unsigned vector)
{
	struct local_vector *v = arg;

	v->handler = NULL;
	v->cookie = NULL;
	return (0);
}

static void
notify_local(void *arg)
{
	struct local_vector *v = arg;

	v->notifications++;
}

/* Use the actual nonpaged request and message pages. No host can see them. */
static uint64_t
post(void *arg, uint64_t code, uint64_t input)
{
	struct vmbus_transport *t = arg;
	struct local_vector *v = t->intr->arg;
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
	v->handler(v->cookie);
	return (0);
}

static void
no_pending(void *arg)
{
	(void)arg;
}

static int
test_contact(struct vmbus_transport *t)
{
	const struct vmbus_intr_ops ops = {
		bind_local, unbind_local, notify_local, NULL, false
	};
	struct vmbus_softc bus = { 0 };
	struct vmbus_intr intr = { 0 };
	struct local_vector v = { 0 };
	int error;

	error = vmbus_intr_setup(&intr, t, &ops, &v);
	if (error)
		return (error);
	t->arg = t;
	t->polls = 4;
	t->hypercall = post;
	t->eom = no_pending;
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
	if (v.notifications != 2 || intr.pending != 0 || vmbus_dma_free(t) != EBUSY)
		error = EIO;
	if (vmbus_intr_teardown(&intr) || v.handler != NULL)
		error = EIO;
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
	if (hyperv_dma_alloc(&ring, 4 * VMBUS_PAGE_SIZE) != 0)
		goto done;
	if (hyperv_dma_rings(&ring, 2 * VMBUS_PAGE_SIZE, &br) != 0 ||
	    br.cbr_page_count != 4 || br.cbr_paddr != (br.cbr_pages[0] << 12))
		goto done;
	for (i = 0; i < 4; i++) {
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
	puts("PASS  CPU-bound kernel IOBD mapping, SINT2 loopback and release");
	return (EXIT_SUCCESS);
}
