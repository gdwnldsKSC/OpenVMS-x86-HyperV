/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/*
 * Fixed-input executive test. No device, hypercall or interrupt operations.
 * Only return a condition code. Guest physical addresses stay in the kernel.
 */
#include <ssdef.h>
#include <starlet.h>
#include <stdio.h>
#include <stdlib.h>
#include "hyperv_machdep.h"
#include "storvsc.h"

/* Use the actual nonpaged request and message pages. No host can see them. */
static uint64_t
post(void *arg, uint64_t code, uint64_t input)
{
	struct vmbus_transport *t = arg;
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
	struct vmbus_softc bus = { 0 };
	int error;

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
	int status;

	puts(hyperv_identify() ? "Hyper-V CPUID features present. Using local peer." :
	    "Hyper-V CPUID features absent. Using local peer.");
	status = sys$cmkrnl(test_mapping, 0);
	if (!(status & 1)) {
		fprintf(stderr, "Kernel mapping test failed with status %08X\n", status);
		return (status);
	}
	puts("PASS  kernel nonpaged allocation, IOBD mapping, VMBus loopback and release");
	return (EXIT_SUCCESS);
}
