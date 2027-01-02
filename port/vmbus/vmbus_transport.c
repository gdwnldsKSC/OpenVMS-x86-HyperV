/*-
 * Copyright (c) 2009-2012,2016-2017 Microsoft Corp.
 * Copyright (c) 2012 NetApp Inc.
 * Copyright (c) 2012 Citrix Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice unmodified, this list of conditions, and the following
 *    disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 * IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT
 * NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 * THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/*
 * FreeBSD 14.3 vmbus.c, vmbus_var.h and vmbus_chan.c. Keep the message
 * hypercalls, contact sequence and signal paths. The OpenVMS worker consumes
 * messages on the owning VP after an interrupt or bounded poll.
 */
#include "vmbus_intr.h"
#ifdef HV_BOOT_CONTACT
#include "hyperv_machdep.h"
#include "vms_boot.h"
#define REPLY_TICKS 250000ULL	/* 25 ms at 100 ns per tick */
#define DVD_TICKS 1000000ULL	/* 100 ms, only for timed optical READ(10) */
#define DVD_MAX_POLLS 131072U

/* Keep one budget for the whole READ, including any interleaved bus
 * notifications. A frozen or unavailable counter cannot stall the fork. */
void
vmbus_read_begin(struct vmbus_transport *t, bool dvd)
{
	memset(&t->data, 0, sizeof(t->data));
	t->data.timed = t->reply_timed;
	t->data.ticks = dvd ? DVD_TICKS : REPLY_TICKS;
	t->data.limit = t->polls;
	if (dvd && t->data.timed)
		t->data.limit = t->polls > DVD_MAX_POLLS / 4 ? DVD_MAX_POLLS : 4 * t->polls;
	t->data.start = t->data.timed ? HV_VMBUS_RDMSR(MSR_HV_TIME_REF_COUNT) : 0;
	t->data.active = true;
}

bool
vmbus_read_end(struct vmbus_transport *t, int error)
{
	t->data.active = false;
	/* A local timeout freezes the counters before the close/GPADL wait.
	 * An immediate completion can bypass the empty-ring waiter altogether. */
	if (!t->data.stop && t->data.timed)
		t->data.elapsed = HV_VMBUS_RDMSR(MSR_HV_TIME_REF_COUNT) - t->data.start;
	HV_TRACE(DATA_WAIT, error, t->data.polls, t->data.elapsed / 10);
	if (t->data.stop)
		HV_TRACE(DATA_LIMIT, t->data.stop, t->data.tx_empty, t->data.event);
	return (t->data.stop != 0 && error == ETIMEDOUT);
}

static void
begin_replies(struct vmbus_transport *t)
{
	t->reply_timed = (HV_VMBUS_CPUID(CPUID_LEAF_HV_FEATURES, 0) &
	    HV_REF_COUNT_AVAILABLE) != 0;
	t->reply_start = t->reply_timed ? HV_VMBUS_RDMSR(MSR_HV_TIME_REF_COUNT) : 0;
	t->reply_polls = 0;
}
#endif

#define VMBUS_CONNID_MESSAGE	1

/* Require channel-specific SynIC events and acknowledged unload (Win8.1+). */
static const uint32_t vmbus_version[] = {
	VMBUS_VERSION_WIN10,
	VMBUS_VERSION_WIN8_1
};

/* vmbus_msghc_reset and vmbus_msghc_exec_noresult use a wired input page. */
static int
vmbus_post(void *arg, const void *data, size_t dsize)
{
	struct vmbus_transport *t = arg;
	struct hypercall_postmsg_in *inprm = t->input.vaddr;
	uint64_t status;
	int i;

	if (data == NULL || dsize < sizeof(struct vmbus_chanmsg_hdr) ||
	    dsize > HYPERCALL_POSTMSGIN_DSIZE_MAX)
		return (EINVAL);

	/* Reconstruct the input before each retry. Only resource exhaustion
	 * is transient. A successful post may already have queued a reply. */
#define HC_RETRY_MAX	20
	for (i = 0; i < HC_RETRY_MAX; ++i) {
		memset(inprm, 0, sizeof(*inprm));
		inprm->hc_connid = VMBUS_CONNID_MESSAGE;
		inprm->hc_msgtype = HYPERV_MSGTYPE_CHANNEL;
		inprm->hc_dsize = dsize;
		memcpy(inprm->hc_data, data, dsize);
		mb();
		status = t->hypercall(t->arg, HYPERCALL_POST_MESSAGE, t->input.paddr);
		if ((uint16_t)status == HYPERCALL_STATUS_SUCCESS) {
#ifdef HV_BOOT_CONTACT
			begin_replies(t);
			if (((const struct vmbus_chanmsg_hdr *)data)->chm_type ==
			    VMBUS_CHANMSG_TYPE_CHREQUEST)
				t->offer_frames = t->offer_bytes = 0;
#endif
			return (0);
		}
		if ((uint16_t)status != HYPERCALL_INSUFFICIENT_BUFFERS)
			return (EIO);
		if (t->poll != NULL)
			t->poll(t->arg);
	}
#undef HC_RETRY_MAX
	return (EAGAIN);
}

#ifdef HV_BOOT_CONTACT
/* Preserve the reason for a failed receive before the connection code
 * reduces ambiguous responses to EISCONN. Never consume a different SINT. */
static void
trace_reply(struct vmbus_transport *t, const struct vmbus_message *copy,
    int error)
{
	const volatile struct vmbus_message *page = t->msg.vaddr;
	uint64_t elapsed;
	unsigned i, slots = 0, inner = 0;
	unsigned expected = VMBUS_CHANMSG_TYPE_CONNECT_RESP;

	if (copy != NULL && !error)
		inner = ((const struct vmbus_chanmsg_hdr *)copy->msg_data)->chm_type;
	/* Avoid console output between individual offers and during a drain. */
	if (t->unloading) {
		expected = VMBUS_CHANMSG_TYPE_DISCONNECT_RESP;
		if (!error && (inner == VMBUS_CHANMSG_TYPE_CHOFFER ||
		    inner == VMBUS_CHANMSG_TYPE_CHOFFER_DONE ||
		    inner == VMBUS_CHANMSG_TYPE_CONNECT_RESP))
			return;
	} else if (t->owner && t->owner->pending.bus == t->owner) {
		/* GPADL continuations share the original transaction identity. */
		expected = t->owner->pending.expected;
	} else if (t->version) {
		expected = VMBUS_CHANMSG_TYPE_CHOFFER_DONE;
		if (!error && inner == VMBUS_CHANMSG_TYPE_CHOFFER) {
			t->offer_frames++;
			t->offer_bytes = copy->msg_dsize;
			return;
		}
	}
	elapsed = t->reply_timed ? HV_VMBUS_RDMSR(MSR_HV_TIME_REF_COUNT) - t->reply_start : 0;
	for (i = 0; i < 16; ++i)
		if (page[i].msg_type != HYPERV_MSGTYPE_NONE)
			slots |= 1U << i;
	HV_TRACE(RECEIVE, expected, error, slots);
	HV_TRACE(WAIT, t->reply_polls, t->reply_timed, elapsed / 10);
	if (copy != NULL)
		HV_TRACE(FRAME, copy->msg_type, copy->msg_dsize, inner);
	if (!error && inner == expected && inner == VMBUS_CHANMSG_TYPE_GPADL_CONNRESP &&
	    copy->msg_dsize == sizeof(struct vmbus_chanmsg_gpadl_connresp)) {
		const struct vmbus_chanmsg_gpadl_connresp *r = (const void *)copy->msg_data;
		HV_TRACE(CONTROL, inner, r->chm_status, r->chm_chanid == t->owner->pending.chanid &&
		    r->chm_gpadl == t->owner->pending.id);
	}
	if (!error && inner == expected && inner == VMBUS_CHANMSG_TYPE_CHOPEN_RESP &&
	    copy->msg_dsize == sizeof(struct vmbus_chanmsg_chopen_resp)) {
		const struct vmbus_chanmsg_chopen_resp *r = (const void *)copy->msg_data;
		HV_TRACE(CONTROL, inner, r->chm_status, r->chm_chanid == t->owner->pending.chanid &&
		    r->chm_openid == t->owner->pending.id);
	}
}
#endif

/* vmbus_msg_task, one message at a time. The host owns a slot again as
 * soon as msg_type is cleared. Check the live pending flag after mb(). */
static int
vmbus_receive_message(void *arg, struct vmbus_message *copy)
{
	struct vmbus_transport *t = arg;
	volatile struct vmbus_message *msg = t->msg.vaddr;
#ifndef HV_BOOT_CONTACT
	unsigned left = t->polls;
#endif
	int error = 0;

	msg += VMBUS_SINT_MESSAGE;
#ifdef HV_BOOT_CONTACT
	/* A stream of immediately pending offers also consumes wall time. */
	if (t->reply_timed && HV_VMBUS_RDMSR(MSR_HV_TIME_REF_COUNT) -
	    t->reply_start >= REPLY_TICKS) {
		trace_reply(t, NULL, ETIMEDOUT);
		return (ETIMEDOUT);
	}
#endif
	while (msg->msg_type == HYPERV_MSGTYPE_NONE) {
#ifdef HV_BOOT_CONTACT
		/* Check the clock in batches and keep the hard iteration limit
		 * even if the reference clock stops advancing. */
		if (t->reply_polls >= t->polls || (t->reply_timed && !(t->reply_polls & 31) &&
		    HV_VMBUS_RDMSR(MSR_HV_TIME_REF_COUNT) - t->reply_start >= REPLY_TICKS)) {
			trace_reply(t, NULL, ETIMEDOUT);
			return (ETIMEDOUT);
		}
		t->reply_polls++;
#else
		if (left-- == 0)
			return (ETIMEDOUT);
#endif
		vmbus_intr_wait(t, VMBUS_INTR_MESSAGE);
	}
	if (t->intr != NULL)
		vmbus_clear_bits(&t->intr->pending, VMBUS_INTR_MESSAGE);
	mb();
	*copy = *msg;
	mb();
	msg->msg_type = HYPERV_MSGTYPE_NONE;
	mb();
	if (msg->msg_flags & VMBUS_MSGFLAG_PENDING)
		t->eom(t->arg);

	if (copy->msg_type != HYPERV_MSGTYPE_CHANNEL ||
	    copy->msg_dsize < sizeof(struct vmbus_chanmsg_hdr) ||
	    copy->msg_dsize > VMBUS_MSG_DSIZE_MAX)
		error = EIO;
#ifdef HV_BOOT_CONTACT
	trace_reply(t, copy, error);
#endif
	return (error);
}

/* The ring indices have already been published when this callback runs.
 * A failed notification must not invite the sender to resend the packet. */
static void
vmbus_signal(struct vmbus_channel *chan)
{
	struct vmbus_transport *t = chan->ch_vmbus->arg;
	uint32_t *evtflags = t->shared.vaddr;
	struct vmbus_mnf *mnf2 = t->mnf2.vaddr;
	struct hyperv_mon_param *monprm;
	uint64_t status;
	unsigned trigger;

	chan->ch_signal_error = 0;
	evtflags += VMBUS_PAGE_SIZE / 2 / sizeof(*evtflags);
	vmbus_set_bits(&evtflags[chan->ch_id / 32], 1U << (chan->ch_id % 32));
	if (chan->ch_has_mnf) {
		trigger = chan->ch_montrig / VMBUS_MONTRIG_LEN;
		vmbus_set_bits(&mnf2->mnf_trigs[trigger].mt_pending,
		    1U << (chan->ch_montrig % VMBUS_MONTRIG_LEN));
	} else {
		monprm = t->input.vaddr;
		memset(monprm, 0, sizeof(*monprm));
		monprm->mp_connid = chan->ch_connid;
		mb();
		status = t->hypercall(t->arg, HYPERCALL_SIGNAL_EVENT, t->input.paddr);
		if ((uint16_t)status != HYPERCALL_STATUS_SUCCESS)
			chan->ch_signal_error = EIO;
	}
}

/* StorVSC hs_wait. Event flags can coalesce, arrive late or be suppressed.
 * Check the ring on every pass, clearing only this channel's event bit. */
int
vmbus_transport_wait(void *channel)
{
	return (vmbus_transport_wait_io(channel, NULL, NULL));
}

int
vmbus_transport_wait_io(void *channel, bool (*cancelled)(void *), void *arg)
{
	struct vmbus_channel *chan = channel;
	struct vmbus_transport *t;
	volatile uint32_t *flags;
	unsigned left;
	uint32_t mask;
#ifdef HV_BOOT_CONTACT
	uint64_t start;
#endif

	if (chan == NULL || !chan->ch_opened || chan->ch_vmbus == NULL ||
	    chan->ch_vmbus->signal != vmbus_signal || chan->ch_vmbus->primary != chan)
		return (EINVAL);
	t = chan->ch_vmbus->arg;
#ifdef HV_BOOT_CONTACT
	/* Bound each initialization completion even if EOM polls are slow. */
	start = t->reply_timed && !t->data.active ? HV_VMBUS_RDMSR(MSR_HV_TIME_REF_COUNT) : 0;
#endif
	flags = (uint32_t *)t->event.vaddr +
	    VMBUS_SINT_MESSAGE * VMBUS_EVTFLAGS_SIZE / sizeof(*flags) + chan->ch_id / 32;
	mask = 1U << (chan->ch_id % 32);
	left = t->polls;
	for (;;) {
		if (*flags & mask) {
#ifdef HV_BOOT_CONTACT
			if (t->data.active)
				t->data.event = true;
#endif
			vmbus_clear_bits(flags, mask);
		}
		if (!vmbus_rxbr_empty(&chan->ch_rxbr)) {
			if (t->intr != NULL)
				vmbus_clear_bits(&t->intr->pending, VMBUS_INTR_CHANNEL);
			return (0);
		}
		/* Consume an available completion before honoring a racing
		 * cancellation. The caller still owns the posted command. */
		if (cancelled && cancelled(arg))
			return (EINTR);
		if (chan->ch_signal_error != 0)
			return (chan->ch_signal_error);
#ifdef HV_BOOT_CONTACT
		if (t->data.active) {
			if (t->data.timed && (!(t->data.polls & 31) || t->data.polls >= t->data.limit))
				t->data.elapsed = HV_VMBUS_RDMSR(MSR_HV_TIME_REF_COUNT) - t->data.start;
			if (t->data.elapsed >= t->data.ticks || t->data.polls >= t->data.limit) {
				t->data.stop = t->data.elapsed >= t->data.ticks ? 1 : 2;
				t->data.tx_empty = vmbus_txbr_empty(&chan->ch_txbr);
				return (ETIMEDOUT);
			}
			t->data.polls++;
			vmbus_intr_wait(t, VMBUS_INTR_CHANNEL);
			continue;
		}
		if (t->reply_timed && !((t->polls - left) & 31) &&
		    HV_VMBUS_RDMSR(MSR_HV_TIME_REF_COUNT) - start >= REPLY_TICKS)
			return (ETIMEDOUT);
#endif
		if (left-- == 0)
			return (ETIMEDOUT);
		vmbus_intr_wait(t, VMBUS_INTR_CHANNEL);
	}
}

static int
vmbus_connect(struct vmbus_transport *t, uint32_t version)
{
	struct vmbus_chanmsg_connect request = { 0 }, *req = &request;
	const struct vmbus_chanmsg_connect_resp *resp;
	struct vmbus_message msg;
	int error;

	req->chm_hdr.chm_type = VMBUS_CHANMSG_TYPE_CONNECT;
	req->chm_ver = version;
	req->chm_evtflags = t->shared.paddr;
	req->chm_mnf1 = t->mnf1.paddr;
	req->chm_mnf2 = t->mnf2.paddr;

	error = vmbus_post(t, req, sizeof(*req));
	if (error)
		return (error);

	/* Once posted, only an explicit rejection permits version fallback. */
	error = vmbus_receive_message(t, &msg);
	resp = (const struct vmbus_chanmsg_connect_resp *)msg.msg_data;
#ifdef HV_BOOT_CONTACT
	if (!error && msg.msg_dsize >= sizeof(*resp) &&
	    resp->chm_hdr.chm_type == VMBUS_CHANMSG_TYPE_CONNECT_RESP)
		HV_TRACE(VERSION, version, msg.msg_dsize, resp->chm_done);
#endif
	if (error || msg.msg_dsize < sizeof(*resp) ||
	    resp->chm_hdr.chm_type != VMBUS_CHANMSG_TYPE_CONNECT_RESP ||
	    resp->chm_done > 1)
		return (EISCONN);
	return (resp->chm_done ? 0 : EOPNOTSUPP);
}

static bool
vmbus_valid_pages(struct vmbus_transport *t)
{
	const struct hyperv_dma *pages[] = {
		&t->msg, &t->event, &t->shared, &t->mnf1, &t->mnf2, &t->input
	};
	uintptr_t va, prev;
	unsigned i, j;

	for (i = 0; i < sizeof(pages) / sizeof(pages[0]); i++) {
		va = (uintptr_t)pages[i]->vaddr;
		if (va == 0 || (va & 7) != 0 || pages[i]->size < VMBUS_PAGE_SIZE ||
		    (pages[i]->paddr & VMBUS_PAGE_MASK) != 0)
			return (false);
		for (j = 0; j < i; j++) {
			prev = (uintptr_t)pages[j]->vaddr;
			if (pages[i]->paddr == pages[j]->paddr ||
			    (va > prev ? va - prev : prev - va) < VMBUS_PAGE_SIZE)
				return (false);
		}
	}
	return (true);
}

static void
vmbus_channel_ready(struct vmbus_channel *chan)
{
	struct vmbus_transport *t = chan->ch_vmbus->arg;

	if (t->intr != NULL)
		vmbus_handle_intr(t->intr);
}

int
vmbus_transport_connect(struct vmbus_softc *sc, struct vmbus_transport *t)
{
	unsigned i;
	int error;

	if (sc == NULL || t == NULL || t->hypercall == NULL || t->eom == NULL ||
	    t->polls == 0 || !vmbus_valid_pages(t) ||
	    (t->intr != NULL && !atomic_load_acq_32(&t->intr->enabled)))
		return (EINVAL);
	if (sc->arg != NULL || sc->post != NULL || sc->receive != NULL ||
	    sc->signal != NULL || sc->opened != NULL || sc->primary != NULL ||
	    sc->pending.bus != NULL ||
	    t->owner != NULL)
		return (EBUSY);

	for (i = 0; i < sizeof(vmbus_version) / sizeof(vmbus_version[0]); ++i) {
		error = vmbus_connect(t, vmbus_version[i]);
		if (error == EOPNOTSUPP)
			continue;
		if (error && error != EISCONN)
			return (error);
		t->owner = sc;
		sc->arg = t;
		sc->signal = vmbus_signal;
		sc->opened = vmbus_channel_ready;
		if (error == EISCONN)
			return (error);
		t->version = vmbus_version[i];
		sc->post = vmbus_post;
		sc->receive = vmbus_receive_message;
		return (0);
	}
	return (EOPNOTSUPP);
}

int
vmbus_transport_disconnect(struct vmbus_softc *sc)
{
	struct vmbus_chanmsg_disconnect req = { 0 };
	const struct vmbus_chanmsg_hdr *hdr;
	struct vmbus_transport *t;
	struct vmbus_message msg;
	int error;
#ifdef HV_BOOT_CONTACT
	unsigned drained = 0;
#endif

	if (sc == NULL || sc->signal != vmbus_signal || sc->arg == NULL)
		return (EINVAL);
	if (sc->primary != NULL || sc->pending.bus != NULL)
		return (EBUSY);
	t = sc->arg;
	if (t->owner != sc)
		return (EINVAL);
	sc->post = NULL;
	sc->receive = NULL;
	if (!t->unloading) {
		req.chm_hdr.chm_type = VMBUS_CHANMSG_TYPE_DISCONNECT;
		error = vmbus_post(t, &req, sizeof(req));
		if (error)
			return (EISCONN);
		t->unloading = true;
#ifdef HV_BOOT_CONTACT
	} else {
		begin_replies(t);
#endif
	}

	/* Win8.1+ UNLOAD_RESPONSE confirms the host released the pages.
	 * A retry waits for the original reply without posting a second UNLOAD. */
#ifdef HV_BOOT_CONTACT
	/* A late CONNECT or an unfinished offer stream can precede the ACK.
	 * Drain only known frames under the same time and iteration limits. */
	for (;;) {
		error = vmbus_receive_message(t, &msg);
		hdr = (const struct vmbus_chanmsg_hdr *)msg.msg_data;
		if (error || drained >= VMBUS_CHAN_MAX ||
		    (hdr->chm_type != VMBUS_CHANMSG_TYPE_CONNECT_RESP &&
		    hdr->chm_type != VMBUS_CHANMSG_TYPE_CHOFFER &&
		    hdr->chm_type != VMBUS_CHANMSG_TYPE_CHOFFER_DONE))
			break;
		drained++;
	}
	if (drained)
		HV_TRACE(DRAIN, drained, 0, 0);
	if (error || msg.msg_dsize != sizeof(*hdr))
		return (EISCONN);
#else
	error = vmbus_receive_message(t, &msg);
	hdr = (const struct vmbus_chanmsg_hdr *)msg.msg_data;
#endif
	if (error || hdr->chm_type != VMBUS_CHANMSG_TYPE_DISCONNECT_RESP)
		return (EISCONN);

	t->unloading = false;
	t->owner = NULL;
	t->version = 0;
	sc->signal = NULL;
	sc->opened = NULL;
	sc->arg = NULL;
	return (0);
}
