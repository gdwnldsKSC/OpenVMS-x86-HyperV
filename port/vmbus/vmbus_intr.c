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
 * FreeBSD 14.3 vmbus.c and vmbus_chan.c, one channel on one VP.
 * The interrupt handler touches only wired flags and the SINT2 slot.
 * The serialized worker retains ownership of the rings, channel and EOM.
 */
#include "vmbus_intr.h"

static __inline uint32_t
vmbus_event_flags_proc(struct vmbus_softc *sc, volatile uint32_t *event_flags)
{
	uint32_t chid, mask;

	if (sc == NULL)
		return (0);
	chid = atomic_load_acq_32(&sc->event_id);
	if (chid == 0 || chid >= VMBUS_CHAN_MAX)
		return (0);

	/* FreeBSD swaps every word and dispatches all its channels. Only our
	 * bit belongs to this primary. Preserve neighboring channels' bits. */
	mask = 1U << (chid % 32);
	if ((event_flags[chid / 32] & mask) == 0)
		return (0);
	if (vmbus_clear_bits(&event_flags[chid / 32], mask) & mask)
		return (VMBUS_INTR_CHANNEL);
	return (0);
}

static __inline uint32_t
vmbus_handle_intr1(struct vmbus_transport *t)
{
	volatile struct vmbus_message *msg;
	volatile uint32_t *flags = t->event.vaddr;
	uint32_t work;

	/* As in FreeBSD, check channel events before management messages. */
	flags += VMBUS_SINT_MESSAGE * VMBUS_EVTFLAGS_SIZE / sizeof(*flags);
	work = vmbus_event_flags_proc(t->owner, flags);

	msg = (volatile struct vmbus_message *)t->msg.vaddr + VMBUS_SINT_MESSAGE;
	if (msg->msg_type != HYPERV_MSGTYPE_NONE)
		work |= VMBUS_INTR_MESSAGE;
	return (work);
}

void
vmbus_handle_intr(void *arg)
{
	struct vmbus_intr *intr = arg;
	uint32_t work, old;

	if (atomic_load_acq_32(&intr->enabled) == 0)
		return;
	work = vmbus_handle_intr1(intr->transport);
	if (work != 0) {
		old = __ATOMIC_OR_LONG(&intr->pending, work);
		if (work & ~old)
			intr->ops->notify(intr->arg);
	}
}

void
vmbus_intr_wait(struct vmbus_transport *t, uint32_t bit)
{
	struct vmbus_intr *intr = t->intr;

	if (intr != NULL && atomic_load_acq_32(&intr->enabled)) {
		if (vmbus_clear_bits(&intr->pending, bit) & bit)
			return;
		if (intr->ops->wait != NULL) {
			intr->ops->wait(intr->arg, &intr->pending, bit);
			return;
		}
	}
	if (t->poll != NULL)
		t->poll(t->arg);
}

/* FreeBSD vmbus_chan_task, masked and drained by the serialized worker.
 * A callback must consume data. Avoid spinning on a stalled consumer. */
static void
vmbus_chan_task(struct vmbus_channel *chan)
{
	vmbus_chan_callback_t cb = chan->ch_cb;
	void *cbarg = chan->ch_cbarg;

	vmbus_rxbr_intr_mask(&chan->ch_rxbr);
	for (;;) {
		uint32_t left, before = chan->ch_rxbr.rxbr_rindex;

		cb(chan, cbarg);

		left = vmbus_rxbr_intr_unmask(&chan->ch_rxbr);
		if (left == 0 || before == chan->ch_rxbr.rxbr_rindex)
			break;
		vmbus_rxbr_intr_mask(&chan->ch_rxbr);
	}
}

void
vmbus_intr_dispatch(struct vmbus_intr *intr)
{
	struct vmbus_softc *sc;
	struct vmbus_channel *chan;

	if (!atomic_load_acq_32(&intr->enabled) ||
	    !(vmbus_clear_bits(&intr->pending, VMBUS_INTR_CHANNEL) & VMBUS_INTR_CHANNEL))
		return;
	sc = intr->transport->owner;
	if (sc == NULL || sc->primary == NULL)
		return;
	chan = sc->primary;
	if (chan->ch_opened && chan->ch_cb != NULL &&
	    atomic_load_acq_32(&sc->event_id) == chan->ch_id &&
	    !vmbus_rxbr_empty(&chan->ch_rxbr))
		vmbus_chan_task(chan);
}

int
vmbus_intr_setup(struct vmbus_intr *intr, struct vmbus_transport *t,
    const struct vmbus_intr_ops *ops, void *arg)
{
	int error;

	if (intr == NULL || t == NULL || ops == NULL || ops->bind == NULL ||
	    ops->unbind == NULL || ops->notify == NULL ||
	    t->msg.vaddr == NULL || t->msg.size < VMBUS_PAGE_SIZE ||
	    t->event.vaddr == NULL || t->event.size < VMBUS_PAGE_SIZE ||
	    (((uintptr_t)t->msg.vaddr | (uintptr_t)t->event.vaddr) & 7) != 0)
		return (EINVAL);
	if (intr->transport != NULL || t->intr != NULL || t->owner != NULL ||
	    t->hypercall != NULL)
		return (EBUSY);

	intr->transport = t;
	intr->ops = ops;
	intr->arg = arg;
	/* Keep dispatch disabled until bind has published the vector. */
	error = ops->bind(arg, vmbus_handle_intr, intr, &intr->vector);
	if (error) {
		memset(intr, 0, sizeof(*intr));
		return (error);
	}
	t->intr = intr;
	if (intr->vector < 32 || intr->vector > 255)
		return (vmbus_intr_teardown(intr) == 0 ? EINVAL : EISCONN);
	atomic_store_rel_32(&intr->enabled, 1);
	return (0);
}

int
vmbus_intr_teardown(struct vmbus_intr *intr)
{
	struct vmbus_transport *t;

	if (intr == NULL || intr->transport == NULL)
		return (EINVAL);
	t = intr->transport;
	if (t->owner != NULL || t->hypercall != NULL)
		return (EBUSY);
	atomic_store_rel_32(&intr->enabled, 0);
	mb();
	if (intr->ops->unbind(intr->arg, intr->vector) != 0)
		return (EISCONN);
	t->intr = NULL;
	memset(intr, 0, sizeof(*intr));
	return (0);
}
