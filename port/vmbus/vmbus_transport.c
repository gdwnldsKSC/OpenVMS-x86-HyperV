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

/* OpenVMS bounded waits and timing for the primary storage channel. */
#include "vmbus_intr.h"
#ifdef HV_BOOT_CONTACT
#include "hyperv_machdep.h"
#include "vms_boot.h"
#define DVD_TICKS 1000000ULL	/* 100 ms, only for timed optical READ(10) */
#define DVD_MAX_POLLS 131072U

/* Keep one budget for the whole READ, including any interleaved bus
 * notifications. A frozen or unavailable counter cannot stall the fork. */
void
vmbus_read_begin(struct vmbus_transport *t, bool dvd)
{
	memset(&t->data, 0, sizeof(t->data));
	t->data.timed = t->reply_timed;
	t->data.ticks = dvd ? DVD_TICKS : VMBUS_REPLY_TICKS;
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
#endif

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
		    HV_VMBUS_RDMSR(MSR_HV_TIME_REF_COUNT) - start >= VMBUS_REPLY_TICKS)
			return (ETIMEDOUT);
#endif
		if (left-- == 0)
			return (ETIMEDOUT);
		vmbus_intr_wait(t, VMBUS_INTR_CHANNEL);
	}
}
