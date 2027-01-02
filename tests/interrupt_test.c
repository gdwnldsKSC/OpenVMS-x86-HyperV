/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 *
 * A user-mode OpenVMS AST drives the bound handler. The SINT2 pages,
 * vector registration and host ring are local to this test.
 */
#include <ssdef.h>
#include <starlet.h>
#include "channel_peer.h"
#include "vmbus_intr.h"

struct test_vector {
	void (*handler)(void *);
	void *arg;
	unsigned vector, waits, callbacks, polls;
	volatile unsigned deliveries, wakes, in_ast, wrong_context;
	bool stall_once;
	int bind_error, unbind_error;
};

static struct test_vector vector;

static int
bind_vector(void *arg, void (*handler)(void *), void *cookie, unsigned *number)
{
	struct test_vector *v = arg;

	CHECK(v->handler == NULL);
	if (v->bind_error)
		return (v->bind_error);
	v->handler = handler;
	v->arg = cookie;
	*number = v->vector;
	return (0);
}

static int
unbind_vector(void *arg, unsigned number)
{
	struct test_vector *v = arg;

	CHECK(number == v->vector && v->handler != NULL);
	if (v->unbind_error)
		return (v->unbind_error);
	v->handler = NULL;
	v->arg = NULL;
	return (0);
}

static void
notify_worker(void *arg)
{
	struct test_vector *v = arg;

	if (!v->in_ast)
		v->wrong_context++;
	v->wakes++;
}

static void
interrupt_ast(uint64_t unused)
{
	(void)unused;
	vector.in_ast = 1;
	vector.handler(vector.arg);
	vector.in_ast = 0;
	vector.deliveries++;
}

/* Queue while inhibited, then restore AST delivery before checking results.
 * No sleep, timer or unbounded wait if delivery fails. */
static void
deliver(void)
{
	unsigned before = vector.deliveries;
	int status, deferred, enabled;

	CHECK(vector.handler != NULL);
	CHECK(sys$setast(0) == SS$_WASSET);
	status = sys$dclast(interrupt_ast, 0, 0);
	deferred = vector.deliveries == before;
	enabled = sys$setast(1);
	CHECK((status & 1) && deferred && enabled == SS$_WASCLR);
	CHECK(vector.deliveries == before + 1 && !vector.wrong_context);
}

static void
wait_worker(void *arg, volatile uint32_t *pending, uint32_t bit)
{
	struct test_vector *v = arg;

	v->waits++;
	if (!(atomic_load_acq_32(pending) & bit))
		deliver();
}

static void
poll_worker(void *arg)
{
	struct test_vector *v = arg;

	v->polls++;
}

static void
drain(struct vmbus_channel *ch, void *arg)
{
	struct test_vector *v = arg;
	uint64_t data;
	boolean_t signal;

	if (v->in_ast) {
		v->wrong_context++;
		return;
	}
	CHECK(ch->ch_rxbr.rxbr_imask == 1);
	if (v->stall_once) {
		v->stall_once = false;
		return;
	}
	CHECK(vmbus_rxbr_read(&ch->ch_rxbr, &data, sizeof(data), 0, &signal) == 0);
	CHECK(data == 0x12345678);
	v->callbacks++;
}

int
main(void)
{
	static const struct vmbus_intr_ops ops = {
		bind_vector, unbind_vector, notify_worker, wait_worker, false
	};
	static uint64_t messages[FRAME / 8], events[FRAME / 8], ring[2 * FRAME / 8];
	struct vmbus_transport t = { 0 };
	struct vmbus_intr intr = { 0 };
	struct vmbus_softc sc = { 0 };
	struct vmbus_channel ch = { 0 };
	struct vmbus_txbr tx;
	volatile uint32_t *flags = (uint32_t *)events + (512 + 4) / 4;
	volatile uint32_t *last = (uint32_t *)events + (512 + 252) / 4;
	volatile uint32_t *slot = (uint32_t *)messages + 512 / 4;
	uint64_t data = 0x12345678;
	struct iovec iov;
	boolean_t signal;

	t.msg.vaddr = messages;
	t.event.vaddr = events;
	t.msg.size = t.event.size = FRAME;
	t.arg = &vector;
	t.poll = poll_worker;
	vector.bind_error = EIO;
	CHECK(vmbus_intr_setup(&intr, &t, &ops, &vector) == EIO);
	CHECK(t.intr == NULL && intr.transport == NULL && vector.handler == NULL);
	vector.bind_error = 0;
	vector.vector = 31;
	CHECK(vmbus_intr_setup(&intr, &t, &ops, &vector) == EINVAL);
	CHECK(t.intr == NULL && vector.handler == NULL);
	vector.vector = 0xb1;
	CHECK(vmbus_intr_setup(&intr, &t, &ops, &vector) == 0);
	CHECK(intr.vector == 0xb1 && intr.enabled && t.intr == &intr);
	CHECK(vmbus_intr_setup(&intr, &t, &ops, &vector) == EBUSY);

	t.owner = &sc;
	sc.primary = &ch;
	sc.event_id = ch.ch_id = 63;
	ch.ch_opened = true;
	ch.ch_cb = drain;
	ch.ch_cbarg = &vector;
	vmbus_rxbr_init(&ch.ch_rxbr);
	vmbus_txbr_init(&tx);
	vmbus_rxbr_setup(&ch.ch_rxbr, ring, sizeof(ring));
	vmbus_txbr_setup(&tx, ring, sizeof(ring));

	/* A neighbor bit alone is spurious. Preserve it throughout. */
	*flags = 4;
	deliver();
	CHECK(*flags == 4 && intr.pending == 0 && vector.wakes == 0);
	iov.iov_base = (char *)&data;
	iov.iov_len = sizeof(data);
	CHECK(vmbus_txbr_write(&tx, &iov, 1, &signal) == 0 && signal);
	/* The second packet has no separate edge. One wake must drain both. */
	CHECK(vmbus_txbr_write(&tx, &iov, 1, &signal) == 0 && !signal);
	*slot = 1;
	*flags |= 0x80000000U;
	vmbus_intr_wait(&t, VMBUS_INTR_CHANNEL);
	CHECK(vector.waits == 1 && vector.wakes == 1 && vector.callbacks == 0);
	CHECK(intr.pending == (VMBUS_INTR_CHANNEL | VMBUS_INTR_MESSAGE));
	CHECK(*flags == 4 && *slot == 1 && !vmbus_rxbr_empty(&ch.ch_rxbr));

	/* A repeated interrupt coalesces. The worker alone consumes the slot
	 * and drains the ring after returning from the AST. */
	*flags |= 0x80000000U;
	deliver();
	CHECK(vector.wakes == 1 && *flags == 4 && *slot == 1);
	vmbus_intr_wait(&t, VMBUS_INTR_MESSAGE);
	CHECK(vector.waits == 1 && intr.pending == VMBUS_INTR_CHANNEL);
	*slot = 0;
	vmbus_intr_dispatch(&intr);
	CHECK(vector.callbacks == 2 && vmbus_rxbr_empty(&ch.ch_rxbr));
	vmbus_intr_dispatch(&intr);
	CHECK(intr.pending == 0 && !vector.wrong_context);
	/* Channel 2047 ends SINT2. Channel 2048 must not consume SINT3. */
	sc.event_id = ch.ch_id = 2047;
	last[0] = 0x80000004U;
	last[1] = 0x80000001U;
	deliver();
	CHECK(last[0] == 4 && last[1] == 0x80000001U && *flags == 4);
	vmbus_intr_dispatch(&intr);
	CHECK(vector.callbacks == 2 && vector.wakes == 2 && intr.pending == 0);
	sc.event_id = 2048;
	deliver();
	CHECK(last[1] == 0x80000001U && !intr.pending && vector.wakes == 2);

	/* Stall just once so a broken drain loop fails instead of spinning. */
	sc.event_id = ch.ch_id = 63;
	CHECK(vmbus_txbr_write(&tx, &iov, 1, &signal) == 0 && signal);
	vector.stall_once = true;
	*flags |= 0x80000000U;
	deliver();
	vmbus_intr_dispatch(&intr);
	CHECK(!vector.stall_once && vector.callbacks == 2 && !intr.pending);
	CHECK(!ch.ch_rxbr.rxbr_imask && !vmbus_rxbr_empty(&ch.ch_rxbr));
	*flags |= 0x80000000U;
	deliver();
	vmbus_intr_dispatch(&intr);
	CHECK(vector.callbacks == 3 && vector.wakes == 4 && *flags == 4);
	CHECK(!intr.pending && !ch.ch_rxbr.rxbr_imask && vmbus_rxbr_empty(&ch.ch_rxbr));
	puts("PASS  VMBus stalled callback unmasks the ring and resumes on a new event");

	CHECK(vmbus_intr_teardown(&intr) == EBUSY && intr.enabled);
	sc.event_id = 0;
	*flags |= 0x80000000U;
	deliver();
	CHECK(*flags == 0x80000004U && vector.wakes == 4);
	t.owner = NULL;
	vector.unbind_error = EIO;
	CHECK(vmbus_intr_teardown(&intr) == EISCONN);
	CHECK(!intr.enabled && t.intr == &intr && vector.handler != NULL);
	*slot = 1;
	deliver();
	vmbus_intr_dispatch(&intr);
	CHECK(intr.pending == 0 && vector.wakes == 4 && vector.callbacks == 3);
	vmbus_intr_wait(&t, VMBUS_INTR_CHANNEL);
	CHECK(vector.polls == 1 && vector.waits == 1);
	vector.unbind_error = 0;
	CHECK(vmbus_intr_teardown(&intr) == 0);
	CHECK(t.intr == NULL && intr.transport == NULL && vector.handler == NULL);
	vmbus_txbr_deinit(&tx);
	vmbus_rxbr_deinit(&ch.ch_rxbr);
	puts("PASS  OpenVMS AST delivery, SINT2 coalescing, deferred drain and teardown retry");
	return (EXIT_SUCCESS);
}
