/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 *
 * Drive the VMBus transport through its hypercall and SynIC page boundary.
 * Synthetic GPAs are above 4 GiB. No privileged instructions in this peer.
 */
#include "channel_peer.h"
#include "vmbus_intr.h"

struct transport_peer {
	struct peer control;
	struct vmbus_transport t;
	struct vmbus_intr intr;
	void (*handler)(void *);
	unsigned wakes;
	uint64_t pages[6][FRAME / 8];
	unsigned target, contacts, attempts, unloads, polls, eoms, signals;
	unsigned monitor, transient;
	bool lost_contact, bad_contact, lost_unload, fail_unload, fail_signal;
};

static int
bind_vector(void *arg, void (*handler)(void *), void *cookie, unsigned *vector)
{
	struct transport_peer *host = arg;

	CHECK(cookie == &host->intr);
	host->handler = handler;
	*vector = 0x91;
	return (0);
}

static int
unbind_vector(void *arg, unsigned vector)
{
	struct transport_peer *host = arg;

	CHECK(vector == 0x91 && host->handler != NULL);
	host->handler = NULL;
	return (0);
}

static void
notify(void *arg)
{
	((struct transport_peer *)arg)->wakes++;
}

static const struct vmbus_intr_ops ops = { bind_vector, unbind_vector, notify, NULL, true };

static void
inject(struct transport_peer *host)
{
	if (host->handler != NULL)
		host->handler(&host->intr);
}

static void
publish(struct transport_peer *host)
{
	struct vmbus_message msg = { 0 };
	uint8_t *slot = (uint8_t *)host->pages[0] + 512;

	CHECK(word(slot) == 0);
	CHECK(receive_message(&host->control, &msg) == 0);
	if (word(msg.msg_data) == 1 && host->monitor != 0) {
		msg.msg_data[188] = host->monitor;
		msg.msg_data[189] = 1;
	}
	/* Deliver a channel event together with the host's OPEN reply. */
	if (word(msg.msg_data) == 6 && host->handler != NULL)
		put((uint8_t *)host->pages[1] + 516, 0x21);
	memcpy(slot + 16, msg.msg_data, msg.msg_dsize);
	slot[4] = msg.msg_dsize;
	slot[5] = host->control.reply != 0;
	put(slot, 1);
	inject(host);
}

static void
poll_peer(void *arg)
{
	struct transport_peer *host = arg;

	host->polls++;
	if (host->control.reply != 0)
		publish(host);
}

static void
end_message(void *arg)
{
	struct transport_peer *host = arg;

	/* Refill the released slot immediately, before receive returns. */
	CHECK(host->control.reply == 1);
	host->eoms++;
	publish(host);
}

static void
response(struct transport_peer *host, unsigned type, unsigned size)
{
	uint8_t *slot = (uint8_t *)host->pages[0] + 512;

	CHECK(word(slot) == 0);
	memset(slot, 0, 256);
	put(slot + 16, type);
	slot[4] = size;
	put(slot, 1);
	inject(host);
}

static uint64_t
hypercall(void *arg, uint64_t code, uint64_t input)
{
	static const uint32_t versions[] = { 0x40000, 0x30000 };
	struct transport_peer *host = arg;
	uint8_t *p = (uint8_t *)host->pages[5];
	uint8_t *slot = (uint8_t *)host->pages[0] + 512;
	uint64_t gpa;
	unsigned i, length;

	CHECK(input == host->t.input.paddr);
	if (code == 0x5d) {
		CHECK(word(p) == 0x123 && word(p + 4) == 0);
		CHECK(word((uint8_t *)host->pages[2] + 2052) == 0x22);
		host->signals++;
		return host->fail_signal ? 5 : 0;
	}
	CHECK(code == 0x5c && word(p) == 1 && word(p + 4) == 0);
	CHECK(word(p + 8) == 1);
	length = word(p + 12);
	CHECK(length >= 8 && length <= 240);
	p += 16;
	CHECK(word(p + 4) == 0);
	for (i = length; i < 240; ++i)
		CHECK(p[i] == 0);
	if (host->attempts++ < host->transient) {
		/* Force the next post to rebuild the header, payload and padding. */
		memset(host->pages[5], 0xff, 256);
		return 0x13;
	}
	switch (word(p)) {
	case 14: /* INITIATE_CONTACT */
		CHECK(length == 40 && word(p + 12) == 0);
		CHECK(host->contacts < 2 && word(p + 8) == versions[host->contacts]);
		host->contacts++;
		for (i = 0; i < 3; ++i) {
			memcpy(&gpa, p + 16 + i * 8, sizeof(gpa));
			CHECK(gpa == (base_pfn + 10 + i * 3) * FRAME);
		}
		if (!host->lost_contact) {
			response(host, 15, host->bad_contact ? 8 : 16);
			slot[24] = word(p + 8) == host->target;
		}
		break;
	case 16: /* UNLOAD */
		CHECK(length == 8);
		host->unloads++;
		if (host->fail_unload)
			return 6;
		if (!host->lost_unload)
			response(host, 17, 8);
		break;
	default:
		CHECK(post_message(&host->control, p, length) == 0);
	}
	return 0;
}

static void
setup(struct transport_peer *host)
{
	struct vmbus_transport *t = &host->t;
	struct hyperv_dma *pages[] = {
		&t->msg, &t->event, &t->shared, &t->mnf1, &t->mnf2, &t->input
	};
	unsigned i;

	memset(host, 0, sizeof(*host));
	for (i = 0; i < 6; ++i) {
		pages[i]->vaddr = host->pages[i];
		pages[i]->paddr = (base_pfn + 4 + i * 3) * FRAME;
		pages[i]->size = FRAME;
	}
	t->hypercall = hypercall;
	t->eom = end_message;
	t->poll = poll_peer;
	t->polls = 4;
	t->arg = host;
	host->target = 0x40000;
	host->control.pages = 4;
}

static bool
cancel_wait(void *arg)
{
	unsigned *calls = arg;

	return (++*calls >= 2);
}

static void
exchange(struct transport_peer *host, unsigned monitor)
{
	struct vmbus_softc sc = { 0 };
	struct vmbus_channel ch = { 0 };
	struct vmbus_chan_br rings = { 0 };
	struct vmbus_txbr tx;
	struct iovec iov;
	uint8_t packet[24] = { 0 }, bytes[8] = { 0 };
	uint8_t *flags = (uint8_t *)host->pages[1] + 516;
	uint8_t *shared = (uint8_t *)host->pages[2] + 2052;
	uint8_t *trigger = (uint8_t *)host->pages[4] + 32;
	uint64_t id;
	boolean_t signal;
	unsigned checks = 0;
	int length = sizeof(bytes);

	setup(host);
	if (monitor) {
		host->t.hypercall = NULL;
		CHECK(vmbus_intr_setup(&host->intr, &host->t, &ops, host) == 0);
		host->t.hypercall = hypercall;
	}
	host->monitor = monitor;
	host->target = 0x30000;
	host->transient = 2;
	CHECK(vmbus_transport_connect(&sc, &host->t) == 0);
	CHECK(host->contacts == 2 && host->attempts == 4 && host->t.version == 0x30000);
	CHECK(vmbus_transport_connect(&sc, &host->t) == EBUSY);
	CHECK(vmbus_scan(&sc, &storage, &ch) == 0 && host->eoms == 3);
	CHECK(ch.ch_id == RELID && ch.ch_connid == 0x123);
	if (monitor)
		CHECK(host->wakes > 0 && host->intr.pending == 0);
	CHECK(vmbus_transport_disconnect(&sc) == EBUSY);
	ch.ch_vcpuid = VP;
	rings.cbr = malloc(4 * FRAME);
	CHECK(rings.cbr != NULL);
	rings.cbr_paddr = base_pfn * FRAME;
	rings.cbr_txsz = rings.cbr_rxsz = 2 * FRAME;
	CHECK(vmbus_chan_open_br(&ch, &rings, NULL, 0, NULL, NULL) == EINVAL);
	CHECK(strcmp(host->control.trace, "Q") == 0);
	ch.ch_vcpuid = 0;
	CHECK(vmbus_chan_open_br(&ch, &rings, NULL, 0, NULL, NULL) == 0);
	if (monitor) {
		CHECK(word(flags) == 1 && host->intr.pending == VMBUS_INTR_CHANNEL);
		vmbus_intr_wait(&host->t, VMBUS_INTR_CHANNEL);
	}

	put(shared, 2);
	put(trigger, 4);
	CHECK(vmbus_chan_send(&ch, 6, 0, bytes, sizeof(bytes), 1) == 0);
	CHECK(word(shared) == 0x22 && host->signals == (monitor ? 0 : 1));
	CHECK(word(trigger) == (monitor ? 0x80000004 : 4));
	put(shared, 2);
	put(trigger, 4);
	put(flags, 0x21);
	CHECK(vmbus_transport_wait_io(&ch, cancel_wait, &checks) == EINTR);
	CHECK(checks == 2 && word(flags) == 1);
	CHECK(vmbus_transport_wait(&ch) == ETIMEDOUT && word(flags) == 1);

	/* Ring data without a new interrupt must still wake the caller. */
	vmbus_txbr_init(&tx);
	vmbus_txbr_setup(&tx, (uint8_t *)rings.cbr + 2 * FRAME, 2 * FRAME);
	put(packet, 0x0002000b);
	put(packet + 4, 3);
	put(packet + 8, 1);
	put(packet + 16, 0xabcdef);
	iov.iov_base = (char *)packet;
	iov.iov_len = sizeof(packet);
	CHECK(vmbus_txbr_write(&tx, &iov, 1, &signal) == 0);
	if (monitor) {
		put(flags, 0x21);
		inject(host);
		CHECK(word(flags) == 1 && host->intr.pending == VMBUS_INTR_CHANNEL);
	}
	vmbus_txbr_set_pending_snd_sz(&tx, FRAME - 32);
	CHECK(vmbus_transport_wait_io(&ch, cancel_wait, &checks) == 0 && checks == 2);
	CHECK(vmbus_transport_wait(&ch) == 0 && host->intr.pending == 0);
	host->fail_signal = true;
	CHECK(vmbus_chan_recv(&ch, bytes, &length, &id) == 0);
	CHECK(id == 1 && length == 8 && word(bytes) == 0xabcdef);
	CHECK(word(shared) == 0x22 && host->signals == (monitor ? 0 : 2));
	CHECK(word(trigger) == (monitor ? 0x80000004 : 4));
	if (!monitor)
		CHECK(vmbus_transport_wait(&ch) == EIO);
	vmbus_txbr_deinit(&tx);
	CHECK(vmbus_chan_close_direct(&ch) == 0);
	CHECK(vmbus_chan_free(&ch) == 0);
	free(rings.cbr);
	CHECK(strcmp(host->control.trace, "QGOCD") == 0);
	CHECK(vmbus_transport_disconnect(&sc) == 0);
	CHECK(host->unloads == 1 && sc.arg == NULL && host->t.owner == NULL);
	if (monitor) {
		host->t.hypercall = NULL;
		CHECK(vmbus_intr_teardown(&host->intr) == 0);
	}
}

static void
last_retry(struct transport_peer *host)
{
	struct vmbus_softc sc = { 0 };

	setup(host);
	host->transient = 19;
	CHECK(vmbus_transport_connect(&sc, &host->t) == 0);
	CHECK(host->attempts == 20 && host->polls == 19 && host->contacts == 1);
	CHECK(host->t.version == host->target && host->t.owner == &sc);
	CHECK(vmbus_transport_disconnect(&sc) == 0 && host->unloads == 1);
}

static void
failures(struct transport_peer *host)
{
	struct vmbus_softc sc = { 0 };
	struct vmbus_channel ch = { 0 };
	struct vmbus_transport *t = &host->t;

	setup(host);
	t->input.paddr++;
	CHECK(vmbus_transport_connect(&sc, t) == EINVAL);
	t->input.paddr = t->msg.paddr;
	CHECK(vmbus_transport_connect(&sc, t) == EINVAL);
	CHECK(host->attempts == 0);

	setup(host);
	host->transient = 100;
	CHECK(vmbus_transport_connect(&sc, t) == EAGAIN);
	CHECK(host->attempts == 20 && t->owner == NULL);
	setup(host);
	host->target = 0;
	CHECK(vmbus_transport_connect(&sc, t) == EOPNOTSUPP);
	CHECK(host->contacts == 2 && sc.arg == NULL);

	setup(host);
	host->bad_contact = true;
	CHECK(vmbus_transport_connect(&sc, t) == EISCONN);
	CHECK(host->contacts == 1 && sc.post == NULL && t->owner == &sc);
	CHECK(vmbus_transport_disconnect(&sc) == 0);

	setup(host);
	host->lost_contact = true;
	CHECK(vmbus_transport_connect(&sc, t) == EISCONN);
	CHECK(host->polls == t->polls && host->contacts == 1);
	host->fail_unload = true;
	CHECK(vmbus_transport_disconnect(&sc) == EISCONN);
	CHECK(sc.arg == t && !t->unloading);
	host->fail_unload = false;
	host->lost_unload = true;
	CHECK(vmbus_transport_disconnect(&sc) == EISCONN);
	CHECK(sc.arg == t && t->unloading);
	response(host, 17, 8);
	CHECK(vmbus_transport_disconnect(&sc) == 0 && host->unloads == 2);

	setup(host);
	host->monitor = 128;
	CHECK(vmbus_transport_connect(&sc, t) == 0);
	CHECK(vmbus_scan(&sc, &storage, &ch) == EINVAL && sc.primary == NULL);
	CHECK(vmbus_transport_disconnect(&sc) == 0);
}

int
main(void)
{
	static struct transport_peer host;

	exchange(&host, 0);
	puts("PASS  VMBus contact, SINT2 offers, EOM and signal events");
	exchange(&host, 127);
	puts("PASS  VMBus monitor triggers, event flags and ring polling");
	puts("PASS  interruptible storage wait and queued completion priority");
	last_retry(&host);
	puts("PASS  VMBus rebuilds the full POST_MESSAGE on the last retry");
	failures(&host);
	puts("PASS  VMBus contact errors, page ownership and unload retry");
	return EXIT_SUCCESS;
}
