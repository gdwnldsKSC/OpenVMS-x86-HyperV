/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 *
 * One simulated primary channel. Decode posts by byte offset to avoid
 * reproducing a packing error in both the guest and its test peer.
 */
#include <stdlib.h>
#include "loopback.h"

#define CHECK(expr) do { \
	if (!(expr)) { \
		fprintf(stderr, "Channel test line %d failed  %s\n", __LINE__, #expr); \
		exit(EXIT_FAILURE); \
	} \
} while (0)

enum fault {
	OK, NO_PRIMARY, SHORT_OFFER, BAD_ID, SCAN_TIMEOUT,
	BAD_HANDLE, NEGATIVE_CONNECT, FAIL_CONTINUATION,
	NEGATIVE_OPEN, WRONG_CHANNEL, WRONG_OPEN_ID, SHORT_OPEN, LOST_OPEN,
	FAIL_CLOSE, WRONG_DISCONNECT, FAILED_ROLLBACK
};

enum { FRAME = 4096, RELID = 37, VP = 3, TX_PAGES = 2 };
static const uint64_t base_pfn = ((uint64_t)1 << 32) + 5;
static const struct hyperv_guid storage = {{
	0xd9, 0x63, 0x61, 0xba, 0xa1, 0x04, 0x29, 0x4d,
	0xb6, 0x05, 0x72, 0xe2, 0xff, 0xb1, 0xdc, 0x7f
}};
static const uint8_t user_data[] = { 7, 0, 9, 1, 2 };

struct peer {
	enum fault fault;
	unsigned pages, sent, offer, reply;
	uint32_t handle;
	char trace[32];
};

static uint32_t
word(const uint8_t *p)
{
	uint32_t value;

	memcpy(&value, p, sizeof(value));
	return value;
}

static void
put(uint8_t *p, uint32_t value)
{
	memcpy(p, &value, sizeof(value));
}

static int
post_message(void *arg, const void *data, size_t length)
{
	struct peer *host = arg;
	const uint8_t *p = data;
	unsigned n, limit, i;
	uint64_t pfn;
	size_t step = strlen(host->trace);

	CHECK(step + 1 < sizeof(host->trace) && host->reply == 0);
	CHECK(length >= 8 && length <= 240 && word(p + 4) == 0);
	switch (word(p)) {
	case 3: /* request offers */
		CHECK(length == 8);
		host->trace[step] = 'Q';
		host->reply = 1;
		host->offer = 0;
		return 0;
	case 8: /* one contiguous range */
		host->trace[step] = 'G';
		CHECK(length >= 28 && word(p + 8) == RELID);
		host->handle = word(p + 12);
		CHECK(host->handle != 0);
		CHECK(word(p + 16) == 0x10000 + 8 + 8 * host->pages);
		CHECK(word(p + 20) == FRAME * host->pages && word(p + 24) == 0);
		host->sent = 0;
		p += 28;
		length -= 28;
		limit = 26;
		break;
	case 9: /* continuation */
		host->trace[step] = 'S';
		CHECK(length >= 16 && word(p + 8) == 0);
		CHECK(word(p + 12) == host->handle && host->sent >= 26);
		if (host->fault == FAIL_CONTINUATION)
			return EIO;
		p += 16;
		length -= 16;
		limit = 28;
		break;
	case 5: /* open */
		host->trace[step] = 'O';
		CHECK(length == 148 && host->sent == host->pages);
		CHECK(word(p + 8) == RELID && word(p + 12) == RELID);
		CHECK(word(p + 16) == host->handle && word(p + 20) == VP);
		CHECK(word(p + 24) == TX_PAGES);
		CHECK(memcmp(p + 28, user_data, sizeof(user_data)) == 0);
		for (i = 28 + sizeof(user_data); i < length; i++)
			CHECK(p[i] == 0);
		host->reply = 6;
		return 0;
	case 7: /* close */
		host->trace[step] = 'C';
		CHECK(length == 12 && word(p + 8) == RELID);
		return host->fault == FAIL_CLOSE ? EIO : 0;
	case 11: /* disconnect */
		host->trace[step] = 'D';
		CHECK(length == 16 && word(p + 8) == RELID);
		CHECK(word(p + 12) == host->handle);
		host->reply = 12;
		return 0;
	default:
		CHECK(0);
		return EIO;
	}

	n = host->pages - host->sent;
	if (n > limit)
		n = limit;
	CHECK(n > 0 && length == n * 8);
	for (i = 0; i < n; ++i) {
		memcpy(&pfn, p + 8 * i, sizeof(pfn));
		CHECK(pfn == base_pfn + host->sent);
		++host->sent;
	}
	if (host->sent == host->pages)
		host->reply = 10;
	return 0;
}

static int
receive_message(void *arg, struct vmbus_message *msg)
{
	struct peer *host = arg;
	uint8_t *p = msg->msg_data;
	enum fault fault = host->fault;
	unsigned reply = host->reply;

	host->reply = 0;
	msg->msg_type = 1;
	msg->msg_dsize = 20;
	put(p, reply);
	switch (reply) {
	case 1:
		/* Unrelated device, matching subchannel, then primary. */
		if (++host->offer == 4) {
			if (fault == SCAN_TIMEOUT)
				return ETIMEDOUT;
			put(p, 4);
			msg->msg_dsize = 8;
			return 0;
		}
		host->reply = 1;
		msg->msg_dsize = fault == SHORT_OFFER ? 195 : 196;
		if (host->offer != 1 && fault != NO_PRIMARY)
			memcpy(p + 8, &storage, 16);
		p[24] = 0x5a;
		p[180] = (host->offer == 2);
		put(p + 184, fault == BAD_ID ? 2048 : RELID);
		put(p + 192, 0x123);
		return 0;
	case 10:
		put(p + 8, RELID);
		put(p + 12, host->handle + (fault == BAD_HANDLE));
		put(p + 16, fault == NEGATIVE_CONNECT);
		return 0;
	case 6:
		if (fault == LOST_OPEN)
			return ETIMEDOUT;
		if (fault == SHORT_OPEN)
			msg->msg_dsize = 16;
		put(p + 8, RELID + (fault == WRONG_CHANNEL));
		put(p + 12, RELID + (fault == WRONG_OPEN_ID));
		put(p + 16, fault == NEGATIVE_OPEN || fault == FAILED_ROLLBACK);
		return 0;
	case 12:
		if (fault == FAILED_ROLLBACK)
			return ETIMEDOUT;
		msg->msg_dsize = 12;
		put(p + 8, host->handle + (fault == WRONG_DISCONNECT));
		return 0;
	default:
		CHECK(0);
		return EIO;
	}
}

/* Exercise the rings installed by open_br, with the peer on the other end. */
static void
exchange(struct vmbus_channel *ch, const struct vmbus_chan_br *rings)
{
	struct vmbus_rxbr host_rx;
	struct vmbus_txbr host_tx;
	struct iovec iov;
	uint8_t packet[24];
	uint64_t request = 7, result, id;
	int length = sizeof(result);
	boolean_t signal;

	vmbus_rxbr_init(&host_rx);
	vmbus_txbr_init(&host_tx);
	vmbus_rxbr_setup(&host_rx, rings->cbr, rings->cbr_txsz);
	vmbus_txbr_setup(&host_tx, (uint8_t *)rings->cbr + rings->cbr_txsz,
	    rings->cbr_rxsz);

	CHECK(vmbus_chan_send(ch, VMBUS_CHANPKT_TYPE_INBAND,
	    VMBUS_CHANPKT_FLAG_RC, &request, sizeof(request), 42) == 0);
	CHECK(ch->tx_events == 1 && vmbus_rxbr_empty(&ch->ch_rxbr));
	CHECK(vmbus_rxbr_read(&host_rx, packet, sizeof(packet), 0, &signal) == 0);
	CHECK(word(packet) == 0x00020006 && word(packet + 4) == 0x00010003);
	CHECK(word(packet + 8) == 42 && word(packet + 16) == 7);

	/* Return an in-band completion on the other ring using the same ID. */
	put(packet, 0x0002000b);
	put(packet + 4, 3);
	put(packet + 16, 1);
	iov.iov_base = (char *)packet;
	iov.iov_len = sizeof(packet);
	CHECK(vmbus_txbr_write(&host_tx, &iov, 1, &signal) == 0 && signal);
	CHECK(vmbus_chan_recv(ch, &result, &length, &id) == 0);
	CHECK(id == 42 && result == 1 && length == sizeof(result));
	CHECK(vmbus_txbr_empty(&ch->ch_txbr) && vmbus_rxbr_empty(&ch->ch_rxbr));
	vmbus_txbr_deinit(&host_tx);
	vmbus_rxbr_deinit(&host_rx);
}

static void
exercise(unsigned pages, enum fault fault, int expected, const char *trace)
{
	struct vmbus_softc sc = { 0 };
	struct vmbus_channel ch = { 0 };
	struct vmbus_chan_br rings;
	struct peer host = { 0 };
	uint8_t *buf;
	int error;

	host.fault = fault;
	host.pages = pages;
	sc.arg = &host;
	sc.post = post_message;
	sc.receive = receive_message;
	error = vmbus_scan(&sc, &storage, &ch);
	if (error) {
		CHECK(error == expected && ch.ch_vmbus == NULL);
		CHECK(strcmp(host.trace, trace) == 0 && sc.pending.bus == NULL);
		return;
	}
	CHECK(ch.ch_id == RELID && ch.ch_subidx == 0 && ch.ch_connid == 0x123);
	CHECK(ch.ch_guid_inst.hv_guid[0] == 0x5a && host.offer == 4);
	CHECK(memcmp(&ch.ch_guid_type, &storage, 16) == 0);
	CHECK(vmbus_scan(&sc, &storage, &ch) == EBUSY);
	ch.ch_vcpuid = VP;
	buf = malloc(pages * FRAME);
	CHECK(buf != NULL);
	memset(buf, 0xa5, pages * FRAME);
	rings.cbr = buf;
	rings.cbr_paddr = base_pfn * FRAME;
	rings.cbr_txsz = TX_PAGES * FRAME;
	rings.cbr_rxsz = (pages - TX_PAGES) * FRAME;

	if (fault == OK && pages == 4) {
		struct vmbus_chan_br invalid = rings;
		uint32_t handle = 0;

		invalid.cbr_paddr++;
		CHECK(vmbus_chan_open_br(&ch, &invalid, NULL, 0, NULL, NULL) == EINVAL);
		invalid = rings;
		invalid.cbr_txsz = -FRAME;
		CHECK(vmbus_chan_open_br(&ch, &invalid, NULL, 0, NULL, NULL) == EINVAL);
		invalid.cbr_txsz = FRAME;
		CHECK(vmbus_chan_open_br(&ch, &invalid, NULL, 0, NULL, NULL) == EINVAL);
		invalid = rings;
		invalid.cbr_paddr = UINT64_MAX - (FRAME - 1);
		CHECK(vmbus_chan_open_br(&ch, &invalid, NULL, 0, NULL, NULL) == EINVAL);
		CHECK(vmbus_chan_open_br(&ch, &rings, NULL, 1, NULL, NULL) == EINVAL);
		CHECK(vmbus_chan_open_br(&ch, &rings, NULL, -1, NULL, NULL) == EINVAL);
		puts("Checking oversized GPADL rejection. A size diagnostic is expected.");
		CHECK(vmbus_chan_gpadl_connect(&ch, 0, 8191 * FRAME, &handle) == EOPNOTSUPP);
		CHECK(buf[0] == 0xa5 && handle == 0 && strcmp(host.trace, "Q") == 0);
	}

	error = vmbus_chan_open_br(&ch, &rings, user_data, sizeof(user_data), NULL, NULL);
	CHECK(error == expected);
	if (!error) {
		CHECK(ch.ch_opened && ch.ch_bufring_gpadl == host.handle);
		CHECK((void *)ch.ch_txbr.txbr.vbr == buf);
		CHECK((void *)ch.ch_rxbr.rxbr.vbr == buf + rings.cbr_txsz);
		CHECK(ch.ch_txbr.txbr_fvalue == 1 && ch.ch_rxbr.rxbr_fvalue == 0);
		CHECK(buf[pages * FRAME - 1] == 0);
		CHECK(vmbus_chan_free(&ch) == EBUSY);
		exchange(&ch, &rings);
		buf[FRAME] = 0x77;
		CHECK(vmbus_chan_open_br(&ch, &rings, NULL, 0, NULL, NULL) == EBUSY);
		CHECK(buf[FRAME] == 0x77);

		error = vmbus_chan_close_direct(&ch);
		if (fault == WRONG_DISCONNECT || fault == FAIL_CLOSE) {
			CHECK(error == EISCONN && ch.ch_bufring_gpadl == host.handle);
			CHECK(vmbus_chan_free(&ch) == EBUSY);
			CHECK(vmbus_chan_open_br(&ch, &rings, NULL, 0, NULL, NULL) == EBUSY);
			CHECK(buf[FRAME] == 0x77);
			host.fault = OK;
			error = vmbus_chan_close_direct(&ch);
		}
		CHECK(error == 0);
	} else if (error == EISCONN) {
		CHECK(!ch.ch_opened && ch.ch_bufring_gpadl == host.handle);
		CHECK(vmbus_chan_free(&ch) == EBUSY);
		CHECK(vmbus_chan_open_br(&ch, &rings, NULL, 0, NULL, NULL) == EBUSY);
		host.fault = OK;
		CHECK(vmbus_chan_close_direct(&ch) == 0);
	}
	CHECK(!ch.ch_opened && ch.ch_bufring_gpadl == 0);
	CHECK(ch.ch_txbr.txbr.vbr == NULL && ch.ch_rxbr.rxbr.vbr == NULL);
	CHECK(vmbus_chan_close_direct(&ch) == 0);
	CHECK(sc.pending.bus == NULL && strcmp(host.trace, trace) == 0);
	CHECK(vmbus_chan_free(&ch) == 0);
	free(buf);
}

int
main(void)
{
	exercise(4, NO_PRIMARY, ENOENT, "Q");
	exercise(4, SHORT_OFFER, EIO, "Q");
	exercise(4, BAD_ID, EINVAL, "Q");
	exercise(4, SCAN_TIMEOUT, ETIMEDOUT, "Q");
	puts("PASS  primary offer selection and incomplete scans");

	exercise(4, OK, 0, "QGOCD");
	exercise(26, OK, 0, "QGOCD");
	exercise(27, OK, 0, "QGSOCD");
	exercise(54, OK, 0, "QGSOCD");
	exercise(55, OK, 0, "QGSSOCD");
	puts("PASS  GPADL boundaries, 64-bit frames, two-ring exchange and close");

	puts("Injecting channel failures. The following diagnostics are expected.");
	exercise(27, FAIL_CONTINUATION, EIO, "QGSD");
	exercise(4, BAD_HANDLE, EIO, "QGD");
	exercise(4, NEGATIVE_CONNECT, EIO, "QG");
	exercise(4, NEGATIVE_OPEN, ENXIO, "QGOD");
	exercise(4, WRONG_CHANNEL, EIO, "QGOCD");
	exercise(4, WRONG_OPEN_ID, EIO, "QGOCD");
	exercise(4, SHORT_OPEN, EIO, "QGOCD");
	exercise(4, LOST_OPEN, ETIMEDOUT, "QGOCD");
	exercise(4, FAIL_CLOSE, 0, "QGOCCD");
	exercise(4, WRONG_DISCONNECT, 0, "QGOCDD");
	exercise(4, FAILED_ROLLBACK, EISCONN, "QGODD");
	puts("PASS  reply validation, rollback and teardown retry");
	return EXIT_SUCCESS;
}
