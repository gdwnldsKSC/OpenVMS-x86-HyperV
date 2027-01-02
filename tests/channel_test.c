/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */
#include "vmbus_var.h"
#include "channel_peer.h"

static const uint8_t user_data[] = { 7, 0, 9, 1, 2 };

static void
test_management(void)
{
	struct vmbus_softc sc = { 0 };
	struct vmbus_channel ch = { 0 };
	struct peer host = { 0 };
	struct vmbus_msghc *mh;
	uint8_t *data;

	sc.arg = &host;
	sc.post = post_message;
	sc.receive = receive_message;
	CHECK(vmbus_msghc_get(&sc, VMBUS_MSG_DSIZE_MAX + 1) == NULL);
	mh = vmbus_msghc_get(&sc, VMBUS_MSG_DSIZE_MAX);
	CHECK(mh != NULL);
	data = vmbus_msghc_dataptr(mh);
	data[0] = data[VMBUS_MSG_DSIZE_MAX - 1] = 0xa5;
	/* The pending transaction alone must exclude a new offer scan. */
	CHECK(vmbus_msghc_get(&sc, 8) == NULL);
	CHECK(vmbus_scan(&sc, &storage, &ch) == EBUSY);
	CHECK(!host.trace[0] && !ch.ch_vmbus && sc.pending.bus == &sc);
	CHECK(data[0] == 0xa5 && data[VMBUS_MSG_DSIZE_MAX - 1] == 0xa5);
	vmbus_msghc_put(&sc, mh);
	mh = vmbus_msghc_get(&sc, VMBUS_MSG_DSIZE_MAX);
	CHECK(mh != NULL);
	data = vmbus_msghc_dataptr(mh);
	CHECK(!data[0] && !data[VMBUS_MSG_DSIZE_MAX - 1]);
	vmbus_msghc_put(&sc, mh);
	CHECK(!sc.pending.bus);

	sc.vmbus_gpadl = UINT32_MAX;
	CHECK(vmbus_gpadl_alloc(&sc) == UINT32_MAX);
	CHECK(vmbus_gpadl_alloc(&sc) == 1);
	CHECK(vmbus_gpadl_alloc(&sc) == 2);
	puts("PASS  management transaction ownership, request reuse and GPADL rollover");
}

static void
unexpected_event(struct vmbus_channel *ch)
{
	CHECK(0);
}

static void
unexpected_callback(struct vmbus_channel *ch, void *arg)
{
	CHECK(0);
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
exercise_map(unsigned pages, const uint64_t *pfns, enum fault fault,
    int expected, const char *trace, uint8_t disconnect_size, bool fail_first_close)
{
	struct vmbus_softc sc = { 0 };
	struct vmbus_channel ch = { 0 };
	struct vmbus_chan_br rings = { 0 };
	struct peer host = { 0 };
	uint8_t *buf;
	int error;

	host.fault = fault;
	host.vp = VP;
	host.pages = pages;
	host.pfns = pfns;
	memcpy(host.open_data, user_data, sizeof(user_data));
	sc.arg = &host;
	sc.post = post_message;
	sc.receive = receive_message;
	if (fail_first_close) {
		host.fail_first_close = true;
		host.vp = 0;
		sc.signal = sc.opened = unexpected_event;
	}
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
	ch.ch_vcpuid = host.vp;
	buf = malloc(pages * FRAME);
	CHECK(buf != NULL);
	memset(buf, 0xa5, pages * FRAME);
	rings.cbr = buf;
	rings.cbr_paddr = (pfns ? pfns[0] : base_pfn) * FRAME;
	rings.cbr_pages = pfns;
	rings.cbr_page_count = pfns ? pages : 0;
	rings.cbr_txsz = TX_PAGES * FRAME;
	rings.cbr_rxsz = (pages - TX_PAGES) * FRAME;

	if (fault == OK && pages == 4) {
		struct vmbus_chan_br invalid = rings;
		uint32_t handle = 0;
		uint64_t frames[4];
		unsigned i;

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

		/* Invalid page lists must leave both rings and the host untouched. */
		for (i = 0; i < pages; i++)
			frames[i] = base_pfn + 3 * i;
		invalid = rings;
		invalid.cbr_page_count = pages;
		CHECK(vmbus_chan_open_br(&ch, &invalid, NULL, 0, NULL, NULL) == EINVAL);
		invalid.cbr_pages = frames;
		invalid.cbr_page_count = 0;
		CHECK(vmbus_chan_open_br(&ch, &invalid, NULL, 0, NULL, NULL) == EINVAL);
		invalid.cbr_page_count = pages - 1;
		CHECK(vmbus_chan_open_br(&ch, &invalid, NULL, 0, NULL, NULL) == EINVAL);
		invalid.cbr_page_count = pages + 1;
		CHECK(vmbus_chan_open_br(&ch, &invalid, NULL, 0, NULL, NULL) == EINVAL);
		invalid.cbr_page_count = pages;
		invalid.cbr_paddr += FRAME;
		CHECK(vmbus_chan_open_br(&ch, &invalid, NULL, 0, NULL, NULL) == EINVAL);
		invalid.cbr_paddr = rings.cbr_paddr;
		frames[3] = (UINT64_MAX >> 12) + 1;
		CHECK(vmbus_chan_open_br(&ch, &invalid, NULL, 0, NULL, NULL) == EINVAL);
		frames[3] = frames[1];
		CHECK(vmbus_chan_open_br(&ch, &invalid, NULL, 0, NULL, NULL) == EINVAL);
		for (i = 0; i < pages * FRAME; i++)
			CHECK(buf[i] == 0xa5);
		puts("Checking oversized GPADL rejection. A size diagnostic is expected.");
		CHECK(vmbus_chan_gpadl_connect(&ch, 0, 8191 * FRAME, &handle) == EOPNOTSUPP);
		CHECK(buf[0] == 0xa5 && handle == 0 && strcmp(host.trace, "Q") == 0);
	}

	error = vmbus_chan_open_br(&ch, &rings, user_data, sizeof(user_data),
	    unexpected_callback, &host);
	CHECK(error == expected);
	if (!error) {
		CHECK(ch.ch_opened && ch.ch_bufring_gpadl == host.handle);
		CHECK(ch.ch_cb == unexpected_callback && ch.ch_cbarg == &host);
		CHECK((void *)ch.ch_txbr.txbr.vbr == buf);
		CHECK((void *)ch.ch_rxbr.rxbr.vbr == buf + rings.cbr_txsz);
		CHECK(ch.ch_txbr.txbr_fvalue == 1 && ch.ch_rxbr.rxbr_fvalue == 0);
		CHECK(buf[pages * FRAME - 1] == 0);
		CHECK(vmbus_chan_free(&ch) == EBUSY);
		exchange(&ch, &rings);
		buf[FRAME] = 0x77;
		CHECK(vmbus_chan_open_br(&ch, &rings, NULL, 0, NULL, NULL) == EBUSY);
		CHECK(buf[FRAME] == 0x77);

		host.disconnect_size = disconnect_size;
		error = vmbus_chan_close_direct(&ch);
		if (fault == WRONG_DISCONNECT || fault == FAIL_CLOSE || disconnect_size) {
			CHECK(error == EISCONN && ch.ch_bufring_gpadl == host.handle);
			CHECK(vmbus_chan_free(&ch) == EBUSY);
			CHECK(vmbus_chan_open_br(&ch, &rings, NULL, 0, NULL, NULL) == EBUSY);
			CHECK(buf[FRAME] == 0x77);
			host.fault = OK;
			host.disconnect_size = 0;
			error = vmbus_chan_close_direct(&ch);
		}
		CHECK(error == 0);
	} else if (error == EISCONN) {
		CHECK(ch.ch_opened == fail_first_close && host.handle && ch.ch_bufring_gpadl == host.handle);
		CHECK(vmbus_chan_free(&ch) == EBUSY);
		CHECK(vmbus_chan_open_br(&ch, &rings, NULL, 0, NULL, NULL) == EBUSY);
		if (fail_first_close) {
			/* A lost OPEN might be live, but cannot receive events. */
			CHECK(sc.primary == &ch && !sc.event_id && !strcmp(host.trace, "QGOC"));
			CHECK((void *)ch.ch_txbr.txbr.vbr == buf);
			CHECK((void *)ch.ch_rxbr.rxbr.vbr == buf + rings.cbr_txsz);
			CHECK(ch.ch_cb == unexpected_callback && ch.ch_cbarg == &host);
		}
		host.fault = OK;
		CHECK(vmbus_chan_close_direct(&ch) == 0);
	}
	CHECK(!ch.ch_opened && ch.ch_bufring_gpadl == 0);
	CHECK(!sc.event_id && !ch.ch_cb && !ch.ch_cbarg);
	CHECK(ch.ch_txbr.txbr.vbr == NULL && ch.ch_rxbr.rxbr.vbr == NULL);
	CHECK(vmbus_chan_close_direct(&ch) == 0);
	CHECK(sc.pending.bus == NULL && strcmp(host.trace, trace) == 0);
	CHECK(vmbus_chan_free(&ch) == 0);
	free(buf);
}

static void
exercise(unsigned pages, enum fault fault, int expected, const char *trace)
{
	exercise_map(pages, NULL, fault, expected, trace, 0, false);
}

int
main(void)
{
	uint64_t pfns[55];
	unsigned i;

	test_management();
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
	/* Keep a non-monotonic order through the 26 + 28 + 1 page split. */
	for (i = 0; i < 55; i++)
		pfns[i] = base_pfn + 9 + 3 * ((19 * i) % 55);
	exercise_map(55, pfns, OK, 0, "QGSSOCD", 0, false);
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
	exercise_map(4, NULL, LOST_OPEN, EISCONN, "QGOCCD", 0, true);
	exercise(4, FAIL_CLOSE, 0, "QGOCCD");
	exercise(4, WRONG_DISCONNECT, 0, "QGOCDD");
	/* Correct handle, but the type-12 response must be exactly 12 bytes. */
	exercise_map(5, NULL, OK, 0, "QGOCDD", 11, false);
	exercise_map(5, NULL, OK, 0, "QGOCDD", 13, false);
	exercise(4, FAILED_ROLLBACK, EISCONN, "QGODD");
	puts("PASS  reply validation, rollback and teardown retry");
	return EXIT_SUCCESS;
}
