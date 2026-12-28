/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 *
 * OpenVMS user-mode loopback through the FreeBSD channel and ring code.
 */
#include <stdlib.h>
#include "loopback.h"

/* Keep the upstream storage header byte-for-byte intact. */
#pragma pack(push, 1)
#define __packed
#include "hv_vstorage.h"
#undef __packed
#pragma pack(pop)

typedef char srb_size[sizeof(struct vmscsi_req) == 52 ? 1 : -1];
typedef char packet_size[sizeof(struct vstor_packet) == 64 ? 1 : -1];
typedef char packet_body[offsetof(struct vstor_packet, u) == 12 ? 1 : -1];

#define CHECK(expr) do { \
	if (!(expr)) { \
		fprintf(stderr, "Line %d failed  %s\n", __LINE__, #expr); \
		exit(EXIT_FAILURE); \
	} \
} while (0)

enum { DATA_BYTES = 4096, RING_BYTES = 4096 + DATA_BYTES };

static void
test_wrap(struct vmbus_channel *ch, struct vmbus_bufring *ring)
{
	const uint64_t id = ((uint64_t)0x12345678 << 32) | 0x9abcdef0;
	struct vstor_packet query, result;
	struct vmbus_chanpkt_hdr header;
	uint64_t trailer, received_id;
	int n;

	memset(&query, 0, sizeof(query));
	query.operation = VSTOR_OPERATION_QUERYPROTOCOLVERSION;
	query.flags = REQUEST_COMPLETION_FLAG;
	query.u.version.major_minor = VMSTOR_PROTOCOL_VERSION_WIN10;

	/* Split the header across the end of the data area. */
	ring->br_rindex = ring->br_windex = DATA_BYTES - 8;
	CHECK(vmbus_chan_send(ch, VMBUS_CHANPKT_TYPE_INBAND,
	    VMBUS_CHANPKT_FLAG_RC, &query, sizeof(query), id) == 0);
	CHECK(ch->tx_events == 1);
	CHECK(ring->br_windex == 80);
	CHECK(vmbus_rxbr_available(&ch->ch_rxbr) == 88);
	CHECK(vmbus_rxbr_peek(&ch->ch_rxbr, &header, sizeof(header)) == 0);
	CHECK(header.cph_type == 6 && header.cph_flags == 1);
	CHECK(header.cph_hlen == 2 && header.cph_tlen == 10);
	CHECK(header.cph_xactid == id);
	CHECK(ring->br_data[8] == 9 && ring->br_data[12] == 1);
	CHECK(ring->br_data[20] == 2 && ring->br_data[21] == 6);
	memcpy(&trailer, ring->br_data + 72, sizeof(trailer));
	CHECK(trailer == ((uint64_t)(DATA_BYTES - 8) << 32));

	/* A short receive reports the required size and leaves the packet. */
	n = sizeof(result) - 1;
	CHECK(vmbus_chan_recv(ch, &result, &n, &received_id) == ENOBUFS);
	CHECK(n == sizeof(result) && ring->br_rindex == DATA_BYTES - 8);

	/* Reclaiming this packet crosses the pending-send threshold. */
	vmbus_txbr_set_pending_snd_sz(&ch->ch_txbr, DATA_BYTES - 88);
	CHECK(vmbus_chan_recv(ch, &result, &n, &received_id) == 0);
	CHECK(received_id == id && n == sizeof(result));
	CHECK(memcmp(&query, &result, sizeof(query)) == 0);
	CHECK(ch->rx_events == 1 && ring->br_rindex == 80);
	CHECK(vmbus_chan_recv(ch, &result, &n, &received_id) == EAGAIN);
	vmbus_txbr_set_pending_snd_sz(&ch->ch_txbr, 0);
	puts("PASS  wrapped VSTOR query, trailer, retry and flow control");
}

static void
test_events(struct vmbus_channel *ch)
{
	unsigned char bytes[5] = { 1, 2, 3, 4, 5 }, result[8];
	uint64_t received_id;
	int n, i;

	vmbus_rxbr_intr_mask(&ch->ch_rxbr);
	CHECK(vmbus_txbr_get_imask(&ch->ch_txbr) == 1);
	CHECK(vmbus_chan_send(ch, VMBUS_CHANPKT_TYPE_INBAND, 0,
	    bytes, sizeof(bytes), 1) == 0);
	CHECK(vmbus_rxbr_intr_unmask(&ch->ch_rxbr) == 32);
	CHECK(vmbus_chan_send(ch, VMBUS_CHANPKT_TYPE_INBAND, 0,
	    bytes, sizeof(bytes), 2) == 0);
	/* Neither a masked send nor a send to a nonempty ring needs an event. */
	CHECK(ch->tx_events == 1);
	for (i = 1; i <= 2; i++) {
		n = sizeof(result);
		CHECK(vmbus_chan_recv(ch, result, &n, &received_id) == 0);
		CHECK(received_id == (uint64_t)i && n == sizeof(result));
		CHECK(memcmp(result, bytes, sizeof(bytes)) == 0);
		CHECK(result[5] == 0 && result[6] == 0 && result[7] == 0);
	}
	CHECK(ch->rx_events == 1 && vmbus_rxbr_empty(&ch->ch_rxbr));
	puts("PASS  interrupt masking, queued packets and padding");
}

static void
test_capacity(struct vmbus_channel *ch)
{
	static unsigned char data[DATA_BYTES];
	struct iovec iov;
	boolean_t signal;

	/* Exactly filling a ring would make full look empty. */
	iov.iov_base = (char *)data;
	iov.iov_len = DATA_BYTES - sizeof(uint64_t);
	CHECK(vmbus_txbr_write(&ch->ch_txbr, &iov, 1, &signal) == EAGAIN);
	CHECK(vmbus_txbr_empty(&ch->ch_txbr));
	iov.iov_len -= 8;
	CHECK(vmbus_txbr_write(&ch->ch_txbr, &iov, 1, &signal) == 0);
	CHECK(signal && vmbus_txbr_available(&ch->ch_txbr) == 8);
	CHECK(vmbus_rxbr_idxadv(&ch->ch_rxbr, iov.iov_len, &signal) == 0);
	CHECK(!signal && vmbus_txbr_available(&ch->ch_txbr) == DATA_BYTES);
	puts("PASS  full-ring rejection and space recovery");
}

int
main(void)
{
	struct vmbus_channel ch = { 0 };
	struct vmbus_bufring *ring = calloc(1, RING_BYTES);

	CHECK(ring != NULL && ((uintptr_t)ring & 7) == 0);
	vmbus_txbr_init(&ch.ch_txbr);
	vmbus_rxbr_init(&ch.ch_rxbr);
	vmbus_txbr_setup(&ch.ch_txbr, ring, RING_BYTES);
	vmbus_rxbr_setup(&ch.ch_rxbr, ring, RING_BYTES);
	CHECK(ring->br_feature_bits.value == 1);
	test_wrap(&ch, ring);
	test_events(&ch);
	test_capacity(&ch);
	vmbus_rxbr_deinit(&ch.ch_rxbr);
	vmbus_txbr_deinit(&ch.ch_txbr);
	free(ring);
	return EXIT_SUCCESS;
}
