/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 *
 * Simulate the storage service on the far ends of the two VMBus rings.
 * Check the bytes independently of the driver's packet and version table.
 */
#ifndef STORAGE_PEER_H
#define STORAGE_PEER_H

#include "channel_peer.h"
#include "storvsc.h"

enum response {
	ACCEPT, TEST_SCSI, REJECT_BEGIN, REJECT_PROPERTIES, REJECT_END, BAD_OPERATION,
	BAD_TYPE, BAD_LENGTH, TRUNCATED, STALE_ID, HIGH_ID, LOST_REPLY,
	LOST_TEARDOWN, OPEN_FAILURE
};

struct storage_peer {
	struct vmbus_rxbr rx;
	struct vmbus_txbr tx;
	struct vmbus_chan_br rings;
	enum response response;
	unsigned target, queries, accepted, next, calls;
	uint64_t last_id;
};

static int
host_step(void *arg)
{
	static const unsigned versions[] = { 0x0602, 0x0600, 0x0501, 0x0402, 0x0200 };
	struct storage_peer *host = arg;
	uint8_t packet[80];
	struct iovec iov;
	boolean_t signal;
	uint64_t id, previous;
	unsigned length, op, status, i;

	if (host->calls++ == 0) {
		struct vmbus_chan_br *rings = &host->rings;

		vmbus_rxbr_setup(&host->rx, rings->cbr, rings->cbr_txsz);
		vmbus_txbr_setup(&host->tx, (uint8_t *)rings->cbr + rings->cbr_txsz,
		    rings->cbr_rxsz);
	}

	/* Header plus 48 bytes up to and including the accepted version. */
	length = host->accepted >= 0x0501 ? 80 : 64;
	CHECK(vmbus_rxbr_available(&host->rx) == length + 8);
	CHECK(vmbus_rxbr_read(&host->rx, packet, length, 0, &signal) == 0);
	CHECK(word(packet) == 0x00020006);
	CHECK(word(packet + 4) == (0x00010000 | (length / 8)));
	previous = host->last_id;
	memcpy(&id, packet + 8, sizeof(id));
	CHECK(id != 0 && id != previous);
	host->last_id = id;
	op = word(packet + 16);
	CHECK(op == host->next && word(packet + 20) == 1);
	CHECK(word(packet + 24) == 0);
	for (i = op == 9 ? 32 : 28; i < length; ++i)
		CHECK(packet[i] == 0);

	/* Each request has exactly one completion. The channel header keeps
	 * its 64-bit transaction ID. Compose the reply in little-endian words. */
	put(packet, 0x0002000b);
	put(packet + 4, length / 8);
	status = 0;
	switch (op) {
	case 7: /* BEGININITIALIZATION */
		status = host->response == REJECT_BEGIN;
		host->next = 9;
		break;
	case 9: /* QUERYPROTOCOLVERSION, including the zero revision */
		CHECK(host->queries < sizeof(versions) / sizeof(versions[0]));
		CHECK(word(packet + 28) == versions[host->queries]);
		++host->queries;
		if (word(packet + 28) == host->target) {
			host->accepted = host->target;
			host->next = 10;
		} else {
			status = 1;
		}
		break;
	case 10: /* QUERYPROPERTIES */
		status = host->response == REJECT_PROPERTIES;
		put(packet + 28, 0x05020000); /* target 5, path 2 */
		put(packet + 32, 0x002a0003); /* port 42, three subchannels */
		put(packet + 36, host->accepted >= 0x0501 ? 1 : 0);
		put(packet + 40, 8 * 1024 * 1024);
		put(packet + 44, 0x76543210);
		put(packet + 48, 0xfedcba98);
		host->next = 8;
		break;
	case 8: /* ENDINITIALIZATION */
		status = host->response == REJECT_END ||
		    host->response == LOST_TEARDOWN;
		host->next = 0;
		break;
	default:
		CHECK(0);
		return EIO;
	}

	put(packet + 16, 1); /* COMPLETEIO */
	put(packet + 20, 0);
	put(packet + 24, status);
	if (op == 9) {
		switch (host->response) {
		case BAD_OPERATION:
			put(packet + 16, 9);
			break;
		case BAD_TYPE:
			put(packet, 0x00020006);
			break;
		case BAD_LENGTH:
			put(packet + 4, length / 8 - 1);
			break;
		case TRUNCATED:
			length -= 8; /* Header still claims the original length. */
			break;
		case STALE_ID:
			memcpy(packet + 8, &previous, sizeof(previous));
			break;
		case HIGH_ID:
			packet[15] ^= 0x80;
			break;
		case LOST_REPLY:
			return ETIMEDOUT;
		default:
			break;
		}
	}

	iov.iov_base = (char *)packet;
	iov.iov_len = length;
	CHECK(vmbus_txbr_write(&host->tx, &iov, 1, &signal) == 0 && signal);
	return 0;
}

#endif /* STORAGE_PEER_H */
