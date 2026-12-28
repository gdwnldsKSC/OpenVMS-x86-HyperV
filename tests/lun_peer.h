/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */
#ifndef LUN_PEER_H
#define LUN_PEER_H

#include "storage_peer.h"

/* One mapped frame shared by all probes on the serialized primary. */
struct lun_peer {
	uint64_t pfn;
	uint64_t page[4096 / 8];
	unsigned inquiries, capacities;
	bool fail_io;
};

static void
lun_sense(uint8_t *reply, uint8_t key, uint8_t asc)
{
	reply[30] = 0x84;	/* SRB error with valid autosense */
	reply[31] = 2;		/* CHECK CONDITION */
	reply[37] = 18;
	reply[44] = 0x70;	/* fixed format, current error */
	reply[46] = key;
	reply[51] = 10;		/* additional sense length */
	reply[56] = asc;
}

static int
lun_step(struct storage_peer *storage, struct lun_peer *peer)
{
	static const uint8_t inquiry[6] = { 0x12, 0, 0, 0, 36, 0 };
	static const uint8_t capacity[10] = { 0x25 };
	static const unsigned media[] = { 0, 4, 7, 8, 127 };
	uint8_t packet[40 + 64], reply[80] = { 0 };
	uint8_t *data = (uint8_t *)peer->page;
	const uint8_t *vstor = packet + 40, *cdb = vstor + 28;
	unsigned modern = storage->accepted >= 0x0501, size = modern ? 64 : 48;
	unsigned index, actual, type, i;
	uint64_t id, pfn;
	struct iovec iov;
	boolean_t signal;

	/* Decode the single-range GPA packet independently of the sender. */
	CHECK(storage->accepted && storage->next == 0);
	CHECK(vmbus_rxbr_available(&storage->rx) == 40 + size + 8);
	CHECK(vmbus_rxbr_read(&storage->rx, packet, 40 + size, 0, &signal) == 0);
	CHECK(word(packet) == 0x00050009);
	CHECK(word(packet + 4) == (0x10000 | ((40 + size) / 8)));
	memcpy(&id, packet + 8, sizeof(id));
	CHECK(id != 0 && id != storage->last_id);
	CHECK(word(packet + 16) == 0 && word(packet + 20) == 1);
	CHECK(word(packet + 28) == 0);
	memcpy(&pfn, packet + 32, sizeof(pfn));
	CHECK(pfn == peer->pfn);
	CHECK(word(vstor) == 3 && word(vstor + 4) == 1 && word(vstor + 8) == 0);
	CHECK(word(vstor + 12) == size - 12);
	CHECK(vstor[16] == 0 && vstor[17] == 0 && vstor[18] < 2 && vstor[19] < 64);
	index = vstor[18] * 64 + vstor[19];
	CHECK(vstor[21] == (modern ? 20 : 18) && vstor[22] == 1 && vstor[23] == 0);
	actual = cdb[0] == 0x12 ? 36 : 8;
	CHECK(word(packet + 24) == actual && word(vstor + 24) == actual);
	CHECK(vstor[20] == (cdb[0] == 0x12 ? 6 : 10));
	for (i = vstor[20]; i < 20; i++)
		CHECK(cdb[i] == 0);

	put(reply, 0x0002000b);
	put(reply + 4, (16 + size) / 8);
	put(reply + 16, 1);	/* COMPLETEIO */
	reply[28] = size - 12;
	reply[30] = 1;
	memset(data, 0, actual);
	if (cdb[0] == 0x12) {
		CHECK(memcmp(cdb, inquiry, sizeof(inquiry)) == 0);
		CHECK(index == peer->inquiries);
		peer->inquiries++;
		if (peer->fail_io && index == 1) {
			CHECK(peer->capacities == 1);
			id = storage->last_id;	/* stale completion after disk 0 */
		}
		switch (index) {
		case 0:
		case 8:
		case 127:
			type = 0;
			break;
		case 4:
		case 7:
			type = 5;
			break;
		case 6:
			type = 1;	/* tape, no disk capacity query */
			break;
		default:
			if (index == 9)
				lun_sense(reply, 5, 0x25);	/* unsupported LUN */
			else
				reply[30] = index & 1 ? 0x20 : 0x08;
			actual = 0;
			goto complete;
		}
		data[0] = type;
		data[1] = type == 5 ? 0x80 : 0;
		data[2] = type == 5 ? 0 : 6;
		data[3] = 2;
		data[4] = 31;
		memcpy(data + 8, "Msft    ", 8);
		memcpy(data + 16, type == 5 ? "Virtual DVD-ROM " :
		    type == 1 ? "Virtual Tape    " : "Virtual Disk    ", 16);
		memcpy(data + 32, "1.0 ", 4);
	} else {
		CHECK(memcmp(cdb, capacity, sizeof(capacity)) == 0);
		CHECK(peer->capacities < sizeof(media) / sizeof(media[0]));
		CHECK(index == media[peer->capacities] && index + 1 == peer->inquiries);
		peer->capacities++;
		/* Big-endian last logical block and bytes per logical block. */
		switch (index) {
		case 0:
			memcpy(data, "\x00\x00\x0f\xff\x00\x00\x02\x00", 8);
			break;
		case 4:
			memcpy(data, "\x00\x00\x03\xff\x00\x00\x08\x00", 8);
			break;
		case 7:
			lun_sense(reply, 2, 0x3a);	/* empty optical drive */
			actual = 0;
			break;
		case 8:
			memcpy(data, "\xff\xff\xff\xff\x00\x00\x02\x00", 8);
			break;
		case 127:
			memcpy(data, "\x2f\xff\xff\xff\x00\x00\x10\x00", 8);
			break;
		}
	}
complete:
	memcpy(reply + 8, &id, sizeof(id));
	storage->last_id = id;
	put(reply + 40, actual);
	iov.iov_base = (char *)reply;
	iov.iov_len = 16 + size;
	CHECK(vmbus_txbr_write(&storage->tx, &iov, 1, &signal) == 0 && signal);
	return (0);
}

#endif /* LUN_PEER_H */
