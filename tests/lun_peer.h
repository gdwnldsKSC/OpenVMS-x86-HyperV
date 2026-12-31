/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */
#ifndef LUN_PEER_H
#define LUN_PEER_H

#include "storage_peer.h"

enum lun_phase {
	LUN_INQUIRY, LUN_DEVICE_ID, LUN_SERIAL, LUN_READY, LUN_SENSE, LUN_RETRY,
	LUN_CAPACITY, LUN_CAPACITY16,
#ifdef HV_BOOT_DIAG
	LUN_READ512, LUN_READ2048, LUN_READ4096,
#endif
	LUN_REPORT
};

struct lun_identity {
	uint8_t naa, serial, port;
	bool truncated;
};

static const struct lun_identity first_drive = { 1, 'A', 1 };

/* One mapped frame shared by all probes on the serialized primary. */
struct lun_peer {
	uint64_t pfn;
	uint64_t page[4096 / 8];
	unsigned reports, inquiries, vpd, ready, senses, capacities, wide;
#ifdef HV_BOOT_DIAG
	unsigned reads;
#endif
	enum lun_phase next;
	bool fail_io, sparse;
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

/* Boot and runtime inventory must describe the same disk until the
 * test replaces it. The two designators can appear in either order. */
static unsigned
lun_vpd(const struct lun_identity *id, unsigned index, uint8_t page,
    uint8_t *data, uint8_t *reply)
{
	static const uint8_t naa[] = { 1, 3, 0, 8, 0x50, 0x12, 0x34, 0x56, 0, 0, 0, 0 };
	uint8_t *drive, *port;

	CHECK(page == 0x83 || page == 0x80);
	if (!id || !(page == 0x83 ? id->naa : id->serial)) {
		if (index & 1)
			lun_sense(reply, 5, 0x24);	/* invalid field in CDB */
		else
			reply[30] = 6;			/* SRB_STATUS_INVALID_REQUEST */
		return (0);
	}
	data[0] = data[2] = 0;
	data[1] = page;
	if (page == 0x80) {
		data[3] = 8;
		memcpy(data + 4, "DRIVE-  ", 8);
		data[10] = id->serial;
		return (12);
	}
	data[3] = 24;
	drive = data + (id->port & 1 ? 16 : 4);
	port = data + (id->port & 1 ? 4 : 16);
	memcpy(drive, naa, sizeof(naa));
	drive[11] = id->naa;
	memcpy(port, naa, sizeof(naa));
	port[1] = 0x13;				/* target port, not the LUN */
	port[10] = 1;
	port[11] = id->port;
	return (id->truncated ? 27 : 28);
}

static int
lun_step(struct storage_peer *storage, struct lun_peer *peer)
{
	/* Expected wire bytes by phase, including zero padding in the SRB. */
	static const struct {
		unsigned bytes, length;
		uint8_t cdb[20];
	} probes[] = {
		{ 36, 6, { 0x12, 0, 0, 0, 36, 0 } },
		{ 512, 6, { 0x12, 1, 0x83, 2, 0, 0 } },
		{ 512, 6, { 0x12, 1, 0x80, 2, 0, 0 } },
		{ 0, 6, { 0 } },
		{ 18, 6, { 3, 0, 0, 0, 18, 0 } },
		{ 0, 6, { 0 } },
		{ 8, 10, { 0x25 } },
		{ 32, 16, { 0x9e, 0x10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 32 } },
#ifdef HV_BOOT_DIAG
		/* One native block at LBA zero, or the DVD descriptor at 16. */
		{ 512, 10, { 0x28, 0, 0, 0, 0, 0, 0, 0, 1, 0 } },
		{ 2048, 10, { 0x28, 0, 0, 0, 0, 16, 0, 0, 1, 0 } },
		{ 4096, 10, { 0x28, 0, 0, 0, 0, 0, 0, 0, 1, 0 } },
#endif
		{ 520, 12, { 0xa0, 0, 0, 0, 0, 0, 0, 0, 2, 8, 0, 0 } }
	};
	static const unsigned media[] = { 0, 4, 8, 10, 11, 12, 13, 14, 15, 16, 127 };
	static const uint8_t listed[] = { 0, 4, 6, 7, 8, 10, 11, 12, 13, 14, 15, 16, 17, 18, 127 };
	unsigned first_count = peer->sparse ? sizeof(listed) - 1 : 64;
	enum lun_phase phase = peer->next == LUN_INQUIRY && peer->reports < 2 &&
	    peer->inquiries == peer->reports * first_count ? LUN_REPORT : peer->next;
	unsigned actual = probes[phase].bytes, hlen = actual ? 40 : 16;
	uint8_t packet[40 + 64], reply[80] = { 0 };
	uint8_t *data = (uint8_t *)peer->page;
	const uint8_t *vstor = packet + hlen;
	unsigned modern = storage->accepted >= 0x0501, size = modern ? 64 : 48;
	unsigned index, type, i;
	uint64_t id, pfn;
	struct iovec iov;
	boolean_t signal;

	/* Only TEST UNIT READY uses an in-band packet without a GPA list. */
	CHECK(storage->accepted && storage->next == 0);
	CHECK(vmbus_rxbr_available(&storage->rx) == hlen + size + 8);
	CHECK(vmbus_rxbr_read(&storage->rx, packet, hlen + size, 0, &signal) == 0);
	CHECK(word(packet) == (actual ? 0x00050009 : 0x00020006));
	CHECK(word(packet + 4) == (0x10000 | ((hlen + size) / 8)));
	memcpy(&id, packet + 8, sizeof(id));
	CHECK(id != 0 && id != storage->last_id);
	if (actual) {
		CHECK(word(packet + 16) == 0 && word(packet + 20) == 1);
		CHECK(word(packet + 24) == actual && word(packet + 28) == 0);
		memcpy(&pfn, packet + 32, sizeof(pfn));
		CHECK(pfn == peer->pfn);
	}
	CHECK(word(vstor) == 3 && word(vstor + 4) == 1 && word(vstor + 8) == 0);
	CHECK(word(vstor + 12) == size - 12);
	CHECK(vstor[16] == 0 && vstor[17] == 0 && vstor[18] < 2 && vstor[19] < 64);
	index = vstor[18] * 64 + vstor[19];
	CHECK(vstor[20] == probes[phase].length && vstor[21] == (modern ? 20 : 18));
	CHECK(vstor[22] == (actual ? 1 : 2) && vstor[23] == 0 && word(vstor + 24) == actual);
	CHECK(memcmp(vstor + 28, probes[phase].cdb, sizeof(probes[phase].cdb)) == 0);
	if (modern)
		CHECK(word(vstor + 52) == (actual ? 0x48 : 8));
	if (phase == LUN_REPORT)
		CHECK(index == peer->reports * 64);
	else {
		unsigned pos = phase == LUN_INQUIRY ? peer->inquiries : peer->inquiries - 1;

		CHECK(pos < (peer->sparse ? sizeof(listed) : 128));
		CHECK(index == (peer->sparse ? listed[pos] : pos));
	}

	put(reply, 0x0002000b);
	put(reply + 4, (16 + size) / 8);
	put(reply + 16, 1);	/* COMPLETEIO */
	reply[28] = size - 12;
	reply[30] = 1;
	memset(data, 0, actual);
	peer->next = LUN_INQUIRY;
	if (phase == LUN_REPORT) {
		peer->reports++;
		if (!peer->sparse) {
			if (index == 0)
				lun_sense(reply, 5, 0x20);	/* unsupported opcode */
			else
				reply[30] = 6;			/* invalid request */
			actual = 0;
		} else if (index == 0) {
			/* Return peripheral addresses in reverse probe order. */
			data[3] = first_count * 8;
			for (i = 0; i < first_count; i++)
				data[9 + i * 8] = listed[first_count - 1 - i];
			actual = 8 + data[3];
		} else {
			data[3] = 8;
			data[8] = 0x40;	/* flat address, only the last slot */
			data[9] = 63;
			actual = 16;
		}
	} else if (phase == LUN_INQUIRY) {
		peer->inquiries++;
		if (peer->fail_io && index == 1) {
			CHECK(peer->capacities == 1);
#ifdef HV_BOOT_DIAG
			CHECK(peer->reads == 1);
#endif
			id = storage->last_id;	/* stale completion after disk 0 */
		}
		switch (index) {
		case 0:
		case 8:
		case 10:
		case 11:
		case 12:
		case 13:
		case 14:
		case 15:
		case 16:
		case 17:
		case 18:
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
		if (type == 0 || type == 5)
			peer->next = LUN_DEVICE_ID;
	} else if (phase == LUN_DEVICE_ID || phase == LUN_SERIAL) {
		peer->vpd++;
		actual = lun_vpd(index == 0 ? &first_drive : NULL, index,
		    probes[phase].cdb[2], data, reply);
		peer->next = phase == LUN_DEVICE_ID && !actual ? LUN_SERIAL : LUN_READY;
	} else if (phase == LUN_READY || phase == LUN_RETRY) {
		peer->ready++;
		if (index == 17)
			lun_sense(reply, 5, 0x25);	/* disappeared after INQUIRY */
		else if (index == 18)
			reply[30] = 6;			/* readiness unsupported */
		else if (phase == LUN_READY && index == 4) {
			lun_sense(reply, 6, 0x28);	/* changed medium */
			peer->next = LUN_RETRY;
		} else if (phase == LUN_READY && (index == 7 || index == 8)) {
			reply[30] = 4;
			reply[31] = 2;			/* CHECK CONDITION, no autosense */
			peer->next = LUN_SENSE;
		} else
			peer->next = LUN_CAPACITY;
	} else if (phase == LUN_SENSE) {
		peer->senses++;
		data[0] = 0x70;
		data[7] = 10;
		if (index == 7) {
			data[2] = 2;
			data[12] = 0x3a;
			data[13] = 2;			/* no medium, tray open */
		} else {
			CHECK(index == 8);
			data[2] = 6;
			data[12] = 0x29;		/* device reset */
			peer->next = LUN_RETRY;
		}
	} else if (phase == LUN_CAPACITY16) {
		uint64_t last;

		CHECK(index == media[peer->capacities - 1]);
		peer->wide++;
		switch (index) {
		case 8:
			last = 0x100001233ULL;
			break;
		case 10:
			last = 0x100000043ULL;
			break;
		case 11:
			lun_sense(reply, 5, 0x20);	/* unsupported command */
			actual = 0;
			goto complete;
		case 12:
			last = 0x1fffffffffffffffULL;	/* 512-byte count overflows */
			break;
		case 13:
			last = UINT32_MAX;	/* exactly 2^32 blocks */
			break;
		case 14:
			last = 0x01000000000000ffULL;	/* byte address overflows */
			break;
		case 15:
			reply[30] = 6;	/* SRB_STATUS_INVALID_REQUEST, no sense */
			actual = 0;
			goto complete;
		default:
			CHECK(index == 16);
			last = 0x1ffffffffffffffeULL;	/* overlaps sign-extended P3 */
			break;
		}
		for (i = 0; i < 8; i++)
			data[7 - i] = (uint8_t)(last >> (8 * i));
		data[10] = index == 8 || index == 13 ? 2 : 16;
#ifdef HV_BOOT_DIAG
		if (index == 8 || index == 13)
			peer->next = LUN_READ512;
		else if (index == 10 || index == 14)
			peer->next = LUN_READ4096;
	} else if (phase >= LUN_READ512) {
		static const uint8_t readable[] = { 0, 4, 8, 10, 13, 14, 127 };

		CHECK(peer->reads < sizeof(readable) && index == readable[peer->reads]);
		peer->reads++;
		if (index == 4)
			memcpy(data, "\001CD001\001", 7);
		else
			memset(data, 0x80 | index, actual);
#endif
	} else {
		CHECK(peer->capacities < sizeof(media) / sizeof(media[0]));
		CHECK(index == media[peer->capacities]);
		peer->capacities++;
		/* Big-endian last logical block and bytes per logical block. */
		switch (index) {
		case 0:
			memcpy(data, "\x00\x00\x0f\xff\x00\x00\x02\x00", 8);
			break;
		case 4:
			memcpy(data, "\x00\x00\x03\xff\x00\x00\x08\x00", 8);
			break;
		case 127:
			memcpy(data, "\x2f\xff\xff\xff\x00\x00\x10\x00", 8);
			break;
		default:
			peer->next = LUN_CAPACITY16;
			memcpy(data, "\xff\xff\xff\xff\x00\x00\x02\x00", 8);
			if (index != 8 && index != 13)
				data[6] = 16;
			break;
		}
#ifdef HV_BOOT_DIAG
		if (peer->next != LUN_CAPACITY16)
			peer->next = index == 0 ? LUN_READ512 :
			    index == 4 ? LUN_READ2048 : LUN_READ4096;
#endif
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
