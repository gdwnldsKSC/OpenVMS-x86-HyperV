/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */
#ifndef DISK_PEER_H
#define DISK_PEER_H

#include "lun_peer.h"
#include "hyperv_busdma.h"
#include "disk_test.h"

enum disk_command {
	PEER_RW, PEER_FLUSH, PEER_TUR, PEER_SENSE, PEER_RC10, PEER_RC16, PEER_INQUIRY,
	PEER_DEVICE_ID, PEER_SERIAL, PEER_REPORT, PEER_RESET
};

struct disk_request {
	unsigned target, lun, sector, listed;
	uint64_t lba;	/* starting LBA for I/O, last LBA for capacity replies */
	uint32_t blocks;
	bool writing, fua;
	enum disk_command command;
	enum disk_reply reply;
};

enum { DISK_FRAMES = 33 };

struct disk_peer {
	/* Include sense retrieval, readiness and capacity probes. */
	struct disk_request request[12];
	struct lun_identity identity[2];
	unsigned count, calls, notify;
	uint64_t delayed;
	uint64_t first;
	uint32_t bytes;
	uint8_t image[DISK_FRAMES * FRAME];
	uint8_t stable[DISK_FRAMES * FRAME];
	unsigned cache_target, cache_lun;
	bool cached;
	bool mapped;
	uint64_t frames[DISK_FRAMES];
	uint64_t data[DISK_FRAMES][FRAME / 8];
};

static uint64_t
disk_pfn(unsigned index)
{
	return (base_pfn + 2048 + 7 * ((13 * index) % DISK_FRAMES));
}

static void
disk_map(struct disk_peer *peer, struct hyperv_dma *dma)
{
	unsigned i;

	CHECK(!peer->mapped && !dma->vaddr);
	peer->identity[0] = first_drive;
	peer->identity[1].serial = 'B';	/* only the unit serial is available */
	for (i = 0; i < DISK_FRAMES; i++)
		peer->frames[i] = disk_pfn(i);
	dma->vaddr = peer->data;
	dma->paddr = peer->frames[0] * FRAME;
	dma->size = sizeof(peer->data);
	dma->pages = peer->frames;
	dma->page_count = DISK_FRAMES;
	peer->mapped = true;
}

/* Resolve guest frames independently of the PFN array given to the driver.
 * Only the first segment starts at the supplied in-page offset. */
static void
disk_transfer(struct disk_peer *peer, const struct disk_request *req,
    const uint8_t *packet, unsigned left)
{
	uint64_t pos = (req->lba & 255) * req->sector, pfn;
	unsigned offset = word(packet + 28);
	unsigned i, page, first = 0, n, j;
	uint8_t *frame, *medium = NULL;

	if (peer->bytes) {
		uint64_t start;

		CHECK(req->lba >= peer->first && req->lba - peer->first < peer->bytes / req->sector);
		start = (req->lba - peer->first) * req->sector;
		CHECK(left <= peer->bytes - start);
		medium = peer->image + start;
	} else
		CHECK(!req->writing);
	for (i = 0; left; i++) {
		memcpy(&pfn, packet + 32 + i * 8, sizeof(pfn));
		for (page = 0; page < DISK_FRAMES && disk_pfn(page) != pfn; page++)
			;
		CHECK(page < DISK_FRAMES);
		if (!i)
			first = page;
		CHECK(page == first + i);
		frame = (uint8_t *)peer->data[page] + offset;
		n = FRAME - offset;
		if (n > left)
			n = left;
		if (medium) {
			if (req->writing) {
				memcpy(medium, frame, n);
				if (req->fua && peer->cached)
					memcpy(peer->stable + (medium - peer->image), frame, n);
			} else
				memcpy(frame, medium, n);
			medium += n;
		} else {
			for (j = 0; j < n; j++, pos++)
				frame[j] = (uint8_t)(req->target * 71 + req->lun * 13 + (pos >> 9) + pos);
		}
		left -= n;
		offset = 0;
	}
}

/* A failed command can return sense inline. A successful REQUEST SENSE
 * instead returns it in the mapped page and leaves the SRB error-free. */
static unsigned
disk_condition(const struct disk_request *req, uint8_t *reply, uint8_t *data,
    uint8_t key, uint8_t asc, uint8_t ascq)
{
	if (req->command != PEER_SENSE) {
		lun_sense(reply, key, asc);
		reply[57] = ascq;
		return (0);
	}
	if (req->reply == DISK_CHANGE) {
		memset(data, 0, 8);
		data[0] = 0x72;	/* current, descriptor format */
		data[1] = key;
		data[2] = asc;
		data[3] = ascq;
		return (8);
	}
	memset(data, 0, 18);
	data[0] = 0x70;	/* current, fixed format */
	data[2] = key;
	data[7] = 10;
	data[12] = asc;
	data[13] = ascq;
	return (18);
}

static void
disk_capacity_reply(const struct disk_request *req, uint8_t *data, unsigned bytes)
{
	unsigned width = req->command == PEER_RC10 ? 4 : 8;
	unsigned i;

	memset(data, 0, bytes);
	for (i = 0; i < width; i++)
		data[width - 1 - i] = (uint8_t)(req->lba >> (8 * i));
	for (i = 0; i < 4; i++)
		data[width + 3 - i] = (uint8_t)(req->sector >> (8 * i));
}

/* An unsolicited in-band packet has no completion flag or transaction ID.
 * Only the first packet on an empty ring needs a signal. */
static void
disk_notify(struct storage_peer *storage, unsigned op)
{
	uint8_t packet[80] = { 0 };
	struct iovec iov;
	boolean_t signal;
	bool empty = vmbus_txbr_empty(&storage->tx);

	/* COMPLETEIO on an idle channel has no matching request. */
	CHECK(storage->accepted && !storage->next && (op == 1 || op == 11 || op == 2));
	iov.iov_base = (char *)packet;
	iov.iov_len = storage->accepted >= 0x0501 ? 80 : 64;
	put(packet, op == 1 ? 0x0002000b : 0x00020006);
	put(packet + 4, iov.iov_len / 8);
	put(packet + 16, op);
	CHECK(vmbus_txbr_write(&storage->tx, &iov, 1, &signal) == 0 && !!signal == empty);
}

static void
disk_step(struct storage_peer *storage, struct disk_peer *peer, struct peer *control)
{
	/* Expected lengths and all CDB bytes, including reserved SRB space. */
	static const struct {
		unsigned length, bytes;
		uint8_t cdb[20];
	} commands[] = {
		{ 0, 0, { 0 } },	/* data I/O checked separately */
		{ 10, 0, { 0x35 } },
		{ 6, 0, { 0 } },
		{ 6, 18, { 3, 0, 0, 0, 18 } },
		{ 10, 8, { 0x25 } },
		{ 16, 32, { 0x9e, 0x10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 32 } },
		{ 6, 36, { 0x12, 0, 0, 0, 36 } },
		{ 6, 512, { 0x12, 1, 0x83, 2, 0, 0 } },
		{ 6, 512, { 0x12, 1, 0x80, 2, 0, 0 } },
		{ 12, 520, { 0xa0, 0, 0, 0, 0, 0, 0, 0, 2, 8, 0, 0 } }
	};
	const struct disk_request *req;
	uint8_t packet[32 + 8 * DISK_FRAMES + 64], reply[80] = { 0 };
	uint8_t *data = (uint8_t *)peer->data;
	const uint8_t *vstor, *cdb;
	unsigned modern = storage->accepted >= 0x0501, size = modern ? 64 : 48;
	unsigned total, hlen, bytes, offset, blocks, i;
	uint64_t lba, id, pfn;
	bool wide, nodata;
	struct iovec iov;
	boolean_t signal;

	CHECK(storage->accepted && !storage->next && peer->mapped && peer->calls < peer->count);
	req = &peer->request[peer->calls++];
	nodata = req->command == PEER_FLUSH || req->command == PEER_TUR ||
	    req->command == PEER_RESET;
	total = vmbus_rxbr_available(&storage->rx);
	CHECK(total >= (nodata ? 16 : 40) + size + 8 && total <= sizeof(packet) + 8);
	total -= 8;	/* trailing ring index */
	hlen = total - size;
	CHECK(vmbus_rxbr_read(&storage->rx, packet, total, 0, &signal) == 0);
	CHECK(word(packet) == ((nodata ? 6 : 9) | ((hlen / 8) << 16)));
	CHECK(word(packet + 4) == (0x10000 | (total / 8)));
	memcpy(&id, packet + 8, sizeof(id));
	CHECK(id && id != storage->last_id);
	if (nodata) {
		CHECK(hlen == 16);
		bytes = 0;
	} else {
		CHECK(word(packet + 16) == 0 && word(packet + 20) == 1);
		bytes = word(packet + 24);
		offset = word(packet + 28);
		CHECK(bytes && bytes <= 128 * 1024 && offset < FRAME);
		CHECK(hlen == 32 + 8 * ((offset + bytes + FRAME - 1) / FRAME));
		if (req->command != PEER_RW) {
			memcpy(&pfn, packet + 32, sizeof(pfn));
			CHECK(hlen == 40 && !offset && pfn == disk_pfn(0));
		} else if (peer->cached)
			CHECK(req->target == peer->cache_target && req->lun == peer->cache_lun);
	}

	vstor = packet + hlen;
	put(reply, 0x0002000b);
	put(reply + 4, (16 + size) / 8);
	put(reply + 16, 1);
	if (req->command == PEER_RESET) {
		/* RESETLUN is an in-band control, with no CDB or transfer.
		 * A reset reply carries only the VSTOR completion status. */
		uint8_t expected[64] = { 0 };

		put(expected, 4);
		put(expected + 4, 1);
		expected[18] = req->target;
		expected[19] = req->lun;
		CHECK(!memcmp(vstor, expected, size));
		if (req->reply == DISK_UNSUPPORTED)
			put(reply + 24, 0xc00000bb);	/* STATUS_NOT_SUPPORTED */
		goto complete;
	}
	cdb = vstor + 28;
	CHECK(word(vstor) == 3 && word(vstor + 4) == 1 && word(vstor + 8) == 0);
	CHECK(word(vstor + 12) == size - 12 && !vstor[16] && !vstor[17]);
	CHECK(vstor[18] == req->target && vstor[19] == req->lun);
	CHECK(vstor[21] == (modern ? 20 : 18));
	CHECK(vstor[22] == (nodata ? 2 : !req->writing));
	CHECK(!vstor[23] && word(vstor + 24) == bytes);
	if (req->command != PEER_RW) {
		CHECK(vstor[20] == commands[req->command].length);
		CHECK(bytes == commands[req->command].bytes);
		CHECK(!memcmp(cdb, commands[req->command].cdb, 20));
	} else {
		wide = req->lba + req->blocks - 1 > UINT32_MAX;
		CHECK(vstor[20] == (wide ? 16 : 10));
		CHECK(cdb[1] == (req->fua ? 8 : 0));
		if (wide) {
			CHECK(cdb[0] == (req->writing ? 0x8a : 0x88));
			lba = 0;
			for (i = 2; i < 10; i++)
				lba = (lba << 8) | cdb[i];
			blocks = ((uint32_t)cdb[10] << 24) | (cdb[11] << 16) | (cdb[12] << 8) | cdb[13];
		} else {
			CHECK(cdb[0] == (req->writing ? 0x2a : 0x28) && !cdb[6]);
			lba = ((uint32_t)cdb[2] << 24) | (cdb[3] << 16) | (cdb[4] << 8) | cdb[5];
			blocks = (cdb[7] << 8) | cdb[8];
		}
		CHECK(lba == req->lba && blocks && blocks == req->blocks);
		CHECK(bytes == blocks * req->sector);
		for (i = wide ? 14 : 9; i < 20; i++)
			CHECK(!cdb[i]);
	}
	if (modern) {
		CHECK(!word(vstor + 48));
		CHECK(word(vstor + 52) == (nodata ? 8 : req->writing ? 0x88 : 0x48));
		CHECK(word(vstor + 56) == 60 && !word(vstor + 60));
	}

	reply[28] = size - 12;
	reply[30] = 1;
	switch (req->reply) {
	case DISK_ERROR:
		if (req->command != PEER_SENSE) {
			bytes = disk_condition(req, reply, data, 3, req->writing ? 0x0c : 0x11, 0);
			break;
		}
		/* A failed REQUEST SENSE must not trigger another one. */
		/* FALLTHROUGH */
	case DISK_NO_SENSE:
		reply[30] = 4;	/* SRB error without autosense */
		reply[31] = 2;
		bytes = 0;
		break;
	case DISK_EMPTY:
		bytes = disk_condition(req, reply, data, 2, 0x3a, 0);
		break;
	case DISK_CHANGE:
		bytes = disk_condition(req, reply, data, 6, 0x28, 0);
		break;
	case DISK_RESIZED:
		bytes = disk_condition(req, reply, data, 6, 0x2a, 9);
		break;
	case DISK_NOT_READY:
		bytes = disk_condition(req, reply, data, 2, 4, 1);
		break;
	case DISK_PROTECTED:
		CHECK(req->writing || req->command == PEER_SENSE);
		bytes = disk_condition(req, reply, data, 7, 0x27, 1);
		break;
	case DISK_STALE:
		/* The host may have written the data before losing the reply. */
		id = storage->last_id;
		control->fault = FAIL_CLOSE;
		break;
	case DISK_SHORT:
		if (req->command == PEER_REPORT) {
			memset(data, 0, bytes);
			data[3] = 16;	/* Only LUN zero made it across. */
			bytes = 16;
			break;
		}
		CHECK(req->writing && req->blocks > 1);
		bytes -= req->sector;
		break;
	case DISK_UNSUPPORTED:
		CHECK(req->command != PEER_RW || req->fua);
		lun_sense(reply, 5, req->fua ? 0x24 : 0x20);
		bytes = 0;
		break;
	case DISK_TIMEOUT:
		reply[30] = 9;	/* SRB_STATUS_TIMEOUT */
		bytes = 0;
		break;
	case DISK_ABORTED:
		put(reply + 24, 0xc0000120);	/* STATUS_CANCELLED */
		reply[30] = 2;
		bytes = 0;
		break;
	case DISK_ABORT_FAILED:
		reply[30] = 3;
		bytes = 0;
		break;
	case DISK_CMD_TIMEOUT:
		put(reply + 24, 0xc00000b5);	/* STATUS_IO_TIMEOUT */
		reply[30] = 0x0b;
		bytes = 0;
		break;
	case DISK_CANCEL_WAIT:
	case DISK_TIMEOUT_WAIT:
		/* No response until the client has posted RESETLUN. */
		CHECK(req->command == PEER_RW && !req->writing && !peer->delayed);
		peer->delayed = storage->last_id = id;
		if (req->reply == DISK_CANCEL_WAIT)
			disk_cancel_active();
		return;
	case DISK_CANCEL_AFTER:
		CHECK(req->command == PEER_RW && req->writing);
		break;
	case DISK_OK:
		if (req->command == PEER_REPORT) {
			CHECK(!req->lun && req->listed <= 3);
			memset(data, 0, bytes);
			bytes = 8;
			for (i = 0; i < 2; i++)
				if (req->listed & (1U << i)) {
					data[bytes + 1] = i;
					bytes += 8;
				}
			data[3] = bytes - 8;
		} else if (req->command == PEER_INQUIRY) {
			if (!req->blocks) {
				reply[30] = 8;	/* SRB_STATUS_NO_DEVICE */
				bytes = 0;
				break;
			}
			memset(data, 0, bytes);
			data[2] = 6;
			data[3] = 2;
			data[4] = 31;
			memcpy(data + 8, "Msft    Virtual Disk    1.0 ", 28);
		} else if (req->command == PEER_DEVICE_ID || req->command == PEER_SERIAL) {
			unsigned index = req->target * 64 + req->lun;

			bytes = lun_vpd(index < 2 ? &peer->identity[index] : NULL,
			    index, cdb[2], data, reply);
		} else if (req->command == PEER_RC10 || req->command == PEER_RC16)
			disk_capacity_reply(req, data, bytes);
		else if (req->command == PEER_SENSE)
			bytes = disk_condition(req, reply, data, 0, 0, 0);
		else if (req->command == PEER_FLUSH && peer->cached && req->target == peer->cache_target &&
		    req->lun == peer->cache_lun)
			memcpy(peer->stable, peer->image, peer->bytes);
		break;
	}
	if (bytes && req->command == PEER_RW)
		disk_transfer(peer, req, packet, bytes);
complete:
	memcpy(reply + 8, &id, sizeof(id));
	storage->last_id = id;
	put(reply + 40, bytes);
	iov.iov_base = (char *)reply;
	iov.iov_len = 16 + size;
	if (peer->notify) {
		CHECK(vmbus_txbr_empty(&storage->tx));
		disk_notify(storage, peer->notify);
	}
	CHECK(vmbus_txbr_write(&storage->tx, &iov, 1, &signal) == 0);
	CHECK(!!signal == !peer->notify);
	peer->notify = 0;
	if (peer->delayed) {
		/* Acknowledge reset first. Only this second packet retires
		 * the DMA request. No second interrupt should be necessary. */
		CHECK(req->command == PEER_RESET && !word(reply + 24));
		memcpy(reply + 8, &peer->delayed, sizeof(peer->delayed));
		reply[28] = size - 12;
		reply[30] = 2;
		CHECK(!vmbus_txbr_write(&storage->tx, &iov, 1, &signal) && !signal);
		peer->delayed = 0;
	}
	if (req->reply == DISK_CANCEL_AFTER)
		disk_cancel_active();
}

#endif /* DISK_PEER_H */
