/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */
#ifndef DISK_PEER_H
#define DISK_PEER_H

#include "lun_peer.h"
#include "hyperv_busdma.h"
#include "disk_test.h"

struct disk_request {
	unsigned target, lun, sector;
	uint32_t lba, blocks;
	bool writing;
	enum disk_reply reply;
};

enum { DISK_FRAMES = 33 };

struct disk_peer {
	/* Two edge reads and at most two writes on these test disks. */
	struct disk_request request[4];
	unsigned count, calls;
	uint32_t first, bytes;
	uint8_t image[DISK_FRAMES * FRAME];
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
	uint64_t pos = (uint64_t)req->lba * req->sector, pfn;
	unsigned offset = word(packet + 28);
	unsigned i, page, first = 0, n, j;
	uint8_t *frame, *medium = NULL;

	if (peer->bytes) {
		uint64_t start = (uint64_t)(req->lba - peer->first) * req->sector;

		CHECK(req->lba >= peer->first && start + left <= peer->bytes);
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
			if (req->writing)
				memcpy(medium, frame, n);
			else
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

static void
disk_step(struct storage_peer *storage, struct disk_peer *peer, struct peer *control)
{
	const struct disk_request *req;
	uint8_t packet[32 + 8 * DISK_FRAMES + 64], reply[80] = { 0 };
	const uint8_t *vstor, *cdb;
	unsigned modern = storage->accepted >= 0x0501, size = modern ? 64 : 48;
	unsigned total, hlen, bytes, offset, blocks, i;
	uint32_t lba;
	uint64_t id;
	struct iovec iov;
	boolean_t signal;

	CHECK(storage->accepted && !storage->next && peer->mapped && peer->calls < peer->count);
	req = &peer->request[peer->calls++];
	total = vmbus_rxbr_available(&storage->rx);
	CHECK(total >= 40 + size + 8 && total <= sizeof(packet) + 8);
	total -= 8;	/* trailing ring index */
	hlen = total - size;
	CHECK(vmbus_rxbr_read(&storage->rx, packet, total, 0, &signal) == 0);
	CHECK(word(packet) == (9 | ((hlen / 8) << 16)));
	CHECK(word(packet + 4) == (0x10000 | (total / 8)));
	memcpy(&id, packet + 8, sizeof(id));
	CHECK(id && id != storage->last_id);
	CHECK(word(packet + 16) == 0 && word(packet + 20) == 1);
	bytes = word(packet + 24);
	offset = word(packet + 28);
	CHECK(bytes && bytes <= 128 * 1024 && offset < FRAME);
	CHECK(hlen == 32 + 8 * ((offset + bytes + FRAME - 1) / FRAME));

	vstor = packet + hlen;
	cdb = vstor + 28;
	CHECK(word(vstor) == 3 && word(vstor + 4) == 1 && word(vstor + 8) == 0);
	CHECK(word(vstor + 12) == size - 12 && !vstor[16] && !vstor[17]);
	CHECK(vstor[18] == req->target && vstor[19] == req->lun);
	CHECK(vstor[20] == 10 && vstor[21] == (modern ? 20 : 18));
	CHECK(vstor[22] == !req->writing && !vstor[23] && word(vstor + 24) == bytes);
	CHECK(cdb[0] == (req->writing ? 0x2a : 0x28) && !cdb[1] && !cdb[6]);
	lba = ((uint32_t)cdb[2] << 24) | (cdb[3] << 16) | (cdb[4] << 8) | cdb[5];
	blocks = (cdb[7] << 8) | cdb[8];
	CHECK(lba == req->lba && blocks && blocks == req->blocks);
	CHECK(bytes == blocks * req->sector);
	for (i = 9; i < 20; i++)
		CHECK(!cdb[i]);
	if (modern) {
		CHECK(!word(vstor + 48) && word(vstor + 52) == (req->writing ? 0x88 : 0x48));
		CHECK(word(vstor + 56) == 60 && !word(vstor + 60));
	}

	put(reply, 0x0002000b);
	put(reply + 4, (16 + size) / 8);
	put(reply + 16, 1);
	reply[28] = size - 12;
	reply[30] = 1;
	switch (req->reply) {
	case DISK_ERROR:
		lun_sense(reply, 3, req->writing ? 0x0c : 0x11);
		bytes = 0;
		break;
	case DISK_EMPTY:
		lun_sense(reply, 2, 0x3a);
		bytes = 0;
		break;
	case DISK_PROTECTED:
		CHECK(req->writing);
		lun_sense(reply, 7, 0x27);
		reply[57] = 1;	/* hardware write protected */
		bytes = 0;
		break;
	case DISK_STALE:
		/* The host may have written the data before losing the reply. */
		id = storage->last_id;
		control->fault = FAIL_CLOSE;
		break;
	case DISK_SHORT:
		CHECK(req->writing && blocks > 1);
		bytes -= req->sector;
		break;
	case DISK_OK:
		break;
	}
	if (bytes)
		disk_transfer(peer, req, packet, bytes);
	memcpy(reply + 8, &id, sizeof(id));
	storage->last_id = id;
	put(reply + 40, bytes);
	iov.iov_base = (char *)reply;
	iov.iov_len = 16 + size;
	CHECK(vmbus_txbr_write(&storage->tx, &iov, 1, &signal) == 0 && signal);
}

#endif /* DISK_PEER_H */
