/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */
#ifndef READ_PEER_H
#define READ_PEER_H

#include "lun_peer.h"
#include "hyperv_busdma.h"

/* One QIO may need several consecutive READ(10) commands. */
struct read_request {
	unsigned target, lun, sector, calls;
	uint32_t lba, remaining;
	int fault;
};

enum { READ_FRAMES = 33 };

struct read_peer {
	struct read_request request;
	bool mapped;
	uint64_t frames[READ_FRAMES];
	uint64_t data[READ_FRAMES][FRAME / 8];
};

static uint64_t
read_pfn(unsigned index)
{
	return (base_pfn + 2048 + 7 * ((13 * index) % READ_FRAMES));
}

static void
read_map(struct read_peer *peer, struct hyperv_dma *dma)
{
	unsigned i;

	CHECK(!peer->mapped && !dma->vaddr);
	for (i = 0; i < READ_FRAMES; i++)
		peer->frames[i] = read_pfn(i);
	dma->vaddr = peer->data;
	dma->paddr = peer->frames[0] * FRAME;
	dma->size = sizeof(peer->data);
	dma->pages = peer->frames;
	dma->page_count = READ_FRAMES;
	peer->mapped = true;
}

/* Resolve guest frames independently of the PFN array given to the driver.
 * Only the first segment starts at the supplied in-page offset. */
static void
read_scatter(struct read_peer *peer, const uint8_t *packet)
{
	const struct read_request *req = &peer->request;
	uint64_t pos = (uint64_t)req->lba * req->sector, pfn;
	unsigned left = word(packet + 24), offset = word(packet + 28);
	unsigned i, page, first = 0, n, j;
	uint8_t *dst;

	for (i = 0; left; i++) {
		memcpy(&pfn, packet + 32 + i * 8, sizeof(pfn));
		for (page = 0; page < READ_FRAMES && read_pfn(page) != pfn; page++)
			;
		CHECK(page < READ_FRAMES);
		if (!i)
			first = page;
		CHECK(page == first + i);
		dst = (uint8_t *)peer->data[page] + offset;
		n = FRAME - offset;
		if (n > left)
			n = left;
		for (j = 0; j < n; j++, pos++)
			dst[j] = (uint8_t)(req->target * 71 + req->lun * 13 + (pos >> 9) + pos);
		left -= n;
		offset = 0;
	}
}

static void
read_step(struct storage_peer *storage, struct read_peer *peer, struct peer *control)
{
	struct read_request *req = &peer->request;
	uint8_t packet[32 + 8 * READ_FRAMES + 64], reply[80] = { 0 };
	const uint8_t *vstor, *cdb;
	unsigned modern = storage->accepted >= 0x0501, size = modern ? 64 : 48;
	unsigned total, hlen, bytes, offset, blocks, i;
	uint32_t lba;
	uint64_t id;
	struct iovec iov;
	boolean_t signal;

	CHECK(storage->accepted && !storage->next && peer->mapped && req->remaining);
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
	CHECK(vstor[22] == 1 && !vstor[23] && word(vstor + 24) == bytes);
	CHECK(cdb[0] == 0x28 && !cdb[1] && !cdb[6]);
	lba = ((uint32_t)cdb[2] << 24) | (cdb[3] << 16) | (cdb[4] << 8) | cdb[5];
	blocks = (cdb[7] << 8) | cdb[8];
	CHECK(lba == req->lba && blocks && blocks <= req->remaining);
	CHECK(bytes == blocks * req->sector);
	for (i = 9; i < 20; i++)
		CHECK(!cdb[i]);
	if (modern) {
		CHECK(!word(vstor + 48) && word(vstor + 52) == 0x48);
		CHECK(word(vstor + 56) == 60 && !word(vstor + 60));
	}

	read_scatter(peer, packet);
	req->calls++;
	req->lba += blocks;
	req->remaining -= blocks;
	put(reply, 0x0002000b);
	put(reply + 4, (16 + size) / 8);
	put(reply + 16, 1);
	reply[28] = size - 12;
	reply[30] = 1;
	if (!req->remaining && req->fault == 1) {
		lun_sense(reply, 3, 0x11);	/* unrecovered read error */
		bytes = 0;
	} else if (!req->remaining && req->fault == 3) {
		lun_sense(reply, 2, 0x3a);	/* medium not present */
		bytes = 0;
	} else if (!req->remaining && req->fault == 2) {
		id = storage->last_id;
		control->fault = FAIL_CLOSE;
	}
	memcpy(reply + 8, &id, sizeof(id));
	storage->last_id = id;
	put(reply + 40, bytes);
	iov.iov_base = (char *)reply;
	iov.iov_len = 16 + size;
	CHECK(vmbus_txbr_write(&storage->tx, &iov, 1, &signal) == 0 && signal);
}

#endif /* READ_PEER_H */
