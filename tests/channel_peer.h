/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */
#ifndef CHANNEL_PEER_H
#define CHANNEL_PEER_H

#include <stdlib.h>
#include "loopback.h"

#define CHECK(expr) do { \
	if (!(expr)) { \
		fprintf(stderr, "%s line %d failed  %s\n", __FILE__, __LINE__, #expr); \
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
extern const uint64_t base_pfn;
extern const struct hyperv_guid storage;

struct peer {
	enum fault fault;
	unsigned pages, tx_pages, sent, offer, reply, vp;
	const uint64_t *pfns;
	uint32_t handle;
	char trace[32];
	uint8_t open_data[120];
};

uint32_t word(const uint8_t *);
void put(uint8_t *, uint32_t);
int post_message(void *, const void *, size_t);
int receive_message(void *, struct vmbus_message *);

#endif /* CHANNEL_PEER_H */
