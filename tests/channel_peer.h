/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */
#ifndef CHANNEL_PEER_H
#define CHANNEL_PEER_H

#include <stdlib.h>
#include "loopback.h"
#include "peer_fault.h"

#define CHECK(expr) do { \
	if (!(expr)) { \
		fprintf(stderr, "%s line %d failed  %s\n", __FILE__, __LINE__, #expr); \
		exit(EXIT_FAILURE); \
	} \
} while (0)

enum { FRAME = 4096, RELID = 37, VP = 3, TX_PAGES = 2 };
extern const uint64_t base_pfn;
extern const struct hyperv_guid storage;

struct peer {
	enum fault fault;
	unsigned pages, tx_pages, sent, offer, reply, vp;
	const uint64_t *pfns;
	uint32_t handle;
	uint8_t disconnect_size;	/* Override the teardown reply length for fault tests. */
	bool fail_first_close;
	char trace[128];
	uint8_t open_data[120];
};

uint32_t word(const uint8_t *);
void put(uint8_t *, uint32_t);
int post_message(void *, const void *, size_t);
int receive_message(void *, struct vmbus_message *);

#endif /* CHANNEL_PEER_H */
