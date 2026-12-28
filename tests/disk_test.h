/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */
#ifndef DISK_TEST_H
#define DISK_TEST_H

/* Expected commands on the in-memory storage peer, in wire order. */
enum disk_reply {
	DISK_OK, DISK_ERROR, DISK_STALE, DISK_EMPTY, DISK_PROTECTED, DISK_SHORT
};

void disk_expect(unsigned, unsigned, bool, uint32_t, uint32_t, enum disk_reply);
void disk_done(unsigned);
uint8_t *disk_image(uint32_t first, uint32_t bytes);

#endif /* DISK_TEST_H */
