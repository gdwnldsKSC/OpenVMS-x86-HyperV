/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */
#ifndef DISK_TEST_H
#define DISK_TEST_H

#include "peer_fault.h"

/* Expected commands on the in-memory storage peer, in wire order. */
enum disk_reply {
	DISK_OK, DISK_ERROR, DISK_STALE, DISK_EMPTY, DISK_PROTECTED, DISK_SHORT,
	DISK_UNSUPPORTED, DISK_TIMEOUT, DISK_CHANGE, DISK_RESIZED, DISK_NO_SENSE,
	DISK_NOT_READY, DISK_ABORTED, DISK_ABORT_FAILED, DISK_CMD_TIMEOUT,
	DISK_CANCEL_AFTER, DISK_CANCEL_WAIT, DISK_TIMEOUT_WAIT
};

void child_retry(enum fault, enum response, unsigned limit);
void child_trace(const char *);
void disk_expect(unsigned, unsigned, bool, uint64_t, uint32_t, enum disk_reply);
void disk_expect_fua(unsigned, unsigned, bool, uint64_t, uint32_t, enum disk_reply);
void disk_expect_flush(unsigned, unsigned, enum disk_reply);
void disk_expect_reset(unsigned, unsigned, enum disk_reply);
void disk_cancel_active(void);
void disk_expect_tur(unsigned, unsigned, enum disk_reply);
void disk_expect_sense(unsigned, unsigned, enum disk_reply);
void disk_expect_capacity(unsigned, unsigned, uint64_t blocks, unsigned sector, enum disk_reply);
const uint8_t *disk_cache(unsigned target, unsigned lun, uint32_t bytes);
void disk_done(unsigned);
uint8_t *disk_image(uint64_t first, uint32_t bytes);

#endif /* DISK_TEST_H */
