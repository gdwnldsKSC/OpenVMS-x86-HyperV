/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 *
 * OpenVMS x86-64 bindings for FreeBSD vmbus_br.c.
 */
#ifndef VMS_RING_H
#define VMS_RING_H

#if !defined(__VMS) || !defined(__x86_64) || \
    (defined(VMBUS_KERNEL) == defined(VMBUS_USER_TEST))
#error Select the OpenVMS x86-64 kernel or user test binding
#endif

#ifdef VMBUS_USER_TEST
#include <assert.h>
#define KASSERT(condition, message) assert(condition)
#else
/* FreeBSD non-INVARIANTS build. No calls to user-mode diagnostics. */
#define KASSERT(condition, message) ((void)0)
#define vmbus_chan_printf(c, ...) ((void)0)
#define __predict_false(condition) (condition)
#endif
#include <builtins.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <sys/uio.h>

typedef int boolean_t;
#define TRUE 1
#define FALSE 0

/*
 * The longword lock needs a quadword-aligned address. The single-VP caller
 * must serialize access. Never reenter this polling path from an AST or ISR.
 */
struct mtx {
	union {
		uint64_t alignment;
		volatile uint32_t word;
	} lock;
};

#define mtx_init(m, name, type, flags) ((m)->lock.word = 0)
#define mtx_destroy(m) KASSERT((m)->lock.word == 0, ("lock held"))
#define mtx_lock_spin(m) ((void)__LOCK_LONG(&(m)->lock.word))
#define mtx_unlock_spin(m) ((void)__UNLOCK_LONG(&(m)->lock.word))

/* Aligned longword accesses on x86-64, with conservative full barriers. */
#define mb() __MB()
#define __compiler_membar() __MB()

static __inline uint32_t
atomic_load_acq_32(const volatile uint32_t *p)
{
	uint32_t value = *p;

	__MB();
	return value;
}

static __inline void
atomic_store_rel_32(volatile uint32_t *p, uint32_t value)
{
	__MB();
	*p = value;
}

/* SynIC flags are shared with the host. Preserve adjacent channels. */
static __inline void
vmbus_set_bits(volatile uint32_t *p, uint32_t mask)
{
	(void)__ATOMIC_OR_LONG(p, mask);
}

static __inline uint32_t
vmbus_clear_bits(volatile uint32_t *p, uint32_t mask)
{
	return __ATOMIC_AND_LONG(p, ~mask);
}

#endif /* VMS_RING_H */
