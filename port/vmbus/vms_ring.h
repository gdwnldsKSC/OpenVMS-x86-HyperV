/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 *
 * OpenVMS x86-64 user-mode bindings for FreeBSD vmbus_br.c.
 */
#ifndef VMS_RING_H
#define VMS_RING_H

#if !defined(__VMS) || !defined(__x86_64) || !defined(VMBUS_USER_TEST)
#error This binding is for the OpenVMS x86-64 user-mode ring test only
#endif

#include <assert.h>
#include <builtins.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <sys/uio.h>

typedef int boolean_t;
#define TRUE 1
#define FALSE 0
#define KASSERT(condition, message) assert(condition)

/*
 * The longword lock needs a quadword-aligned address. No AST or interrupt
 * can enter the ring in this test. A driver must also handle IPL and ASTs.
 */
struct mtx {
	union {
		uint64_t alignment;
		volatile uint32_t word;
	} lock;
};

#define mtx_init(m, name, type, flags) ((m)->lock.word = 0)
#define mtx_destroy(m) assert((m)->lock.word == 0)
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

#endif /* VMS_RING_H */
