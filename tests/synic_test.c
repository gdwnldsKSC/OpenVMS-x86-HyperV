/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 *
 * Stand-ins for amd64/hyperv_machdep.c. No privileged instructions or
 * real interrupts.
 */
#include <stdio.h>
#include <stdlib.h>
#include "vmbus_platform.h"

#ifndef VMBUS_USER_TEST
#error Build this test separately from the kernel register operations
#endif

#define CHECK(e) do { if (!(e)) { \
	fprintf(stderr, "SynIC line %d failed  %s\n", __LINE__, #e); \
	exit(EXIT_FAILURE); \
} } while (0)

static uint64_t regs[256], old[256];
static unsigned reads, writes, calls, pauses, ignore, ignore_next;
static uint32_t vendor, features, rights, iface;
static uint32_t order[96];

#define ENTRY_VA  0xffffffff90000000ULL
#define ENTRY_GPA 0x0000000a12345000ULL
#define INPUT_GPA 0x0000000123461000ULL

uint32_t
HV_VMBUS_CPUID(uint32_t leaf, uint32_t reg)
{
	switch (leaf) {
	case 1:
		return (0x80000000U);
	case 0x40000000:
		if (reg == 0) return (0x40000005);
		if (reg == 1) return (vendor);
		return (reg == 2 ? 0x666f736f : 0x76482074);
	case 0x40000001:
		return (iface);
	case 0x40000003:
		return (reg == 0 ? features : rights);
	default:
		CHECK(0);
		return (0);
	}
}

uint64_t
HV_VMBUS_RDMSR(uint32_t msr)
{
	CHECK((msr & 0xffffff00) == 0x40000000);
	reads++;
	return (regs[msr & 255]);
}

void
HV_VMBUS_WRMSR(uint32_t msr, uint64_t value)
{
	CHECK((msr & 0xffffff00) == 0x40000000 && writes < 96);
	msr &= 255;
	CHECK(msr == 0 || msr == 1 || msr == 0x80 || msr == 0x82 || msr == 0x83 || msr == 0x84 || msr == 0x92);
	order[writes++] = msr;
	if (writes != ignore && writes != ignore_next)
		regs[msr] = value;
}

void
HV_VMBUS_PAUSE(void)
{
	pauses++;
}

uint64_t
HV_VMBUS_CALL(uint64_t entry, uint64_t code, uint64_t gpa)
{
	CHECK(entry == ENTRY_VA && gpa == INPUT_GPA);
	CHECK(code == 0x5c || code == 0x5d);
	calls++;
	return (0);
}

/* Check ordering across the page, vector and SynIC, including a failed
 * vector drain. This fake dispatcher owns EOI. */
static int bound, fail_unbind;

static int
bind_test(void *arg, void (*isr)(void *), void *cookie, unsigned *vector)
{
	CHECK(!bound && !(regs[0x80] & 1));
	CHECK(isr == vmbus_handle_intr && cookie == arg);
	bound = 1;
	*vector = 0xb1;
	return (0);
}

static int
unbind_test(void *arg, unsigned vector)
{
	CHECK(bound && vector == 0xb1 && (regs[0x92] & 0x10000));
	CHECK(!(regs[0x80] & 1) && (regs[1] & 1));
	if (fail_unbind)
		return (EIO);
	bound = 0;
	return (0);
}

static void
notify_test(void *arg)
{
	CHECK(0);
}

static void
platform_test(struct vmbus_transport *t)
{
	static const struct vmbus_intr_ops ops = {
		bind_test, unbind_test, notify_test, NULL, false
	};
	struct vmbus_platform platform = { 0 };
	struct vmbus_softc bus = { 0 };
	unsigned before;

	t->polls = 8;
	regs[0] = 0x7abc010902040001ULL;
	regs[1] = 0x4000;
	memcpy(old, regs, sizeof(regs));
	before = writes;
#define START() vmbus_platform_start(&platform, t, &ops, &platform.intr, ENTRY_VA, ENTRY_GPA, 0)
	regs[2] = 1;
	CHECK(START() == ENXIO && !bound && writes == before);
	regs[2] = 0;
	t->input.paddr = ENTRY_GPA;
	CHECK(START() == EINVAL && !bound && writes == before);
	t->input.paddr = INPUT_GPA;
	regs[0x80] |= 1;
	CHECK(START() == EBUSY && !bound && writes == before);
	regs[0x80] = old[0x80];

	/* A failed SynIC install unwinds the vector and overlay too. */
	ignore = writes + 4;
	CHECK(START() == EIO && !bound && platform.transport == NULL);
	CHECK(memcmp(regs, old, sizeof(regs)) == 0);
	before = writes;
	CHECK(START() == 0 && START() == EBUSY && bound);
	CHECK(regs[0x92] == 0xb1 && order[before] == 1 && regs[1] == (ENTRY_GPA | 1));
	t->owner = &bus;
	CHECK(vmbus_platform_stop(&platform) == EBUSY && bound);
	t->owner = NULL;
	fail_unbind = 1;
	CHECK(vmbus_platform_stop(&platform) == EISCONN && bound);
	CHECK(regs[1] == (ENTRY_GPA | 1) && t->intr != NULL && !t->intr->enabled);
	fail_unbind = 0;
	CHECK(vmbus_platform_stop(&platform) == 0 && !bound);
	CHECK(memcmp(regs, old, sizeof(regs)) == 0 && t->intr == NULL);
	puts("PASS  vector, hypercall page and SynIC startup, EOI selection and cleanup");
}

int
main(void)
{
	static uint8_t memory[7 * 4096];
	struct hyperv_synic ctx = { 0 };
	struct vmbus_transport t = { 0 };
	struct vmbus_softc owner = { 0 };
	struct hyperv_dma *pages[] = {
		&t.msg, &t.event, &t.shared, &t.mnf1, &t.mnf2, &t.input
	};
	uint8_t *aligned;
	uint64_t event;
	unsigned before, i;

	aligned = memory + ((-(uintptr_t)memory) & 4095);
	for (i = 0; i < 6; i++) {
		pages[i]->vaddr = aligned + i * 4096;
		pages[i]->size = 4096;
		pages[i]->paddr = INPUT_GPA - (5 - i) * 4096;
	}
	regs[1] = ENTRY_GPA | 1;
	regs[0x83] = 0x4002;
	regs[0x82] = 0x8004;
	regs[0x92] = 0x10051;
	regs[0x80] = 0x10;
	regs[0x84] = 0;
	memcpy(old, regs, sizeof(regs));

#define SETUP() vmbus_synic_setup(&ctx, &t, 0xb1, ENTRY_VA, ENTRY_GPA)
	CHECK(SETUP() == ENXIO);
	vendor = 0x7263694d;
	CHECK(SETUP() == ENXIO);
	iface = 0x31237648;
	features = 0x64;
	CHECK(SETUP() == ENXIO);
	rights = 0x30;
	features &= ~4U;
	CHECK(SETUP() == ENXIO && reads == 0);
	features |= 4;

	CHECK(vmbus_synic_setup(&ctx, &t, 10, ENTRY_VA, ENTRY_GPA) == EINVAL);
	t.msg.paddr++;
	CHECK(SETUP() == EINVAL);
	t.msg.paddr--;
	t.input.size = 4095;
	CHECK(SETUP() == EINVAL);
	t.input.size = 4096;
	t.input.paddr = t.msg.paddr;
	CHECK(SETUP() == EINVAL);
	t.input.paddr = ENTRY_GPA;
	CHECK(SETUP() == EINVAL && reads == 0);
	t.input.paddr = INPUT_GPA;
	regs[1] = ENTRY_GPA;
	CHECK(SETUP() == ENXIO);
	regs[1] = (ENTRY_GPA + 4096) | 1;
	CHECK(SETUP() == ENXIO);
	regs[1] = old[1];
	regs[2] = 1;
	CHECK(SETUP() == ENXIO);
	regs[2] = 0;
	regs[0x83] |= 1;
	CHECK(SETUP() == EBUSY);
	regs[0x83] = old[0x83];
	regs[0x92] = 0;
	CHECK(SETUP() == EBUSY && writes == 0);
	regs[0x92] = old[0x92];

	CHECK(SETUP() == 0 && SETUP() == EBUSY);
	CHECK(writes == 4 && order[0] == 0x83 && order[1] == 0x82);
	CHECK(order[2] == 0x92 && order[3] == 0x80);
	CHECK(regs[0x83] == (t.msg.paddr | 3) && regs[0x82] == (t.event.paddr | 5));
	CHECK(regs[0x92] == 0x200b1 && regs[0x80] == 0x11);
	CHECK(t.hypercall(t.arg, 0x5c, INPUT_GPA) == 0);
	CHECK(t.hypercall(t.arg, 0x5d, INPUT_GPA) == 0);
	/* Refuse to call through an overlay replaced after setup. */
	regs[1] = (ENTRY_GPA + 4096) | 1;
	CHECK(t.hypercall(t.arg, 0x5c, INPUT_GPA) != 0 && calls == 2);
	regs[1] = old[1];
	CHECK(t.hypercall(t.arg, 0x5d, INPUT_GPA + 8) != 0);
	CHECK(t.hypercall(t.arg, 0xff, INPUT_GPA) != 0);
	t.eom(t.arg);
	t.poll(t.arg);
	CHECK(calls == 2 && order[4] == 0x84 && pauses == 1);
	t.owner = &owner;
	CHECK(vmbus_synic_teardown(&ctx) == EBUSY);
	t.owner = NULL;
	regs[2] = 1;
	CHECK(t.hypercall(t.arg, 0x5c, INPUT_GPA) != 0 && calls == 2);
	CHECK(vmbus_synic_teardown(&ctx) == EISCONN && writes == 5);
	regs[2] = 0;
	CHECK(vmbus_synic_teardown(&ctx) == 0);
	CHECK(order[5] == 0x80 && order[6] == 0x92 && order[7] == 0x82 && order[8] == 0x83);
	CHECK(t.hypercall == NULL && memcmp(regs, old, sizeof(regs)) == 0);

	/* Simulate a refused SINT write followed by a failed restore. */
	ignore = writes + 3;
	ignore_next = writes + 4;
	CHECK(SETUP() == EISCONN && t.hypercall != NULL && !ctx.ready);
	CHECK(t.hypercall(t.arg, 0x5c, INPUT_GPA) != 0);
	CHECK(vmbus_synic_teardown(&ctx) == 0 && t.hypercall == NULL);
	CHECK(memcmp(regs, old, sizeof(regs)) == 0);
	ignore = writes + 4;
	CHECK(SETUP() == EIO && t.hypercall == NULL);
	CHECK(memcmp(regs, old, sizeof(regs)) == 0);
	puts("PASS  SynIC feature gates, VP ownership, setup and rollback");

	/* Stop at a replaced SIEFP. A retry must leave the already restored
	 * SINT alone even if another user has since changed its vector. */
	CHECK(SETUP() == 0);
	before = writes;
	event = regs[0x82];
	regs[0x82] = event ^ 0x10000;
	CHECK(vmbus_synic_teardown(&ctx) == EISCONN);
	CHECK(!ctx.ready && ctx.installed == 2 && t.arg == &ctx);
	CHECK(writes == before + 2 && regs[0x82] == (event ^ 0x10000));
	CHECK(regs[0x80] == old[0x80] && regs[0x92] == old[0x92]);
	regs[0x82] = event;
	regs[0x92] ^= 1;
	CHECK(vmbus_synic_teardown(&ctx) == 0 && t.arg == NULL);
	CHECK(writes == before + 4 && regs[0x92] == (old[0x92] ^ 1));
	regs[0x92] = old[0x92];
	CHECK(memcmp(regs, old, sizeof(regs)) == 0);
	puts("PASS  SynIC teardown preserves foreign registers and resumes at SIEFP");
	platform_test(&t);
	return EXIT_SUCCESS;
}
