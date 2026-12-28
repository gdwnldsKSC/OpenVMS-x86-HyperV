/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 *
 * Synthetic registers and addresses only. No hypercall is executed.
 */
#include <stdio.h>
#include <stdlib.h>
#include "hyperv_x86.h"

#ifndef VMBUS_USER_TEST
#error Link with the test register operations only
#endif

#define CHECK(e) do { if (!(e)) { \
	fprintf(stderr, "Hypercall line %d failed  %s\n", __LINE__, #e); \
	exit(EXIT_FAILURE); \
} } while (0)

/* Synthetic identifiers for the register model, never used on a host. */
#define TEST_ID		0x7abc010902040001ULL
#define VA		0xffffffff90000000ULL
#define GPA		0x0000000a12345000ULL
#define SAVED		0x0000000012345aacULL
#define ACTIVE		(GPA | 0xaadULL)

static uint64_t id, page, vp;
static unsigned reads, writes, ignore, refuse_enable;
static uint32_t features;

uint32_t
HV_VMBUS_CPUID(uint32_t leaf, uint32_t reg)
{
	static const uint32_t vendor[] = {
	    0x40000005, 0x7263694d, 0x666f736f, 0x76482074
	};

	switch (leaf) {
	case 1:
		return (0x80000000U);
	case 0x40000000:
		return (vendor[reg]);
	case 0x40000001:
		return (0x31237648);
	case 0x40000003:
		return (reg == 0 ? features : 0x30);
	default:
		return (0);
	}
}

uint64_t
HV_VMBUS_RDMSR(uint32_t msr)
{
	reads++;
	switch (msr) {
	case 0x40000000: return (id);
	case 0x40000001: return (page);
	case 0x40000002: return (vp);
	default: CHECK(0); return (0);
	}
}

void
HV_VMBUS_WRMSR(uint32_t msr, uint64_t value)
{
	CHECK(vp == 0);
	writes++;
	if (msr == 0x40000000) {
		CHECK((page & 1) == 0);
		if (writes != ignore)
			id = value;
	} else {
		CHECK(msr == 0x40000001 && id != 0);
		CHECK((page & 2) == 0 && (value & 2) == 0);
		CHECK((value & 0xffc) == (page & 0xffc));
		if (writes != ignore)
			page = refuse_enable ? value & ~1ULL : value;
	}
}

void HV_VMBUS_PAUSE(void) { CHECK(0); }

uint64_t
HV_VMBUS_CALL(uint64_t entry, uint64_t code, uint64_t input)
{
	(void)entry;
	(void)code;
	(void)input;
	CHECK(0);
	return (5);
}

int
main(void)
{
	struct hypercall_ctx ctx = { 0 };
	unsigned before;

#define SETUP(value) hypercall_page_setup(&ctx, VA, GPA, (value))
	CHECK(SETUP(TEST_ID) == ENXIO && reads == 0);
	features = 0x64;
	CHECK(hypercall_page_setup(&ctx, VA + 1, GPA, 0) == EINVAL);
	CHECK(hypercall_page_setup(&ctx, VA, GPA + 1, 0) == EINVAL);
	CHECK(reads == 0);
	vp = 1;
	CHECK(SETUP(TEST_ID) == ENXIO && writes == 0);
	vp = 0;
	CHECK(SETUP(0) == EINVAL && SETUP(1) == EINVAL);
	CHECK(SETUP(TEST_ID | (1ULL << 63)) == EINVAL);
	page = SAVED | 2;
	CHECK(SETUP(TEST_ID) == EBUSY && writes == 0);

	/* An existing page can be borrowed, including a locked mapping. */
	id = TEST_ID;
	page = SAVED | 1;
	CHECK(SETUP(0) == EBUSY);
	page = ACTIVE | 2;
	CHECK(SETUP(0) == 0 && ctx.hc_borrowed);
	CHECK(ctx.hc_addr == VA && ctx.hc_paddr == GPA);
	CHECK(SETUP(0) == EBUSY && hypercall_disable(&ctx) == 0);
	CHECK(page == (ACTIVE | 2) && ctx.hc_addr == 0 && writes == 0);

	/* Preserve an existing ID and the complete disabled register. */
	page = SAVED;
	CHECK(SETUP(0) == 0 && page == ACTIVE && writes == 1);
	vp = 1;
	CHECK(hypercall_disable(&ctx) == EISCONN && ctx.hc_addr == VA);
	vp = 0;
	CHECK(hypercall_disable(&ctx) == 0 && page == SAVED);
	CHECK(id == TEST_ID && writes == 2);

	/* Reject ID installation, then a refused page enable. */
	id = 0;
	ignore = writes + 1;
	CHECK(SETUP(TEST_ID) == EIO && ctx.hc_addr == 0 && id == 0);
	ignore = writes + 2;
	CHECK(SETUP(TEST_ID) == EIO && ctx.hc_addr == 0 && id == 0);
	CHECK(page == SAVED);

	/* PFN accepted without enable, followed by a failed page restore. */
	refuse_enable = 1;
	ignore = writes + 3;
	CHECK(SETUP(TEST_ID) == EISCONN && ctx.hc_addr == VA);
	CHECK(id == TEST_ID && page == (ACTIVE & ~1ULL));
	refuse_enable = 0;
	CHECK(hypercall_disable(&ctx) == 0 && id == 0 && page == SAVED);

	/* Never undo a replacement mapping, new lock or changed identity. */
	CHECK(SETUP(TEST_ID) == 0 && page == ACTIVE && id == TEST_ID);
	before = writes;
	page = ACTIVE + 4096;
	CHECK(hypercall_disable(&ctx) == EISCONN);
	page = ACTIVE | 2;
	CHECK(hypercall_disable(&ctx) == EISCONN);
	page = ACTIVE;
	id++;
	CHECK(hypercall_disable(&ctx) == EISCONN && writes == before);
	id = TEST_ID;
	ignore = writes + 2;
	CHECK(hypercall_disable(&ctx) == EISCONN && page == SAVED);
	CHECK(ctx.hc_addr == VA && id == TEST_ID);
	CHECK(hypercall_disable(&ctx) == 0 && ctx.hc_addr == 0);
	CHECK(id == 0 && page == SAVED && writes == before + 3);
	puts("PASS  hypercall page identity, ownership, lock and rollback");
	return EXIT_SUCCESS;
}
