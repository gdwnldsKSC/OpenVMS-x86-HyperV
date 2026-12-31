/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 *
 * Process-private registers and message peer. No privileged instructions.
 */
#include <stdio.h>
#include <stdlib.h>
#include "vmbus_platform.h"
#include "vms_boot.h"

#if !defined(VMBUS_USER_TEST) || !defined(HV_BOOT_CONTACT) || !defined(HV_BOOT_DIAG)
#error Build the contact test with simulated registers and diagnostic tracing
#endif

#define CHECK(e) do { if (!(e)) { \
	fprintf(stderr, "Contact line %d failed  %s\n", __LINE__, #e); \
	exit(EXIT_FAILURE); \
} } while (0)
#define ENTRY_VA  0xffffffff90000000ULL
#define ENTRY_GPA 0x12345000ULL
#define CONTACT(n) vmbus_boot_contact(&platform, &t, &bus, ENTRY_VA, ENTRY_GPA, (n))

static struct vmbus_platform platform;
static struct vmbus_transport t;
static struct vmbus_softc bus;
static uint64_t regs[256], old[256];
static unsigned writes, contacts, unloads, reply, eoms;
static bool fail_post, lose_ack, fail_setup, fail_restore;
volatile unsigned hv_boot_irqs;

void
hv_boot_trace(enum hv_event event, unsigned a, unsigned b, unsigned c)
{
	CHECK((unsigned)event < HV_EVT_COUNT);
}

uint32_t
HV_VMBUS_CPUID(uint32_t leaf, uint32_t reg)
{
	static const uint32_t vendor[] = { 0x40000005, 0x7263694d, 0x666f736f, 0x76482074 };

	switch (leaf) {
	case 1: return (0x80000000U);
	case 0x40000000: return (vendor[reg]);
	case 0x40000001: return (0x31237648);
	case 0x40000003: return (reg == 0 ? 0x64 : 0x30);
	default: CHECK(0); return (0);
	}
}

uint64_t
HV_VMBUS_RDMSR(uint32_t msr)
{
	CHECK((msr & 0xffffff00) == 0x40000000);
	return (regs[msr & 255]);
}

void
HV_VMBUS_PAUSE(void)
{
}

void
HV_VMBUS_WRMSR(uint32_t msr, uint64_t value)
{
	struct vmbus_message *slot = t.msg.vaddr;

	CHECK((msr & 0xffffff00) == 0x40000000 && ++writes < 128);
	msr &= 255;
	/* No writes to any SINT or to the existing SCONTROL. Only EOM
	 * makes a posted reply visible to the guest, including a late ACK. */
	if (msr == 0x84) {
		CHECK(!value && (regs[0x83] & 1) && (regs[0x82] & 1));
		eoms++;
		if (!reply || (lose_ack && reply == 17))
			return;
		slot += VMBUS_SINT_MESSAGE;
		CHECK(!slot->msg_type);
		memset(slot, 0, sizeof(*slot));
		slot->msg_data[0] = reply;
		slot->msg_dsize = reply == 15 ? 16 : 8;
		slot->msg_data[8] = reply == 15;
		slot->msg_type = HYPERV_MSGTYPE_CHANNEL;
		reply = 0;
		return;
	}
	CHECK(msr == 0 || msr == 1 || msr == 0x83 || msr == 0x82);
	if (msr == 0)
		CHECK(!(regs[1] & 1) && (!value || value == HV_CONTACT_ID));
	if (msr == 1)
		CHECK(regs[0] == HV_CONTACT_ID && !(regs[0x83] & 1) && !(regs[0x82] & 1));
	if (msr == 0x82 && ((value & 1) ? fail_setup : fail_restore))
		return;
	regs[msr] = value;
}

uint64_t
HV_VMBUS_CALL(uint64_t entry, uint64_t code, uint64_t gpa)
{
	struct hypercall_postmsg_in *in = t.input.vaddr;
	struct vmbus_chanmsg_connect req;

	CHECK(entry == ENTRY_VA && code == HYPERCALL_POST_MESSAGE && gpa == t.input.paddr);
	CHECK(regs[0] == HV_CONTACT_ID && regs[1] == (ENTRY_GPA | 1));
	CHECK(regs[0x83] == (t.msg.paddr | 3) && regs[0x82] == (t.event.paddr | 5));
	CHECK(!reply && !t.intr && in->hc_connid == 1 && in->hc_msgtype == 1);
	memcpy(&req, in->hc_data, sizeof(req));
	if (req.chm_hdr.chm_type == 14) {
		CHECK(!contacts++ && !unloads && in->hc_dsize == sizeof(req));
		CHECK(req.chm_ver == VMBUS_VERSION_WIN10 && req.chm_evtflags == t.shared.paddr);
		CHECK(req.chm_mnf1 == t.mnf1.paddr && req.chm_mnf2 == t.mnf2.paddr);
		if (fail_post)
			return (5);
		reply = 15;
	} else {
		CHECK(req.chm_hdr.chm_type == 16 && in->hc_dsize == 8);
		CHECK(contacts == 1 && !unloads++);
		reply = 17;
	}
	return (0);
}

static void
restored(void)
{
	CHECK(!memcmp(regs, old, sizeof(regs)) && !reply && !hv_boot_irqs);
	CHECK(!platform.transport && !platform.synic.transport && !platform.hc.hc_addr);
	CHECK(!bus.arg && !t.owner && !t.intr && !t.arg && !t.hypercall && !t.poll && !t.eom);
	writes = contacts = unloads = eoms = 0;
}

int
main(void)
{
	static uint8_t memory[7 * 4096];
	struct hyperv_dma *pages[] = { &t.msg, &t.event, &t.shared, &t.mnf1, &t.mnf2, &t.input };
	uint8_t *base = memory + ((-(uintptr_t)memory) & 4095);
	unsigned i;

	for (i = 0; i < 6; ++i) {
		pages[i]->vaddr = base + i * 4096;
		pages[i]->paddr = 0x200000 + i * 4096;
		pages[i]->size = 4096;
	}
	for (i = 0; i < 16; ++i)
		regs[0x90 + i] = MSR_HV_SINT_MASKED;
	regs[0x80] = 1;
	regs[0x83] = 2;
	regs[0x82] = 4;
	memcpy(old, regs, sizeof(regs));
	CHECK(CONTACT(1) != 0 && !writes);
	t.polls = 8;
	CHECK(CONTACT(2) != 0 && !writes);
#define REFUSE(field, value) do { field = (value); CHECK(CONTACT(1) != 0 && !writes); } while (0)
	REFUSE(t.owner, &bus); t.owner = NULL;
	REFUSE(t.input.paddr, ENTRY_GPA); t.input.paddr = 0x205000;
#define BUSY(r, value) do { REFUSE(regs[r], value); regs[r] = old[r]; } while (0)
	BUSY(2, 1); BUSY(0x80, 0); BUSY(0, HV_CONTACT_ID); BUSY(1, 1); BUSY(1, 2);
	BUSY(0x83, 1); BUSY(0x82, 1); BUSY(0x9f, 0);
	BUSY(0x91, MSR_HV_SINT_MASKED | MSR_HV_SINT_POLLING);
	BUSY(0x92, MSR_HV_SINT_MASKED | 0xde);
	restored();
	puts("PASS  contact refuses busy registers, foreign pages and multiple processors");

	fail_setup = true;
	CHECK(CONTACT(1) != 0 && writes && !contacts);
	fail_setup = false;
	restored();
	fail_post = true;
	CHECK(CONTACT(1) != 0 && contacts == 1 && !unloads);
	fail_post = false;
	restored();
	CHECK(!CONTACT(1) && contacts == 1 && unloads == 1 && eoms >= 2);
	restored();
	puts("PASS  masked CONNECT and UNLOAD via EOM, setup and post rollback");

	lose_ack = true;
	CHECK(CONTACT(1) == EISCONN && t.owner == &bus && t.unloading && platform.transport == &t);
	CHECK(vmbus_platform_stop(&platform) == EBUSY && (regs[0x83] & 1));
	lose_ack = false;
	CHECK(!vmbus_transport_disconnect(&bus) && unloads == 1);
	fail_restore = true;
	CHECK(vmbus_platform_stop(&platform) == EISCONN && platform.transport == &t);
	fail_restore = false;
	CHECK(!vmbus_platform_stop(&platform));
	restored();
	puts("PASS  retained state on lost ACK and failed restore, no duplicate UNLOAD");
	return (EXIT_SUCCESS);
}
