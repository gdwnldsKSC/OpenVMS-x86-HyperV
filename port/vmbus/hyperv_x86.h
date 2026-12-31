/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */
#ifndef VMS_HYPERV_X86_H
#define VMS_HYPERV_X86_H

#include "hyperv_machdep.h"

#ifdef HV_BOOT_CONTACT
/* Guest identity on the E9.2-4 compatibility path. The high byte is
 * the TLFS FreeBSD encoding, not a new vendor assignment. */
#define HV_CONTACT_ID 0x82000000000d0000ULL
#endif

struct hypercall_ctx {
	uint64_t hc_addr, hc_paddr;
	uint64_t hc_saved, hc_id;
	bool hc_borrowed, hc_id_owned;
};

/*
 * Zero before first use. Serialize partition-wide setup and teardown on VP 0.
 * Supply a dedicated resident, executable VA and its actual 4 KiB GPA.
 * guest_id is used only when no ID is registered. Supply the authorized
 * OpenVMS identity or zero to require a pre-existing registration.
 * Stop all users, including SynIC, before disable. EISCONN retains the
 * mapping and context until a subsequent hypercall_disable succeeds.
 */
int hypercall_page_setup(struct hypercall_ctx *, uint64_t va, uint64_t gpa,
    uint64_t guest_id);
int hypercall_disable(struct hypercall_ctx *);

#endif /* VMS_HYPERV_X86_H */
