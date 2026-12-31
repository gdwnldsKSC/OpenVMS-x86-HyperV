/*- SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2022 Microsoft Corp.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice unmodified, this list of conditions, and the following
 *    disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 * IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT
 * NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 * THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/* FreeBSD 14.3 vmbus/x86/hyperv_reg.h and vmbus/hyperv_common_reg.h. */
#ifndef VMS_HYPERV_MACHDEP_H
#define VMS_HYPERV_MACHDEP_H

#include "vmbus_transport.h"

#define MSR_HV_VP_INDEX			0x40000002
#define MSR_HV_SCONTROL			0x40000080
#define MSR_HV_SIEFP            0x40000082
#define MSR_HV_SIMP             0x40000083
#define MSR_HV_EOM			0x40000084
#define MSR_HV_SINT0			0x40000090
#define MSR_HV_SINT_AUTOEOI		0x00020000ULL
#define CPUID_LEAF_HV_FEATURES		0x40000003
#define MSR_HV_HYPERCALL		0x40000001
#define MSR_HV_HYPERCALL_ENABLE		0x0001ULL
#define MSR_HV_HYPERCALL_PGSHIFT	12
#define MSR_HV_SCTRL_ENABLE		0x0001ULL
#define MSR_HV_SCTRL_RSVD_MASK		0xfffffffffffffffeULL
#define MSR_HV_SIEFP_ENABLE		0x0001ULL
#define MSR_HV_SIEFP_RSVD_MASK		0x0ffeULL
#define MSR_HV_SIEFP_PGSHIFT		12
#define MSR_HV_SIEFP_PGMASK		(~0ULL << MSR_HV_SIEFP_PGSHIFT)
#define MSR_HV_SIMP_ENABLE		0x0001ULL
#define MSR_HV_SIMP_RSVD_MASK		0x0ffeULL
#define MSR_HV_SIMP_PGSHIFT		12
#define	MSR_HV_SIMP_PGMASK		(~0ULL << MSR_HV_SIMP_PGSHIFT)
#define MSR_HV_SINT_VECTOR_MASK		0x00ffULL
#define MSR_HV_SINT_RSVD1_MASK		0xff00ULL
#define MSR_HV_SINT_MASKED		0x00010000ULL
#define MSR_HV_SINT_POLLING		0x00040000ULL
#ifdef HV_BOOT_CONTACT
#define HV_SINT_POLL_AVAILABLE		(1U << 17)	/* Features EDX */
#define HV_REF_COUNT_AVAILABLE		(1U << 1)	/* Features EAX */
#define MSR_HV_TIME_REF_COUNT		0x40000020
#endif
#define MSR_HV_SINT_RSVD2_MASK		0xfffffffffffc0000ULL
#define MSR_HV_SINT_RSVD_MASK		(MSR_HV_SINT_RSVD1_MASK |	\
					 MSR_HV_SINT_RSVD2_MASK)
#define CPUID_LEAF_HV_MAXLEAF		0x40000000
#define CPUID_LEAF_HV_INTERFACE		0x40000001
#define CPUID_HV_IFACE_HYPERV		0x31237648	/* HV#1 */

struct hyperv_synic {
	struct vmbus_transport *transport;
	uint64_t entry_va, entry_gpa;
	uint64_t saved[4], active[4];
	unsigned installed;
	bool ready;
#ifdef HV_BOOT_CONTACT
	uint16_t last_status;
#endif
};

/* Read-only CPUID check. No MSRs, guest ID changes or hypercalls. */
bool hyperv_identify(void);
int vmbus_synic_probe(struct vmbus_transport *, uint64_t, uint64_t);

#ifdef HV_BOOT_CONTACT
/* Diagnostic contact and unload on VP 0. Use SINT2 polling when offered,
 * otherwise keep SINT2 masked. Never enable interrupt delivery. */
uint32_t HV_VMBUS_CPUID(uint32_t, uint32_t);
uint64_t HV_VMBUS_RDMSR(uint32_t);
int vmbus_masked_probe(struct vmbus_transport *, uint64_t, uint64_t);
int vmbus_masked_setup(struct hyperv_synic *, struct vmbus_transport *,
    uint64_t, uint64_t);
#endif

/*
 * Keep the caller pinned to VP 0 for all operations. Supply a registered
 * interrupt vector and the existing kernel hypercall page mapping. If no
 * dispatcher is bound, the caller supplies a dedicated AutoEOI vector.
 * Start with a zeroed context, transport and six wired pages. EISCONN
 * retains the pages and vector until teardown succeeds.
 */
int vmbus_synic_setup(struct hyperv_synic *, struct vmbus_transport *,
    unsigned vector, uint64_t entry_va, uint64_t entry_gpa);
int vmbus_synic_teardown(struct hyperv_synic *);

#endif /* VMS_HYPERV_MACHDEP_H */
