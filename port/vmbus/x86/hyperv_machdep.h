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

#ifndef _HYPERV_MACHDEP_H_
#define _HYPERV_MACHDEP_H_

#ifdef __VMS
#include "vmbus_transport.h"

/* OpenVMS Clang provides the register operations. Tests supply stand-ins. */
uint32_t HV_VMBUS_CPUID(uint32_t, uint32_t);
uint64_t HV_VMBUS_RDMSR(uint32_t);
void HV_VMBUS_WRMSR(uint32_t, uint64_t);
uint64_t HV_VMBUS_CALL(uint64_t, uint64_t, uint64_t);
void HV_VMBUS_PAUSE(void);

#define rdmsr(msr)		HV_VMBUS_RDMSR(msr)
#define wrmsr(msr, val)		HV_VMBUS_WRMSR(msr, val)
#else
#include <sys/param.h>

uint64_t hypercall_md(volatile void *hc_addr, uint64_t in_val,
    uint64_t in_paddr, uint64_t out_paddr);
#endif

#define WRMSR(msr, val) wrmsr(msr, val)
#define RDMSR(msr) rdmsr(msr)

#ifdef __VMS
/* Diagnostic polling is an extension to the pinned SINT definitions. */
#define MSR_HV_SINT_POLLING		0x00040000ULL
#ifdef HV_BOOT_CONTACT
#define HV_SINT_POLL_AVAILABLE		(1U << 17)	/* Features EDX */
#define HV_REF_COUNT_AVAILABLE		CPUID_HV_MSR_TIME_REFCNT
#endif

/* Shared installation order for interrupt and polling modes. */
enum { SYNIC_SIMP, SYNIC_SIEFP, SYNIC_SINT, SYNIC_SCONTROL, SYNIC_NREG };
extern const uint32_t vmbus_synic_msr[SYNIC_NREG];

struct hyperv_synic {
	struct vmbus_transport *transport;
	uint64_t entry_va, entry_gpa;
	uint64_t saved[SYNIC_NREG], active[SYNIC_NREG];
	unsigned installed;
	bool ready;
#ifdef HV_BOOT_CONTACT
	uint16_t last_status;
#endif
};

/* Read-only CPUID check. No MSRs, guest ID changes or hypercalls. */
bool hyperv_identify(void);
int vmbus_synic_probe(struct vmbus_transport *, uint64_t, uint64_t);
/* Internal to setup. Check ownership, save the MSRs and bind callbacks. */
int vmbus_synic_prepare(struct hyperv_synic *, struct vmbus_transport *,
    unsigned, uint64_t, uint64_t);

#ifdef HV_BOOT_CONTACT
/* Diagnostic contact and unload on VP 0. Use SINT2 polling when offered,
 * otherwise keep SINT2 masked. Never enable interrupt delivery. */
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

#endif /* __VMS */
#endif /* !_HYPERV_MACHDEP_H_ */
