/*-
 * Copyright (c) 2009-2012,2016-2017 Microsoft Corp.
 * Copyright (c) 2012 NetApp Inc.
 * Copyright (c) 2012 Citrix Inc.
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

/*
 * FreeBSD 14.3 vmbus.c, vmbus_synic_setup and vmbus_synic_teardown.
 * Single VP, no timer. Keep the original disabled state for rollback.
 */
#include "hyperv_machdep.h"
#include "vmbus_intr.h"

/* hv_x86.c in the kernel, synic_test.c in the user-mode test. */
uint32_t HV_VMBUS_CPUID(uint32_t, uint32_t);
uint64_t HV_VMBUS_RDMSR(uint32_t);
void HV_VMBUS_WRMSR(uint32_t, uint64_t);
uint64_t HV_VMBUS_CALL(uint64_t, uint64_t, uint64_t);
void HV_VMBUS_PAUSE(void);

#define RDMSR(msr)		HV_VMBUS_RDMSR(msr)
#define WRMSR(msr, val)		HV_VMBUS_WRMSR(msr, val)
#define HV_REG_ACCESS		0x64	/* SynIC, hypercall MSR and VP index */
#define HV_CALL_ACCESS		0x30	/* PostMessages and SignalEvents */

enum { SIMP, SIEFP, SINT, SCONTROL };
static const uint32_t synic_msr[] = {
	MSR_HV_SIMP, MSR_HV_SIEFP, MSR_HV_SINT0 + VMBUS_SINT_MESSAGE, MSR_HV_SCONTROL
};

bool
hyperv_identify(void)
{
	/* Hypervisor present, Microsoft Hv, Hv#1 and partition privileges. */
	return ((HV_VMBUS_CPUID(1, 2) & 0x80000000U) != 0 &&
	    HV_VMBUS_CPUID(CPUID_LEAF_HV_MAXLEAF, 0) >= 0x40000005 &&
	    HV_VMBUS_CPUID(CPUID_LEAF_HV_MAXLEAF, 1) == 0x7263694d &&
	    HV_VMBUS_CPUID(CPUID_LEAF_HV_MAXLEAF, 2) == 0x666f736f &&
	    HV_VMBUS_CPUID(CPUID_LEAF_HV_MAXLEAF, 3) == 0x76482074 &&
	    HV_VMBUS_CPUID(CPUID_LEAF_HV_INTERFACE, 0) == CPUID_HV_IFACE_HYPERV &&
	    (HV_VMBUS_CPUID(CPUID_LEAF_HV_FEATURES, 0) & HV_REG_ACCESS) == HV_REG_ACCESS &&
	    (HV_VMBUS_CPUID(CPUID_LEAF_HV_FEATURES, 1) & HV_CALL_ACCESS) == HV_CALL_ACCESS);
}

static bool
hypercall_enabled(uint64_t gpa)
{
	uint64_t reg = RDMSR(MSR_HV_HYPERCALL);

	return ((reg & MSR_HV_HYPERCALL_ENABLE) != 0 &&
	    (reg >> MSR_HV_HYPERCALL_PGSHIFT) == (gpa >> MSR_HV_HYPERCALL_PGSHIFT));
}

static uint64_t
hypercall_md(void *arg, uint64_t code, uint64_t input)
{
	struct hyperv_synic *ctx = arg;

	if (!ctx->ready || (code != HYPERCALL_POST_MESSAGE && code != HYPERCALL_SIGNAL_EVENT) ||
	    input != ctx->transport->input.paddr || RDMSR(MSR_HV_VP_INDEX) != 0 ||
	    !hypercall_enabled(ctx->entry_gpa))
		return (5);	/* HV_STATUS_INVALID_PARAMETER */
	return (HV_VMBUS_CALL(ctx->entry_va, code, input));
}

static void
vmbus_eom(void *arg)
{
	struct hyperv_synic *ctx = arg;

	if (ctx->ready && RDMSR(MSR_HV_VP_INDEX) == 0)
		WRMSR(MSR_HV_EOM, 0);
}

static void
vmbus_pause(void *arg)
{
	(void)arg;
	HV_VMBUS_PAUSE();
}

static bool
synic_pages_valid(struct vmbus_transport *t, uint64_t entry_va, uint64_t entry_gpa)
{
	const struct hyperv_dma *pages[] = {
		&t->msg, &t->event, &t->shared, &t->mnf1, &t->mnf2, &t->input
	};
	unsigned i, j;
	uint64_t va;

	if (entry_va == 0 || ((entry_va | entry_gpa) & VMBUS_PAGE_MASK) != 0)
		return (false);
	for (i = 0; i < sizeof(pages) / sizeof(pages[0]); i++) {
		va = (uint64_t)(intptr_t)pages[i]->vaddr;
		if (va == 0 || ((va | pages[i]->paddr) & VMBUS_PAGE_MASK) != 0 ||
		    pages[i]->size < VMBUS_PAGE_SIZE || va == entry_va ||
		    pages[i]->paddr == entry_gpa)
			return (false);
		for (j = 0; j < i; j++)
			if (pages[i]->paddr == pages[j]->paddr ||
			    pages[i]->vaddr == pages[j]->vaddr)
				return (false);
	}
	return (true);
}

/* Preflight for the combined attach path, before enabling the overlay. */
int
vmbus_synic_probe(struct vmbus_transport *t, uint64_t va, uint64_t gpa)
{
	if (t == NULL || !synic_pages_valid(t, va, gpa))
		return (EINVAL);
	if (!hyperv_identify() || RDMSR(MSR_HV_VP_INDEX) != 0)
		return (ENXIO);
	if ((RDMSR(MSR_HV_SCONTROL) & MSR_HV_SCTRL_ENABLE) ||
	    (RDMSR(MSR_HV_SIMP) & MSR_HV_SIMP_ENABLE) ||
	    (RDMSR(MSR_HV_SIEFP) & MSR_HV_SIEFP_ENABLE) ||
	    !(RDMSR(MSR_HV_SINT0 + VMBUS_SINT_MESSAGE) & MSR_HV_SINT_MASKED))
		return (EBUSY);
	return (0);
}

#ifdef HV_BOOT_CONTACT
/* Only signal the open primary, using its offered connection ID. Monitor
 * notifications do not require a hypercall. Keep the SINT2 guard for both
 * control messages and the signal-event path. */
static uint64_t
masked_post(void *arg, uint64_t code, uint64_t input)
{
	struct hyperv_synic *ctx = arg;
	struct vmbus_transport *t = ctx->transport;
	uint64_t status = 5;	/* HV_STATUS_INVALID_PARAMETER */
	bool allowed = code == HYPERCALL_POST_MESSAGE;

	if (code == HYPERCALL_SIGNAL_EVENT && t && t->owner && !t->unloading) {
		const struct vmbus_channel *chan = t->owner->primary;
		const struct hyperv_mon_param *param = t->input.vaddr;

		allowed = chan && chan->ch_opened && !chan->ch_has_mnf &&
		    chan->ch_vmbus == t->owner && param->mp_connid == chan->ch_connid &&
		    !param->mp_evtflag_ofs && !param->mp_rsvd;
	}
	if (allowed && RDMSR(synic_msr[SINT]) == ctx->active[SINT])
		status = hypercall_md(arg, code, input);
	ctx->last_status = (uint16_t)status;
	return (status);
}

int
vmbus_masked_probe(struct vmbus_transport *t, uint64_t va, uint64_t gpa)
{
	unsigned i;
	uint64_t sint;

	if (t == NULL || !synic_pages_valid(t, va, gpa))
		return (EINVAL);
	if (t->intr != NULL || t->owner != NULL || t->unloading || t->arg != NULL ||
	    t->hypercall != NULL || t->eom != NULL || t->poll != NULL)
		return (EBUSY);
	if (!hyperv_identify() || RDMSR(MSR_HV_VP_INDEX) != 0)
		return (ENXIO);
	if (!(RDMSR(MSR_HV_SCONTROL) & MSR_HV_SCTRL_ENABLE) ||
	    (RDMSR(MSR_HV_SIMP) & MSR_HV_SIMP_ENABLE) ||
	    (RDMSR(MSR_HV_SIEFP) & MSR_HV_SIEFP_ENABLE))
		return (EBUSY);
	for (i = 0; i < 16; ++i) {
		sint = RDMSR(MSR_HV_SINT0 + i);
		if (!(sint & MSR_HV_SINT_MASKED) || (sint & (MSR_HV_SINT_VECTOR_MASK |
		    MSR_HV_SINT_AUTOEOI | MSR_HV_SINT_POLLING)))
			return (EBUSY);
	}
	return (0);
}

int
vmbus_masked_setup(struct hyperv_synic *ctx, struct vmbus_transport *t,
    uint64_t va, uint64_t gpa)
{
	int error;
	unsigned i;

	if (ctx == NULL)
		return (EINVAL);
	if (ctx->transport != NULL || ctx->installed || ctx->ready)
		return (EBUSY);
	error = vmbus_masked_probe(t, va, gpa);
	if (error)
		return (error);
	if (!hypercall_enabled(gpa))
		return (ENXIO);

	ctx->saved[SIMP] = RDMSR(MSR_HV_SIMP);
	ctx->saved[SIEFP] = RDMSR(MSR_HV_SIEFP);
	ctx->saved[SINT] = RDMSR(synic_msr[SINT]);
	if ((ctx->saved[SIMP] & MSR_HV_SIMP_ENABLE) ||
	    (ctx->saved[SIEFP] & MSR_HV_SIEFP_ENABLE) ||
	    !(ctx->saved[SINT] & MSR_HV_SINT_MASKED) ||
	    (ctx->saved[SINT] & (MSR_HV_SINT_VECTOR_MASK | MSR_HV_SINT_AUTOEOI |
	    MSR_HV_SINT_POLLING)))
		return (EBUSY);
	ctx->active[SINT] = ctx->saved[SINT];
	ctx->active[SIMP] = t->msg.paddr | MSR_HV_SIMP_ENABLE |
	    (ctx->saved[SIMP] & MSR_HV_SIMP_RSVD_MASK);
	ctx->active[SIEFP] = t->event.paddr | MSR_HV_SIEFP_ENABLE |
	    (ctx->saved[SIEFP] & MSR_HV_SIEFP_RSVD_MASK);
	ctx->entry_va = va;
	ctx->entry_gpa = gpa;
	ctx->last_status = UINT16_MAX;
	ctx->transport = t;
	t->arg = ctx;
	t->hypercall = masked_post;
	t->eom = t->poll = vmbus_eom;

	/* Record each write before readback so teardown retains uncertain
	 * mappings. SCONTROL belongs to the guest and is never changed. */
	mb();
	for (i = SIMP; i <= SIEFP; ++i) {
		if (RDMSR(synic_msr[i]) != ctx->saved[i])
			return (vmbus_synic_teardown(ctx) == 0 ? EBUSY : EISCONN);
		ctx->installed = i + 1;
		WRMSR(synic_msr[i], ctx->active[i]);
		if (RDMSR(synic_msr[i]) != ctx->active[i])
			return (vmbus_synic_teardown(ctx) == 0 ? EIO : EISCONN);
	}
	if (HV_VMBUS_CPUID(CPUID_LEAF_HV_FEATURES, 3) & HV_SINT_POLL_AVAILABLE) {
		uint64_t staged, active, value;

		/* Verify Polling while still masked. 0x20 is a valid vector field
		 * for polling only. Never use the XBUS IRQ or an AutoEOI vector.
		 * Clear Masked only with Polling set in the same register write. */
		if (RDMSR(synic_msr[SINT]) != ctx->saved[SINT])
			return (vmbus_synic_teardown(ctx) == 0 ? EBUSY : EISCONN);
		staged = ctx->saved[SINT] | MSR_HV_SINT_POLLING | 0x20;
		ctx->active[SINT] = staged;
		ctx->installed = SINT + 1;
		WRMSR(synic_msr[SINT], staged);
		if (RDMSR(synic_msr[SINT]) != staged)
			return (vmbus_synic_teardown(ctx) == 0 ? EIO : EISCONN);
		active = staged & ~MSR_HV_SINT_MASKED;
		WRMSR(synic_msr[SINT], active);
		value = RDMSR(synic_msr[SINT]);
		if (value != active)
			return (vmbus_synic_teardown(ctx) == 0 ? EIO : EISCONN);
		ctx->active[SINT] = active;
	}
	ctx->ready = true;
	return (0);
}
#endif

int
vmbus_synic_setup(struct hyperv_synic *ctx, struct vmbus_transport *t,
    unsigned vector, uint64_t entry_va, uint64_t entry_gpa)
{
	unsigned i;

	if (ctx == NULL || t == NULL || vector < 32 || vector > MSR_HV_SINT_VECTOR_MASK ||
	    !synic_pages_valid(t, entry_va, entry_gpa))
		return (EINVAL);
	if (t->intr != NULL && (t->intr->vector != vector ||
	    !atomic_load_acq_32(&t->intr->enabled)))
		return (EINVAL);
	if (ctx->transport != NULL || t->owner != NULL || t->arg != NULL ||
	    t->hypercall != NULL || t->eom != NULL || t->poll != NULL)
		return (EBUSY);
	if (!hyperv_identify() || RDMSR(MSR_HV_VP_INDEX) != 0 || !hypercall_enabled(entry_gpa))
		return (ENXIO);

	/* No takeover of the operating system's existing SynIC or SINT. */
	for (i = 0; i <= SCONTROL; i++)
		ctx->saved[i] = RDMSR(synic_msr[i]);
	if ((ctx->saved[SCONTROL] & MSR_HV_SCTRL_ENABLE) ||
	    (ctx->saved[SIMP] & MSR_HV_SIMP_ENABLE) ||
	    (ctx->saved[SIEFP] & MSR_HV_SIEFP_ENABLE) ||
	    !(ctx->saved[SINT] & MSR_HV_SINT_MASKED))
		return (EBUSY);

	ctx->active[SIMP] = (t->msg.paddr & MSR_HV_SIMP_PGMASK) |
	    MSR_HV_SIMP_ENABLE | (ctx->saved[SIMP] & MSR_HV_SIMP_RSVD_MASK);
	ctx->active[SIEFP] = (t->event.paddr & MSR_HV_SIEFP_PGMASK) |
	    MSR_HV_SIEFP_ENABLE | (ctx->saved[SIEFP] & MSR_HV_SIEFP_RSVD_MASK);
	ctx->active[SINT] = vector | (ctx->saved[SINT] & MSR_HV_SINT_RSVD_MASK);
	if (t->intr == NULL || t->intr->ops->auto_eoi)
		ctx->active[SINT] |= MSR_HV_SINT_AUTOEOI;
	ctx->active[SCONTROL] = MSR_HV_SCTRL_ENABLE |
	    (ctx->saved[SCONTROL] & MSR_HV_SCTRL_RSVD_MASK);

	ctx->entry_va = entry_va;
	ctx->entry_gpa = entry_gpa;
	ctx->transport = t;
	ctx->ready = false;
	t->arg = ctx;
	t->hypercall = hypercall_md;
	t->eom = vmbus_eom;
	t->poll = vmbus_pause;

	/* Publish zeroed pages before installing them. Enable SynIC last. */
	mb();
	for (i = 0; i <= SCONTROL; i++) {
		ctx->installed = i + 1;
		WRMSR(synic_msr[i], ctx->active[i]);
		if (RDMSR(synic_msr[i]) != ctx->active[i])
			return (vmbus_synic_teardown(ctx) == 0 ? EIO : EISCONN);
	}
	ctx->ready = true;
	return (0);
}

int
vmbus_synic_teardown(struct hyperv_synic *ctx)
{
	struct vmbus_transport *t;
	uint64_t value;
	unsigned i;

	if (ctx == NULL || ctx->transport == NULL)
		return (EINVAL);
	t = ctx->transport;
	if (t->owner != NULL)
		return (EBUSY);
	if (RDMSR(MSR_HV_VP_INDEX) != 0)
		return (EISCONN);

	/* Disable, mask, then remove the pages. Retain them on uncertain
	 * readback. A retry resumes at the first unconfirmed register. */
	ctx->ready = false;
	while (ctx->installed > 0) {
		i = ctx->installed - 1;
		value = RDMSR(synic_msr[i]);
		if (value != ctx->saved[i]) {
			if (value != ctx->active[i])
				return (EISCONN);
			WRMSR(synic_msr[i], ctx->saved[i]);
			if (RDMSR(synic_msr[i]) != ctx->saved[i])
				return (EISCONN);
		}
		ctx->installed--;
	}
	mb();
	t->arg = NULL;
	t->hypercall = NULL;
	t->eom = NULL;
	t->poll = NULL;
	memset(ctx, 0, sizeof(*ctx));
	return (0);
}
