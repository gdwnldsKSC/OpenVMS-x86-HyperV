/*- SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2009-2012,2016-2017, 2022 Microsoft Corp.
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

/* FreeBSD 14.3 sys/dev/hyperv/vmbus/x86/hyperv_x86.c.
 * OpenVMS provides the executable mapping and the partition identity. */
#include "hyperv_x86.h"

uint64_t HV_VMBUS_RDMSR(uint32_t);
void HV_VMBUS_WRMSR(uint32_t, uint64_t);

#define rdmsr(msr)		HV_VMBUS_RDMSR(msr)
#define wrmsr(msr, val)		HV_VMBUS_WRMSR(msr, val)
#define MSR_HV_HYPERCALL_LOCKED		0x0002ULL
/* The reset-only lock bit must never be copied as a reserved bit. */
#define HV_HYPERCALL_PRESERVE	(MSR_HV_HYPERCALL_RSVD_MASK & ~MSR_HV_HYPERCALL_LOCKED)

int
hypercall_page_setup(struct hypercall_ctx *ctx, uint64_t va, uint64_t paddr,
    uint64_t guest_id)
{
	uint64_t hc, hc_orig, id;

	if (ctx == NULL || va == 0 || ((va | paddr) & VMBUS_PAGE_MASK) != 0)
		return (EINVAL);
	if (ctx->hc_addr != 0)
		return (EBUSY);
	if (!hyperv_identify() || rdmsr(MSR_HV_VP_INDEX) != 0)
		return (ENXIO);
	id = rdmsr(MSR_HV_GUEST_OS_ID);
	hc_orig = rdmsr(MSR_HV_HYPERCALL);

	/* Never move an existing overlay or set the reset-only lock bit. */
	if (hc_orig & MSR_HV_HYPERCALL_ENABLE) {
		if (id == 0 || (hc_orig & ~(uint64_t)VMBUS_PAGE_MASK) != paddr)
			return (EBUSY);
		ctx->hc_addr = va;
		ctx->hc_paddr = paddr;
		ctx->hc_borrowed = true;
		return (0);
	}
	if (hc_orig & MSR_HV_HYPERCALL_LOCKED)
		return (EBUSY);
	/* Normal installations require a proprietary ID with a nonzero vendor.
	 * Only the isolated contact test can use the kit's compatibility ID. */
	if (id == 0 && ((guest_id >> 48) == 0 || (guest_id >> 63) != 0)
#ifdef HV_BOOT_CONTACT
	    && guest_id != HV_CONTACT_ID
#endif
	    )
		return (EINVAL);

	ctx->hc_addr = va;
	ctx->hc_paddr = paddr;
	ctx->hc_saved = hc_orig;
	ctx->hc_id = id ? id : guest_id;
	ctx->hc_id_owned = (id == 0);
	if (ctx->hc_id_owned) {
		wrmsr(MSR_HV_GUEST_OS_ID, guest_id);
		if (rdmsr(MSR_HV_GUEST_OS_ID) != guest_id)
			goto failed;
	}

	/*
	 * Setup the Hypercall page.
	 *
	 * NOTE: 'reserved' bits MUST be preserved.
	 */
	hc = ((paddr >> VMBUS_PAGE_SHIFT) << MSR_HV_HYPERCALL_PGSHIFT) |
	    (hc_orig & HV_HYPERCALL_PRESERVE) | MSR_HV_HYPERCALL_ENABLE;
	mb();
	wrmsr(MSR_HV_HYPERCALL, hc);

	/*
	 * Confirm that Hypercall page did get setup.
	 */
	hc = rdmsr(MSR_HV_HYPERCALL);
	if ((hc & ~HV_HYPERCALL_PRESERVE) ==
	    (paddr | MSR_HV_HYPERCALL_ENABLE))
		return (0);
failed:
	return (hypercall_disable(ctx) == 0 ? EIO : EISCONN);
}

int
hypercall_disable(struct hypercall_ctx *ctx)
{
	uint64_t hc, id, saved;

	if (ctx == NULL || ctx->hc_addr == 0)
		return (EINVAL);
	if (!hyperv_identify() || rdmsr(MSR_HV_VP_INDEX) != 0)
		return (EISCONN);
	if (!ctx->hc_borrowed) {
		id = rdmsr(MSR_HV_GUEST_OS_ID);
		if (id != 0 && id != ctx->hc_id)
			return (EISCONN);

		/* Disable Hypercall. Refuse to overwrite another owner's page.
		 * A rejected enable can leave our PFN with the enable bit clear. */
		hc = rdmsr(MSR_HV_HYPERCALL);
		saved = ctx->hc_saved & ~HV_HYPERCALL_PRESERVE;
		if ((hc & ~HV_HYPERCALL_PRESERVE) != saved) {
			if ((hc & MSR_HV_HYPERCALL_LOCKED) ||
			    (hc & ~(uint64_t)VMBUS_PAGE_MASK) != ctx->hc_paddr)
				return (EISCONN);
			wrmsr(MSR_HV_HYPERCALL, saved |
			    (hc & HV_HYPERCALL_PRESERVE));
			hc = rdmsr(MSR_HV_HYPERCALL);
			if ((hc & ~HV_HYPERCALL_PRESERVE) != saved)
				return (EISCONN);
		}

		/* Clearing the ID also disables the overlay. Do it last. */
		if (ctx->hc_id_owned && id != 0) {
			wrmsr(MSR_HV_GUEST_OS_ID, 0);
			if (rdmsr(MSR_HV_GUEST_OS_ID) != 0)
				return (EISCONN);
		}
	}
	mb();
	memset(ctx, 0, sizeof(*ctx));
	return (0);
}
