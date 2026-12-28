/*-
 * Copyright (c) 2016-2017 Microsoft Corp.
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
 * FreeBSD 14.3 vmbus/amd64/hyperv_machdep.c, hypercall_md.
 * Compile this unit with OpenVMS Clang. The other driver units use VSI C.
 * Pass addresses as quadwords across the compiler boundary.
 */
#ifdef VMBUS_USER_TEST
#error The user-mode test supplies its own register operations
#endif

#include <stdint.h>

uint32_t
HV_VMBUS_CPUID(uint32_t leaf, uint32_t reg)
{
	uint32_t r[4];

	__asm__ __volatile__("cpuid"
	    : "=a"(r[0]), "=b"(r[1]), "=c"(r[2]), "=d"(r[3])
	    : "a"(leaf), "c"(0));
	return (r[reg]);
}

uint64_t
HV_VMBUS_RDMSR(uint32_t msr)
{
	uint32_t lo, hi;

	__asm__ __volatile__("rdmsr" : "=a"(lo), "=d"(hi) : "c"(msr) : "memory");
	return (((uint64_t)hi << 32) | lo);
}

void
HV_VMBUS_WRMSR(uint32_t msr, uint64_t value)
{
	__asm__ __volatile__("wrmsr" : :
	    "c"(msr), "a"((uint32_t)value), "d"((uint32_t)(value >> 32)) : "memory");
}

void
HV_VMBUS_PAUSE(void)
{
	__asm__ __volatile__("pause" : : : "memory");
}

uint64_t
HV_VMBUS_CALL(uint64_t hc_addr, uint64_t in_val, uint64_t in_paddr)
{
	uint64_t status;

	/* Post and signal have no output buffer. Keep R8 zeroing and the
	 * indirect call in one statement so Clang cannot reuse R8. */
	__asm__ __volatile__("xor %%r8d, %%r8d\n\tcall *%3"
	    : "=a"(status), "+c"(in_val), "+d"(in_paddr)
	    : "r"(hc_addr) : "r8", "r9", "r10", "r11", "cc", "memory");
	return (status);
}
