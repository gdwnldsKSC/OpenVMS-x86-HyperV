/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 *
 * Tests that only exercise the bus or controller must never program SynIC.
 * The controller supplies its own read-only register model.
 */
#include <stdio.h>
#include <stdlib.h>
#include "hyperv_machdep.h"

#if !defined(VMBUS_USER_TEST) && !defined(VMBUS_PRIVATE_ISR)
#error Only link these stand-ins into process-private tests
#endif

static void
unexpected_access(void)
{
	fputs("Unexpected SynIC access in a bus or controller test\n", stderr);
	exit(EXIT_FAILURE);
}

int
vmbus_synic_prepare(struct hyperv_synic *ctx, struct vmbus_transport *t,
    unsigned vector, uint64_t va, uint64_t gpa)
{
	unexpected_access();
	return (ENXIO);
}

#ifdef VMBUS_USER_TEST
uint64_t
HV_VMBUS_RDMSR(uint32_t msr)
{
	unexpected_access();
	return (0);
}
#endif

void
HV_VMBUS_WRMSR(uint32_t msr, uint64_t val)
{
	unexpected_access();
}
