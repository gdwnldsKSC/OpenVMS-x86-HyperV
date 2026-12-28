/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 *
 * Run in a development process with ALTPRI. Always restore on the same
 * thread, including the deliberately failed nested bind.
 */
#include <errno.h>
#include <efndef.h>
#include <iledef.h>
#include <iosbdef.h>
#include <starlet.h>
#include <stdio.h>
#include <stdlib.h>
#include <syidef.h>
#include "vms_affinity.h"

/* Exercise restoration of a nonzero mask on a multiprocessor. The outer
 * CPU 0 binding remains in force after the temporary binding is dropped. */
static int
test_migration(struct vmbus_affinity *outer)
{
	struct vmbus_affinity inner = { 0 };
	uint64_t active[4] = { 0 };
	ILE3 items[] = {
		{ sizeof(active), SYI$_ACTIVE_CPU_BITMAP, active, NULL },
		{ 0 }
	};
	IOSB iosb = { 0 };
	unsigned cpu;
	int status, error, cleanup;

	status = sys$getsyiw(EFN$C_ENF, 0, 0, items, &iosb, 0, 0);
	if (!(status & 1) || !(iosb.iosb$w_status & 1)) {
		fprintf(stderr, "Active CPU query failed %08X, IOSB %04X\n",
		    status, iosb.iosb$w_status);
		return (EIO);
	}
	for (cpu = 1; cpu < 8 * sizeof(active); ++cpu)
		if (active[cpu / 64] & ((uint64_t)1 << (cpu % 64)))
			break;
	if (cpu == 8 * sizeof(active))
		return (0);
	error = vmbus_cpu_bind(&inner, cpu);
	if (!error && (inner.saved[0] != 1 || vmbus_cpu_check(&inner)))
		error = EIO;
	if (error)
		fprintf(stderr, "CPU %u bind/check failed %d, VMS %08X\n",
		    cpu, error, inner.status);
	if (inner.active) {
		cleanup = vmbus_cpu_unbind(&inner);
		if (cleanup) {
			fprintf(stderr, "Nested restore failed %d, VMS %08X\n", cleanup, inner.status);
			return (cleanup);
		}
	}
	if (error || vmbus_cpu_check(outer))
		return (EIO);
	printf("Verified CPU 0 to CPU %u to CPU 0 migration\n", cpu);
	return (0);
}

int
main(void)
{
	struct vmbus_affinity a = { 0 };
	int error, cleanup;

	error = vmbus_cpu_bind(&a, 0);
	if (!error) {
		if (vmbus_cpu_bind(&a, 0) != EBUSY)
			error = EIO;
		else
			error = test_migration(&a);
	}
	if (error)
		fprintf(stderr, "Affinity bind/check failed %d, VMS %08X\n", error, a.status);
	if (a.active) {
		cleanup = vmbus_cpu_unbind(&a);
		if (cleanup) {
			fprintf(stderr, "Affinity restore failed %d, VMS %08X\n", cleanup, a.status);
			return (EXIT_FAILURE);
		}
	}
	if (error || a.active || vmbus_cpu_unbind(&a) != EINVAL)
		return (EXIT_FAILURE);
	puts("PASS  calling thread pinned to CPU 0, verified and restored");
	return (EXIT_SUCCESS);
}
