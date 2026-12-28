/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 *
 * Bind one process-context worker for the single-VP VMBus transport.
 * An OpenVMS CPU number is not a Hyper-V VP index. The SynIC code checks
 * the actual VP before accessing its registers.
 */
#include <errno.h>
#include <string.h>
#include <efndef.h>
#include <iledef.h>
#include <iosbdef.h>
#include <jpidef.h>
#include <starlet.h>
#include <syidef.h>
#include "vms_affinity.h"

static int
cpu_count(struct vmbus_affinity *a, uint32_t *count)
{
	ILE3 items[] = {
		{ sizeof(*count), SYI$_MAX_CPUS, count, NULL },
		{ 0 }
	};
	IOSB iosb = { 0 };

	a->status = sys$getsyiw(EFN$C_ENF, 0, 0, items, &iosb, 0, 0);
	if (a->status & 1)
		a->status = iosb.iosb$w_status;
	return ((a->status & 1) ? 0 : EIO);
}

static int
caller(struct vmbus_affinity *a, int *cpu)
{
	uint32_t pid = 0, thread = 0;
	ILE3 items[] = {
		{ sizeof(pid), JPI$_PID, &pid, NULL },
		{ sizeof(thread), JPI$_THREAD_INDEX, &thread, NULL },
		{ sizeof(*cpu), JPI$_CPU_ID, cpu, NULL },
		{ 0 }
	};
	IOSB iosb = { 0 };

	a->status = sys$getjpiw(EFN$C_ENF, 0, 0, items, &iosb, 0, 0);
	if (a->status & 1)
		a->status = iosb.iosb$w_status;
	if (!(a->status & 1))
		return (EIO);
	if (a->active && (pid != a->pid || thread != a->thread))
		return (EPERM);
	a->pid = pid;
	a->thread = thread;
	return (0);
}

/* Null PID and name select the calling thread. Omit flags to preserve
 * the permanent mask and require a runnable CPU. Read back the full mask. */
static int
affinity(struct vmbus_affinity *a, void *select, void *mask, void *previous)
{
	a->status = sys$process_affinity(0, 0, select, mask, previous, 0, &a->bytes);
	return ((a->status & 1) ? 0 : EIO);
}

int
vmbus_cpu_check(struct vmbus_affinity *a)
{
	uint64_t current[4] = { 0 };
	int cpu, error;

	if (a == NULL || !a->active)
		return (EINVAL);
	error = caller(a, &cpu);
	if (error)
		return (error);
	/* GETJPI returns -1 for a uniprocessor. */
	if (cpu != (int)a->cpu && !(cpu == -1 && a->cpu == 0))
		return (EXDEV);
	error = affinity(a, NULL, NULL, current);
	if (error)
		return (error);
	current[a->cpu / 64] ^= (uint64_t)1 << (a->cpu % 64);
	return ((current[0] | current[1] | current[2] | current[3]) ? EIO : 0);
}

int
vmbus_cpu_unbind(struct vmbus_affinity *a)
{
	uint64_t current[4] = { 0 }, select[4] = { 0 };
	unsigned i;
	int cpu, error;

	if (a == NULL || !a->active)
		return (EINVAL);
	error = caller(a, &cpu);
	if (error)
		return (error);
	error = affinity(a, NULL, NULL, select);
	if (error)
		return (error);
	for (i = 0; i < sizeof(select) / sizeof(select[0]); i++)
		select[i] |= a->saved[i];
	error = affinity(a, select, a->saved, NULL);
	if (error)
		return (error);
	error = affinity(a, NULL, NULL, current);
	if (error || memcmp(current, a->saved, a->bytes) != 0)
		return (EIO);
	a->active = 0;
	return (0);
}

int
vmbus_cpu_bind(struct vmbus_affinity *a, unsigned cpu)
{
	uint64_t select[4] = { 0 }, target[4] = { 0 };
	uint32_t count = 0;
	int current, error, status, cleanup;

	if (a == NULL)
		return (EINVAL);
	if (a->active)
		return (EBUSY);
	error = cpu_count(a, &count);
	if (error)
		return (error);
	if (cpu >= count)
		return (EINVAL);
	if (count > 8 * sizeof(a->saved))
		return (EOPNOTSUPP);
	a->bytes = ((count + 63) / 64) * sizeof(uint64_t);
	a->cpu = cpu;
	error = caller(a, &current);
	if (error)
		return (error);

	/* Select only the old explicit CPUs and the requested new CPU. Save
	 * the actual previous mask in the same operation that installs it. */
	error = affinity(a, NULL, NULL, select);
	if (error)
		return (error);
	target[cpu / 64] = (uint64_t)1 << (cpu % 64);
	select[cpu / 64] |= target[cpu / 64];
	memset(a->saved, 0, sizeof(a->saved));
	error = affinity(a, select, target, a->saved);
	if (error)
		return (error);
	a->active = 1;
	error = vmbus_cpu_check(a);
	if (error) {
		status = a->status;
		cleanup = vmbus_cpu_unbind(a);
		if (cleanup)
			return (cleanup);
		a->status = status;
	}
	return (error);
}
