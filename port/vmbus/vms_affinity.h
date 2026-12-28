/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */
#ifndef VMS_AFFINITY_H
#define VMS_AFFINITY_H

#include <stdint.h>

/* Image-scoped binding for the calling OpenVMS kernel thread. Start zeroed.
 * Use from process context with ALTPRI, outside the interrupt path. Keep
 * the same thread through teardown. An active binding owns its saved mask. */
struct vmbus_affinity {
	uint64_t saved[4];
	uint64_t bytes;
	uint32_t cpu, pid, thread;
	int active;
	int status;	/* Last OpenVMS service condition code */
};

int vmbus_cpu_bind(struct vmbus_affinity *, unsigned);
int vmbus_cpu_check(struct vmbus_affinity *);
int vmbus_cpu_unbind(struct vmbus_affinity *);

#endif /* VMS_AFFINITY_H */
