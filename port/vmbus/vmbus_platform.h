/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */
#ifndef VMBUS_PLATFORM_H
#define VMBUS_PLATFORM_H

#include "hyperv_x86.h"
#include "vmbus_intr.h"

/* Keep this context and the transport resident until all teardown succeeds.
 * The worker and interrupt target must both be on VP 0. Serialize changes
 * to the partition-wide guest ID and hypercall MSR across all processors. */
struct vmbus_platform {
	struct hypercall_ctx hc;
	struct hyperv_synic synic;
	struct vmbus_intr intr;
	struct vmbus_transport *transport;
};

int vmbus_platform_start(struct vmbus_platform *, struct vmbus_transport *,
    const struct vmbus_intr_ops *, void *, uint64_t, uint64_t, uint64_t);
int vmbus_platform_stop(struct vmbus_platform *);

#ifdef HV_BOOT_CONTACT
struct vms_children;
/* CONTACT build only. Keep all DMA pages resident if the platform or
 * transport still has an owner on return. No channel is ever opened. */
int vmbus_boot_contact(struct vmbus_platform *, struct vmbus_transport *,
    struct vmbus_softc *, struct vms_children *, uint64_t, uint64_t, unsigned);
#endif

#ifdef VMBUS_KERNEL
uint64_t vms_hypercall_address(void);
int vms_hypercall_gpa(uint64_t, uint64_t *);
int vmbus_vms_start(struct vmbus_platform *, struct vmbus_transport *,
    const struct vmbus_intr_ops *, void *, uint64_t);
#endif

#endif /* VMBUS_PLATFORM_H */
