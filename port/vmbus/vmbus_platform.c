/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/* One OpenVMS worker owns the vector, hypercall mapping and SynIC.
 * The caller owns the DMA pages before start and after successful stop. */
#include "vmbus_platform.h"
#include "vms_boot.h"

int
vmbus_platform_stop(struct vmbus_platform *p)
{
	if (p == NULL || p->transport == NULL)
		return (EINVAL);
	if (p->transport->owner != NULL)
		return (EBUSY);

	/* Stop delivery before draining the dispatcher. If a step fails,
	 * retain everything still in use and resume here on the next call. */
	if (p->synic.transport != NULL && vmbus_synic_teardown(&p->synic))
		return (EISCONN);
	if (p->intr.transport != NULL && vmbus_intr_teardown(&p->intr))
		return (EISCONN);
	if (p->hc.hc_addr != 0 && hypercall_disable(&p->hc))
		return (EISCONN);
	p->transport = NULL;
	return (0);
}

int
vmbus_platform_start(struct vmbus_platform *p, struct vmbus_transport *t,
    const struct vmbus_intr_ops *ops, void *arg, uint64_t va, uint64_t gpa,
    uint64_t guest_id)
{
	int error;

	if (p == NULL || t == NULL || ops == NULL || t->polls == 0)
		return (EINVAL);
	if (p->transport != NULL || t->owner != NULL || t->arg != NULL ||
	    t->intr != NULL || t->hypercall != NULL || t->eom != NULL || t->poll != NULL)
		return (EBUSY);

	/* Do not overlay a transport page even momentarily. */
	error = vmbus_synic_probe(t, va, gpa);
	HV_TRACE(STARTUP, 1, error, 0);
	if (error)
		return (error);

	p->transport = t;
	error = vmbus_intr_setup(&p->intr, t, ops, arg);
	HV_TRACE(STARTUP, 2, error, p->intr.vector);
	if (!error) {
#ifdef HV_BOOT_DIAG
		extern uint64_t HV_VMBUS_RDMSR(uint32_t);
		uint64_t hc = HV_VMBUS_RDMSR(MSR_HV_HYPERCALL);

		HV_TRACE(STATE, HV_VMBUS_RDMSR(0x40000000) != 0, hc & 1, (hc >> 1) & 1);
#endif
		error = hypercall_page_setup(&p->hc, va, gpa, guest_id);
		HV_TRACE(STARTUP, 3, error, p->intr.vector);
	}
	if (!error) {
		error = vmbus_synic_setup(&p->synic, t, p->intr.vector, va, gpa);
		HV_TRACE(STARTUP, 4, error, p->intr.vector);
	}
	if (error) {
		if (vmbus_platform_stop(p))
			return (EISCONN);
		if (error == EISCONN)
			return (EIO);
	}
	return (error);
}
