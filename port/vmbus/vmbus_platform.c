/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/* One OpenVMS worker owns the vector, hypercall mapping and SynIC.
 * The caller owns the DMA pages before start and after successful stop. */
#include "vmbus_platform.h"
#include "vms_boot.h"

#ifdef HV_BOOT_CONTACT
#include "vms_children.h"

/* One bounded NOVECTOR exchange per discovery or requested block read. */
int
vmbus_boot_contact(struct vmbus_platform *p, struct vmbus_transport *t,
    struct vmbus_softc *bus, struct vms_children *children, uint64_t va,
    uint64_t gpa, unsigned cpus)
{
	int error, restore, unload = EISCONN, detach = 0;
	bool reading, partial = false;

	if (p == NULL || t == NULL || bus == NULL || children == NULL || !t->polls)
		return (EINVAL);
	reading = children->read.expected.blocks != 0;
	children->read.bytes = 0;
	if (reading)
		memset(children->read.data, 0, sizeof(children->read.data));
	if (cpus != 1 || p->transport != NULL || p->hc.hc_addr ||
	    children->channel.ch_vmbus != NULL || children->rings.vaddr != NULL ||
	    children->probe.vaddr != NULL ||
	    children->attached != NULL || children->devices.complete ||
	    p->synic.transport != NULL || p->intr.transport != NULL || bus->arg != NULL)
		error = EBUSY;
	else
		error = vmbus_masked_probe(t, va, gpa);
	/* Do not borrow an existing overlay or change an existing identity. */
	if (!error && (HV_VMBUS_RDMSR(0x40000000) != 0 ||
	    (HV_VMBUS_RDMSR(MSR_HV_HYPERCALL) & 3)))
		error = EBUSY;
	HV_TRACE(GUARD, error, cpus, t->polls);
	if (error)
		return (error);

	if (!reading)
		memset(children->sampled, 0, sizeof(children->sampled));
	p->transport = t;
	error = hypercall_page_setup(&p->hc, va, gpa, HV_CONTACT_ID);
	if (!error && (!p->hc.hc_id_owned || p->hc.hc_borrowed))
		error = EBUSY;
	HV_TRACE(OVERLAY, error, p->hc.hc_id_owned, p->hc.hc_borrowed);
	if (!error) {
		uint64_t sint;

		error = vmbus_masked_setup(&p->synic, t, va, gpa);
		HV_TRACE(MASKED, error, p->synic.installed, 0);
		sint = HV_VMBUS_RDMSR(MSR_HV_SINT0 + VMBUS_SINT_MESSAGE);
		HV_TRACE(POLLING, !!(sint & MSR_HV_SINT_POLLING), !!(sint & MSR_HV_SINT_MASKED),
		    !!(HV_VMBUS_CPUID(CPUID_LEAF_HV_FEATURES, 3) & HV_SINT_POLL_AVAILABLE));
	}
	if (!error) {
		error = vmbus_transport_connect(bus, t);
		HV_TRACE(BUS, error, t->version, hv_boot_irqs);
		HV_TRACE(POST, p->synic.last_status, t->owner == bus, 0);
		if (!error) {
			struct vmbus_channel *chan = &children->channel;

			/* Defer all native unit changes until after this exchange. */
			error = vms_children_attach(children, t);
			HV_TRACE(STORAGE_OPEN, chan->ch_opened, chan->ch_bufring_gpadl != 0, error);
			if (!error && children->attached != NULL)
				error = vms_boot_scsi(children, &partial);
			if (!error && reading && !children->read.bytes)
				error = ENXIO;
			/* A failed rollback may already have posted a teardown.
			 * Retain the live channel rather than posting it twice. */
			if (error == EISCONN && (chan->ch_opened || chan->ch_bufring_gpadl))
				detach = EISCONN;
			else
				detach = vms_children_detach(children);
			HV_TRACE(STORAGE_DETACH, detach, chan->ch_opened, chan->ch_bufring_gpadl != 0);
		}
		/* Even after a lost CONNECT reply the host might own the pages. */
		if (!detach && t->owner == bus) {
			unload = vmbus_transport_disconnect(bus);
			HV_TRACE(UNLOAD, unload, p->synic.last_status, !unload);
		}
	}
	restore = t->owner ? EISCONN : vmbus_platform_stop(p);
	HV_TRACE(RESTORE, restore, p->transport != NULL, hv_boot_irqs);
	/* A failed DVD read cannot publish the DVD. Preserve the completed
	 * disk sample only after all teardown acknowledgements. The controller
	 * still requires successful page release and a valid route. */
	if (partial && !reading && error == ETIMEDOUT && !detach && !unload &&
	    !restore && !t->owner && !p->transport && !children->channel.ch_opened &&
	    !children->channel.ch_bufring_gpadl && !children->channel.ch_vmbus &&
	    !children->rings.vaddr && !children->probe.vaddr) {
		HV_TRACE(PARTIAL, 1, 1, error);
		error = 0;
	}
	if (error || restore) {
		if (reading) {
			children->read.bytes = 0;
			memset(children->read.data, 0, sizeof(children->read.data));
		} else
			memset(children->sampled, 0, sizeof(children->sampled));
	}
	return (restore ? EISCONN : error);
}
#endif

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
