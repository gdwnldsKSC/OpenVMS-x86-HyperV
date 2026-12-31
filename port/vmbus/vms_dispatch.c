/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/*
 * OpenVMS x86-64 direct-vector adapter for the single-VP VMBus.
 * Only the controller owner changes the VEC, with delivery quiesced.
 * The IDB association outlives individual SynIC connections.
 */
#include <vms_macros.h>
#include <crbdef.h>
#include <idbdef.h>
#include <vecdef.h>
#include "vms_vector.h"
#include "vms_boot.h"
#include <didtdef.h>

#ifndef VMBUS_KERNEL
#error Build with the OpenVMS executive interfaces
#endif

#define IRQ_CLOSED	1U
#define IRQ_RUNNING	2U

void HV_VMBUS_PAUSE(void);

/* The test build may only publish a process entry into process-private
 * control blocks. The driver build requires system-space addresses.
 * Residency itself remains a driver allocation and link requirement. */
static bool
valid_address(const void *p)
{
#ifdef VMBUS_PRIVATE_ISR
	return ((intptr_t)p > 0);
#else
	return ((intptr_t)p < 0);
#endif
}

static VEC *
first_vector(CRB *crb)
{
	return ((VEC *)&crb->crb$l_intd[0]);
}

static bool
dedicated(CRB *crb, IDB *idb, uint32_t offset)
{
	return (crb->crb$w_size >= CRB$K_LENGTH &&
	    idb->idb$w_size >= IDB$K_BASE_LENGTH &&
	    !crb->crb$v_shared_queue && !idb->idb$v_shared_int &&
	    !idb->idb$v_distributed_int && !idb->idb$v_vle &&
	    first_vector(crb)->vec$l_idb == idb &&
	    (uint32_t)idb->idb$l_vector == offset);
}

bool
vms_irq_installed(const struct vms_irq *irq)
{
	VEC *vec;

	if (irq == NULL || irq->crb == NULL || irq->idb == NULL)
		return (false);
	vec = first_vector(irq->crb);

	return ((irq->allocation == NULL ||
	    (irq->route.vector == irq->allocation->route.vector &&
	    irq->route.scb_offset == irq->allocation->route.scb_offset &&
	    vms_vector_owned(irq->allocation, irq->crb, irq->idb))) &&
	    vec->vec$l_idb == irq->idb &&
	    irq->idb->idb$ps_auxstruc == irq &&
	    vec->vec$ps_isr_pd == vms_irq_dispatch &&
	    vec->vec$ps_isr_code == (void *)vms_irq_dispatch);
}

/* Device IPL. No UCB access, scheduling, ring operations or EOM here.
 * The OpenVMS interrupt path owns EOI. A closed entry may still be
 * called, but cannot follow the transient VMBus handler or cookie. */
void
vms_irq_dispatch(IDB *idb, int scb_offset)
{
	struct vms_irq *irq;
	uint32_t old;

	if (idb == NULL || (irq = idb->idb$ps_auxstruc) == NULL ||
	    irq->idb != idb || irq->route.scb_offset != (uint32_t)scb_offset)
		return;

	/* One dedicated vector at one IPL on VP 0 cannot preempt itself. */
	old = __ATOMIC_OR_LONG(&irq->gate, IRQ_RUNNING);
	if (old & IRQ_RUNNING)
		return;
	if (!(old & IRQ_CLOSED)) {
		mb();
#ifdef HV_BOOT_DIAG
		hv_boot_irqs++;	/* Single VP, never print from the ISR. */
#endif
		irq->handler(irq->cookie);
	}
	mb();
	vmbus_clear_bits(&irq->gate, IRQ_RUNNING);
}

static int
bind_irq(void *arg, void (*handler)(void *), void *cookie, unsigned *vector)
{
	struct vms_irq *irq = arg;

	if (irq == NULL || irq->crb == NULL || !valid_address((void *)handler) ||
	    !valid_address(cookie) || vector == NULL)
		return (EINVAL);
	if (atomic_load_acq_32(&irq->gate) != IRQ_CLOSED ||
	    irq->handler != NULL || !vms_irq_installed(irq) ||
	    !dedicated(irq->crb, irq->idb, irq->route.scb_offset))
		return (EBUSY);

	irq->wake = 0;
	irq->handler = handler;
	irq->cookie = cookie;
	*vector = irq->route.vector;
	mb();
	vmbus_clear_bits(&irq->gate, IRQ_CLOSED);
	return (0);
}

static int
unbind_irq(void *arg, unsigned vector)
{
	struct vms_irq *irq = arg;

	if (irq == NULL || irq->handler == NULL || vector != irq->route.vector)
		return (EINVAL);
	/* A running handler owns the cookie. Keep both for a later retry
	 * instead of spinning at an IPL that might prevent its return. */
	if (__ATOMIC_OR_LONG(&irq->gate, IRQ_CLOSED) & IRQ_RUNNING)
		return (EBUSY);
	mb();
	irq->handler = NULL;
	irq->cookie = NULL;
	irq->wake = 0;
	return (0);
}

/* The worker is already running on the delivery VP. Signal it without
 * a fork or a scheduler call. The pending bits remain authoritative. */
static void
notify_irq(void *arg)
{
	struct vms_irq *irq = arg;

	atomic_store_rel_32(&irq->wake, 1);
}

static void
wait_irq(void *arg, volatile uint32_t *pending, uint32_t bit)
{
	struct vms_irq *irq = arg;

	if (vmbus_clear_bits(&irq->wake, 1) == 0 &&
	    !(atomic_load_acq_32(pending) & bit))
		HV_VMBUS_PAUSE();
}

int
vms_irq_install(struct vms_irq *irq, CRB *crb, IDB *idb,
    const struct vms_irq_route *route)
{
	VEC *vec;

	if (!valid_address(irq) || !valid_address(crb) || !valid_address(idb) ||
	    !valid_address((void *)vms_irq_dispatch) || route == NULL ||
	    route->vector < DIDT$K_MIN_DEV_VEC || route->vector > DIDT$K_MAX_DEV_VEC ||
	    route->scb_offset == 0 || (route->scb_offset & 15) != 0)
		return (EINVAL);
	if (irq->crb != NULL || !dedicated(crb, idb, route->scb_offset))
		return (EBUSY);
	vec = first_vector(crb);
	if (idb->idb$ps_auxstruc != NULL || vec->vec$ps_isr_pd != NULL ||
	    vec->vec$ps_isr_code != NULL)
		return (EBUSY);

	irq->ops.bind = bind_irq;
	irq->ops.unbind = unbind_irq;
	irq->ops.notify = notify_irq;
	irq->ops.wait = wait_irq;
	irq->ops.auto_eoi = false;
	irq->route = *route;
	irq->allocation = NULL;
	irq->crb = crb;
	irq->idb = idb;
	irq->gate = IRQ_CLOSED;
	idb->idb$ps_auxstruc = irq;

	/* The x86 procedure value is callable. Use the same direct entry
	 * in both fields. The resident link check rejects trampolines. */
	mb();
	vec->vec$ps_isr_code = (void *)vms_irq_dispatch;
	vec->vec$ps_isr_pd = vms_irq_dispatch;
	mb();
	return (0);
}

int
vms_irq_remove(struct vms_irq *irq)
{
	VEC *vec;

	if (irq == NULL || irq->crb == NULL)
		return (EINVAL);
	if (irq->handler != NULL || atomic_load_acq_32(&irq->gate) != IRQ_CLOSED ||
	    !vms_irq_installed(irq))
		return (EBUSY);

	/* The controller must have stopped and synchronized OS delivery
	 * before removal. A closed gate alone cannot retire a VEC. */
	vec = first_vector(irq->crb);
	vec->vec$ps_isr_pd = NULL;
	vec->vec$ps_isr_code = NULL;
	mb();
	irq->idb->idb$ps_auxstruc = NULL;
	memset(irq, 0, sizeof(*irq));
	return (0);
}
