/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/*
 * E9.2-4 x86-64 binding for the single interrupt used by VMBus.
 * Use the platform vector allocator only during serialized discovery.
 * The executive connects the device interrupt dispatch table (DIDT).
 * This module never writes an SCB, IDT, DIDT or platform allocation map.
 */
#include <vms_macros.h>
#include <cbbdef.h>
#include <busarraydef.h>
#include <crbdef.h>
#include <idbdef.h>
#include <vecdef.h>
#include <didtdef.h>
#include <hwscbdef.h>
#include "vms_vector.h"

#ifndef VMBUS_KERNEL
#error Build with the OpenVMS executive interfaces
#endif

#ifdef VMBUS_PRIVATE_ISR
/* The process image has no reference to the real allocation service. */
extern int vms_test_next_vector(BUSARRAYENTRY *, int *);
extern const volatile DIDT *vms_test_entry(unsigned);
#define next_vector vms_test_next_vector
#define vector_entry vms_test_entry
#else
/* E9.2-4 SYS$PLATFORM_SUPPORT private interface. Both arguments are
 * 32-bit pointers. The second argument receives the hardware number. */
extern int IRQ$$GET_NEXT_VECTOR(BUSARRAYENTRY *, int *);
#define next_vector IRQ$$GET_NEXT_VECTOR
extern unsigned char *EXE$GL_SCB;

static const volatile DIDT *
vector_entry(unsigned vector)
{
	if ((intptr_t)EXE$GL_SCB >= 0)
		return (NULL);
	return ((const volatile DIDT *)(EXE$GL_SCB + HWSCB$Q_IO_INTERRUPT_BASE)
	    + vector);
}
#endif

static bool
controller_address(const void *p)
{
#ifdef VMBUS_PRIVATE_ISR
	return ((intptr_t)p > 0);
#else
	return ((intptr_t)p < 0);
#endif
}

static bool
synthetic(const BUSARRAYENTRY *bae)
{
	/* No physical global interrupt, redirection entry or PCI message.
	 * A physical line may return a vector shared with another device. */
	return (bae->busarray$l_gsin == 0 && bae->busarray$ps_ioapic == NULL &&
	    !bae->busarray$v_msi && !bae->busarray$v_msix);
}

static bool
route_valid(const struct vms_irq_route *r)
{
	return (r->vector >= DIDT$K_MIN_DEV_VEC &&
	    r->vector <= DIDT$K_MAX_DEV_VEC &&
	    r->scb_offset == HWSCB$Q_IO_INTERRUPT_BASE + r->vector * DIDT$K_SIZE);
}

static bool
published(const struct vms_vector *v)
{
	return (v->published && controller_address(v->bae) &&
	    route_valid(&v->route) && synthetic(v->bae) &&
	    v->bae->busarray$l_ivec == (int)v->route.vector &&
	    v->bae->busarray$l_scb_offset == v->route.scb_offset);
}

int
vms_vector_alloc(struct vms_vector *v, BUSARRAYENTRY *bae)
{
	const volatile DIDT *slot;
	int number = -1;

	if (!controller_address(v) || !controller_address(bae) ||
	    sizeof(DIDT) != DIDT$K_SIZE)
		return (EINVAL);
	if (v->bae != NULL) {
		if (v->bae != bae)
			return (EBUSY);
		return (published(v) ? 0 : EISCONN);
	}
	if (!synthetic(bae) || bae->busarray$v_int_enabled ||
	    bae->busarray$ps_crb != NULL || bae->busarray$l_ivec != 0 ||
	    bae->busarray$l_scb_offset != 0)
		return (EBUSY);

	/* The pool belongs to the platform. Never choose a free-looking
	 * DIDT slot or treat the generic IOC SCB service as an allocator. */
	v->status = next_vector(bae, &number);
	if (!(v->status & 1) && number == -1)
		return (ENOSPC);

	/* Once a grant is possible, retain the record even on a bad reply.
	 * A retry must not consume another vector or adopt a foreign slot. */
	v->bae = bae;
	v->route.vector = number;
	v->published = false;
	if (!(v->status & 1) || number < DIDT$K_MIN_DEV_VEC ||
	    number > DIDT$K_MAX_DEV_VEC)
		return (EISCONN);
	v->route.scb_offset = HWSCB$Q_IO_INTERRUPT_BASE + number * DIDT$K_SIZE;
	slot = vector_entry(number);
	if (slot == NULL || slot->didt$q_isr != 0 || slot->didt$l_vec != 0 ||
	    (slot->didt$l_scb_offset != 0 &&
	    slot->didt$l_scb_offset != v->route.scb_offset))
		return (EISCONN);

	bae->busarray$l_ivec = number;
	bae->busarray$l_scb_offset = v->route.scb_offset;
	mb();
	v->published = true;
	return (0);
}

bool
vms_vector_owned(const struct vms_vector *v, const CRB *crb, const IDB *idb)
{
	const volatile DIDT *slot;
	const VEC *vec;

	if (!controller_address(v) || !controller_address(crb) ||
	    !controller_address(idb) || !published(v) ||
	    crb->crb$w_size < CRB$K_LENGTH || idb->idb$w_size < IDB$K_BASE_LENGTH ||
	    v->bae->busarray$ps_crb != crb || idb->idb$v_vle ||
	    idb->idb$v_shared_int || idb->idb$v_distributed_int ||
	    crb->crb$v_shared_queue || idb->idb$l_vector != v->route.scb_offset)
		return (false);

	vec = (const VEC *)&crb->crb$l_intd[0];
	slot = vector_entry(v->route.vector);
	return (slot != NULL && vec->vec$l_idb == idb && slot->didt$q_isr == 0 &&
	    slot->didt$l_scb_offset == v->route.scb_offset &&
	    (const VEC *)(intptr_t)slot->didt$l_vec == vec);
}

int
vms_vector_install(struct vms_vector *v, struct vms_irq *irq, CRB *crb, IDB *idb)
{
	int error;

	if (!vms_vector_owned(v, crb, idb) || v->bae->busarray$v_int_enabled)
		return (EBUSY);
	error = vms_irq_install(irq, crb, idb, &v->route);
	if (error == 0)
		irq->allocation = v;
	return (error);
}
