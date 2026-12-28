/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */
#ifndef VMS_DISPATCH_H
#define VMS_DISPATCH_H

#include "vmbus_intr.h"

struct _crb;
struct _idb;
struct vms_vector;

/*
 * One dedicated, direct interrupt route supplied by the controller owner.
 * The SCB byte offset identifies the VMS route. The hardware vector is
 * the separately assigned x86 vector that goes into the SINT2 register.
 */
struct vms_irq_route {
	uint32_t scb_offset;
	unsigned vector;
};

/*
 * Resident for the lifetime of the controller, including periods when the
 * VMBus is stopped. Only the serialized VP 0 worker may bind or unbind.
 * The interrupt entry may preempt that worker at any point.
 */
struct vms_irq {
	struct vmbus_intr_ops ops;
	struct _crb *crb;
	struct _idb *idb;
	struct vms_irq_route route;
	const struct vms_vector *allocation;
	volatile uint32_t gate;
	volatile uint32_t wake;
	void (*handler)(void *);
	void *cookie;
};

/* Use only at quiescent driver initialization and final removal. The
 * executive owns the vector allocation, IDB, adapter and CRB lifetime. */
int vms_irq_install(struct vms_irq *, struct _crb *, struct _idb *,
    const struct vms_irq_route *);
bool vms_irq_installed(const struct vms_irq *);
int vms_irq_remove(struct vms_irq *);
void vms_irq_dispatch(struct _idb *, int);

#endif /* VMS_DISPATCH_H */
