/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */
#ifndef VMS_VECTOR_H
#define VMS_VECTOR_H

#include "vms_dispatch.h"

struct _busarrayentry;

/*
 * Zero once at adapter discovery. Both objects live until reboot. The
 * platform keeps a reference to the bus array entry (BAE) it allocated
 * the vector for. Closing a channel or removing the ISR cannot free it.
 */
struct vms_vector {
	struct _busarrayentry *bae;
	struct vms_irq_route route;
	int status;
	bool published;
};

/* Call under serialized adapter configuration, before connecting the
 * controller. A nonzero return with bae set retains the grant for review. */
int vms_vector_alloc(struct vms_vector *, struct _busarrayentry *);

/* After the executive connects the direct vector, install the dispatcher
 * with delivery disabled. Reuse the allocation on every reconnect. */
int vms_vector_install(struct vms_vector *, struct vms_irq *, struct _crb *,
    struct _idb *);
bool vms_vector_owned(const struct vms_vector *, const struct _crb *,
    const struct _idb *);

#endif /* VMS_VECTOR_H */
