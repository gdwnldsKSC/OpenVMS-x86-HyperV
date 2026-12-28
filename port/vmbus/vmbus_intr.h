/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */
#ifndef VMBUS_INTR_H
#define VMBUS_INTR_H

#include "vmbus_transport.h"

#define VMBUS_INTR_CHANNEL	1U
#define VMBUS_INTR_MESSAGE	2U

/*
 * The resident driver's vector dispatcher calls the handler on VP 0.
 * bind returns a hardware vector, never an SCB byte offset. On failure
 * it retains no references. unbind masks delivery and synchronously drains
 * both the handler and any scheduled work before returning success.
 *
 * notify must be interrupt-safe and may only wake or queue a worker.
 * wait is optional. Recheck the pending bit before sleeping and return
 * after at most one bounded wait, even if a notification was lost.
 */
struct vmbus_intr_ops {
	int (*bind)(void *, void (*)(void *), void *, unsigned *);
	int (*unbind)(void *, unsigned);
	void (*notify)(void *);
	void (*wait)(void *, volatile uint32_t *, uint32_t);
	bool auto_eoi;	/* false when the OpenVMS dispatcher issues EOI */
};

struct vmbus_intr {
	struct vmbus_transport *transport;
	const struct vmbus_intr_ops *ops;
	void *arg;
	unsigned vector;
	volatile uint32_t enabled;
	volatile uint32_t pending;
};

int vmbus_intr_setup(struct vmbus_intr *, struct vmbus_transport *,
    const struct vmbus_intr_ops *, void *);
int vmbus_intr_teardown(struct vmbus_intr *);
void vmbus_handle_intr(void *);
void vmbus_intr_wait(struct vmbus_transport *, uint32_t);
/* For a serialized worker using ch_cb instead of the StorVSC waiter.
 * Consume at least one packet per callback. Defer channel closure until
 * dispatch returns. The callback must leave ring ownership unchanged. */
void vmbus_intr_dispatch(struct vmbus_intr *);

#endif /* VMBUS_INTR_H */
