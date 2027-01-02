/*-
 * Copyright (c) 2009-2012,2016-2017 Microsoft Corp.
 * Copyright (c) 2012 NetApp Inc.
 * Copyright (c) 2012 Citrix Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice unmodified, this list of conditions, and the following
 *    disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 * IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT
 * NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 * THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/* OpenVMS vector binding and bounded waits for the serialized worker. */
#include "vmbus_intr.h"

void
vmbus_intr_wait(struct vmbus_transport *t, uint32_t bit)
{
	struct vmbus_intr *intr = t->intr;

	if (intr != NULL && atomic_load_acq_32(&intr->enabled)) {
		if (vmbus_clear_bits(&intr->pending, bit) & bit)
			return;
		if (intr->ops->wait != NULL) {
			intr->ops->wait(intr->arg, &intr->pending, bit);
			return;
		}
	}
	if (t->poll != NULL)
		t->poll(t->arg);
}

int
vmbus_intr_setup(struct vmbus_intr *intr, struct vmbus_transport *t,
    const struct vmbus_intr_ops *ops, void *arg)
{
	int error;

	if (intr == NULL || t == NULL || ops == NULL || ops->bind == NULL ||
	    ops->unbind == NULL || ops->notify == NULL ||
	    t->msg.vaddr == NULL || t->msg.size < VMBUS_PAGE_SIZE ||
	    t->event.vaddr == NULL || t->event.size < VMBUS_PAGE_SIZE ||
	    (((uintptr_t)t->msg.vaddr | (uintptr_t)t->event.vaddr) & 7) != 0)
		return (EINVAL);
	if (intr->transport != NULL || t->intr != NULL || t->owner != NULL ||
	    t->hypercall != NULL)
		return (EBUSY);

	intr->transport = t;
	intr->ops = ops;
	intr->arg = arg;
	/* Keep dispatch disabled until bind has published the vector. */
	error = ops->bind(arg, vmbus_handle_intr, intr, &intr->vector);
	if (error) {
		memset(intr, 0, sizeof(*intr));
		return (error);
	}
	t->intr = intr;
	if (intr->vector < 32 || intr->vector > 255)
		return (vmbus_intr_teardown(intr) == 0 ? EINVAL : EISCONN);
	atomic_store_rel_32(&intr->enabled, 1);
	return (0);
}

int
vmbus_intr_teardown(struct vmbus_intr *intr)
{
	struct vmbus_transport *t;

	if (intr == NULL || intr->transport == NULL)
		return (EINVAL);
	t = intr->transport;
	if (t->owner != NULL || t->hypercall != NULL)
		return (EBUSY);
	atomic_store_rel_32(&intr->enabled, 0);
	mb();
	if (intr->ops->unbind(intr->arg, intr->vector) != 0)
		return (EISCONN);
	t->intr = NULL;
	memset(intr, 0, sizeof(*intr));
	return (0);
}
