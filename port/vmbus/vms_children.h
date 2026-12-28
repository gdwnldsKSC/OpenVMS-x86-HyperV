/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

#ifndef VMS_CHILDREN_H
#define VMS_CHILDREN_H

#include "vmbus_transport.h"
#include "storvsc.h"

/* One resident inventory and one active primary on the VP 0 transport.
 * attached is published only after the storage protocol is negotiated. */
struct vms_children {
	struct vmbus_inventory devices;
	struct vmbus_channel channel;
	struct hyperv_dma rings;
	struct storvsc_softc storage;
	const struct vmbus_child *attached;
};

/* Zero before first use. Detach before UNLOAD, including on failed attach.
 * EISCONN retains the mapping and requires a later teardown attempt. */
int vms_children_attach(struct vms_children *, struct vmbus_transport *);
int vms_children_detach(struct vms_children *);

#endif /* VMS_CHILDREN_H */
