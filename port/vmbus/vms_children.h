/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

#ifndef VMS_CHILDREN_H
#define VMS_CHILDREN_H

#include "vmbus_transport.h"
#include "storvsc.h"

#ifdef HV_BOOT_CONTACT
/* The diagnostic configuration reserves HVA1 and HVA2 after HVA0. */
#define HV_BOOT_SLOTS 2

struct hv_boot_range {
	uint32_t lba;
	unsigned blocks, skip;
};

int hv_boot_range(const struct storvsc_lun *, uint64_t, unsigned, struct hv_boot_range *);

/* The serialized VP 0 fork owns this result. No DMA address, IRP or
 * caller pointer survives a diagnostic exchange. */
struct hv_boot_read {
	struct storvsc_lun expected;	/* Nonzero blocks select a targeted read. */
	uint64_t lbn;			/* OpenVMS logical blocks of 512 bytes. */
	unsigned length;		/* Bytes requested by the caller. */
	uint8_t data[VMBUS_PAGE_SIZE];
	unsigned bytes;			/* Bytes staged after a complete READ(10). */
};
#endif

/* One resident inventory and one active primary on the VP 0 transport.
 * attached is published only after the storage protocol is negotiated. */
struct vms_children {
	struct vmbus_inventory devices;
	struct vmbus_channel channel;
	struct hyperv_dma rings;
#ifdef HV_BOOT_CONTACT
	struct hyperv_dma probe;	/* Owned until confirmed channel teardown. */
	struct storvsc_lun sampled[HV_BOOT_SLOTS];	/* Geometry only, no DMA pointers. */
	struct hyperv_guid instance;
	struct hv_boot_read read;
#endif
	struct storvsc_softc storage;
	const struct vmbus_child *attached;
};

/* Zero before first use. Detach before UNLOAD, including on failed attach.
 * EISCONN retains the mapping and requires a later teardown attempt. */
int vms_children_attach(struct vms_children *, struct vmbus_transport *);
#ifdef HV_BOOT_CONTACT
int vms_boot_scsi(struct vms_children *, bool *);
#endif
/* Serialized VP 0 worker, with disk I/O stopped. Reopen the same primary
 * on the connected bus. Keep all mappings resident on every failure. */
int vms_children_reconnect(struct vms_children *, struct vmbus_transport *);
int vms_children_detach(struct vms_children *);

#endif /* VMS_CHILDREN_H */
