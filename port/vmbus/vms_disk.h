/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

#ifndef VMS_DISK_H
#define VMS_DISK_H

#include "vms_controller.h"
#include "storvsc.h"

/* FreeBSD StorVSC has two targets and 64 LUNs per target. Keep controller
 * unit zero separate and give each address a stable OpenVMS unit number. */
#define HV_TARGETS 2
#define HV_LUNS 64
#define HV_DISKS (HV_TARGETS * HV_LUNS)
#define HV_UNITS (1 + HV_DISKS)
#define HV_SCAN_BATCH 8

/* The executive supplies the same UCB allocation size for all units.
 * Only a confirmed disk or optical unit has an associated LUN. */
struct hv_unit {
	DT_UCB disk;
	const struct storvsc_lun *lun;
};

struct hv_slot {
	struct hv_unit *unit;
	volatile uint32_t state;
	struct storvsc_lun lun;
};

struct hv_disks {
	DDB *ddb;
	CRB *crb;
	struct hv_slot slot[HV_DISKS];
	struct hyperv_dma probe;
	unsigned next, found, unsupported, empty;
	uint32_t max_transfer;
};

int hv_disk_unit(struct hv_disks *, UCB *);
int hv_disk_scan(struct hv_disks *, struct storvsc_softc *);
void hv_disk_abort(struct hv_disks *);

#endif /* VMS_DISK_H */
