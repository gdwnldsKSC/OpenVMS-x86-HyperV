/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

#ifndef VMS_DISK_H
#define VMS_DISK_H

#include "vms_controller.h"
#include "storvsc.h"
#include <fkbdef.h>

/* FreeBSD StorVSC has two targets and 64 LUNs per target. Keep controller
 * unit zero separate and give each address a stable OpenVMS unit number. */
#define HV_TARGETS 2
#define HV_LUNS STORVSC_LUNS_PER_TARGET
#define HV_DISKS (HV_TARGETS * HV_LUNS)
#define HV_UNITS (1 + HV_DISKS)
#define HV_SCAN_BATCH 8
#define VMS_BLOCK 512U
#define HV_MAX_IO (128U * 1024)

/* The executive supplies the same UCB allocation size for all units.
 * Only a confirmed disk or optical unit has an associated LUN. */
struct hv_unit {
	DT_UCB disk;
	struct storvsc_lun *lun;
	volatile uint32_t generation;
};

struct hv_slot {
	FKB fork;
	IRP *held;
	struct hv_unit *unit;
	volatile uint32_t state;
	struct storvsc_lun lun;
	bool present;
	/* A rescan must not overwrite the geometry behind a queued IRP. */
	struct storvsc_lun candidate;
	bool detected, uncertain, optical_lock;
};

struct hv_disks {
	DDB *ddb;
	CRB *crb;
	struct hv_slot slot[HV_DISKS];
	struct hyperv_dma probe, data;
	struct storvsc_softc *storage;
	CPU *cpu;
	volatile uint32_t enabled;
	uint64_t target_mask;	/* Current target only, refreshed on every sweep. */
	unsigned next, commit, found, unsupported, empty;
	uint32_t max_transfer;
};

int hv_disk_unit(struct hv_disks *, UCB *);
#ifdef HV_BOOT_CONTACT
void hv_disk_snapshot(struct hv_disks *, const struct storvsc_lun *);
int hv_boot_read_block(struct hv_unit *, uint64_t, unsigned, uint8_t **);
void hv_boot_clear_block(void);
#endif
int hv_disk_scan(struct hv_disks *, struct storvsc_softc *);
void hv_disk_shutdown(struct hv_disks *);
bool hv_rescan_needed(void);
void hv_disk_abort(struct hv_disks *);
int hv_disk_error(struct hv_disks *, struct hv_unit *, struct storvsc_result *, int);
int hv_disk_packack(struct hv_disks *, struct hv_unit *);
void hv_disk_release(struct hv_unit *);
struct hv_disks *hv_disk_owner(UCB *);
struct hv_disks *hv_qio_target(UCB *);
bool hv_qio_ready(void);
int hv_qio_fdt(IRP *, PCB *, UCB *, CCB *);
void hv_qio_start(IRP *, UCB *);

#endif /* VMS_DISK_H */
