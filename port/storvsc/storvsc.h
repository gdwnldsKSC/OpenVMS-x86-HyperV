/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 *
 * OpenVMS bindings for the primary StorVSC channel.
 */
#ifndef VMS_STORVSC_H
#define VMS_STORVSC_H

#include "vmbus_chanvar.h"

/* Keep the original wire definitions in the pinned FreeBSD header. */
#pragma pack(push, 1)
#define __packed
#include "hv_vstorage.h"
#undef __packed
#pragma pack(pop)

typedef char check_vstor_packet[sizeof(struct vstor_packet) == 64 ? 1 : -1];
typedef char check_vstor_body[offsetof(struct vstor_packet, u) == 12 ? 1 : -1];
typedef char check_srb_extension[sizeof(struct vmscsi_win8_extension) == 16 ? 1 : -1];
typedef char check_chan_props[sizeof(struct vmstor_chan_props) == 24 ? 1 : -1];
typedef char check_chan_id[offsetof(struct vmstor_chan_props, unique_id) == 16 ? 1 : -1];

extern const struct hyperv_guid gStorVscDeviceType;

/* Zero before first use. The caller supplies a scanned primary channel and
 * a bounded wait for one receive event. Only one request can be pending. */
struct storvsc_softc {
	struct vmbus_channel *hs_chan;
	int (*hs_wait)(void *);
	void *hs_wait_arg;
	uint64_t hs_xactid;

	/* Published only after ENDINITIALIZATION succeeds. */
	int vmstor_proto_version;
	int sense_buffer_size;
	int vmscsi_size_delta;
	struct vmstor_chan_props hs_props;
};

/* On success the caller owns the open channel. EISCONN requires a close
 * retry before the caller can release or reuse the ring memory. */
int hv_storvsc_connect_vsp(struct storvsc_softc *, const struct vmbus_chan_br *);

/* The caller supplies the SCSI address. INQUIRY fills the identification
 * fields and READ CAPACITY(10) fills the geometry. Zero before first use. */
struct storvsc_lun {
	uint8_t port, path_id, target_id, lun;
	uint8_t type, removable;
	char vendor[9], product[17], revision[5];
	uint32_t block_size;
	uint64_t blocks;
};

struct storvsc_result {
	uint32_t vstor_status, transferred, residual;
	uint8_t srb_status, scsi_status, sense_len;
	uint8_t sense[SENSE_BUFFER_SIZE];
};

/* data points to the first byte of a linear view of the mapped buffer.
 * pages lists 4 KiB guest frame numbers, offset is within pages[0].
 * Keep the mapping and buffer alive through completion or channel teardown.
 * The user-mode peer uses synthetic frames. No addresses are translated here. */
struct storvsc_io {
	uint8_t *data;
	uint32_t length;
	const uint64_t *pages;
	uint32_t page_count, offset;
	struct storvsc_result result;
};

/* One synchronous command at a time. EISCONN requires a close retry
 * before releasing the mapping. Never replay an unconfirmed write. */
int hv_storvsc_inquiry(struct storvsc_softc *, struct storvsc_lun *,
    struct storvsc_io *);
int hv_storvsc_read_capacity(struct storvsc_softc *, struct storvsc_lun *,
    struct storvsc_io *);
int hv_storvsc_read_10(struct storvsc_softc *, const struct storvsc_lun *,
    struct storvsc_io *, uint32_t lba, uint32_t blocks);
/* Direct-access disks only. Supply complete SCSI blocks in the mapping. */
int hv_storvsc_write_10(struct storvsc_softc *, const struct storvsc_lun *,
    struct storvsc_io *, uint32_t lba, uint32_t blocks);

#endif /* VMS_STORVSC_H */
