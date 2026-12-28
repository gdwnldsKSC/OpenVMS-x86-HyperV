/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 *
 * OpenVMS user-mode bindings for the primary StorVSC channel.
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

#endif /* VMS_STORVSC_H */
