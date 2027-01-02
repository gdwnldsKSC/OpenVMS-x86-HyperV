/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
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

/*
 * FreeBSD 14.3 hv_storvsc_drv_freebsd.c, primary channel and SCSI requests.
 * OpenVMS supplies caller-owned rings and a synchronous wait.
 */
#include "storvsc.h"
#include "scsi_all.h"
#ifdef HV_BOOT_CONTACT
#include "vms_boot.h"
#endif

#define nitems(a)	(sizeof(a) / sizeof((a)[0]))
#define VSTOR_PKT_SIZE	(sizeof(struct vstor_packet) - vmscsi_size_delta)

/*
 * 33 segments are needed to allow 128KB maxio, in case the data
 * in the first page is _not_ PAGE_SIZE aligned, e.g.
 *
 *     |<----------- 128KB ----------->|
 *     |                               |
 *  0  2K 4K    8K   16K   124K  128K  130K
 *  |  |  |     |     |       |     |  |
 *  +--+--+-----+-----+.......+-----+--+--+
 *  |  |  |     |     |       |     |  |  | DATA
 *  |  |  |     |     |       |     |  |  |
 *  +--+--+-----+-----+.......------+--+--+
 *     |  |                         |  |
 *     | 1|            31           | 1| ...... # of segments
 */
#define STORVSC_DATA_SEGCNT_MAX		33
#define STORVSC_DATA_SEGSZ_MAX		VMBUS_PAGE_SIZE
#define STORVSC_NOTIFY_MAX		64
#define STORVSC_DATA_SIZE_MAX		\
	((STORVSC_DATA_SEGCNT_MAX - 1) * STORVSC_DATA_SEGSZ_MAX)

enum storvsc_request_type {
	WRITE_TYPE,
	READ_TYPE,
	UNKNOWN_TYPE
};

struct storvsc_gpa_range {
	struct vmbus_gpa_range	gpa_range;
	uint64_t		gpa_page[STORVSC_DATA_SEGCNT_MAX];
};

struct hv_storvsc_request {
	struct vstor_packet		vstor_packet;
	int				prp_cnt;
	struct storvsc_gpa_range	prp_list;
};

typedef char check_prp_pages[offsetof(struct storvsc_gpa_range, gpa_page) == 8 ? 1 : -1];

/* {ba6163d9-04a1-4d29-b605-72e2ffb1dc7f} */
const struct hyperv_guid gStorVscDeviceType={
	.hv_guid = {0xd9, 0x63, 0x61, 0xba, 0xa1, 0x04, 0x29, 0x4d,
		 0xb6, 0x05, 0x72, 0xe2, 0xff, 0xb1, 0xdc, 0x7f}
};

struct vmstor_proto {
        int proto_version;
        int sense_buffer_size;
        int vmscsi_size_delta;
};

static const struct vmstor_proto vmstor_proto_list[] = {
        {
                VMSTOR_PROTOCOL_VERSION_WIN10,
                POST_WIN7_STORVSC_SENSE_BUFFER_SIZE,
                0
        },
        {
                VMSTOR_PROTOCOL_VERSION_WIN8_1,
                POST_WIN7_STORVSC_SENSE_BUFFER_SIZE,
                0
        },
        {
                VMSTOR_PROTOCOL_VERSION_WIN8,
                POST_WIN7_STORVSC_SENSE_BUFFER_SIZE,
                0
        },
        {
                VMSTOR_PROTOCOL_VERSION_WIN7,
                PRE_WIN8_STORVSC_SENSE_BUFFER_SIZE,
                sizeof(struct vmscsi_win8_extension),
        },
        {
                VMSTOR_PROTOCOL_VERSION_WIN6,
                PRE_WIN8_STORVSC_SENSE_BUFFER_SIZE,
                sizeof(struct vmscsi_win8_extension),
        }
};

/* Use a fresh opaque ID for every attempt, including version fallback. */
static uint64_t
storvsc_next_id(struct storvsc_softc *sc)
{
	if (++sc->hs_xactid == 0)
		++sc->hs_xactid;
	return sc->hs_xactid;
}

/* Reset and original completion share a single receive budget. */
struct storvsc_drain {
	uint64_t id;
	unsigned waits;
};

/*
 * Serialized counterpart of hv_storvsc_on_channel_callback. A host
 * notification can share a ring event with a command completion. Inspect
 * the envelope before chan_recv strips it and leave rescans to the
 * controller worker, outside the current command.
 */
static int
storvsc_receive(struct storvsc_softc *sc, struct vstor_packet *packet, int size,
    bool waiting, struct storvsc_drain *drain)
{
	struct vmbus_channel *channel = sc->hs_chan;
	struct vmbus_chanpkt_hdr hdr;
	uint64_t request_id;
	unsigned notifications = 0;
	int bytes_recvd, ret;

	for (;;) {
		if (vmbus_rxbr_empty(&channel->ch_rxbr)) {
			if (!waiting)
				return (0);
			if (drain != NULL) {
				if (!drain->waits)
					return (ETIMEDOUT);
				drain->waits--;
			}
			if (!drain && sc->hs_cancelled && sc->hs_wait_io)
				ret = sc->hs_wait_io(sc->hs_wait_arg, sc->hs_cancelled,
				    sc->hs_cancel_arg);
			else
				ret = sc->hs_wait(sc->hs_wait_arg);
			if (ret != 0)
				return (ret);
		}
		if (vmbus_rxbr_peek(&channel->ch_rxbr, &hdr, sizeof(hdr)) != 0 ||
		    VMBUS_CHANPKT_GETLEN(hdr.cph_hlen) != sizeof(hdr) ||
		    VMBUS_CHANPKT_GETLEN(hdr.cph_tlen) != sizeof(hdr) + size ||
		    vmbus_rxbr_available(&channel->ch_rxbr) <
		    sizeof(hdr) + size + sizeof(uint64_t))
			return (EIO);

		memset(packet, 0, sizeof(*packet));
		bytes_recvd = size;
		ret = vmbus_chan_recv(channel, packet, &bytes_recvd, &request_id);
		if (ret != 0)
			return (ret);
		if (bytes_recvd != size)
			return (EIO);
		if (hdr.cph_type == VMBUS_CHANPKT_TYPE_COMP) {
			if (drain != NULL) {
				drain->id = request_id;
				return (0);
			}
			return (waiting && request_id == sc->hs_xactid ? 0 : EIO);
		}

		/* No transaction, completion request or command status. Only
		 * accept notifications after protocol negotiation succeeds. */
		if (hdr.cph_type != VMBUS_CHANPKT_TYPE_INBAND ||
		    hdr.cph_flags != VMBUS_CHANPKT_FLAG_NONE || request_id != 0 ||
		    sc->vmstor_proto_version <= 0 || packet->flags || packet->status ||
		    ++notifications > STORVSC_NOTIFY_MAX)
			return (EIO);
		switch (packet->operation) {
		case VSTOR_OPERATION_ENUMERATE_BUS:
		case VSTOR_OPERATION_REMOVEDEVICE:
			sc->hs_rescan = 1;
			break;
		default:
			return (EIO);
		}
		if (!waiting && notifications == STORVSC_NOTIFY_MAX)
			return (0);
	}
}

static int
storvsc_wait(struct storvsc_softc *sc, struct vstor_packet *packet, int size)
{
#ifdef HV_BOOT_CONTACT
	/* During initialization the request and its reply share one packet. */
	if (sc->vmstor_proto_version == VMSTOR_INVALID_PROTOCOL_VERSION) {
		unsigned op = packet->operation;
		unsigned version = op == VSTOR_OPERATION_QUERYPROTOCOLVERSION ?
		    packet->u.version.major_minor : 0;
		int error = storvsc_receive(sc, packet, size, true, NULL);

		HV_TRACE(EXCHANGE, op, version, error);
		if (!error) {
			HV_TRACE(COMPLETION, packet->operation, size, packet->status);
		} else {
			struct vmbus_chanpkt_hdr hdr;
			if (!vmbus_rxbr_peek(&sc->hs_chan->ch_rxbr, &hdr, sizeof(hdr)))
				HV_TRACE(RING, hdr.cph_type, VMBUS_CHANPKT_GETLEN(hdr.cph_hlen),
				    VMBUS_CHANPKT_GETLEN(hdr.cph_tlen));
		}
		return (error);
	}
#endif
	return (storvsc_receive(sc, packet, size, true, NULL));
}

static int
hv_storvsc_channel_init(struct storvsc_softc *sc)
{
	int ret = 0, i;
	struct vstor_packet packet, *vstor_packet = &packet;
	struct vmstor_chan_props props;
	int vmstor_proto_version = VMSTOR_INVALID_PROTOCOL_VERSION;
	int sense_buffer_size = PRE_WIN8_STORVSC_SENSE_BUFFER_SIZE;
	int vmscsi_size_delta = sizeof(struct vmscsi_win8_extension);

	/**
	 * Initiate the vsc/vsp initialization protocol on the open channel
	 */
	memset(vstor_packet, 0, sizeof(struct vstor_packet));
	vstor_packet->operation = VSTOR_OPERATION_BEGININITIALIZATION;
	vstor_packet->flags = REQUEST_COMPLETION_FLAG;

	ret = vmbus_chan_send(sc->hs_chan,
	    VMBUS_CHANPKT_TYPE_INBAND, VMBUS_CHANPKT_FLAG_RC,
	    vstor_packet, VSTOR_PKT_SIZE, storvsc_next_id(sc));

	if (ret != 0)
		goto cleanup;

	ret = storvsc_wait(sc, vstor_packet, VSTOR_PKT_SIZE);
	if (ret != 0)
		goto cleanup;

	if (vstor_packet->operation != VSTOR_OPERATION_COMPLETEIO ||
	    vstor_packet->status != 0) {
		ret = EIO;
		goto cleanup;
	}

	for (i = 0; i < nitems(vmstor_proto_list); i++) {
		/* reuse the packet for version range supported */

		memset(vstor_packet, 0, sizeof(struct vstor_packet));
		vstor_packet->operation = VSTOR_OPERATION_QUERYPROTOCOLVERSION;
		vstor_packet->flags = REQUEST_COMPLETION_FLAG;

		vstor_packet->u.version.major_minor =
			vmstor_proto_list[i].proto_version;

		/* revision is only significant for Windows guests */
		vstor_packet->u.version.revision = 0;

		ret = vmbus_chan_send(sc->hs_chan,
		    VMBUS_CHANPKT_TYPE_INBAND, VMBUS_CHANPKT_FLAG_RC,
		    vstor_packet, VSTOR_PKT_SIZE, storvsc_next_id(sc));

		if (ret != 0)
			goto cleanup;

		ret = storvsc_wait(sc, vstor_packet, VSTOR_PKT_SIZE);
		if (ret != 0)
			goto cleanup;

		if (vstor_packet->operation != VSTOR_OPERATION_COMPLETEIO) {
			ret = EINVAL;
			goto cleanup;
		}
		if (vstor_packet->status == 0) {
			vmstor_proto_version =
				vmstor_proto_list[i].proto_version;
			sense_buffer_size =
				vmstor_proto_list[i].sense_buffer_size;
			vmscsi_size_delta =
				vmstor_proto_list[i].vmscsi_size_delta;
			break;
		}
	}

	if (vstor_packet->status != 0) {
		ret = EINVAL;
		goto cleanup;
	}
	/**
	 * Query channel properties
	 */
	memset(vstor_packet, 0, sizeof(struct vstor_packet));
	vstor_packet->operation = VSTOR_OPERATION_QUERYPROPERTIES;
	vstor_packet->flags = REQUEST_COMPLETION_FLAG;

	ret = vmbus_chan_send(sc->hs_chan,
	    VMBUS_CHANPKT_TYPE_INBAND, VMBUS_CHANPKT_FLAG_RC,
	    vstor_packet, VSTOR_PKT_SIZE, storvsc_next_id(sc));

	if (ret != 0)
		goto cleanup;

	ret = storvsc_wait(sc, vstor_packet, VSTOR_PKT_SIZE);
	if (ret != 0)
		goto cleanup;

	if (vstor_packet->operation != VSTOR_OPERATION_COMPLETEIO ||
	    vstor_packet->status != 0) {
		ret = EIO;
		goto cleanup;
	}

	/* Preserve the reported limits. Only the primary is opened here. */
	props = vstor_packet->u.chan_props;

	memset(vstor_packet, 0, sizeof(struct vstor_packet));
	vstor_packet->operation = VSTOR_OPERATION_ENDINITIALIZATION;
	vstor_packet->flags = REQUEST_COMPLETION_FLAG;

	ret = vmbus_chan_send(sc->hs_chan,
	    VMBUS_CHANPKT_TYPE_INBAND, VMBUS_CHANPKT_FLAG_RC,
	    vstor_packet, VSTOR_PKT_SIZE, storvsc_next_id(sc));

	if (ret != 0) {
		goto cleanup;
	}

	ret = storvsc_wait(sc, vstor_packet, VSTOR_PKT_SIZE);
	if (ret != 0)
		goto cleanup;

	if (vstor_packet->operation != VSTOR_OPERATION_COMPLETEIO ||
	    vstor_packet->status != 0) {
		ret = EIO;
		goto cleanup;
	}

	sc->vmstor_proto_version = vmstor_proto_version;
	sc->sense_buffer_size = sense_buffer_size;
	sc->vmscsi_size_delta = vmscsi_size_delta;
	sc->hs_props = props;
cleanup:
	return (ret);
}

int
hv_storvsc_connect_vsp(struct storvsc_softc *sc, const struct vmbus_chan_br *rings)
{
	int ret = 0;
	struct vmstor_chan_props props;

	if (sc == NULL || sc->hs_chan == NULL || sc->hs_wait == NULL ||
	    rings == NULL || sc->hs_chan->ch_subidx != 0 ||
	    memcmp(&sc->hs_chan->ch_guid_type, &gStorVscDeviceType,
	    sizeof(gStorVscDeviceType)) != 0)
		return (EINVAL);
	if (sc->hs_chan->ch_opened || sc->hs_chan->ch_bufring_gpadl != 0)
		return (EBUSY);

	sc->vmstor_proto_version = VMSTOR_INVALID_PROTOCOL_VERSION;
	sc->hs_rescan = 0;
	sc->sense_buffer_size = 0;
	sc->vmscsi_size_delta = 0;
	memset(&sc->hs_props, 0, sizeof(sc->hs_props));
	memset(&props, 0, sizeof(struct vmstor_chan_props));

	/*
	 * Open the channel
	 */
	ret = vmbus_chan_open_br(sc->hs_chan, rings, &props,
	    sizeof(struct vmstor_chan_props), NULL, NULL);

	if (ret != 0) {
		return ret;
	}

	ret = hv_storvsc_channel_init(sc);
	if (ret != 0 && vmbus_chan_close_direct(sc->hs_chan) != 0)
		return (EISCONN);
	return (ret);
}

/* User mode supplies the mapped frames in place of bus_dma segments. */
static int
storvsc_xferbuf_prepare(struct hv_storvsc_request *reqp,
    const struct storvsc_io *io, uint32_t length)
{
	struct storvsc_gpa_range *prplist;
	unsigned i, j, nsegs;

	if (io->pages == NULL || io->offset > VMBUS_PAGE_MASK)
		return (EINVAL);
	nsegs = (io->offset + length + VMBUS_PAGE_MASK) >> VMBUS_PAGE_SHIFT;
	if (nsegs > io->page_count || nsegs > STORVSC_DATA_SEGCNT_MAX)
		return (EINVAL);

	prplist = &reqp->prp_list;
	prplist->gpa_range.gpa_len = length;
	prplist->gpa_range.gpa_ofs = io->offset;

	for (i = 0; i < nsegs; i++) {
		if (io->pages[i] > (UINT64_MAX >> VMBUS_PAGE_SHIFT))
			return (EINVAL);
		for (j = 0; j < i; j++)
			if (io->pages[i] == io->pages[j])
				return (EINVAL);
		prplist->gpa_page[i] = io->pages[i];
	}
	reqp->prp_cnt = nsegs;
	return (0);
}

/* The caller provides the address and CDB normally taken from a CAM CCB. */
static void
create_storvsc_request(struct hv_storvsc_request *reqp,
    const struct storvsc_lun *dev, const void *cdb, uint8_t cdb_len,
    enum storvsc_request_type direction, int hv_storvsc_use_win8ext_flags)
{
	reqp->vstor_packet.u.vm_srb.port = dev->port;
	reqp->vstor_packet.u.vm_srb.path_id = dev->path_id;
	reqp->vstor_packet.u.vm_srb.target_id = dev->target_id;
	reqp->vstor_packet.u.vm_srb.lun = dev->lun;

	reqp->vstor_packet.u.vm_srb.cdb_len = cdb_len;
	memcpy(&reqp->vstor_packet.u.vm_srb.u.cdb, cdb, cdb_len);

	if (hv_storvsc_use_win8ext_flags) {
		reqp->vstor_packet.u.vm_srb.win8_extension.time_out_value = 60;
		reqp->vstor_packet.u.vm_srb.win8_extension.srb_flags |=
			SRB_FLAGS_DISABLE_SYNCH_TRANSFER;
	}
	reqp->vstor_packet.u.vm_srb.data_in = direction;
	if (hv_storvsc_use_win8ext_flags) {
		switch (direction) {
		case WRITE_TYPE:
			reqp->vstor_packet.u.vm_srb.win8_extension.srb_flags |=
				SRB_FLAGS_DATA_OUT;
			break;
		case READ_TYPE:
			reqp->vstor_packet.u.vm_srb.win8_extension.srb_flags |=
				SRB_FLAGS_DATA_IN;
			break;
		case UNKNOWN_TYPE:
			reqp->vstor_packet.u.vm_srb.win8_extension.srb_flags |=
				SRB_FLAGS_NO_DATA_TRANSFER;
			break;
		}
	}
}

static int
hv_storvsc_io_request(struct storvsc_softc *sc,
    struct hv_storvsc_request *request)
{
	struct vstor_packet *vstor_packet = &request->vstor_packet;
	struct vmbus_channel *outgoing_channel = sc->hs_chan;
	int vmscsi_size_delta = sc->vmscsi_size_delta;
	int sense_buffer_size = sc->sense_buffer_size;

	vstor_packet->flags |= REQUEST_COMPLETION_FLAG;

	vstor_packet->u.vm_srb.length =
	    sizeof(struct vmscsi_req) - vmscsi_size_delta;

	vstor_packet->u.vm_srb.sense_info_len = sense_buffer_size;

	vstor_packet->u.vm_srb.transfer_len =
	    request->prp_list.gpa_range.gpa_len;

	vstor_packet->operation = VSTOR_OPERATION_EXECUTESRB;

	if (request->prp_list.gpa_range.gpa_len)
		return (vmbus_chan_send_prplist(outgoing_channel,
		    &request->prp_list.gpa_range, request->prp_cnt,
		    vstor_packet, VSTOR_PKT_SIZE, storvsc_next_id(sc)));
	return (vmbus_chan_send(outgoing_channel,
	    VMBUS_CHANPKT_TYPE_INBAND, VMBUS_CHANPKT_FLAG_RC,
	    vstor_packet, VSTOR_PKT_SIZE, storvsc_next_id(sc)));
}

/* A missing or untrustworthy completion cannot be matched to a later I/O.
 * Retain the mapping for a close retry if teardown was not acknowledged. */
static int
storvsc_abort_io(struct storvsc_softc *sc, int error)
{
	sc->vmstor_proto_version = VMSTOR_INVALID_PROTOCOL_VERSION;
#ifndef HV_BOOT_CONTACT
	/* The diagnostic must see any removal notice until it decides
	 * whether a completed sibling read can survive this timeout. */
	sc->hs_rescan = 0;
#endif
	if (vmbus_chan_close_direct(sc->hs_chan) != 0)
		return (EISCONN);
	return (error);
}

int
hv_storvsc_poll(struct storvsc_softc *sc)
{
	struct vstor_packet packet;
	int vmscsi_size_delta, ret;

	if (sc == NULL || sc->hs_chan == NULL || !sc->hs_chan->ch_opened ||
	    sc->vmstor_proto_version <= 0)
		return (EINVAL);
	vmscsi_size_delta = sc->vmscsi_size_delta;
	ret = storvsc_receive(sc, &packet, VSTOR_PKT_SIZE, false, NULL);
	if (ret != 0)
		return (storvsc_abort_io(sc, ret));
	return (0);
}

/* A reset completion is not a DMA fence. If the original EXECUTESRB
 * was interrupted, drain both tags in either order. A late response may
 * retire the mapping but must never turn the failed command into success. */
static bool
storvsc_valid_srb(const struct storvsc_softc *sc, const struct vmscsi_req *srb,
    uint32_t length)
{
	return (srb->length == sizeof(*srb) - sc->vmscsi_size_delta &&
	    SRB_STATUS(srb->srb_status) != SRB_STATUS_PENDING &&
	    srb->transfer_len <= length &&
	    (!(srb->srb_status & SRB_STATUS_AUTOSENSE_VALID) ||
	    srb->sense_info_len <= sc->sense_buffer_size));
}

/* Use FreeBSD's in-band reset pattern, scoped to the affected LUN.
 * There is no per-tag abort operation in the negotiated VSTOR protocol.
 * This function never calls the normal SCSI command or retry path. */
static int
storvsc_reset(struct storvsc_softc *sc, const struct storvsc_lun *dev,
    uint64_t original, uint32_t length)
{
	struct vstor_packet packet = { 0 };
	struct storvsc_drain drain = { 0 };
	struct vmscsi_req *srb = &packet.u.vm_srb;
	int vmscsi_size_delta = sc->vmscsi_size_delta;
	uint64_t reset = storvsc_next_id(sc);
	int ret, status = 0;

	packet.operation = VSTOR_OPERATION_RESETLUN;
	packet.flags = REQUEST_COMPLETION_FLAG;
	srb->port = dev->port;
	srb->path_id = dev->path_id;
	srb->target_id = dev->target_id;
	srb->lun = dev->lun;
	ret = vmbus_chan_send(sc->hs_chan, VMBUS_CHANPKT_TYPE_INBAND,
	    VMBUS_CHANPKT_FLAG_RC, &packet, VSTOR_PKT_SIZE, reset);
	if (ret)
		return (original ? storvsc_abort_io(sc, ret) : ret);

	drain.waits = original ? 2 : 1;
	while (reset || original) {
		ret = storvsc_receive(sc, &packet, VSTOR_PKT_SIZE, true, &drain);
		if (ret)
			return (storvsc_abort_io(sc, ret));
		if (!drain.id || packet.operation != VSTOR_OPERATION_COMPLETEIO)
			return (storvsc_abort_io(sc, EIO));
		if (drain.id == reset) {
			/* Control completions carry VSTOR status, no SCSI data. */
			status = packet.status ? EIO : 0;
			reset = 0;
		} else if (drain.id == original && storvsc_valid_srb(sc, srb, length))
			original = 0;
		else
			return (storvsc_abort_io(sc, EIO));
	}
	return (status);
}

int
hv_storvsc_reset_lun(struct storvsc_softc *sc, const struct storvsc_lun *dev)
{
	if (sc == NULL || dev == NULL || sc->hs_chan == NULL || !sc->hs_chan->ch_opened ||
	    sc->vmstor_proto_version <= 0 || sc->hs_wait == NULL)
		return (EINVAL);
	return (storvsc_reset(sc, dev, 0, 0));
}

static int
hv_storvsc_on_iocompletion(struct storvsc_softc *sc,
    const struct vstor_packet *vstor_packet, struct storvsc_result *result)
{
	const struct vmscsi_req *vm_srb = &vstor_packet->u.vm_srb;
	int srb_status;

	if (vstor_packet->operation != VSTOR_OPERATION_COMPLETEIO)
		return (storvsc_abort_io(sc, EIO));
	result->vstor_status = vstor_packet->status;
	if (!storvsc_valid_srb(sc, vm_srb, result->residual)) {
#ifdef HV_BOOT_CONTACT
		HV_TRACE(SCSI_SRB, vm_srb->length, vm_srb->srb_status, vm_srb->transfer_len);
#endif
		return (storvsc_abort_io(sc, EIO));
	}
	result->scsi_status = vm_srb->scsi_status;
	result->srb_status = vm_srb->srb_status;
	/* A host can return a failing NTSTATUS alongside the SRB error.
	 * Never credit bytes for an aborted or timed-out operation. */
	srb_status = SRB_STATUS(vm_srb->srb_status);
	switch (srb_status) {
	case SRB_STATUS_ABORTED:
	case SRB_STATUS_ABORT_FAILED:
	case SRB_STATUS_REQUEST_FLUSHED:
		return (ECANCELED);
	case SRB_STATUS_TIMEOUT:
	case SRB_STATUS_COMMAND_TIMEOUT:
	case SRB_STATUS_SELECTION_TIMEOUT:
		return (ETIMEDOUT);
	}
	if (result->vstor_status != 0)
		return (EIO);
	if (vm_srb->scsi_status == SCSI_STATUS_CHECK_COND &&
	    (vm_srb->srb_status & SRB_STATUS_AUTOSENSE_VALID)) {
		memcpy(result->sense, vm_srb->u.sense_data,
		    vm_srb->sense_info_len);
		result->sense_len = vm_srb->sense_info_len;
	}

	/* Use storvsc_io_done's residual rules without the CAM callbacks. */
	if (srb_status == SRB_STATUS_SUCCESS ||
	    srb_status == SRB_STATUS_DATA_OVERRUN) {
		result->transferred = vm_srb->transfer_len;
		result->residual -= vm_srb->transfer_len;
	}
	if (vm_srb->scsi_status != SCSI_STATUS_OK)
		return (EIO);
	switch (srb_status) {
	case SRB_STATUS_SUCCESS:
		return (0);
	case SRB_STATUS_BUSY:
		return (EBUSY);
	case SRB_STATUS_NO_DEVICE:
	case SRB_STATUS_INVALID_LUN:
	case SRB_STATUS_INVALID_TARGET_ID:
		return (ENXIO);
	default:
		return (EIO);
	}
}

static int
storvsc_command(struct storvsc_softc *sc, const struct storvsc_lun *dev,
    struct storvsc_io *io, enum storvsc_request_type direction,
    const void *cdb, uint8_t cdb_len, uint64_t length)
{
	struct hv_storvsc_request request;
	struct vstor_packet reply;
	int vmscsi_size_delta, ret;

	if (sc == NULL || sc->hs_chan == NULL || !sc->hs_chan->ch_opened ||
	    sc->vmstor_proto_version <= 0 || sc->hs_wait == NULL)
		return (EINVAL);
#ifdef HV_BOOT_CONTACT
	/* The boot probe accepts only its data-in commands. */
	if (direction != READ_TYPE || !cdb_len)
		return (EINVAL);
	switch (*(const uint8_t *)cdb) {
	case REPORT_LUNS:
	case INQUIRY:
	case READ_CAPACITY:
	case READ_10:
		break;
	case SERVICE_ACTION_IN:
		if (cdb_len == 16 && ((const uint8_t *)cdb)[1] == 0x10)
			break;
		/* FALLTHROUGH */
	default:
		return (EINVAL);
	}
#endif
	if (direction == UNKNOWN_TYPE) {
		if (length != 0)
			return (EINVAL);
	} else if (io->data == NULL || length == 0 || length > io->length ||
	    length > STORVSC_DATA_SIZE_MAX || length > sc->hs_props.max_transfer_bytes)
		return (EINVAL);

	vmscsi_size_delta = sc->vmscsi_size_delta;
	memset(&request, 0, sizeof(request));
	if (length) {
		ret = storvsc_xferbuf_prepare(&request, io, (uint32_t)length);
		if (ret != 0)
			return (ret);
	}
	create_storvsc_request(&request, dev, cdb, cdb_len, direction,
	    vmscsi_size_delta == 0);
	if (sc->hs_cancelled && sc->hs_cancelled(sc->hs_cancel_arg))
		return (EINTR);
	io->result.residual = (uint32_t)length;
	ret = hv_storvsc_io_request(sc, &request);
	if (ret != 0)
		return (ret);

	ret = storvsc_wait(sc, &reply, VSTOR_PKT_SIZE);
#ifdef HV_BOOT_CONTACT
	/* Never reset a LUN for the diagnostic. A lost completion requires a
	 * channel close before the single borrowed probe page can be freed. */
	if (ret)
		return (storvsc_abort_io(sc, ret));
	return (hv_storvsc_on_iocompletion(sc, &reply, &io->result));
#else
	if (ret == ETIMEDOUT || ret == EINTR) {
		/* The host still owns the original mapping. Abort locally,
		 * issue exactly one reset and wait for both terminal replies. */
		io->result.reset = true;
		if (storvsc_reset(sc, dev, sc->hs_xactid, (uint32_t)length) == EISCONN)
			return (EISCONN);
		return (ret);
	}
	if (ret != 0)
		return (storvsc_abort_io(sc, ret));
	ret = hv_storvsc_on_iocompletion(sc, &reply, &io->result);
	if (ret == ETIMEDOUT || (ret == ECANCELED &&
	    SRB_STATUS(io->result.srb_status) == SRB_STATUS_ABORT_FAILED)) {
		/* Matched command completion. Only the reset tag is pending. */
		io->result.reset = true;
		if (hv_storvsc_reset_lun(sc, dev) == EISCONN)
			return (EISCONN);
	}
	return (ret);
#endif
}

int
hv_storvsc_test_unit_ready(struct storvsc_softc *sc, const struct storvsc_lun *dev,
    struct storvsc_result *result)
{
	struct scsi_test_unit_ready cmd;
	struct storvsc_io io = { 0 };
	int ret;

	if (result == NULL)
		return (EINVAL);
	memset(result, 0, sizeof(*result));
	if (dev == NULL)
		return (EINVAL);
	scsi_test_unit_ready(&cmd);
	ret = storvsc_command(sc, dev, &io, UNKNOWN_TYPE, &cmd, sizeof(cmd), 0);
	*result = io.result;
	return (ret);
}

int
hv_storvsc_request_sense(struct storvsc_softc *sc, const struct storvsc_lun *dev,
    struct storvsc_io *io)
{
	struct scsi_request_sense cmd;
	uint32_t length;
	int ret;

	if (io == NULL)
		return (EINVAL);
	memset(&io->result, 0, sizeof(io->result));
	if (dev == NULL)
		return (EINVAL);
	scsi_request_sense(&cmd, STORVSC_REQUEST_SENSE_BYTES);
	ret = storvsc_command(sc, dev, io, READ_TYPE, &cmd, sizeof(cmd), cmd.length);
	/* An SRB underrun can carry a complete short sense record. Accept
	 * only GOOD status and a reply containing the declared bytes. */
	if (ret && (ret != EIO || io->result.srb_status != SRB_STATUS_DATA_OVERRUN ||
	    io->result.scsi_status != SCSI_STATUS_OK || !io->result.residual))
		return (ret);
	length = io->result.transferred;
	if (length < 8 || (io->result.residual && io->data[7] > length - 8))
		return (EIO);
	/* The caller decides whether a current or deferred error applies. */
	switch (io->data[0] & SSD_ERRCODE) {
	case SSD_CURRENT_ERROR:
	case SSD_DEFERRED_ERROR:
	case SSD_DESC_CURRENT_ERROR:
	case SSD_DESC_DEFERRED_ERROR:
		return (0);
	default:
		return (EIO);
	}
}

/* Accept only complete, single-level LUNs representable on this primary.
 * Both peripheral bus zero and flat addressing can name the same slot.
 * Publish nothing if even the final entry is invalid or duplicated. */
int
hv_storvsc_report_luns(struct storvsc_softc *sc, const struct storvsc_lun *dev,
    struct storvsc_io *io, uint64_t *mask)
{
	struct scsi_report_luns cmd;
	const uint8_t *p;
	uint64_t bit, found = 0;
	uint32_t length;
	int ret;

	if (mask != NULL)
		*mask = 0;
	if (io == NULL)
		return (EINVAL);
	memset(&io->result, 0, sizeof(io->result));
	if (dev == NULL || dev->lun || mask == NULL)
		return (EINVAL);
	scsi_report_luns(&cmd, RPL_REPORT_DEFAULT, STORVSC_REPORT_LUNS_BYTES);
	ret = storvsc_command(sc, dev, io, READ_TYPE, &cmd, sizeof(cmd),
	    STORVSC_REPORT_LUNS_BYTES);
	/* As with VPD, an underrun can carry the entire declared list. */
	if (ret && (ret != EIO || io->result.srb_status != SRB_STATUS_DATA_OVERRUN ||
	    io->result.scsi_status != SCSI_STATUS_OK || !io->result.residual))
		return (ret);
	p = io->data;
	if (io->result.transferred < 8 || scsi_4btoul(p + 4))
		return (EIO);
	length = scsi_4btoul(p);
	if ((length & 7) || length > io->result.transferred - 8)
		return (EIO);
	for (p += 8; length; length -= 8, p += 8) {
		if ((p[0] != RPL_LUNDATA_ATYP_PERIPH && p[0] != RPL_LUNDATA_ATYP_FLAT) ||
		    p[1] >= STORVSC_LUNS_PER_TARGET || p[2] || p[3] || scsi_4btoul(p + 4))
			return (EIO);
		bit = (uint64_t)1 << p[1];
		if (found & bit)
			return (EIO);
		found |= bit;
	}
	*mask = found;
	return (0);
}

static void
storvsc_inquiry_string(char *dst, const uint8_t *src, size_t length)
{
	while (length != 0 && src[length - 1] == ' ')
		length--;
	memcpy(dst, src, length);
	dst[length] = 0;
}

int
hv_storvsc_inquiry(struct storvsc_softc *sc, struct storvsc_lun *dev,
    struct storvsc_io *io)
{
	struct scsi_inquiry cmd;
	uint8_t *resp_buf;
	uint32_t resp_xfer_len, resp_buf_len, data_len;
	uint16_t inq_len;
	int ret;

	if (io == NULL)
		return (EINVAL);
	memset(&io->result, 0, sizeof(io->result));
	if (dev == NULL)
		return (EINVAL);

	/* A new probe may reuse the record for a different LUN or medium. */
	dev->type = dev->removable = 0;
	memset(&dev->id, 0, sizeof(dev->id));
	dev->vendor[0] = dev->product[0] = dev->revision[0] = 0;
	dev->blocks = dev->block_size = 0;
	if (io->length < SHORT_INQUIRY_LENGTH)
		return (EINVAL);
	inq_len = io->length < 96 ? io->length : 96;
	scsi_inquiry(&cmd, inq_len, 0, 0);
	ret = storvsc_command(sc, dev, io, READ_TYPE, &cmd, sizeof(cmd), inq_len);
	if (ret != 0)
		return (ret);

	/* As in storvsc_io_done, honor both lengths before reading fields. */
	resp_buf = io->data;
	resp_xfer_len = io->result.transferred;
	resp_buf_len = resp_xfer_len >= 5 ? resp_buf[4] + 5 : 0;
	data_len = (resp_buf_len < resp_xfer_len) ? resp_buf_len : resp_xfer_len;
	if (data_len < SHORT_INQUIRY_LENGTH)
		return (EIO);
	if ((resp_buf[0] & 0xe0) != 0 || (resp_buf[0] & 0x1f) == 0x1f)
		return (ENXIO);
	dev->type = resp_buf[0] & 0x1f;
	dev->removable = (resp_buf[1] & 0x80) != 0;
	storvsc_inquiry_string(dev->vendor, resp_buf + 8, 8);
	storvsc_inquiry_string(dev->product, resp_buf + 16, 16);
	storvsc_inquiry_string(dev->revision, resp_buf + 32, 4);
	return (0);
}

/* Ignore path and target designators. A binary T10 vendor designator
 * can contain a GUID after the eight-byte vendor field. Keep it opaque. */
static unsigned
storvsc_id_rank(const uint8_t *desc)
{
	const uint8_t *value = desc + 4;
	unsigned code = desc[0] & SVPD_ID_CODESET_MASK;
	unsigned length = desc[3], i, naa;

	if ((desc[1] & SVPD_ID_ASSOC_MASK) != SVPD_ID_ASSOC_LUN || !length)
		return (0);
	switch (desc[1] & SVPD_ID_TYPE_MASK) {
	case SVPD_ID_TYPE_NAA:
		if (code != SVPD_ID_CODESET_BINARY)
			return (0);
		naa = value[0] >> 4;
		if (length == 16 && naa == SVPD_ID_NAA_IEEE_REG_EXT)
			return (5);
		if (length == 8 && (naa == SVPD_ID_NAA_IEEE_EXT ||
		    naa == SVPD_ID_NAA_LOCAL_REG || naa == SVPD_ID_NAA_IEEE_REG))
			return (4);
		break;
	case SVPD_ID_TYPE_EUI64:
		if (code != SVPD_ID_CODESET_BINARY ||
		    (length != 8 && length != 12 && length != 16))
			break;
		for (i = 0; i < length; i++)
			if (value[i] != value[0] || (value[i] != 0 && value[i] != 0xff))
				return (3);
		break;
	case SVPD_ID_TYPE_SCSI_NAME:
		if (code != SVPD_ID_CODESET_UTF8)
			break;
		for (i = 0; i < length; i++)
			if (value[i] > ' ')
				return (2);
		break;
	case SVPD_ID_TYPE_T10:
		if (code != SVPD_ID_CODESET_ASCII && code != SVPD_ID_CODESET_BINARY)
			break;
		for (i = 8; i < length; i++)
			if (value[i] != 0 && value[i] != ' ')
				return (1);
		break;
	}
	return (0);
}

/* Bounds-check the entire descriptor list before publishing the winner.
 * Bytewise tie-breaking keeps the choice independent of descriptor order. */
static int
storvsc_device_id(const uint8_t *p, unsigned left, struct storvsc_id *id)
{
	const uint8_t *best = NULL;
	unsigned length, rank, highest = 0, common;
	int cmp;

	while (left) {
		if (left < 4 || p[3] > left - 4)
			return (EIO);
		length = p[3];
		rank = storvsc_id_rank(p);
		if (rank && rank == highest) {
			common = length < best[3] ? length : best[3];
			cmp = memcmp(p + 4, best + 4, common);
			if (cmp < 0 || (!cmp && length < best[3]))
				best = p;
		} else if (rank > highest) {
			highest = rank;
			best = p;
		}
		p += 4 + length;
		left -= 4 + length;
	}
	if (best == NULL)
		return (EOPNOTSUPP);
	id->type = best[1] & SVPD_ID_TYPE_MASK;
	id->length = best[3];
	memcpy(id->value, best + 4, id->length);
	return (0);
}

int
hv_storvsc_vpd(struct storvsc_softc *sc, const struct storvsc_lun *dev,
    struct storvsc_io *io, uint8_t page, struct storvsc_id *id)
{
	struct scsi_inquiry cmd;
	const uint8_t *data;
	uint32_t length, i;
	int ret;

	if (id != NULL)
		memset(id, 0, sizeof(*id));
	if (io == NULL)
		return (EINVAL);
	memset(&io->result, 0, sizeof(io->result));
	if (dev == NULL || id == NULL ||
	    (page != SVPD_DEVICE_ID && page != SVPD_UNIT_SERIAL_NUMBER))
		return (EINVAL);
	scsi_inquiry(&cmd, STORVSC_VPD_BYTES, 1, page);
	ret = storvsc_command(sc, dev, io, READ_TYPE, &cmd, sizeof(cmd), STORVSC_VPD_BYTES);
	/* An underrun is normal when the complete page is shorter than the
	 * allocation. Never parse stale DMA bytes beyond the returned count. */
	if (ret && (ret != EIO || io->result.srb_status != SRB_STATUS_DATA_OVERRUN ||
	    io->result.scsi_status != SCSI_STATUS_OK || !io->result.residual))
		return (ret);
	data = io->data;
	if (io->result.transferred < 4 || data[0] != dev->type || data[1] != page)
		return (EIO);
	length = (data[2] << 8) | data[3];
	if (length > io->result.transferred - 4)
		return (EIO);
	data += 4;
	if (page == SVPD_DEVICE_ID)
		return (storvsc_device_id(data, length, id));

	if (length > sizeof(id->value))
		return (EIO);
	while (length && data[length - 1] == ' ')
		length--;
	while (length && *data == ' ') {
		data++;
		length--;
	}
	if (!length)
		return (EOPNOTSUPP);
	for (i = 0; i < length; i++)
		if (data[i] < ' ' || data[i] > 0x7e)
			return (EIO);
	id->type = SVPD_UNIT_SERIAL_NUMBER;
	id->length = length;
	memcpy(id->value, data, length);
	return (0);
}

int
hv_storvsc_read_capacity(struct storvsc_softc *sc, struct storvsc_lun *dev,
    struct storvsc_io *io)
{
	struct scsi_read_capacity cmd;
	struct scsi_read_capacity_data capacity;
	uint32_t last, block_size;
	int ret;

	if (dev != NULL)
		dev->blocks = dev->block_size = 0;
	if (io == NULL)
		return (EINVAL);
	memset(&io->result, 0, sizeof(io->result));
	if (dev == NULL)
		return (EINVAL);
	scsi_read_capacity(&cmd);
	ret = storvsc_command(sc, dev, io, READ_TYPE, &cmd, sizeof(cmd), sizeof(capacity));
	if (ret != 0)
		return (ret);
	if (io->result.residual != 0)
		return (EIO);
	memcpy(&capacity, io->data, sizeof(capacity));
	last = scsi_4btoul(capacity.addr);
	block_size = scsi_4btoul(capacity.length);
	if (last == UINT32_MAX)
		return (EOPNOTSUPP);	/* Requires READ CAPACITY(16). */
	if (block_size == 0)
		return (EIO);
	dev->blocks = (uint64_t)last + 1;
	dev->block_size = block_size;
	return (0);
}

int
hv_storvsc_read_capacity_16(struct storvsc_softc *sc, struct storvsc_lun *dev,
    struct storvsc_io *io)
{
	struct scsi_read_capacity_16 cmd;
	struct scsi_read_capacity_data_long capacity;
	uint64_t last;
	uint32_t block_size;
	int ret;

	if (dev != NULL)
		dev->blocks = dev->block_size = 0;
	if (io == NULL)
		return (EINVAL);
	memset(&io->result, 0, sizeof(io->result));
	if (dev == NULL)
		return (EINVAL);
	scsi_read_capacity_16(&cmd, sizeof(capacity));
	ret = storvsc_command(sc, dev, io, READ_TYPE, &cmd, sizeof(cmd), sizeof(capacity));
	if (ret != 0)
		return (ret);
	if (io->result.residual != 0)
		return (EIO);
	memcpy(&capacity, io->data, sizeof(capacity));
	last = scsi_8btou64(capacity.addr);
	block_size = scsi_4btoul(capacity.length);
	/* The block count must fit in 64 bits. This port does not transfer
	 * SCSI protection information alongside the logical blocks. */
	if (last == UINT64_MAX || (capacity.prot & SRC16_PROT_EN))
		return (EOPNOTSUPP);
	if (block_size == 0)
		return (EIO);
	dev->blocks = last + 1;
	dev->block_size = block_size;
	return (0);
}

int
hv_storvsc_sync_cache_10(struct storvsc_softc *sc, const struct storvsc_lun *dev,
    struct storvsc_result *result)
{
	struct scsi_sync_cache cmd;
	struct storvsc_io io = { 0 };
	int ret;

	if (result == NULL)
		return (EINVAL);
	memset(result, 0, sizeof(*result));
	if (dev == NULL)
		return (EINVAL);
	if (dev->type != 0)
		return (EOPNOTSUPP);

	/* Zero LBA and count cover the entire LUN. Leave IMMED clear. */
	scsi_synchronize_cache(&cmd, 0, 0);
	ret = storvsc_command(sc, dev, &io, UNKNOWN_TYPE, &cmd, sizeof(cmd), 0);
	*result = io.result;
	return (ret);
}

static int
storvsc_rw(struct storvsc_softc *sc, const struct storvsc_lun *dev,
    struct storvsc_io *io, uint64_t lba, uint32_t blocks,
    enum storvsc_request_type direction, bool fua, bool extended)
{
	union {
		struct scsi_rw_10 rw10;
		struct scsi_rw_16 rw16;
	} cmd;
	uint8_t cdb_len;
	int ret;

	if (io == NULL)
		return (EINVAL);
	memset(&io->result, 0, sizeof(io->result));
	if (dev == NULL || (direction != READ_TYPE && direction != WRITE_TYPE))
		return (EINVAL);
	if (direction == WRITE_TYPE && dev->type != 0)
		return (EOPNOTSUPP);
	/* Subtract only after validating the LBA to avoid wrapping a range
	 * near the end of a 64-bit LUN. Check both ends of a 10-byte CDB. */
	if (blocks == 0 || dev->block_size == 0 || lba >= dev->blocks ||
	    blocks > dev->blocks - lba)
		return (EINVAL);
	if (extended) {
		scsi_read_write_16(&cmd.rw16, direction == READ_TYPE, fua ? SRW16_FUA : 0,
		    lba, blocks);
		cdb_len = sizeof(cmd.rw16);
	} else {
		if (lba > UINT32_MAX || blocks > UINT16_MAX || blocks - 1 > UINT32_MAX - lba)
			return (EINVAL);
		scsi_read_write_10(&cmd.rw10, direction == READ_TYPE, fua ? SRW10_FUA : 0,
		    (uint32_t)lba, (uint16_t)blocks);
		cdb_len = sizeof(cmd.rw10);
	}
	ret = storvsc_command(sc, dev, io, direction, &cmd, cdb_len,
	    (uint64_t)blocks * dev->block_size);
	if (ret != 0)
		return (ret);
	return (io->result.residual == 0 ? 0 : EIO);
}

int
hv_storvsc_read_10(struct storvsc_softc *sc, const struct storvsc_lun *dev,
    struct storvsc_io *io, uint32_t lba, uint32_t blocks)
{
	return (hv_storvsc_read_10_fua(sc, dev, io, lba, blocks, false));
}

int
hv_storvsc_write_10(struct storvsc_softc *sc, const struct storvsc_lun *dev,
    struct storvsc_io *io, uint32_t lba, uint32_t blocks)
{
	return (hv_storvsc_write_10_fua(sc, dev, io, lba, blocks, false));
}

int
hv_storvsc_read_10_fua(struct storvsc_softc *sc, const struct storvsc_lun *dev,
    struct storvsc_io *io, uint32_t lba, uint32_t blocks, bool fua)
{
	return (storvsc_rw(sc, dev, io, lba, blocks, READ_TYPE, fua, false));
}

int
hv_storvsc_write_10_fua(struct storvsc_softc *sc, const struct storvsc_lun *dev,
    struct storvsc_io *io, uint32_t lba, uint32_t blocks, bool fua)
{
	return (storvsc_rw(sc, dev, io, lba, blocks, WRITE_TYPE, fua, false));
}

int
hv_storvsc_read_16(struct storvsc_softc *sc, const struct storvsc_lun *dev,
    struct storvsc_io *io, uint64_t lba, uint32_t blocks, bool fua)
{
	return (storvsc_rw(sc, dev, io, lba, blocks, READ_TYPE, fua, true));
}

int
hv_storvsc_write_16(struct storvsc_softc *sc, const struct storvsc_lun *dev,
    struct storvsc_io *io, uint64_t lba, uint32_t blocks, bool fua)
{
	return (storvsc_rw(sc, dev, io, lba, blocks, WRITE_TYPE, fua, true));
}
