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
 * FreeBSD 14.3 hv_storvsc_drv_freebsd.c, primary channel initialization.
 * OpenVMS supplies caller-owned rings and a synchronous wait in user mode.
 */
#include "storvsc.h"

#define nitems(a)	(sizeof(a) / sizeof((a)[0]))
#define VSTOR_PKT_SIZE	(sizeof(struct vstor_packet) - vmscsi_size_delta)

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

/*
 * User-mode counterpart of the semaphore wait and initialization branch
 * of hv_storvsc_on_channel_callback. Check the envelope before chan_recv
 * strips it. The serialized caller is the only reader of this ring.
 */
static int
storvsc_wait(struct storvsc_softc *sc, struct vstor_packet *packet, int size)
{
	struct vmbus_channel *channel = sc->hs_chan;
	struct vmbus_chanpkt_hdr hdr;
	uint64_t request_id;
	int bytes_recvd = size;
	int ret;

	ret = sc->hs_wait(sc->hs_wait_arg);
	if (ret != 0)
		return (ret);
	ret = vmbus_rxbr_peek(&channel->ch_rxbr, &hdr, sizeof(hdr));
	if (ret != 0)
		return (ret);
	if (hdr.cph_type != VMBUS_CHANPKT_TYPE_COMP ||
	    VMBUS_CHANPKT_GETLEN(hdr.cph_hlen) != sizeof(hdr) ||
	    VMBUS_CHANPKT_GETLEN(hdr.cph_tlen) != sizeof(hdr) + size ||
	    vmbus_rxbr_available(&channel->ch_rxbr) <
	    sizeof(hdr) + size + sizeof(uint64_t))
		return (EIO);

	memset(packet, 0, sizeof(*packet));
	ret = vmbus_chan_recv(channel, packet, &bytes_recvd, &request_id);
	if (ret != 0)
		return (ret);
	if (request_id != sc->hs_xactid || bytes_recvd != size)
		return (EIO);
	return (0);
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
