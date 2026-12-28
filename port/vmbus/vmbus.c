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

/*
 * FreeBSD 14.3 vmbus.c, serialized OpenVMS binding.
 * The caller supplies a connected message transport. No hypercalls here.
 */
#include "vmbus_chanvar.h"

#define VMBUS_GPADL_START		0xe1e10

void
vmbus_msghc_reset(struct vmbus_msghc *mh, size_t dsize)
{
	KASSERT(dsize <= VMBUS_MSG_DSIZE_MAX, ("invalid message size"));
	/* Keep the original reply identity across GPADL continuation posts. */
	memset(&mh->request, 0, sizeof(mh->request));
	mh->request.msg_dsize = dsize;
}

struct vmbus_msghc *
vmbus_msghc_get(struct vmbus_softc *sc, size_t dsize)
{
	struct vmbus_msghc *mh = &sc->pending;

	if (mh->bus != NULL || dsize > VMBUS_MSG_DSIZE_MAX)
		return (NULL);
	mh->bus = sc;
	mh->error = 0;
	vmbus_msghc_reset(mh, dsize);
	return (mh);
}

void
vmbus_msghc_put(struct vmbus_softc *sc, struct vmbus_msghc *mh)
{
	KASSERT(mh->bus == sc, ("wrong transaction owner"));
	mh->bus = NULL;
}

void *
vmbus_msghc_dataptr(struct vmbus_msghc *mh)
{
	return (mh->request.msg_data);
}

int
vmbus_msghc_exec_noresult(struct vmbus_msghc *mh)
{
	struct vmbus_softc *sc = mh->bus;

	return sc->post(sc->arg, mh->request.msg_data, mh->request.msg_dsize);
}

int
vmbus_msghc_exec(struct vmbus_softc *sc, struct vmbus_msghc *mh)
{
	const void *data = vmbus_msghc_dataptr(mh);
	const struct vmbus_chanmsg_hdr *hdr = data;
	const struct vmbus_chanmsg_chopen *open_req = data;
	const struct vmbus_chanmsg_gpadl_conn *conn = data;
	const struct vmbus_chanmsg_gpadl_disconn *disconn = data;

	KASSERT(mh->bus == sc, ("wrong transaction owner"));
	switch (hdr->chm_type) {
	case VMBUS_CHANMSG_TYPE_GPADL_CONN:
		mh->expected = VMBUS_CHANMSG_TYPE_GPADL_CONNRESP;
		mh->chanid = conn->chm_chanid;
		mh->id = conn->chm_gpadl;
		break;
	case VMBUS_CHANMSG_TYPE_CHOPEN:
		mh->expected = VMBUS_CHANMSG_TYPE_CHOPEN_RESP;
		mh->chanid = open_req->chm_chanid;
		mh->id = open_req->chm_openid;
		break;
	case VMBUS_CHANMSG_TYPE_GPADL_DISCONN:
		mh->expected = VMBUS_CHANMSG_TYPE_GPADL_DISCONNRESP;
		mh->id = disconn->chm_gpadl;
		break;
	default:
		return (EINVAL);
	}
	return vmbus_msghc_exec_noresult(mh);
}

static int
vmbus_receive(struct vmbus_softc *sc, struct vmbus_message *msg)
{
	int error;

	memset(msg, 0, sizeof(*msg));
	error = sc->receive(sc->arg, msg);
	if (error)
		return (error);
	if (msg->msg_type != HYPERV_MSGTYPE_CHANNEL ||
	    msg->msg_dsize < sizeof(struct vmbus_chanmsg_hdr) ||
	    msg->msg_dsize > VMBUS_MSG_DSIZE_MAX)
		return (EIO);
	return (0);
}

const struct vmbus_message *
vmbus_msghc_wait_result(struct vmbus_softc *sc, struct vmbus_msghc *mh)
{
	const struct vmbus_message *msg = &mh->response;
	const void *data = msg->msg_data;
	const struct vmbus_chanmsg_hdr *hdr = data;
	const struct vmbus_chanmsg_chopen_resp *opened = data;
	const struct vmbus_chanmsg_gpadl_connresp *created = data;
	const struct vmbus_chanmsg_gpadl_disconnresp *torn = data;

	mh->error = vmbus_receive(sc, &mh->response);
	if (mh->error)
		return (NULL);
	if (hdr->chm_type == mh->expected) {
		switch (mh->expected) {
		case VMBUS_CHANMSG_TYPE_GPADL_CONNRESP:
			if (msg->msg_dsize == sizeof(*created) &&
			    created->chm_chanid == mh->chanid &&
			    created->chm_gpadl == mh->id)
				return (msg);
			break;
		case VMBUS_CHANMSG_TYPE_CHOPEN_RESP:
			if (msg->msg_dsize == sizeof(*opened) &&
			    opened->chm_chanid == mh->chanid &&
			    opened->chm_openid == mh->id)
				return (msg);
			break;
		case VMBUS_CHANMSG_TYPE_GPADL_DISCONNRESP:
			if (msg->msg_dsize == sizeof(*torn) &&
			    torn->chm_gpadl == mh->id)
				return (msg);
			break;
		}
	}
	mh->error = EIO;
	return (NULL);
}

uint32_t
vmbus_gpadl_alloc(struct vmbus_softc *sc)
{
	uint32_t gpadl;

again:
	gpadl = sc->vmbus_gpadl++;
	if (gpadl == 0)
		goto again;
	return (gpadl);
}

static int
vmbus_req_channels(struct vmbus_softc *sc)
{
	struct vmbus_chanmsg_chrequest *req;
	struct vmbus_msghc *mh;
	int error;

	mh = vmbus_msghc_get(sc, sizeof(*req));
	if (mh == NULL)
		return ENXIO;

	req = vmbus_msghc_dataptr(mh);
	req->chm_hdr.chm_type = VMBUS_CHANMSG_TYPE_CHREQUEST;

	error = vmbus_msghc_exec_noresult(mh);
	vmbus_msghc_put(sc, mh);

	return error;
}

/* As in FreeBSD's vmbus_chan_add, the type and instance GUID together
 * name a device. Subchannels share that key but are not new children. */
static int
record_primary(struct vmbus_inventory *inv, unsigned n,
    const struct vmbus_chanmsg_choffer *offer)
{
	struct vmbus_child *child;
	unsigned i;

	for (i = 0; i < n; i++) {
		child = &inv->child[i];
		if (memcmp(&child->type, &offer->chm_chtype, sizeof(child->type)) == 0 &&
		    memcmp(&child->instance, &offer->chm_chinst, sizeof(child->instance)) == 0)
			return (EIO);
	}
	child = &inv->child[n];
	child->type = offer->chm_chtype;
	child->instance = offer->chm_chinst;
	child->id = offer->chm_chanid;
	return (0);
}

/* Drain the offer stream before publishing an inventory or binding any
 * channel. There is at most one offer for each nonzero channel ID. */
int
vmbus_enumerate(struct vmbus_softc *sc, const struct hyperv_guid *type,
    struct vmbus_channel *chan, struct vmbus_inventory *inv)
{
	struct vmbus_message msg, selected;
	const struct vmbus_chanmsg_hdr *hdr;
	const struct vmbus_chanmsg_choffer *offer;
	uint32_t seen[VMBUS_CHAN_MAX / 32] = { 0 };
	unsigned count, id, n = 0;
	int error, invalid = 0;

	if (sc == NULL || sc->post == NULL || sc->receive == NULL ||
	    type == NULL || chan == NULL)
		return (EINVAL);
	if (chan->ch_vmbus != NULL || sc->pending.bus != NULL || sc->primary != NULL)
		return (EBUSY);
	if (inv != NULL) {
		inv->complete = false;
		inv->count = inv->subchannels = 0;
	}
	if (sc->vmbus_gpadl == 0)
		sc->vmbus_gpadl = VMBUS_GPADL_START;

	error = vmbus_req_channels(sc);
	if (error)
		return (error);

	selected.msg_dsize = 0;
	for (count = 0; count < VMBUS_CHAN_MAX; ++count) {
		error = vmbus_receive(sc, &msg);
		if (error)
			return (error);
		hdr = (const struct vmbus_chanmsg_hdr *)msg.msg_data;
		if (hdr->chm_type == VMBUS_CHANMSG_TYPE_CHOFFER_DONE) {
			if (msg.msg_dsize != sizeof(*hdr))
				return (EIO);
			if (invalid)
				return (invalid);
			if (selected.msg_dsize != 0) {
				error = vmbus_chan_msgproc_choffer(sc, &selected, chan);
				if (error)
					return (error);
			}
			if (inv != NULL) {
				inv->count = n;
				inv->subchannels = count - n;
				inv->complete = true;
			}
			return (selected.msg_dsize ? 0 : ENOENT);
		}
		if (hdr->chm_type != VMBUS_CHANMSG_TYPE_CHOFFER)
			return (EIO);
		/* A malformed offer can still have valid offers queued behind
		 * it. Consume those before UNLOAD, without reading missing data. */
		if (msg.msg_dsize != sizeof(*offer))
			invalid = EIO;
		if (invalid)
			continue;
		offer = (const struct vmbus_chanmsg_choffer *)msg.msg_data;
		id = offer->chm_chanid;
		if (id == 0 || id >= VMBUS_CHAN_MAX ||
		    ((offer->chm_flags1 & VMBUS_CHOFFER_FLAG1_HASMNF) &&
		    offer->chm_montrig >= VMBUS_MONTRIGS_MAX * VMBUS_MONTRIG_LEN)) {
			invalid = EINVAL;
			continue;
		}
		if (seen[id / 32] & (1U << (id % 32))) {
			invalid = EIO;
			continue;
		}
		seen[id / 32] |= 1U << (id % 32);
		if (offer->chm_subidx != 0)
			continue;
		if (inv != NULL)
			invalid = record_primary(inv, n, offer);
		n++;
		if (selected.msg_dsize == 0 &&
		    memcmp(&offer->chm_chtype, type, sizeof(*type)) == 0)
			selected = msg;
	}
	return (EIO);
}

int
vmbus_scan(struct vmbus_softc *sc, const struct hyperv_guid *type,
    struct vmbus_channel *chan)
{
	return (vmbus_enumerate(sc, type, chan, NULL));
}
