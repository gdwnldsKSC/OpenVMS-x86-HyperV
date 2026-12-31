/*-
 * Copyright (c) 2009-2012,2016 Microsoft Corp.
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

/* OpenVMS subset. Caller-owned rings and serialized channel messages. */
#include <limits.h>
#include "vmbus_chanvar.h"

#ifdef VMBUS_USER_TEST
#include <stdio.h>
#define vmbus_chan_printf(c, ...) fprintf(stderr, __VA_ARGS__)
#define __predict_false(condition) (condition)
#endif

static __inline void
vmbus_chan_signal(struct vmbus_channel *chan)
{
	struct vmbus_softc *sc = chan->ch_vmbus;

	if (sc != NULL && sc->signal != NULL)
		sc->signal(chan);
}

static __inline void
vmbus_chan_signal_tx(struct vmbus_channel *chan)
{
	chan->tx_events++;
	vmbus_chan_signal(chan);
}

static __inline void
vmbus_chan_signal_rx(struct vmbus_channel *chan)
{
	chan->rx_events++;
	vmbus_chan_signal(chan);
}

/* Reject invalid ranges before clearing the caller's memory. */
static bool
vmbus_valid_range(const struct vmbus_chan_br *cbr, int size)
{
	const uint64_t *pages = cbr->cbr_pages;
	unsigned i, j, count = size >> VMBUS_PAGE_SHIFT;

	if (count > (UINT16_MAX - offsetof(struct vmbus_gpa_range, gpa_page)) /
	    sizeof(uint64_t))
		return (false);
	if (pages == NULL)
		return (cbr->cbr_page_count == 0 &&
		    cbr->cbr_paddr <= UINT64_MAX - (size - 1));
	if (cbr->cbr_page_count != count ||
	    pages[0] != (cbr->cbr_paddr >> VMBUS_PAGE_SHIFT))
		return (false);
	for (i = 0; i < count; i++) {
		if (pages[i] > (UINT64_MAX >> VMBUS_PAGE_SHIFT))
			return (false);
		for (j = 0; j < i; j++)
			if (pages[j] == pages[i])
				return (false);
	}
	return (true);
}

static int vmbus_chan_gpadl_map(struct vmbus_channel *, bus_addr_t,
    const uint64_t *, int, uint32_t *);

int
vmbus_chan_open_br(struct vmbus_channel *chan, const struct vmbus_chan_br *cbr,
    const void *udata, int udlen, vmbus_chan_callback_t cb, void *cbarg)
{
	struct vmbus_softc *sc = chan->ch_vmbus;
	const struct vmbus_message *msg;
	struct vmbus_chanmsg_chopen *req;
	struct vmbus_msghc *mh;
	uint32_t status;
	int error, txbr_size, rxbr_size;
	uint8_t *br;

	if (sc == NULL || cbr == NULL || udlen < 0 ||
	    (udlen != 0 && udata == NULL))
		return (EINVAL);
	/* The single-VP transport owns only the SynIC pages for VP 0. */
	if (sc->primary == chan && chan->ch_vcpuid != 0)
		return (EINVAL);
	/* Check ownership before zeroing even one byte of a live ring. */
	if (chan->ch_opened || chan->ch_bufring_gpadl != 0)
		return (EBUSY);
	if (udlen > VMBUS_CHANMSG_CHOPEN_UDATA_SIZE) {
		vmbus_chan_printf(chan,
		    "invalid udata len %d for chan%u\n", udlen, chan->ch_id);
		return (EINVAL);
	}

	br = cbr->cbr;
	txbr_size = cbr->cbr_txsz;
	rxbr_size = cbr->cbr_rxsz;
	if (br == NULL || ((uintptr_t)br & 7) != 0 ||
	    txbr_size < 2 * (int)VMBUS_PAGE_SIZE || rxbr_size < 2 * (int)VMBUS_PAGE_SIZE ||
	    ((txbr_size | rxbr_size | cbr->cbr_paddr) & VMBUS_PAGE_MASK) != 0 ||
	    txbr_size > INT_MAX - rxbr_size ||
	    !vmbus_valid_range(cbr, txbr_size + rxbr_size))
		return (EINVAL);

	/*
	 * Zero out the TX/RX bufrings, in case that they were used before.
	 */
	memset(br, 0, txbr_size + rxbr_size);

	chan->ch_cb = cb;
	chan->ch_cbarg = cbarg;

	/* TX bufring comes first */
	vmbus_txbr_setup(&chan->ch_txbr, br, txbr_size);
	/* RX bufring immediately follows TX bufring */
	vmbus_rxbr_setup(&chan->ch_rxbr, br + txbr_size, rxbr_size);

	/*
	 * Connect the bufrings, both RX and TX, to this channel.
	 */
	error = vmbus_chan_gpadl_map(chan, cbr->cbr_paddr, cbr->cbr_pages,
	    txbr_size + rxbr_size, &chan->ch_bufring_gpadl);
	if (error) {
		vmbus_chan_printf(chan,
		    "failed to connect bufring GPADL to chan%u\n", chan->ch_id);
		goto failed;
	}

	/*
	 * Open channel w/ the bufring GPADL on the target CPU.
	 */
	mh = vmbus_msghc_get(sc, sizeof(*req));
	if (mh == NULL) {
		vmbus_chan_printf(chan,
		    "can not get msg hypercall for chopen(chan%u)\n",
		    chan->ch_id);
		error = ENXIO;
		goto failed;
	}

	req = vmbus_msghc_dataptr(mh);
	req->chm_hdr.chm_type = VMBUS_CHANMSG_TYPE_CHOPEN;
	req->chm_chanid = chan->ch_id;
	/* Reject a delayed OPEN response from a previous ring mapping. */
	req->chm_openid = chan->ch_bufring_gpadl;
	req->chm_gpadl = chan->ch_bufring_gpadl;
	req->chm_vcpuid = chan->ch_vcpuid;
	req->chm_txbr_pgcnt = txbr_size >> VMBUS_PAGE_SHIFT;
	if (udlen > 0)
		memcpy(req->chm_udata, udata, udlen);

	error = vmbus_msghc_exec(sc, mh);
	if (error) {
		vmbus_chan_printf(chan,
		    "chopen(chan%u) msg hypercall exec failed: %d\n",
		    chan->ch_id, error);
		vmbus_msghc_put(sc, mh);
		goto failed;
	}

	/* A lost acknowledgement leaves the open uncertain. Close first. */
	msg = vmbus_msghc_wait_result(sc, mh);
	if (msg == NULL) {
		error = mh->error;
		vmbus_msghc_put(sc, mh);
		chan->ch_opened = true;
		goto failed;
	}
	status = ((const struct vmbus_chanmsg_chopen_resp *)
	    msg->msg_data)->chm_status;
	vmbus_msghc_put(sc, mh);

	if (status == 0) {
		chan->ch_opened = true;
		if (sc->primary == chan) {
			atomic_store_rel_32(&sc->event_id, chan->ch_id);
			/* An event may have arrived with the OPEN reply. */
			if (sc->opened != NULL)
				sc->opened(chan);
		}
		return (0);
	}

	vmbus_chan_printf(chan, "failed to open chan%u\n", chan->ch_id);
	error = ENXIO;

failed:
	if (vmbus_chan_close_direct(chan) != 0)
		return (EISCONN);
	return (error);
}

int
vmbus_chan_gpadl_connect(struct vmbus_channel *chan, bus_addr_t paddr,
    int size, uint32_t *gpadl0)
{
	return (vmbus_chan_gpadl_map(chan, paddr, NULL, size, gpadl0));
}

/* The list, when present, has already been checked by open_br. */
static int
vmbus_chan_gpadl_map(struct vmbus_channel *chan, bus_addr_t paddr,
    const uint64_t *pages, int size, uint32_t *gpadl0)
{
	struct vmbus_softc *sc = chan->ch_vmbus;
	struct vmbus_msghc *mh;
	struct vmbus_chanmsg_gpadl_conn *req;
	const struct vmbus_message *msg;
	size_t reqsz;
	uint32_t gpadl, status;
	int page_count, range_len, i, cnt, error;
	uint64_t page_id;

	if (sc == NULL || gpadl0 == NULL || *gpadl0 != 0 || size <= 0 ||
	    ((size | paddr) & VMBUS_PAGE_MASK) != 0 ||
	    (pages == NULL && paddr > UINT64_MAX - (size - 1)))
		return (EINVAL);

	page_count = size >> VMBUS_PAGE_SHIFT;
	page_id = paddr >> VMBUS_PAGE_SHIFT;

	range_len = offsetof(struct vmbus_gpa_range, gpa_page[page_count]);
	/*
	 * We don't support multiple GPA ranges.
	 */
	if (range_len > UINT16_MAX) {
		vmbus_chan_printf(chan, "GPA too large, %d pages\n",
		    page_count);
		return EOPNOTSUPP;
	}

	/*
	 * Allocate GPADL id.
	 */
	gpadl = vmbus_gpadl_alloc(sc);

	/*
	 * Connect this GPADL to the target channel.
	 *
	 * NOTE:
	 * Since each message can only hold small set of page
	 * addresses, several messages may be required to
	 * complete the connection.
	 */
	if (page_count > VMBUS_CHANMSG_GPADL_CONN_PGMAX)
		cnt = VMBUS_CHANMSG_GPADL_CONN_PGMAX;
	else
		cnt = page_count;
	page_count -= cnt;

	reqsz = offsetof(struct vmbus_chanmsg_gpadl_conn,
	    chm_range.gpa_page[cnt]);
	mh = vmbus_msghc_get(sc, reqsz);
	if (mh == NULL) {
		vmbus_chan_printf(chan,
		    "can not get msg hypercall for gpadl_conn(chan%u)\n",
		    chan->ch_id);
		return EIO;
	}

	req = vmbus_msghc_dataptr(mh);
	req->chm_hdr.chm_type = VMBUS_CHANMSG_TYPE_GPADL_CONN;
	req->chm_chanid = chan->ch_id;
	req->chm_gpadl = gpadl;
	req->chm_range_len = range_len;
	req->chm_range_cnt = 1;
	req->chm_range.gpa_len = size;
	req->chm_range.gpa_ofs = 0;
	for (i = 0; i < cnt; ++i)
		req->chm_range.gpa_page[i] = pages ? *pages++ : page_id++;

	error = vmbus_msghc_exec(sc, mh);
	if (error) {
		vmbus_chan_printf(chan,
		    "gpadl_conn(chan%u) msg hypercall exec failed: %d\n",
		    chan->ch_id, error);
		vmbus_msghc_put(sc, mh);
		return error;
	}

	while (page_count > 0) {
		struct vmbus_chanmsg_gpadl_subconn *subreq;

		if (page_count > VMBUS_CHANMSG_GPADL_SUBCONN_PGMAX)
			cnt = VMBUS_CHANMSG_GPADL_SUBCONN_PGMAX;
		else
			cnt = page_count;
		page_count -= cnt;

		reqsz = offsetof(struct vmbus_chanmsg_gpadl_subconn,
		    chm_gpa_page[cnt]);
		vmbus_msghc_reset(mh, reqsz);

		subreq = vmbus_msghc_dataptr(mh);
		subreq->chm_hdr.chm_type = VMBUS_CHANMSG_TYPE_GPADL_SUBCONN;
		subreq->chm_gpadl = gpadl;
		for (i = 0; i < cnt; ++i)
			subreq->chm_gpa_page[i] = pages ? *pages++ : page_id++;

		error = vmbus_msghc_exec_noresult(mh);
		if (error)
			goto uncertain;
	}
	KASSERT(page_count == 0, ("invalid page count %d", page_count));

	msg = vmbus_msghc_wait_result(sc, mh);
	if (msg == NULL) {
		error = mh->error;
		goto uncertain;
	}
	status = ((const struct vmbus_chanmsg_gpadl_connresp *)
	    msg->msg_data)->chm_status;

	vmbus_msghc_put(sc, mh);

	if (status != 0) {
		vmbus_chan_printf(chan, "gpadl_conn(chan%u) failed: %u\n",
		    chan->ch_id, status);
		return EIO;
	}

	/* Done; commit the GPADL id. */
	*gpadl0 = gpadl;
	return 0;

uncertain:
	/* The host accepted at least the header. Preserve the handle so
	 * the caller can disconnect even if a continuation or reply failed. */
	vmbus_msghc_put(sc, mh);
	*gpadl0 = gpadl;
	return (error);
}

/*
 * Disconnect the GPA from the target channel
 */
int
vmbus_chan_gpadl_disconnect(struct vmbus_channel *chan, uint32_t gpadl)
{
	struct vmbus_softc *sc = chan->ch_vmbus;
	struct vmbus_msghc *mh;
	struct vmbus_chanmsg_gpadl_disconn *req;
	int error;

	if (sc == NULL || gpadl == 0)
		return (EINVAL);

	mh = vmbus_msghc_get(sc, sizeof(*req));
	if (mh == NULL) {
		vmbus_chan_printf(chan,
		    "can not get msg hypercall for gpadl_disconn(chan%u)\n",
		    chan->ch_id);
		return (EBUSY);
	}

	req = vmbus_msghc_dataptr(mh);
	req->chm_hdr.chm_type = VMBUS_CHANMSG_TYPE_GPADL_DISCONN;
	req->chm_chanid = chan->ch_id;
	req->chm_gpadl = gpadl;

	error = vmbus_msghc_exec(sc, mh);
	if (error) {
		vmbus_msghc_put(sc, mh);

		vmbus_chan_printf(chan,
		    "gpadl_disconn(chan%u) msg hypercall exec failed: %d\n",
		    chan->ch_id, error);
		return (error);
	}

	if (vmbus_msghc_wait_result(sc, mh) == NULL)
		error = mh->error;
	vmbus_msghc_put(sc, mh);
	return (error);
}

int
vmbus_chan_close_direct(struct vmbus_channel *chan)
{
	struct vmbus_softc *sc = chan->ch_vmbus;
	struct vmbus_msghc *mh;
	struct vmbus_chanmsg_chclose *req;
	int error;

	if (sc == NULL)
		return (EINVAL);
	if (!chan->ch_opened)
		goto disconnect;

	/*
	 * Close this channel.
	 */
	mh = vmbus_msghc_get(sc, sizeof(*req));
	if (mh == NULL) {
		vmbus_chan_printf(chan,
		    "can not get msg hypercall for chclose(chan%u)\n",
		    chan->ch_id);
		return (EISCONN);
	}

	req = vmbus_msghc_dataptr(mh);
	req->chm_hdr.chm_type = VMBUS_CHANMSG_TYPE_CHCLOSE;
	req->chm_chanid = chan->ch_id;

	error = vmbus_msghc_exec_noresult(mh);
	vmbus_msghc_put(sc, mh);

	if (error) {
		vmbus_chan_printf(chan,
		    "chclose(chan%u) msg hypercall exec failed: %d\n",
		    chan->ch_id, error);
		return (EISCONN);
	}
	if (sc->primary == chan)
		atomic_store_rel_32(&sc->event_id, 0);
	chan->ch_opened = false;

disconnect:
	/*
	 * Disconnect the TX+RX bufrings from this channel.
	 */
	if (chan->ch_bufring_gpadl != 0) {
		int error1;

		error1 = vmbus_chan_gpadl_disconnect(chan,
		    chan->ch_bufring_gpadl);
		if (error1) {
			/* Keep the handle for a later retry. */
			return (EISCONN);
		}
		chan->ch_bufring_gpadl = 0;
	}

	/* open_br uses caller-owned storage. Drop all borrowed addresses. */
	chan->ch_txbr.txbr.vbr = NULL;
	chan->ch_rxbr.rxbr.vbr = NULL;
	chan->ch_cb = NULL;
	chan->ch_cbarg = NULL;
	return (0);
}

int
vmbus_chan_send(struct vmbus_channel *chan, uint16_t type, uint16_t flags,
    void *data, int dlen, uint64_t xactid)
{
	struct vmbus_chanpkt pkt;
	int pktlen, pad_pktlen, hlen, error;
	uint64_t pad = 0;
	struct iovec iov[3];
	boolean_t send_evt;

	hlen = sizeof(pkt);
	pktlen = hlen + dlen;
	pad_pktlen = VMBUS_CHANPKT_TOTLEN(pktlen);
	KASSERT(pad_pktlen <= vmbus_txbr_maxpktsz(&chan->ch_txbr),
	    ("invalid packet size %d", pad_pktlen));

	pkt.cp_hdr.cph_type = type;
	pkt.cp_hdr.cph_flags = flags;
	VMBUS_CHANPKT_SETLEN(pkt.cp_hdr.cph_hlen, hlen);
	VMBUS_CHANPKT_SETLEN(pkt.cp_hdr.cph_tlen, pad_pktlen);
	pkt.cp_hdr.cph_xactid = xactid;

	iov[0].iov_base = (char *)&pkt;
	iov[0].iov_len = hlen;
	iov[1].iov_base = data;
	iov[1].iov_len = dlen;
	iov[2].iov_base = (char *)&pad;
	iov[2].iov_len = pad_pktlen - pktlen;

	error = vmbus_txbr_write(&chan->ch_txbr, iov, 3, &send_evt);
	if (!error && send_evt)
		vmbus_chan_signal_tx(chan);
	return error;
}

int
vmbus_chan_send_prplist(struct vmbus_channel *chan,
    struct vmbus_gpa_range *prp, int prp_cnt, void *data, int dlen,
    uint64_t xactid)
{
	struct vmbus_chanpkt_prplist pkt;
	int pktlen, pad_pktlen, hlen, error;
	struct iovec iov[4];
	boolean_t send_evt;
	uint64_t pad = 0;

	hlen = offsetof(struct vmbus_chanpkt_prplist,
	    cp_range[0].gpa_page[prp_cnt]);
	pktlen = hlen + dlen;
	pad_pktlen = VMBUS_CHANPKT_TOTLEN(pktlen);
	KASSERT(pad_pktlen <= vmbus_txbr_maxpktsz(&chan->ch_txbr),
	    ("invalid packet size %d", pad_pktlen));

	pkt.cp_hdr.cph_type = VMBUS_CHANPKT_TYPE_GPA;
	pkt.cp_hdr.cph_flags = VMBUS_CHANPKT_FLAG_RC;
	VMBUS_CHANPKT_SETLEN(pkt.cp_hdr.cph_hlen, hlen);
	VMBUS_CHANPKT_SETLEN(pkt.cp_hdr.cph_tlen, pad_pktlen);
	pkt.cp_hdr.cph_xactid = xactid;
	pkt.cp_rsvd = 0;
	pkt.cp_range_cnt = 1;

	iov[0].iov_base = (char *)&pkt;
	iov[0].iov_len = sizeof(pkt);
	iov[1].iov_base = (char *)prp;
	iov[1].iov_len = offsetof(struct vmbus_gpa_range, gpa_page[prp_cnt]);
	iov[2].iov_base = data;
	iov[2].iov_len = dlen;
	iov[3].iov_base = (char *)&pad;
	iov[3].iov_len = pad_pktlen - pktlen;

	error = vmbus_txbr_write(&chan->ch_txbr, iov, 4, &send_evt);
	if (!error && send_evt)
		vmbus_chan_signal_tx(chan);
	return error;
}

int
vmbus_chan_recv(struct vmbus_channel *chan, void *data, int *dlen0,
    uint64_t *xactid)
{
	struct vmbus_chanpkt_hdr pkt;
	int error, dlen, hlen;
	boolean_t sig_event;

	error = vmbus_rxbr_peek(&chan->ch_rxbr, &pkt, sizeof(pkt));
	if (error)
		return (error);

	if (__predict_false(pkt.cph_hlen < VMBUS_CHANPKT_HLEN_MIN)) {
		vmbus_chan_printf(chan, "invalid hlen %u\n", pkt.cph_hlen);
		/* XXX this channel is dead actually. */
		return (EIO);
	}
	if (__predict_false(pkt.cph_hlen > pkt.cph_tlen)) {
		vmbus_chan_printf(chan, "invalid hlen %u and tlen %u\n",
		    pkt.cph_hlen, pkt.cph_tlen);
		/* XXX this channel is dead actually. */
		return (EIO);
	}

	hlen = VMBUS_CHANPKT_GETLEN(pkt.cph_hlen);
	dlen = VMBUS_CHANPKT_GETLEN(pkt.cph_tlen) - hlen;

	if (*dlen0 < dlen) {
		/* Return the size of this packet's data. */
		*dlen0 = dlen;
		return (ENOBUFS);
	}

	*xactid = pkt.cph_xactid;
	*dlen0 = dlen;

	/* Skip packet header */
	error = vmbus_rxbr_read(&chan->ch_rxbr, data, dlen, hlen, &sig_event);
	KASSERT(!error, ("vmbus_rxbr_read failed"));

	if (!error && sig_event)
		vmbus_chan_signal_rx(chan);

	return (0);
}

/* Select a modern primary channel on a bus that has already connected. */
int
vmbus_chan_msgproc_choffer(struct vmbus_softc *sc,
    const struct vmbus_message *msg, struct vmbus_channel *chan)
{
	const struct vmbus_chanmsg_choffer *offer;

	if (sc == NULL || sc->post == NULL || sc->receive == NULL ||
	    chan == NULL || msg == NULL ||
	    msg->msg_type != HYPERV_MSGTYPE_CHANNEL ||
	    msg->msg_dsize != sizeof(*offer))
		return (EINVAL);
	offer = (const struct vmbus_chanmsg_choffer *)msg->msg_data;
	if (offer->chm_hdr.chm_type != VMBUS_CHANMSG_TYPE_CHOFFER ||
	    offer->chm_chanid == 0 || offer->chm_chanid >= VMBUS_CHAN_MAX ||
	    offer->chm_subidx != 0)
		return (EINVAL);
	if ((offer->chm_flags1 & VMBUS_CHOFFER_FLAG1_HASMNF) &&
	    offer->chm_montrig >= VMBUS_MONTRIGS_MAX * VMBUS_MONTRIG_LEN)
		return (EINVAL);
	if (chan->ch_vmbus != NULL || sc->primary != NULL)
		return (EBUSY);

	if (sc->signal != NULL)
		sc->primary = chan;
	chan->ch_vmbus = sc;
	vmbus_rxbr_init(&chan->ch_rxbr);
	vmbus_txbr_init(&chan->ch_txbr);
	chan->ch_id = offer->chm_chanid;
	chan->ch_subidx = offer->chm_subidx;
	chan->ch_guid_type = offer->chm_chtype;
	chan->ch_guid_inst = offer->chm_chinst;
	chan->ch_connid = offer->chm_connid;
	chan->ch_has_mnf = (offer->chm_flags1 & VMBUS_CHOFFER_FLAG1_HASMNF) != 0;
	chan->ch_montrig = offer->chm_montrig;
	return (0);
}

int
vmbus_chan_free(struct vmbus_channel *chan)
{
	if (chan->ch_opened || chan->ch_bufring_gpadl != 0)
		return (EBUSY);
	if (chan->ch_vmbus != NULL && chan->ch_vmbus->primary == chan)
		chan->ch_vmbus->primary = NULL;
	vmbus_rxbr_deinit(&chan->ch_rxbr);
	vmbus_txbr_deinit(&chan->ch_txbr);
	memset(chan, 0, sizeof(*chan));
	return (0);
}
