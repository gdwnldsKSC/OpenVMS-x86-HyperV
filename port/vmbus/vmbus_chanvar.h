/*-
 * Copyright (c) 2016 Microsoft Corp.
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
/* FreeBSD vmbus_chanvar.h and vmbus_var.h, OpenVMS primary channel. */
#ifndef VMBUS_CHANVAR_H
#define VMBUS_CHANVAR_H

#include "vmbus_brvar.h"

/* One outstanding request, possibly followed by GPADL continuations. */
struct vmbus_msghc {
	struct vmbus_softc *bus;
	struct vmbus_message request;
	struct vmbus_message response;
	uint32_t expected;
	uint32_t chanid;
	uint32_t id;
	int error;
};

/*
 * One caller on an already connected bus. post consumes the payload before
 * returning and reports errors only for messages it did not accept.
 * receive must return a single channel message or a bounded wait error.
 * Start with zeroed objects. Drain stale replies after an aborted exchange
 * before starting another scan or reusing the channel's open ID.
 */
struct vmbus_softc {
	void *arg;
	int (*post)(void *, const void *, size_t);
	int (*receive)(void *, struct vmbus_message *);
	void (*signal)(struct vmbus_channel *);
	void (*opened)(struct vmbus_channel *);
	struct vmbus_channel *primary;
	volatile uint32_t event_id;	/* ISR uses the ID, never a channel pointer */
	uint32_t vmbus_gpadl;
	struct vmbus_msghc pending;
};

struct vmbus_channel {
	struct vmbus_rxbr		ch_rxbr;
	vmbus_chan_callback_t		ch_cb;
	void				*ch_cbarg;
	struct vmbus_txbr		ch_txbr;
	uint32_t			ch_id;		/* channel id */
	struct vmbus_softc		*ch_vmbus;
	uint32_t			ch_vcpuid;
	uint32_t			ch_bufring_gpadl;
	uint32_t			ch_subidx;	/* subchan index */
	struct hyperv_guid		ch_guid_type;
	struct hyperv_guid		ch_guid_inst;
	uint32_t			ch_connid;
	uint8_t				ch_montrig;
	bool				ch_has_mnf;
	int				ch_signal_error;
	bool				ch_opened;
	unsigned			tx_events, rx_events;
};

/* One child per primary offer, identified by class and instance together.
 * Keep the inventory off the driver stack. Channel zero is reserved. */
struct vmbus_child {
	struct hyperv_guid type, instance;
	uint32_t id;
};

struct vmbus_inventory {
	unsigned count, subchannels;
	bool complete;
	struct vmbus_child child[VMBUS_CHAN_MAX - 1];
};

/* Enumerate all devices and select the first requested primary. ENOENT
 * with complete set is a successful scan without a matching driver. */
int vmbus_enumerate(struct vmbus_softc *, const struct hyperv_guid *,
    struct vmbus_channel *, struct vmbus_inventory *);
int vmbus_scan(struct vmbus_softc *, const struct hyperv_guid *,
    struct vmbus_channel *);
int vmbus_chan_msgproc_choffer(struct vmbus_softc *,
    const struct vmbus_message *, struct vmbus_channel *);
int vmbus_chan_free(struct vmbus_channel *);

uint32_t	vmbus_gpadl_alloc(struct vmbus_softc *);

struct vmbus_msghc *
		vmbus_msghc_get(struct vmbus_softc *, size_t);
void		vmbus_msghc_put(struct vmbus_softc *, struct vmbus_msghc *);
void		*vmbus_msghc_dataptr(struct vmbus_msghc *);
int		vmbus_msghc_exec_noresult(struct vmbus_msghc *);
int		vmbus_msghc_exec(struct vmbus_softc *, struct vmbus_msghc *);
const struct vmbus_message *
		vmbus_msghc_wait_result(struct vmbus_softc *,
		    struct vmbus_msghc *);
void		vmbus_msghc_reset(struct vmbus_msghc *, size_t);

#endif /* VMBUS_CHANVAR_H */
