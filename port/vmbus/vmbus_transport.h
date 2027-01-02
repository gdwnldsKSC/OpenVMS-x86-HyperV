/*- SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2022 Microsoft Corp.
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

/* FreeBSD 14.3 hyperv_common_reg.h, OpenVMS single-VP binding. */
#ifndef VMBUS_TRANSPORT_H
#define VMBUS_TRANSPORT_H

#include "vmbus_chanvar.h"
#include "hyperv_busdma.h"

/*
 * Hyper-V Monitor Notification Facility
 */
struct hyperv_mon_param {
	uint32_t	mp_connid;
	uint16_t	mp_evtflag_ofs;
	uint16_t	mp_rsvd;
};

#define VMBUS_SINT_MESSAGE		2
#define VMBUS_EVTFLAGS_SIZE		256
#define HYPERV_MSGTYPE_NONE		0
#define HYPERCALL_STATUS_SUCCESS	0x0000
#define HYPERCALL_INSUFFICIENT_BUFFERS	0x0013
#define HYPERCALL_POST_MESSAGE		0x005c
#define HYPERCALL_SIGNAL_EVENT		0x005d

#define HYPERCALL_POSTMSGIN_DSIZE_MAX	240
#define HYPERCALL_POSTMSGIN_SIZE	256

struct hypercall_postmsg_in {
	uint32_t	hc_connid;
	uint32_t	hc_rsvd;
	uint32_t	hc_msgtype;	/* HYPERV_MSGTYPE_ */
	uint32_t	hc_dsize;
	uint8_t		hc_data[HYPERCALL_POSTMSGIN_DSIZE_MAX];
};

typedef char check_post_size[sizeof(struct hypercall_postmsg_in) == 256 ? 1 : -1];
typedef char check_mon_size[sizeof(struct hyperv_mon_param) == 8 ? 1 : -1];

/*
 * One serialized caller on the VP owning SINT2. Supply six distinct, zeroed,
 * wired pages and install SIMP/SIEFP before connect. Each callback runs on
 * that VP. poll may pause or advance the test peer. Do not reenter the bus.
 */
struct vmbus_transport {
	struct vmbus_intr *intr;
	struct hyperv_dma msg, event, shared, mnf1, mnf2, input;
	void *arg;
	uint64_t (*hypercall)(void *, uint64_t, uint64_t);
	void (*eom)(void *);
	void (*poll)(void *);
	unsigned polls;

	/* Private ownership from contact through confirmed disconnect. */
	struct vmbus_softc *owner;
	uint32_t version;
	bool unloading;
#ifdef HV_BOOT_CONTACT
	/* A single reply budget covers all messages for a given request. */
	uint64_t reply_start;
	unsigned reply_polls, offer_frames, offer_bytes;
	bool reply_timed;
	/* Separate from control replies. A close can finish before READ returns. */
	struct {
		uint64_t start, ticks, elapsed;
		unsigned polls, limit, stop;
		bool active, timed, tx_empty, event;
	} data;
#endif
};

/* EISCONN retains all pages. Retry disconnect before disabling SynIC.
 * Close and free the primary channel first. Unwire only after SynIC stops. */
int vmbus_transport_connect(struct vmbus_softc *, struct vmbus_transport *);
int vmbus_transport_disconnect(struct vmbus_softc *);
int vmbus_transport_wait(void *);
int vmbus_transport_wait_io(void *, bool (*)(void *), void *);
#ifdef HV_BOOT_CONTACT
void vmbus_read_begin(struct vmbus_transport *, bool);
bool vmbus_read_end(struct vmbus_transport *, int);
#endif

#endif /* VMBUS_TRANSPORT_H */
