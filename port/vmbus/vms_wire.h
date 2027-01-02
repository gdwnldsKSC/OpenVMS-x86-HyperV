/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/* Included after the FreeBSD wire declarations, with native packing
 * restored. Check the host ABI in every user and resident build. */
#ifndef VMS_WIRE_H
#define VMS_WIRE_H

#define VMBUS_WIRE_SIZE(name, bytes) \
	typedef char check_ ## name[sizeof(struct name) == (bytes) ? 1 : -1]
#define VMBUS_WIRE_OFFSET(name, field, off) \
	typedef char check_ ## field[offsetof(struct name, field) == (off) ? 1 : -1]

VMBUS_WIRE_SIZE(hyperv_guid, 16);
VMBUS_WIRE_SIZE(vmbus_message, 256);
VMBUS_WIRE_OFFSET(vmbus_message, msg_data, 16);
VMBUS_WIRE_SIZE(vmbus_evtflags, 256);
typedef char check_channel_limit[VMBUS_CHAN_MAX == 2048 && VMBUS_EVTFLAG_LEN == 32 ? 1 : -1];
VMBUS_WIRE_SIZE(vmbus_mon_trig, 8);
VMBUS_WIRE_OFFSET(vmbus_mnf, mnf_trigs, 8);
VMBUS_WIRE_OFFSET(vmbus_mnf, mnf_param, 1088);

VMBUS_WIRE_OFFSET(vmbus_bufring, br_windex, 0);
VMBUS_WIRE_OFFSET(vmbus_bufring, br_rindex, 4);
VMBUS_WIRE_OFFSET(vmbus_bufring, br_imask, 8);
VMBUS_WIRE_OFFSET(vmbus_bufring, br_pending_snd_sz, 12);
VMBUS_WIRE_OFFSET(vmbus_bufring, br_feature_bits, 64);
VMBUS_WIRE_OFFSET(vmbus_bufring, br_g2h_intr_cnt, 4088);
VMBUS_WIRE_OFFSET(vmbus_bufring, br_data, 4096);
VMBUS_WIRE_SIZE(vmbus_chanpkt, 16);
VMBUS_WIRE_SIZE(vmbus_chanpkt_prplist, 24);
VMBUS_WIRE_OFFSET(vmbus_chanpkt_prplist, cp_range, 24);
VMBUS_WIRE_OFFSET(vmbus_gpa_range, gpa_page, 8);

VMBUS_WIRE_SIZE(vmbus_chanmsg_connect, 40);
VMBUS_WIRE_SIZE(vmbus_chanmsg_connect_resp, 9);
VMBUS_WIRE_SIZE(vmbus_chanmsg_disconnect, 8);
VMBUS_WIRE_SIZE(vmbus_chanmsg_choffer, 196);
VMBUS_WIRE_OFFSET(vmbus_chanmsg_choffer, chm_subidx, 180);
VMBUS_WIRE_OFFSET(vmbus_chanmsg_choffer, chm_chanid, 184);
VMBUS_WIRE_OFFSET(vmbus_chanmsg_choffer, chm_connid, 192);
VMBUS_WIRE_SIZE(vmbus_chanmsg_chopen, 148);
VMBUS_WIRE_SIZE(vmbus_chanmsg_chopen_resp, 20);
VMBUS_WIRE_SIZE(vmbus_chanmsg_gpadl_connresp, 20);
VMBUS_WIRE_SIZE(vmbus_chanmsg_chclose, 12);
VMBUS_WIRE_SIZE(vmbus_chanmsg_gpadl_disconn, 16);
VMBUS_WIRE_SIZE(vmbus_chanmsg_gpadl_disconnresp, 12);
VMBUS_WIRE_OFFSET(vmbus_chanmsg_gpadl_disconnresp, chm_gpadl, 8);
typedef char check_first_pfn[offsetof(struct vmbus_chanmsg_gpadl_conn,
    chm_range.gpa_page) == 28 ? 1 : -1];
VMBUS_WIRE_OFFSET(vmbus_chanmsg_gpadl_subconn, chm_gpa_page, 16);

#undef VMBUS_WIRE_SIZE
#undef VMBUS_WIRE_OFFSET
#endif /* VMS_WIRE_H */
