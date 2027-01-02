/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 *
 * Process-private registers and message peer. No privileged instructions.
 */
#include <stdio.h>
#include <stdlib.h>
#include "vmbus_platform.h"
#include "vms_children.h"
#include "vms_boot.h"
#include "lun_peer.h"

#if !defined(VMBUS_USER_TEST) || !defined(HV_BOOT_CONTACT) || !defined(HV_BOOT_DIAG)
#error Build the contact test with simulated registers and diagnostic tracing
#endif

#define ENTRY_VA  0xffffffff90000000ULL
#define ENTRY_GPA 0x12345000ULL
#define CONTACT(n) vmbus_boot_contact(&platform, &t, &bus, &children, ENTRY_VA, ENTRY_GPA, (n))

static struct vmbus_platform platform;
static struct vmbus_transport t;
static struct vmbus_softc bus;
static struct vms_children children;
static uint64_t regs[256], old[256];
static unsigned writes, contacts, unloads, reply, eoms;
static bool fail_post, lose_ack, fail_setup, fail_restore;
static bool polling, timed, drop_connect;
static unsigned sint_writes, ignore_sint, tick_step, bad_frame;
static unsigned expected, rx_error, rx_slots, rx_polls, rx_us, inner, acks;
static enum { MIXED, EMPTY, NONSTORAGE, DUPLICATE, SHORT_FRAME, SLOW, BURST,
    NO_DONE, FAIL_REQUEST } mode;
static unsigned requests, sent, selected, drained, scan_polls, scan_error;
static unsigned complete, primaries, subchannels, controllers;
static struct peer control;
static struct storage_peer vsp;
static uint64_t frames[128], rings[128 * FRAME / 8];
static bool monitor, fail_alloc, fail_signal, lose_teardown;
static unsigned allocations, frees, signals, triggers, released, replies;
static unsigned opened, mapped, open_error, detach_error, version, limit;
static struct lun_peer probe;
static enum media_kind { EMPTY_REPORT, DISK_DVD, MANY_LUNS, REJECT_REPORT, MISS_READ,
    BAD_PVD, NO_PROBE_PAGE, NATIVE_PAIR, NATIVE_4K, RESIZED, REPLACED } media;
#define DVD_LUN ((media == NATIVE_PAIR || media == NATIVE_4K || media == BAD_PVD) ? 1U : 4U)
#define DISK_BYTES (media == NATIVE_4K ? 4096U : 512U)
static bool probe_mapped, probe_freed, attention, lost_read;
/* Expected CDB and offset are fixtures, independent of the driver's
 * conversion from 512-byte OpenVMS blocks to native sectors. */
struct read_range {
	unsigned unit;
	uint64_t lbn;
	unsigned length, lba, blocks, skip;
};
static const struct read_range disk_first = { 1, 0, 512, 0, 1, 0 };
static const struct read_range dvd_first = { 2, 64, 2048, 16, 1, 0 };
static const struct read_range *target;
static unsigned range_events, page_events, report_events;
static unsigned report_error, listed, fallback, done, read_count, dvd_pvd;
static unsigned scsi_error, lun_events, read_events, results, descriptors;
static struct {
	uint8_t completion[80];
	unsigned after, polls;
	bool pending, host_timeout, rescan;
} dvd;
static struct {
	unsigned waits, status, polls, us, limits, stop, tx_empty, event_seen, partial;
} timing;
volatile unsigned hv_boot_irqs;

static bool
target_pvd(void)
{
	return (target->unit == 2 && target->lba <= 16 &&
	    16 - target->lba < target->blocks && media != BAD_PVD);
}

void
hv_boot_trace(enum hv_event event, unsigned a, unsigned b, unsigned c)
{
	CHECK((unsigned)event < HV_EVT_COUNT);
	if (event == HV_EVT_RECEIVE) {
		expected = a;
		if (a == 15) {
			rx_error = b;
			rx_slots = c;
		} else if (a == 4) {
			scan_error = b;
		} else {
			CHECK(a == 17 || a == 10 || a == 6 || a == 12);
			if (a != 17 && !b)
				replies |= 1U << a;
		}
	}
	if (event == HV_EVT_UNLOAD && c) {
		CHECK(!a && !b);
		acks++;
	}
	if (event == HV_EVT_WAIT) {
		CHECK(b == timed);
		if (expected == 15) {
			rx_polls = a;
			rx_us = c;
		}
		if (expected == 4)
			scan_polls = a;
		if (dvd.after && ((expected == 12 && lose_teardown) || (expected == 17 && lose_ack)))
			CHECK(a == 32 && c == 50000);	/* original control deadline */
	}
	if (event == HV_EVT_FRAME && expected == 15)
		inner = c;
	if (event == HV_EVT_INVENTORY) {
		CHECK(b == children.devices.count);
		primaries = b;
		controllers = c;
	}
	if (event == HV_EVT_SELECTION) {
		CHECK(a == children.devices.complete && b == children.devices.subchannels);
		complete = a;
		subchannels = b;
		selected = c;
	}
	if (event == HV_EVT_STORAGE_OPEN) {
		opened = a;
		mapped = b;
		open_error = c;
	}
	if (event == HV_EVT_STORAGE_DETACH) {
		CHECK(b == children.channel.ch_opened && c == !!children.channel.ch_bufring_gpadl);
		detach_error = a;
	}
	if (event == HV_EVT_VSTOR && !a) {
		version = b;
		limit = c;
	}
	if (event == HV_EVT_PROBE_PAGE && !a) {
		CHECK(probe_mapped && b == 1);
		page_events++;
	}
	if (event == HV_EVT_REPORT) {
		report_events++;
		report_error = a;
		listed = b;
		fallback = c;
	}
	if (event == HV_EVT_LUN) {
		CHECK((a == 1 && !b && c == DISK_BYTES) || (a == DVD_LUN + 1 && b == 5 && c == 2048));
		lun_events++;
	}
	if (event == HV_EVT_RANGE) {
		CHECK(target && a == target->unit && b == target->blocks && c == target->skip);
		range_events++;
	}
	if (event == HV_EVT_READ) {
		if (target)
			CHECK(a == target->unit && b == target->lba &&
			    c == target->blocks * (a == 1 ? DISK_BYTES : 2048));
		else
			CHECK((a == 1 && !b && c == DISK_BYTES) ||
			    (a == DVD_LUN + 1 && b == 16 && c == 2048));
		read_events++;
	}
	if (event == HV_EVT_DATA_WAIT) {
		CHECK(++timing.waits == read_events);
		timing.status = a;
		timing.polls = b;
		timing.us = c;
	}
	if (event == HV_EVT_DATA_LIMIT) {
		CHECK(++timing.limits == 1 && (a == 1 || a == 2));
		timing.stop = a;
		timing.tx_empty = b;
		timing.event_seen = c;
	}
	if (event == HV_EVT_PARTIAL) {
		CHECK(a == 1 && b == 1 && c == ETIMEDOUT && !timing.partial++);
		CHECK(!target && probe_freed && frees == 1 && acks == 1);
		CHECK(!t.owner && !platform.transport && !memcmp(regs, old, sizeof(regs)));
	}
	if (event == HV_EVT_RESULT && !a) {
		if (target)
			CHECK(b == target->blocks * (target->unit == 1 ? DISK_BYTES : 2048) &&
			    c == target_pvd());
		else
			CHECK((b == DISK_BYTES && !c) || (b == 2048 && c == (media != BAD_PVD)));
		results++;
		descriptors += c;
	}
	if (event == HV_EVT_SCSI_DONE) {
		done++;
		scsi_error = a;
		read_count = b;
		dvd_pvd = c;
	}
	if (event == HV_EVT_DRAIN)
		drained = a;
}

/* A separate one-frame probe follows the pair of 64-frame rings. */
int
hyperv_dma_alloc(struct hyperv_dma *dma, uint32_t bytes)
{
	unsigned i;

	if (dma == &children.probe) {
		CHECK(!dma->vaddr && bytes == FRAME && !probe_mapped && !probe_freed);
		CHECK(children.attached && children.channel.ch_opened && !vsp.next);
		CHECK(allocations == 1 && !frees && !unloads);
		if (media == NO_PROBE_PAGE)
			return (ENOMEM);
		probe_mapped = true;
		probe.next = target ? LUN_INQUIRY : LUN_REPORT;
		probe.pfn = base_pfn + 1024;
		dma->vaddr = probe.page;
		dma->paddr = probe.pfn * FRAME;
		dma->size = FRAME;
		dma->pages = &probe.pfn;
		dma->page_count = 1;
		return (0);
	}
	CHECK(dma == &children.rings && !dma->vaddr && bytes == sizeof(rings));
	CHECK(children.devices.complete && !reply && bus.primary == &children.channel);
	CHECK(!allocations && !unloads);
	if (fail_alloc)
		return (ENOMEM);
	allocations++;
	for (i = 0; i < 128; ++i)
		frames[i] = base_pfn + 3 * i;
	dma->vaddr = rings;
	dma->paddr = frames[0] * FRAME;
	dma->size = bytes;
	dma->page_count = control.pages = 128;
	dma->pages = frames;
	control.pfns = frames;
	control.tx_pages = 64;
	vsp.next = 7;
	if (!vsp.target)
		vsp.target = 0x0602;
	return (hyperv_dma_rings(dma, 64 * FRAME, &vsp.rings));
}

void
hyperv_dma_free(struct hyperv_dma *dma)
{
	if (dma == &children.probe) {
		CHECK(probe_mapped && !probe_freed && dma->vaddr == probe.page);
		CHECK(released && released == control.handle && !unloads && !bus.primary);
		CHECK(!children.channel.ch_opened && !children.channel.ch_bufring_gpadl);
		probe_mapped = false;
		probe_freed = true;
		memset(probe.page, 0xcc, sizeof(probe.page));	/* DMA contents no longer valid. */
		memset(dma, 0, sizeof(*dma));
		return;
	}
	CHECK(dma == &children.rings && dma->vaddr == rings && !bus.primary);
	CHECK(allocations == 1 && !frees && !unloads && !control.reply);
	CHECK(!children.channel.ch_opened && !children.channel.ch_bufring_gpadl);
	CHECK(control.fault == NEGATIVE_CONNECT || released == control.handle);
	frees++;
	memset(dma, 0, sizeof(*dma));
}

/* Each 512-byte block has a distinct pattern. Use the wire address on the
 * host side and the requested LBN to verify the returned slice. */
static void
media_data(uint8_t *data, uint64_t lbn, unsigned bytes, bool optical)
{
	unsigned i;

	for (i = 0; i < bytes; ++i)
		data[i] = (uint8_t)(0x5a + 37 * (lbn + i / 512) + i);
	if (optical && lbn <= 64 && (64 - lbn) * 512 + 7 <= bytes)
		memcpy(data + (64 - lbn) * 512, media == BAD_PVD ? "\001CD001\002" : "\001CD001\001", 7);
}

/* Decode the exact permitted commands independently of the driver. A reset,
 * write, retry after a missing completion or transfer to another PFN fails. */
static void
probe_step(void)
{
	static const struct {
		unsigned bytes, length;
		uint8_t cdb[20];
	} command[] = {
		[LUN_REPORT] = { 520, 12, { 0xa0, 0, 0, 0, 0, 0, 0, 0, 2, 8 } },
		[LUN_INQUIRY] = { 36, 6, { 0x12, 0, 0, 0, 36 } },
		[LUN_CAPACITY] = { 8, 10, { 0x25 } },
		[LUN_CAPACITY16] = { 32, 16, { 0x9e, 0x10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 32 } },
		[LUN_READ512] = { 512, 10, { 0x28, 0, 0, 0, 0, 0, 0, 0, 1 } },
		[LUN_READ2048] = { 2048, 10, { 0x28, 0, 0, 0, 0, 16, 0, 0, 1 } },
		[LUN_READ4096] = { 4096, 10, { 0x28, 0, 0, 0, 0, 0, 0, 0, 1 } }
	};
	const uint8_t sparse[] = { 0, DVD_LUN, 8, 10, 11, 17, 29, 37, 52 };
	enum lun_phase phase = probe.next;
	unsigned bytes = command[phase].bytes, i, lun, pos;
	unsigned count = media == EMPTY_REPORT ? 0 : media == MANY_LUNS ? sizeof(sparse) : 2;
	uint8_t packet[104], completion[80] = { 0 }, cdb[20];
	uint8_t *data = (uint8_t *)probe.page, *vstor = packet + 40;
	uint64_t id, pfn;
	struct iovec iov;
	boolean_t signal;

	CHECK(probe_mapped && !probe_freed && !lost_read && !dvd.pending && vsp.accepted >= 0x0501);
	memcpy(cdb, command[phase].cdb, sizeof(cdb));
	if (target && cdb[0] == 0x28) {
		CHECK(target->blocks && target->blocks <= FRAME / bytes);
		bytes *= target->blocks;
		for (i = 0; i < 4; ++i)
			cdb[2 + i] = (uint8_t)(target->lba >> (24 - 8 * i));
		cdb[8] = target->blocks;
	}
	CHECK(vmbus_rxbr_available(&vsp.rx) == sizeof(packet) + 8);
	CHECK(!vmbus_rxbr_read(&vsp.rx, packet, sizeof(packet), 0, &signal));
	CHECK(word(packet) == 0x00050009 && word(packet + 4) == 0x0001000d);
	memcpy(&id, packet + 8, sizeof(id));
	CHECK(id && id != vsp.last_id);
	vsp.last_id = id;
	CHECK(!word(packet + 16) && word(packet + 20) == 1);
	CHECK(word(packet + 24) == bytes && !word(packet + 28));
	memcpy(&pfn, packet + 32, sizeof(pfn));
	CHECK(pfn == probe.pfn);
	CHECK(word(vstor) == 3 && word(vstor + 4) == 1 && !word(vstor + 8));
	CHECK(word(vstor + 12) == 52 && !vstor[16] && !vstor[17] && !vstor[18]);
	lun = vstor[19];
	CHECK(vstor[20] == command[phase].length && vstor[21] == 20);
	CHECK(vstor[22] == 1 && !vstor[23] && word(vstor + 24) == bytes);
	CHECK(!memcmp(vstor + 28, cdb, sizeof(cdb)) && word(vstor + 52) == 0x48);
	if (target) {
		CHECK(phase != LUN_REPORT && lun + 1 == target->unit);
	} else if (phase != LUN_REPORT) {
		pos = phase == LUN_INQUIRY ? probe.inquiries : probe.inquiries - 1;
		CHECK(pos < 8);
		if (media == REJECT_REPORT)
			CHECK(lun == pos);
		else
			CHECK(pos < count && lun == sparse[pos]);
	}
	put(completion, 0x0002000b);
	put(completion + 4, 10);
	memcpy(completion + 8, &id, sizeof(id));
	put(completion + 16, 1);
	completion[28] = 52;
	completion[30] = 1;
	memset(data, 0, bytes);
	probe.next = LUN_INQUIRY;
	switch (phase) {
	case LUN_REPORT:
		CHECK(!lun && !probe.reports++);
		if (media == REJECT_REPORT) {
			lun_sense(completion, 5, 0x20);
			bytes = 0;
			break;
		}
		data[3] = 8 * count;
		for (i = 0; i < count; ++i)
			data[9 + 8 * i] = sparse[count - i - 1];
		bytes = 8 + 8 * count;
		break;
	case LUN_INQUIRY:
		probe.inquiries++;
		if (lun && lun != DVD_LUN) {
			completion[30] = 8;	/* no such device */
			bytes = 0;
			break;
		}
		data[0] = lun ? 5 : 0;
		data[1] = lun ? 0x80 : 0;
		data[2] = lun ? 0 : 6;
		data[3] = 2;
		data[4] = 31;
		memcpy(data + 8, lun ? "Msft    Virtual DVD-ROM 1.0 " : "Msft    Virtual Disk    1.0 ", 28);
		probe.next = LUN_CAPACITY;
		break;
	case LUN_CAPACITY:
		probe.capacities++;
		if (!lun) {
			memset(data, 0xff, 4);	/* ask for READ CAPACITY(16) */
			data[6] = DISK_BYTES >> 8;
			probe.next = LUN_CAPACITY16;
		} else if (!attention && !target) {
			lun_sense(completion, 6, 0x28);
			attention = true;
			bytes = 0;
			probe.next = LUN_CAPACITY;
		} else {
			data[2] = 3;
			data[3] = 0xff;
			data[6] = 8;
			probe.next = LUN_READ2048;
		}
		break;
	case LUN_CAPACITY16:
		probe.wide++;
		data[3] = 1;	/* last LBA 0x100000000 */
		data[7] = media == RESIZED;
		data[10] = DISK_BYTES >> 8;
		probe.next = media == NATIVE_4K ? LUN_READ4096 : LUN_READ512;
		break;
	case LUN_READ512:
	case LUN_READ2048:
	case LUN_READ4096:
		probe.reads++;
		if (media == MISS_READ) {
			lost_read = true;
			return;
		}
		if (lun && dvd.host_timeout) {
			completion[30] = 9;	/* SRB_STATUS_TIMEOUT is a matched reply. */
			bytes = 0;
		} else {
			uint64_t lba = target ? target->lba : lun ? 16 : 0;

			media_data(data, lba * (lun ? 4 : DISK_BYTES / 512), bytes, lun != 0);
		}
		break;
	default:
		CHECK(0);
	}
	put(completion + 40, bytes);
	if (phase == LUN_READ2048 && dvd.after) {
		CHECK(!monitor && !dvd.polls);
		memcpy(dvd.completion, completion, sizeof(completion));
		dvd.pending = true;
		return;
	}
	iov.iov_base = (char *)completion;
	iov.iov_len = sizeof(completion);
	CHECK(!vmbus_txbr_write(&vsp.tx, &iov, 1, &signal) && signal);
}

static void
service_ring(void)
{
	uint32_t *flags = (uint32_t *)t.shared.vaddr + FRAME / 8;
	int error;

	CHECK(bus.primary == &children.channel && bus.event_id == RELID);
	CHECK(children.channel.ch_opened && !unloads && !frees);
	CHECK(flags[RELID / 32] == (1U << (RELID % 32)));
	flags[RELID / 32] = 0;
	if (!vsp.next) {
		probe_step();
		return;
	}
	error = host_step(&vsp);
	CHECK(!error || (error == ETIMEDOUT && vsp.response == LOST_REPLY));
}

static void
poll_monitor(void)
{
	struct vmbus_mnf *mnf = t.mnf2.vaddr;

	if (monitor && mnf->mnf_trigs[3].mt_pending) {
		CHECK(mnf->mnf_trigs[3].mt_pending == 8);
		mnf->mnf_trigs[3].mt_pending = 0;
		triggers++;
		service_ring();
	}
}

uint32_t
HV_VMBUS_CPUID(uint32_t leaf, uint32_t reg)
{
	static const uint32_t vendor[] = { 0x40000005, 0x7263694d, 0x666f736f, 0x76482074 };

	switch (leaf) {
	case 1: return (0x80000000U);
	case 0x40000000: return (vendor[reg]);
	case 0x40000001: return (0x31237648);
	case 0x40000003:
		if (reg == 0) return (timed ? 0x66 : 0x64);
		if (reg == 3) return (polling ? 1U << 17 : 0);
		return (0x30);
	default: CHECK(0); return (0);
	}
}

uint64_t
HV_VMBUS_RDMSR(uint32_t msr)
{
	CHECK((msr & 0xffffff00) == 0x40000000);
	if (msr == 0x40000020) {
		CHECK(timed);
		return ((uint64_t)eoms * tick_step);
	}
	return (regs[msr & 255]);
}

void
HV_VMBUS_PAUSE(void)
{
	poll_monitor();
}

/* A non-storage primary, a storage primary, its subchannel, and a second
 * storage controller. Deliver one frame per EOM, with DONE last. */
static void
offer_frame(struct vmbus_message *slot)
{
	struct vmbus_chanmsg_choffer offer = { 0 };

	offer.chm_hdr.chm_type = 1;
	offer.chm_chanid = RELID - 2 + ++sent;
	offer.chm_connid = 0x123;
	if (monitor && sent == 2) {
		offer.chm_flags1 = VMBUS_CHOFFER_FLAG1_HASMNF;
		offer.chm_montrig = 99;
	}
	offer.chm_chinst.hv_guid[0] = sent == 3 ? 2 : sent;
	if (media == REPLACED && (sent == 2 || sent == 3))
		offer.chm_chinst.hv_guid[15] = 1;	/* Same channel, different controller. */
	offer.chm_subidx = sent == 3;
	if (sent > 1 && mode != NONSTORAGE)
		offer.chm_chtype = gStorVscDeviceType;
	if (mode == DUPLICATE && sent == 4)
		offer.chm_chanid = RELID;
	memcpy(slot->msg_data, &offer, sizeof(offer));
	slot->msg_dsize = sizeof(offer) - (mode == SHORT_FRAME && sent == 2);
	if (mode == BURST)
		slot->msg_flags = VMBUS_MSGFLAG_PENDING;
	if (sent == 4)
		reply = mode == NO_DONE ? 0 : 4;
}

void
HV_VMBUS_WRMSR(uint32_t msr, uint64_t value)
{
	struct vmbus_message *slot = t.msg.vaddr;

	/* Only the explicitly delayed DVD wait extends the register-write bound. */
	CHECK((msr & 0xffffff00) == 0x40000000 && ++writes < 128 + dvd.polls);
	msr &= 255;
	/* No SCONTROL or unrelated SINT writes. Polling must be verified
	 * while masked before it becomes the sole delivery mode. */
	if (msr == 0x92) {
		CHECK(polling && (regs[0x83] & 1) && (regs[0x82] & 1));
		if (value == 0x50020)
			CHECK(regs[msr] == 0x10000);
		else if (value == 0x40020)
			CHECK(regs[msr] == 0x50020);
		else
			CHECK(value == 0x10000);
		if (++sint_writes != ignore_sint)
			regs[msr] = value;
		return;
	}
	/* Only EOM makes a pending reply visible, including a late ACK. */
	if (msr == 0x84) {
		CHECK(!value && (regs[0x83] & 1) && (regs[0x82] & 1));
		eoms++;
		if (dvd.pending) {
			struct iovec iov;
			boolean_t signal;

			CHECK(!control.reply && !reply && probe_mapped && !unloads);
			CHECK(++dvd.polls <= 131072);
			if (dvd.rescan && dvd.polls == 16) {
				uint8_t notice[80] = { 0 };
				uint32_t *flags = (uint32_t *)t.event.vaddr +
				    VMBUS_SINT_MESSAGE * VMBUS_EVTFLAGS_SIZE / sizeof(*flags);

				put(notice, 0x00020006);	/* in-band, no transaction ID */
				put(notice + 4, 10);
				put(notice + 16, 11);	/* ENUMERATE_BUS */
				iov.iov_base = (char *)notice;
				iov.iov_len = sizeof(notice);
				CHECK(!vmbus_txbr_write(&vsp.tx, &iov, 1, &signal) && signal);
				flags[RELID / 32] |= 1U << (RELID % 32);
			} else if (dvd.polls == dvd.after) {
				/* Publish without an event bit. Polling must notice ring data. */
				iov.iov_base = (char *)dvd.completion;
				iov.iov_len = sizeof(dvd.completion);
				CHECK(!vmbus_txbr_write(&vsp.tx, &iov, 1, &signal) && signal);
				dvd.pending = false;
			}
			return;
		}
		poll_monitor();
		if (control.reply) {
			struct vmbus_message response = { 0 };
			int error;

			slot += VMBUS_SINT_MESSAGE;
			CHECK(!reply && !slot->msg_type && !unloads);
			error = receive_message(&control, &response);
			if (error == ETIMEDOUT)
				return;
			CHECK(!error);
			if (word(response.msg_data) == 12) {
				CHECK(!children.channel.ch_opened && !bus.event_id);
				if (lose_teardown)
					return;
				released = word(response.msg_data + 8);
			}
			*slot = response;
			return;
		}
		if (!reply || (lose_ack && reply == 17))
			return;
		if (mode == SLOW && !unloads && reply == 1 && (eoms - 1) % 3)
			return;
		slot += VMBUS_SINT_MESSAGE;
		CHECK(!slot->msg_type);
		memset(slot, 0, sizeof(*slot));
		slot->msg_data[0] = reply;
		slot->msg_dsize = reply == 15 ? 16 : 8;
		slot->msg_data[8] = reply == 15;
		slot->msg_type = HYPERV_MSGTYPE_CHANNEL;
		if (reply == 1) {
			offer_frame(slot);
			return;
		}
		if (reply == 15 && bad_frame == 1)
			slot->msg_dsize = 3;
		if (reply == 15 && bad_frame == 2)
			slot->msg_data[0] = 4;
		if (reply == 17 && bad_frame == 3)
			slot->msg_dsize++;
		reply = unloads && reply != 17 ? 17 : 0;
		return;
	}
	CHECK(msr == 0 || msr == 1 || msr == 0x83 || msr == 0x82);
	CHECK(regs[0x92] == 0x10000);
	if (msr == 0)
		CHECK(!(regs[1] & 1) && (!value || value == HV_CONTACT_ID));
	if (msr == 1)
		CHECK(regs[0] == HV_CONTACT_ID && !(regs[0x83] & 1) && !(regs[0x82] & 1));
	if (msr == 0x82 && ((value & 1) ? fail_setup : fail_restore))
		return;
	regs[msr] = value;
}

uint64_t
HV_VMBUS_CALL(uint64_t entry, uint64_t code, uint64_t gpa)
{
	struct hypercall_postmsg_in *in = t.input.vaddr;
	struct vmbus_chanmsg_connect req;

	CHECK(entry == ENTRY_VA && gpa == t.input.paddr);
	CHECK(regs[0x92] == (polling ? 0x40020 : 0x10000));
	CHECK(regs[0] == HV_CONTACT_ID && regs[1] == (ENTRY_GPA | 1));
	CHECK(regs[0x83] == (t.msg.paddr | 3) && regs[0x82] == (t.event.paddr | 5));
	if (code == HYPERCALL_SIGNAL_EVENT) {
		CHECK(!monitor && in->hc_connid == 0x123 && !in->hc_rsvd);
		signals++;
		if (fail_signal)
			return (5);
		service_ring();
		return (0);
	}
	CHECK(code == HYPERCALL_POST_MESSAGE && !t.intr && in->hc_connid == 1 && in->hc_msgtype == 1);
	memcpy(&req, in->hc_data, sizeof(req));
	if (req.chm_hdr.chm_type == 14) {
		CHECK(!contacts++ && !unloads && in->hc_dsize == sizeof(req));
		CHECK(req.chm_ver == VMBUS_VERSION_WIN10 && req.chm_evtflags == t.shared.paddr);
		CHECK(req.chm_mnf1 == t.mnf1.paddr && req.chm_mnf2 == t.mnf2.paddr);
		if (fail_post)
			return (5);
		if (!drop_connect)
			reply = 15;
	} else if (req.chm_hdr.chm_type == 3) {
		CHECK(contacts == 1 && !requests++ && !reply && !unloads && in->hc_dsize == 8);
		CHECK(t.version == VMBUS_VERSION_WIN10 && !bus.primary);
		if (mode == FAIL_REQUEST)
			return (5);
		reply = mode == EMPTY ? 4 : 1;
	} else if (req.chm_hdr.chm_type != 16) {
		CHECK(!reply && !unloads && allocations == 1 && !frees && requests == 1);
		CHECK(bus.primary == &children.channel && children.channel.ch_id == RELID);
		if (req.chm_hdr.chm_type == 7)	/* CLOSE ends a missing READ wait. */
			dvd.pending = false;
		return (post_message(&control, in->hc_data, in->hc_dsize) ? 5 : 0);
	} else {
		CHECK(req.chm_hdr.chm_type == 16 && in->hc_dsize == 8);
		CHECK(contacts == 1 && !unloads++);
		CHECK(!bus.primary && !children.channel.ch_vmbus && !children.rings.vaddr);
		CHECK(!probe_mapped && !children.probe.vaddr);
		CHECK(!bus.event_id && allocations == frees && !control.reply);
		if (!reply)
			reply = drop_connect ? 15 : 17;
	}
	return (0);
}

/* Re-arm only the simulated host after a verified teardown. */
static void
reset_peer(void)
{
	CHECK(!memcmp(regs, old, sizeof(regs)) && !reply && !hv_boot_irqs);
	CHECK(!platform.transport && !platform.synic.transport && !platform.hc.hc_addr);
	CHECK(!bus.arg && !t.owner && !t.intr && !t.arg && !t.hypercall && !t.poll && !t.eom);
	CHECK(!bus.primary && !children.attached && !children.channel.ch_opened);
	CHECK(!children.devices.complete && !children.rings.vaddr && allocations == frees);
	CHECK(!probe_mapped && !children.probe.vaddr);
	CHECK(!control.reply && !bus.event_id && !bus.pending.bus);
	CHECK(!dvd.pending && !t.data.active && timing.waits == read_events);
	CHECK(range_events == (target ? read_events : 0));
	memset(&dvd, 0, sizeof(dvd));
	memset(&timing, 0, sizeof(timing));
	memset(&probe, 0, sizeof(probe));
	media = EMPTY_REPORT;
	target = NULL;
	range_events = page_events = report_events = 0;
	probe_freed = attention = lost_read = false;
	report_error = listed = fallback = done = read_count = dvd_pvd = 0;
	scsi_error = lun_events = read_events = results = descriptors = 0;
	memset(&control, 0, sizeof(control));
	memset(&vsp, 0, sizeof(vsp));
	requests = sent = selected = drained = scan_polls = scan_error = 0;
	complete = primaries = subchannels = controllers = 0;
	monitor = fail_alloc = fail_signal = lose_teardown = false;
	allocations = frees = signals = triggers = released = replies = 0;
	opened = mapped = open_error = detach_error = version = limit = 0;
	mode = MIXED;
	writes = contacts = unloads = eoms = 0;
	sint_writes = ignore_sint = expected = rx_error = rx_slots = rx_polls = rx_us = inner = acks = 0;
}

static void
restored(void)
{
	reset_peer();
	memset(t.shared.vaddr, 0, FRAME);
	memset(&children, 0, sizeof(children));
}

static void
request_range(const struct read_range *range)
{
	target = range;
	children.read.expected = children.sampled[range->unit - 1];
	children.read.lbn = range->lbn;
	children.read.length = range->length;
}

/* Preserve the actual bus, storage counters and inventory saved at boot.
 * A second contact must acquire and release its own rings and probe page. */
static void
recontact(const struct read_range *range, enum media_kind source, int error)
{
	unsigned unit = range->unit;
	struct storvsc_lun saved[HV_BOOT_SLOTS];
	struct hyperv_guid instance = children.instance;
	uint64_t last = children.storage.hs_xactid;
	uint32_t handle = bus.vmbus_gpadl;
	uint8_t data[FRAME] = { 0 };

	reset_peer();
	media = source;
	memcpy(saved, children.sampled, sizeof(saved));
	CHECK(instance.hv_guid[0] == 2 && saved[unit - 1].blocks);
	request_range(range);
	CHECK(CONTACT(1) == error);
	CHECK(!memcmp(saved, children.sampled, sizeof(saved)));
	CHECK(!memcmp(&instance, &children.instance, sizeof(instance)));
	CHECK(contacts == 1 && requests == 1 && unloads == 1 && selected == RELID);
	CHECK(!probe.reports && !report_events && !done);
	if (error == EINVAL) {
		CHECK(!probe.reads && !range_events && !read_events && !results);
	} else if (source == REPLACED) {
		CHECK(!probe.inquiries && !probe.capacities && !probe.reads);
	} else {
		CHECK(released == handle && children.storage.hs_xactid > last);
		CHECK(!strcmp(control.trace, "GSSSSOCD") && frees == 1 && probe_freed);
		CHECK(page_events == 1 && probe.inquiries == 1 && probe.capacities == 1);
		CHECK(probe.wide == (unit == 1) && lun_events == 1);
		CHECK(probe.reads == (source != RESIZED) && read_events == probe.reads);
		CHECK(range_events == probe.reads && results == probe.reads && descriptors == target_pvd());
	}
	CHECK(children.read.bytes == (error ? 0 : range->length));
	if (!error)
		media_data(data, range->lbn, range->length, unit == 2);
	CHECK(!memcmp(children.read.data, data, sizeof(data)));
	if (lose_ack) {
		CHECK(!acks && t.owner == &bus && t.unloading && platform.transport == &t);
		CHECK(vmbus_platform_stop(&platform) == EBUSY);
		lose_ack = false;
		CHECK(!vmbus_transport_disconnect(&bus) && unloads == 1);
		CHECK(!vmbus_platform_stop(&platform) && !children.read.bytes);
	} else
		CHECK(acks == 1);
}

static void
exercise_ranges(void)
{
	static const struct read_range valid[] = {
		/* unit, LBN, requested bytes, native LBA, sectors, skip */
		{ 1, 0x10203040, 4096, 0x10203040, 8, 0 },
		{ 1, UINT32_MAX, 512, UINT32_MAX, 1, 0 },
		{ 2, 65, 512, 16, 1, 512 },
		{ 2, 67, 1024, 16, 2, 1536 },
		{ 2, 63, 1024, 15, 2, 1536 },
		{ 2, 68, 2048, 17, 1, 0 }
	};
	static const struct read_range invalid[] = {
		/* Zero native blocks forbid any READ, even on a rejected range. */
		{ 1, 0, 0, 0, 0, 0 },
		{ 1, 0, 513, 0, 0, 0 },
		{ 1, UINT32_MAX, 1024, 0, 0, 0 },	/* last LBA exceeds READ(10) */
		{ 1, 0x100000000ULL, 512, 0, 0, 0 },
		{ 2, 67, 3072, 0, 0, 0 },	/* three native sectors */
		{ 2, 4095, 1024, 0, 0, 0 }	/* beyond DVD capacity */
	};
	static const struct read_range slice4k = { 1, 11, 1536, 1, 1, 1536 };
	static const struct read_range cross4k = { 1, 7, 1024, 0, 0, 0 };
	unsigned i;

	for (i = 0; i < sizeof(valid) / sizeof(valid[0]); ++i) {
		const struct read_range *range = &valid[i];

		recontact(range, NATIVE_PAIR, 0);
		/* Only a native span containing sector 16 requires a PVD. */
		if (range->unit == 2)
			recontact(range, BAD_PVD, range->lba == 17 ? 0 : EIO);
	}
	for (i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i)
		recontact(&invalid[i], NATIVE_PAIR, EINVAL);
	restored();
	puts("PASS  bounded READ(10) ranges, cross-sector DVD slices and PVD validation");

	media = NATIVE_4K;
	CHECK(!CONTACT(1) && acks == 1 && children.sampled[0].block_size == 4096);
	recontact(&disk_first, NATIVE_4K, 0);
	recontact(&slice4k, NATIVE_4K, 0);
	recontact(&cross4k, NATIVE_4K, EINVAL);
	restored();
	puts("PASS  4K native disk slices stay within one mapped frame");
}

/* A local optical timeout can preserve the earlier disk only after a
 * confirmed detach, UNLOAD and register restore. */
static void
dvd_timeout(unsigned polls, unsigned us, unsigned stop)
{
	unsigned budget = t.polls;

	media = NATIVE_PAIR;
	dvd.after = UINT32_MAX;
	CHECK(!CONTACT(1) && t.polls == budget);
	CHECK(timing.waits == 2 && timing.status == ETIMEDOUT && timing.us == us);
	CHECK(timing.polls == polls && dvd.polls == polls && timing.stop == stop);
	CHECK(timing.tx_empty && !timing.event_seen && timing.partial == 1);
	CHECK(done == 1 && scsi_error == ETIMEDOUT && read_count == 1 && !dvd_pvd);
	CHECK(probe.reads == 2 && results == 1 && !strcmp(control.trace, "GSSSSOCD"));
	CHECK(children.sampled[0].blocks == 0x100000001ULL && !children.sampled[1].blocks);
	restored();
}

static void
exercise_read_wait(void)
{
	unsigned i;

	/* 1.5625 ms per EOM. Poll 32 passes the old 25 ms limit, poll 40
	 * delivers the valid completion and poll 64 reaches exactly 100 ms. */
	t.polls = 96;
	tick_step = 15625;
	media = NATIVE_PAIR;
	dvd.after = 40;
	CHECK(!CONTACT(1) && t.polls == 96 && probe.reads == 2 && acks == 1);
	CHECK(timing.waits == 2 && !timing.status && !timing.limits && !timing.partial);
	CHECK(timing.polls == 40 && dvd.polls == 40 && timing.us == 62500);
	CHECK(read_count == 2 && dvd_pvd && children.sampled[1].blocks == 1024);
	reset_peer();
	media = NATIVE_PAIR;
	request_range(&dvd_first);
	dvd.after = UINT32_MAX;
	CHECK(CONTACT(1) == ETIMEDOUT && !children.read.bytes && acks == 1);
	CHECK(!probe.reports && probe.reads == 1 && range_events == 1 && !done && !timing.partial);
	CHECK(timing.status == ETIMEDOUT && timing.stop == 1 && timing.polls == 64);
	CHECK(timing.us == 100000 && children.sampled[0].blocks && children.sampled[1].blocks);
	restored();

	media = MISS_READ;	/* Disk retains its original clock budget. */
	CHECK(CONTACT(1) == ETIMEDOUT && lost_read && !timing.partial);
	CHECK(timing.status == ETIMEDOUT && timing.stop == 1 && timing.polls == 32);
	CHECK(timing.us == 50000 && probe.reads == 1 && acks == 1);
	restored();
	dvd_timeout(64, 100000, 1);
	puts("PASS  delayed DVD completion, disk deadline and targeted timeout without partial success");

	media = NATIVE_PAIR;
	dvd.host_timeout = true;
	CHECK(CONTACT(1) == ETIMEDOUT && !timing.partial && acks == 1);
	CHECK(timing.status == ETIMEDOUT && !timing.polls && !timing.us && !timing.limits);
	CHECK(!children.sampled[0].blocks && !children.sampled[1].blocks);
	restored();
	media = NATIVE_PAIR;
	dvd.after = UINT32_MAX;
	dvd.rescan = true;
	CHECK(CONTACT(1) == ETIMEDOUT && !timing.partial && acks == 1);
	CHECK(timing.event_seen && timing.tx_empty && timing.stop == 1);
	CHECK(timing.polls == 64 && dvd.polls == 64 && timing.us == 100000);
	CHECK(!children.sampled[0].blocks && !children.sampled[1].blocks);
	restored();
	puts("PASS  SRB timeout and mid-read rescan discard samples without extending the wait");

	for (i = 0; i < 3; ++i) {
		media = NATIVE_PAIR;
		dvd.after = UINT32_MAX;
		lose_teardown = i == 0;
		lose_ack = i == 1;
		fail_restore = i == 2;
		CHECK(CONTACT(1) == EISCONN && !timing.partial && platform.transport == &t);
		CHECK(timing.stop == 1 && timing.polls == 64 && timing.us == 100000);
		CHECK(!children.sampled[0].blocks && !children.sampled[1].blocks);
		CHECK(probe.reads == 2 && !strcmp(control.trace, "GSSSSOCD"));
		if (lose_teardown) {
			CHECK(!released && !unloads && probe_mapped && !frees && t.owner == &bus);
			lose_teardown = false;
			CHECK(!vms_children_detach(&children) && probe_freed && frees == 1);
		} else
			CHECK(released && probe_freed && frees == 1 && unloads == 1);
		if (lose_ack) {
			CHECK(!acks && t.owner == &bus && t.unloading);
			lose_ack = false;
		}
		if (fail_restore) {
			CHECK(acks == 1 && !t.owner);
			fail_restore = false;
		} else
			CHECK(!vmbus_transport_disconnect(&bus) && unloads == 1);
		CHECK(!vmbus_platform_stop(&platform));
		restored();
	}
	puts("PASS  DVD timeout preserves no samples on lost GPADL, UNLOAD or restore failure");

	tick_step = 0;	/* Advertised reference clock stops advancing. */
	dvd_timeout(384, 0, 2);
	t.polls = 65536;
	dvd_timeout(131072, 0, 2);
	t.polls = 8;
	timed = false;
	dvd_timeout(8, 0, 2);
	timed = true;
	tick_step = 10000;
	puts("PASS  timed optical poll multiplier, hard cap and unchanged no-clock fallback");
}

int
main(void)
{
	static uint8_t memory[7 * 4096];
	struct hyperv_dma *pages[] = { &t.msg, &t.event, &t.shared, &t.mnf1, &t.mnf2, &t.input };
	uint8_t *base = memory + ((-(uintptr_t)memory) & 4095);
	unsigned i;

	for (i = 0; i < 6; ++i) {
		pages[i]->vaddr = base + i * 4096;
		pages[i]->paddr = 0x200000 + i * 4096;
		pages[i]->size = 4096;
	}
	for (i = 0; i < 16; ++i)
		regs[0x90 + i] = MSR_HV_SINT_MASKED;
	regs[0x80] = 1;
	regs[0x83] = 2;
	regs[0x82] = 4;
	memcpy(old, regs, sizeof(regs));
	CHECK(CONTACT(1) != 0 && !writes);
	t.polls = 8;
	CHECK(CONTACT(2) != 0 && !writes);
#define REFUSE(field, value) do { field = (value); CHECK(CONTACT(1) != 0 && !writes); } while (0)
	REFUSE(t.owner, &bus); t.owner = NULL;
	REFUSE(children.channel.ch_vmbus, &bus); children.channel.ch_vmbus = NULL;
	REFUSE(children.probe.vaddr, base); children.probe.vaddr = NULL;
	REFUSE(t.input.paddr, ENTRY_GPA); t.input.paddr = 0x205000;
#define BUSY(r, value) do { REFUSE(regs[r], value); regs[r] = old[r]; } while (0)
	BUSY(2, 1); BUSY(0x80, 0); BUSY(0, HV_CONTACT_ID); BUSY(1, 1); BUSY(1, 2);
	BUSY(0x83, 1); BUSY(0x82, 1); BUSY(0x9f, 0);
	BUSY(0x91, MSR_HV_SINT_MASKED | MSR_HV_SINT_POLLING);
	BUSY(0x92, MSR_HV_SINT_MASKED | 0xde);
	restored();
	puts("PASS  contact refuses busy registers, foreign pages and multiple processors");

	fail_setup = true;
	CHECK(CONTACT(1) != 0 && writes && !contacts);
	fail_setup = false;
	restored();
	fail_post = true;
	CHECK(CONTACT(1) != 0 && contacts == 1 && !unloads);
	fail_post = false;
	restored();
	CHECK(!CONTACT(1) && contacts == 1 && unloads == 1 && eoms >= 2);
	CHECK(!sint_writes && inner == 15 && acks == 1 && rx_polls == 1);
	CHECK(requests == 1 && t.offer_frames == 4 && t.offer_bytes == 196);
	CHECK(complete && primaries == 3 && subchannels == 1 && controllers == 2 && selected == RELID);
	CHECK(scan_polls == 5 && !scan_error && !drained);
	CHECK(!strcmp(control.trace, "GSSSSOCD") && control.sent == 128 && frees == 1);
	CHECK(replies == ((1U << 10) | (1U << 6) | (1U << 12)));
	CHECK(opened && mapped && !open_error && !detach_error && released);
	CHECK(version == 0x0602 && limit == 8 * 1024 * 1024 && !vsp.next);
	CHECK(signals == 5 && !triggers && vsp.calls == 4 && vsp.queries == 1);
	CHECK(probe_freed && probe.reports == 1 && !probe.inquiries && !fallback && !listed);
	CHECK(done == 1 && !scsi_error && !read_count && !dvd_pvd);
	restored();
	puts("PASS  masked contact, fragmented GPADL, SIGNAL_EVENT, VSTOR 6.2 and release");

	polling = timed = true;
	tick_step = 10000;
	for (i = 1; i <= 2; ++i) {
		ignore_sint = i;
		CHECK(CONTACT(1) == EIO && !contacts);
		restored();
	}
	monitor = true;
	vsp.target = 0x0600;
	media = DISK_DVD;
	CHECK(!CONTACT(1) && sint_writes == 3 && inner == 15 && acks == 1);
	CHECK(rx_polls == 1 && rx_us == 1000 && !rx_error);
	CHECK(controllers == 2 && selected == RELID && unloads == 1);
	CHECK(version == 0x0600 && vsp.queries == 2 && !vsp.next && frees == 1);
	CHECK(!signals && triggers == 14 && vsp.calls == 5 && !strcmp(control.trace, "GSSSSOCD"));
	CHECK(probe.reports == 1 && !report_error && listed == 2 && !fallback);
	CHECK(probe.inquiries == 2 && probe.capacities == 3 && probe.wide == 1 && attention);
	CHECK(probe.reads == 2 && lun_events == 2 && read_events == 2 && results == 2);
	CHECK(done == 1 && !scsi_error && read_count == 2 && dvd_pvd && descriptors == 1 && probe_freed);
	CHECK(children.sampled[0].blocks == 0x100000001ULL && !children.sampled[1].blocks);
	restored();
	puts("PASS  polling SINT2, monitor notifications and VSTOR version fallback");
	puts("PASS  REPORT LUNS, capacity 16, unit attention retry and disk/DVD READ(10)");
	media = MANY_LUNS;
	CHECK(CONTACT(1) == ENXIO && listed == 9 && !fallback && probe.inquiries == 8);
	CHECK(done == 1 && scsi_error == ENXIO && probe.reads == 2);
	CHECK(!children.sampled[0].blocks && !children.sampled[1].blocks);
	CHECK(probe_freed && read_count == 2 && dvd_pvd && acks == 1);
	restored();
	media = REJECT_REPORT;
	CHECK(!CONTACT(1) && report_error == EIO && !listed && fallback && probe.reports == 1);
	CHECK(done == 1 && !scsi_error);
	CHECK(probe.inquiries == 8 && probe.reads == 2 && read_count == 2 && dvd_pvd);
	CHECK(probe_freed && acks == 1);
	restored();
	media = BAD_PVD;
	CHECK(!CONTACT(1) && probe.reads == 2 && results == 2 && !descriptors);
	CHECK(children.sampled[0].blocks && !children.sampled[1].blocks);
	CHECK(probe_freed && read_count == 2 && !dvd_pvd && acks == 1);
	restored();
	puts("PASS  empty and bounded sparse reports, sequential fallback and invalid PVD");
	media = NATIVE_PAIR;
	CHECK(!CONTACT(1) && acks == 1 && probe_freed && frees == 1);
	CHECK(children.sampled[0].lun == 0 && !children.sampled[0].type &&
	    children.sampled[0].block_size == 512 && children.sampled[0].blocks == 0x100000001ULL);
	CHECK(children.sampled[1].lun == 1 && children.sampled[1].type == 5 &&
	    children.sampled[1].block_size == 2048 && children.sampled[1].blocks == 1024);
	CHECK(!children.sampled[0].vendor[0] && !children.sampled[1].product[0]);
	CHECK(!children.read.bytes && children.instance.hv_guid[0] == 2);
	puts("PASS  offline geometry follows LUN numbers and excludes invalid DVD signatures");
	recontact(&dvd_first, NATIVE_PAIR, 0);
	recontact(&disk_first, NATIVE_PAIR, 0);
	recontact(&disk_first, RESIZED, EIO);
	recontact(&dvd_first, BAD_PVD, EIO);
	recontact(&disk_first, REPLACED, EIO);
	recontact(&dvd_first, NATIVE_PAIR, 0);
	lose_ack = true;
	recontact(&dvd_first, NATIVE_PAIR, EISCONN);
	puts("PASS  targeted disk/DVD recontact retains geometry and rejects replacement or lost ACK");
	exercise_ranges();
	media = NO_PROBE_PAGE;
	CHECK(CONTACT(1) == ENOMEM && !probe_freed && !probe.reports && frees == 1 && acks == 1);
	CHECK(done == 1 && scsi_error == ENOMEM && !read_count);
	restored();
	media = MISS_READ;
	CHECK(CONTACT(1) == ETIMEDOUT && lost_read && probe.inquiries == 1 && probe.reads == 1);
	CHECK(timing.stop == 2 && timing.polls == 8 && timing.us == 8000);
	CHECK(done == 1 && scsi_error == ETIMEDOUT && !read_count && !dvd_pvd);
	CHECK(!strcmp(control.trace, "GSSSSOCD") && probe_freed && frees == 1 && acks == 1);
	restored();
	puts("PASS  missing READ(10) completion stops probing without a reset");
	exercise_read_wait();
	mode = EMPTY;
	CHECK(!CONTACT(1) && complete && !primaries);
	CHECK(!controllers && !selected && !t.offer_frames && acks == 1 && !allocations);
	restored();
	mode = NONSTORAGE;
	CHECK(!CONTACT(1) && complete && primaries == 3);
	CHECK(!controllers && !selected && acks == 1 && !allocations);
	restored();
	puts("PASS  multiple storage primaries, subchannel, unrelated and empty inventories");
	mode = DUPLICATE;
	CHECK(CONTACT(1) == EIO && !complete && !selected && acks == 1 && !allocations);
	restored();
	mode = SHORT_FRAME;
	CHECK(CONTACT(1) == EIO && !complete && !controllers && acks == 1 && !allocations);
	restored();
	mode = FAIL_REQUEST;
	CHECK(CONTACT(1) == EIO && requests == 1 && !complete && acks == 1 && !allocations);
	restored();
	mode = NO_DONE;
	CHECK(CONTACT(1) == ETIMEDOUT && scan_polls == 8 && !complete);
	CHECK(!controllers && !selected && acks == 1 && !allocations);
	restored();
	puts("PASS  invalid or incomplete offer stream never selects a channel");
	mode = SLOW;
	t.polls = 5;
	CHECK(CONTACT(1) == ETIMEDOUT && scan_error == ETIMEDOUT && scan_polls == 5);
	CHECK(t.offer_frames == 1 && drained == 4 && unloads == 1 && acks == 1);
	CHECK(!controllers && !selected && !complete && !allocations);
	restored();
	t.polls = 8;
	mode = BURST;
	CHECK(!CONTACT(1) && scan_polls == 1 && t.offer_frames == 4 && acks == 1);
	CHECK(controllers == 2 && selected == RELID);
	restored();
	/* A chain of pending slots can exceed 25 ms with only one idle poll. */
	mode = BURST;
	tick_step = 65000;
	CHECK(CONTACT(1) == ETIMEDOUT && scan_polls == 1 && !complete);
	CHECK(t.offer_frames == 3 && drained == 2 && unloads == 1 && acks == 1);
	tick_step = 10000;
	restored();
	puts("PASS  shared clock and poll limits, pending and delayed offers, one UNLOAD");

	fail_alloc = true;
	CHECK(CONTACT(1) == ENOMEM && !allocations && !control.trace[0] && acks == 1);
	restored();
	control.fault = NEGATIVE_CONNECT;
	CHECK(CONTACT(1) == EIO && !strcmp(control.trace, "GSSSS") && !signals && acks == 1);
	restored();
	control.fault = FAIL_CONTINUATION;
	CHECK(CONTACT(1) == EIO && !strcmp(control.trace, "GSD") && released && acks == 1);
	restored();
	control.fault = NEGATIVE_OPEN;
	CHECK(CONTACT(1) == ENXIO && !strcmp(control.trace, "GSSSSOD") && !signals && acks == 1);
	restored();
	control.fault = LOST_OPEN;
	CHECK(CONTACT(1) == ETIMEDOUT && !strcmp(control.trace, "GSSSSOCD"));
	CHECK(!signals && released && acks == 1);
	restored();
	puts("PASS  allocation, GPADL and OPEN failures release only confirmed mappings");
	fail_signal = true;
	CHECK(CONTACT(1) == EIO && signals == 1 && !vsp.calls && released && acks == 1);
	restored();
	vsp.response = REJECT_PROPERTIES;
	CHECK(CONTACT(1) == EIO && vsp.calls == 3 && !version && released && acks == 1);
	restored();
	vsp.response = LOST_REPLY;
	CHECK(CONTACT(1) == ETIMEDOUT && vsp.calls == 2 && !version && released && acks == 1);
	restored();
	puts("PASS  signal failure, rejected properties and missing VSTOR completion");

	/* Both normal detach and rollback can lose the TORNDOWN reply. Never
	 * retry from the boot exchange or UNLOAD over host-owned rings. */
	for (i = 0; i < 3; ++i) {
		if (i == 1)
			vsp.response = REJECT_END;
		if (i == 2)
			media = MISS_READ;
		lose_teardown = true;
		CHECK(CONTACT(1) == EISCONN && !unloads && !frees && !released);
		CHECK(!probe_freed && probe_mapped == (i != 1));
		if (i == 2)
			CHECK(lost_read && probe.reads == 1 && children.probe.vaddr == probe.page);
		CHECK(!strcmp(control.trace, "GSSSSOCD") && !children.channel.ch_opened);
		CHECK(children.channel.ch_bufring_gpadl == control.handle && children.rings.vaddr == rings);
		CHECK(t.owner == &bus && bus.primary == &children.channel && !t.unloading);
		CHECK(vmbus_platform_stop(&platform) == EBUSY && (regs[0x83] & 1));
		lose_teardown = false;
		CHECK(!vms_children_detach(&children) && frees == 1 && released == control.handle);
		CHECK(!probe_mapped && probe_freed == (i != 1));
		CHECK(!strcmp(control.trace, "GSSSSOCDD"));
		CHECK(!vmbus_transport_disconnect(&bus) && unloads == 1);
		CHECK(!vmbus_platform_stop(&platform));
		restored();
	}
	puts("PASS  lost GPADL teardown retains rings, probe and transport until explicit cleanup");
	ignore_sint = 3;
	CHECK(CONTACT(1) == EISCONN && !t.owner && platform.transport == &t);
	CHECK(regs[0x92] == 0x40020 && (regs[0x83] & 1));
	CHECK(!vmbus_platform_stop(&platform));
	restored();
	puts("PASS  SINT2 polling feature, verified transitions and restore retry");

	bad_frame = 1;
	CHECK(CONTACT(1) == EISCONN && rx_error == EIO && !inner && acks == 1);
	restored();
	bad_frame = 2;
	CHECK(CONTACT(1) == EISCONN && !rx_error && inner == 4 && acks == 1);
	restored();
	bad_frame = 0;
	drop_connect = true;
	((struct vmbus_message *)t.msg.vaddr)[6].msg_type = 1;
	t.polls = 96;
	CHECK(CONTACT(1) == EISCONN && rx_error == ETIMEDOUT && acks == 1);
	CHECK(!requests && drained == 1 && unloads == 1);
	CHECK(rx_polls == 32 && rx_us == 32000 && rx_slots == (1U << 6));
	CHECK(((struct vmbus_message *)t.msg.vaddr)[6].msg_type == 1);
	((struct vmbus_message *)t.msg.vaddr)[6].msg_type = 0;
	restored();
	t.polls = 8;
	tick_step = 0;
	CHECK(CONTACT(1) == EISCONN && rx_error == ETIMEDOUT && rx_polls == 8 && !rx_us);
	restored();
	drop_connect = false;
	puts("PASS  malformed and unexpected replies, slot isolation and bounded timeouts");

	bad_frame = 3;
	CHECK(CONTACT(1) == EISCONN && t.owner == &bus && t.unloading && !reply);
	CHECK(!acks && unloads == 1);
	bad_frame = 0;
	reply = 17;
	CHECK(!vmbus_transport_disconnect(&bus) && unloads == 1);
	CHECK(!vmbus_platform_stop(&platform));
	restored();
	lose_ack = true;
	media = NATIVE_PAIR;
	CHECK(CONTACT(1) == EISCONN && t.owner == &bus && t.unloading && platform.transport == &t);
	CHECK(probe.reads == 2 && !children.sampled[0].blocks && !children.sampled[1].blocks);
	CHECK(!acks && unloads == 1);
	CHECK(vmbus_platform_stop(&platform) == EBUSY && (regs[0x83] & 1));
	lose_ack = false;
	CHECK(!vmbus_transport_disconnect(&bus) && unloads == 1);
	fail_restore = true;
	CHECK(vmbus_platform_stop(&platform) == EISCONN && platform.transport == &t);
	fail_restore = false;
	CHECK(!vmbus_platform_stop(&platform));
	restored();
	puts("PASS  retained state on lost ACK and failed restore, no duplicate UNLOAD");
	return (EXIT_SUCCESS);
}
