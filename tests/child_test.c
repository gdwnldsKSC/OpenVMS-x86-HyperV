/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/* Simulated Hyper-V at the hypercall boundary. Exercise the production
 * offer scan, per-frame GPADL, channel open, waits and VSTOR client. */
#include "disk_peer.h"
#include "vms_children.h"

#ifndef VMBUS_PRIVATE_ISR
#error Process-private controller test only
#endif

enum scenario {
	NORMAL, EMPTY, FULL, MULTIPLE, REPEATED_ID, REPEATED_DEVICE, NO_MEMORY,
	CONTACT_TIMEOUT, RETAIN_RINGS, RETAIN_PROBE
};

static struct {
	struct vmbus_transport *t;
	struct peer control;
	struct storage_peer storage;
	struct lun_peer lun;
	struct disk_peer disk;
	struct {
		bool armed, trailing;
		unsigned mask, index;
		enum disk_command phase;
		enum disk_reply report;
	} scan;
	bool probing, opened, retained;
	uint32_t released;
	uint64_t last_request;
	enum scenario scenario;
	unsigned allocations, frees, contacts, unloads, extra;
	uint64_t page[6][FRAME / 8];
	uint64_t frames[128];
	uint64_t rings[128 * FRAME / 8];
} host;

static bool
scan_complete(void)
{
#ifdef HV_BOOT_DIAG
	if (host.lun.reads != 7)
		return (false);
#endif
	/* Fourteen eligible drives, one usable page 83 and thirteen fallbacks. */
	return (host.lun.reports == 2 && host.lun.inquiries == (host.lun.sparse ? 15 : 128) &&
	    host.lun.vpd == 27 &&
	    host.lun.ready == 16 && host.lun.senses == 2 &&
	    host.lun.capacities == 11 && host.lun.wide == 8 && host.lun.next == LUN_INQUIRY);
}

int
hyperv_dma_alloc(struct hyperv_dma *dma, uint32_t bytes)
{
	unsigned i;

	CHECK(host.control.offer == 4 && !host.control.reply);
	if (bytes == FRAME) {
		CHECK(!dma->vaddr && !host.probing && host.t->owner->primary->ch_opened);
		host.probing = true;
		host.lun.pfn = base_pfn + 1024;
		dma->vaddr = host.lun.page;
		dma->paddr = host.lun.pfn * FRAME;
		dma->size = bytes;
		dma->pages = &host.lun.pfn;
		dma->page_count = 1;
		return (0);
	}
	if (bytes == sizeof(host.disk.data)) {
		CHECK(!host.probing && scan_complete());
		CHECK(host.t->owner->primary->ch_opened && !host.frees);
		host.last_request = host.storage.last_id;
		disk_map(&host.disk, dma);
		return (0);
	}
	CHECK(!dma->vaddr && bytes == sizeof(host.rings) && !host.allocations);
	if (host.scenario == NO_MEMORY)
		return (ENOMEM);
	for (i = 0; i < 128; i++)
		host.frames[i] = base_pfn + 128 + i * 3;
	dma->vaddr = host.rings;
	dma->paddr = host.frames[0] * FRAME;
	dma->size = bytes;
	dma->page_count = 128;
	dma->pages = host.frames;
	host.control.pfns = host.frames;
	host.allocations++;
	return (hyperv_dma_rings(dma, 64 * FRAME, &host.storage.rings));
}

void
hyperv_dma_free(struct hyperv_dma *dma)
{
	if (dma->vaddr == host.disk.data) {
		CHECK(host.disk.mapped && !host.t->owner->primary && host.frees == 1);
		host.disk.mapped = false;
		memset(dma, 0, sizeof(*dma));
		return;
	}
	if (dma->vaddr == host.lun.page) {
		CHECK(host.probing && !host.unloads);
		if (host.lun.fail_io)
			CHECK(!host.t->owner->primary && host.frees == 1);
		else
			CHECK(scan_complete());
		host.probing = false;
		memset(dma, 0, sizeof(*dma));
		return;
	}
	CHECK(dma->vaddr == host.rings && !host.t->owner->primary);
	CHECK(host.allocations == 1 && !host.frees && !host.unloads);
	CHECK(!host.control.reply);
	host.frees++;
	memset(dma, 0, sizeof(*dma));
}

static struct vmbus_message *
slot(void)
{
	return ((struct vmbus_message *)host.page[0] + 2);
}

static void
response(unsigned type)
{
	struct vmbus_message *msg = slot();

	CHECK(!msg->msg_type);
	memset(msg, 0, sizeof(*msg));
	msg->msg_type = 1;
	msg->msg_dsize = type == 15 ? 16 : 8;
	put(msg->msg_data, type);
	if (type == 15)
		msg->msg_data[8] = 1;
}

static void
poll_peer(void *arg)
{
	struct vmbus_message msg = { 0 };
	struct peer *ctl = &host.control;
	int error;

	if (!ctl->reply)
		return;
	CHECK(!slot()->msg_type);
	if (host.scenario == FULL) {
		/* All nonzero channel IDs, then DONE in the last valid slot. */
		unsigned id = ++ctl->offer;

		msg.msg_type = 1;
		if (id < 2048) {
			msg.msg_dsize = 196;
			put(msg.msg_data, 1);
			put(msg.msg_data + 24, id);
			put(msg.msg_data + 184, id);
		} else {
			ctl->reply = 0;
			msg.msg_dsize = 8;
			put(msg.msg_data, 4);
		}
		*slot() = msg;
		return;
	}
	error = receive_message(ctl, &msg);
	if (error == ETIMEDOUT)
		return;
	CHECK(!error);
	if (word(msg.msg_data) == 12 && word(msg.msg_data + 8) == ctl->handle) {
		CHECK(!host.opened);
		host.released = ctl->handle;
		host.retained = false;
	}
	if (word(msg.msg_data) == 6 && !word(msg.msg_data + 16)) {
		/* Every successful OPEN requires a fresh VSTOR handshake.
		 * Preserve the wire transaction sequence and the DMA mapping. */
		CHECK(!host.opened);
		host.opened = true;
		host.storage.calls = host.storage.queries = host.storage.accepted = 0;
		host.storage.next = 7;
	}
	if (word(msg.msg_data) == 4 && !host.extra &&
	    (host.scenario == MULTIPLE || host.scenario == REPEATED_ID ||
	    host.scenario == REPEATED_DEVICE)) {
		/* A second SCSI offer after the selected primary, before DONE. */
		host.extra++;
		ctl->offer = 3;
		ctl->reply = 1;
		msg.msg_dsize = 196;
		put(msg.msg_data, 1);
		memcpy(msg.msg_data + 8, &storage, 16);
		msg.msg_data[24] = host.scenario == REPEATED_DEVICE ? 0x5a : 0x5b;
		put(msg.msg_data + 184, host.scenario == REPEATED_ID ? RELID - 1 : RELID + 1);
		put(msg.msg_data + 192, 0x124);
	}
	*slot() = msg;
}

/* Raise only the selected channel's event bit. The controller test
 * controls when the interrupt arrives, including coalesced events. */
void
child_notify(unsigned op)
{
	volatile uint32_t *flags = host.t->event.vaddr;

	CHECK(host.t->owner->event_id == RELID);
	disk_notify(&host.storage, op);
	flags += VMBUS_SINT_MESSAGE * VMBUS_EVTFLAGS_SIZE / sizeof(*flags);
	flags[RELID / 32] |= 1U << (RELID % 32);
}

/* No interrupt here. The synchronous waiter must notice the additional
 * packet ahead of its completion, even with only one signal. */
void
child_during_io(unsigned op)
{
	CHECK(host.disk.mapped && !host.disk.notify && (op == 11 || op == 2));
	host.disk.notify = op;
}

void
child_identity(unsigned lun, uint8_t naa, uint8_t serial, uint8_t port)
{
	struct lun_identity id = { naa, serial, port };

	CHECK(host.disk.mapped && !host.scan.armed && lun < 2);
	host.disk.identity[lun] = id;
}

void
child_bad_page(void)
{
	CHECK(host.disk.mapped && !host.scan.armed && host.disk.identity[0].naa);
	host.disk.identity[0].truncated = true;
}

void
child_inventory(unsigned mask, enum disk_reply report)
{
	CHECK(host.disk.mapped && !host.probing && !host.scan.armed && mask <= 3);
	host.scan.mask = mask;
	host.scan.index = 0;
	host.scan.phase = PEER_REPORT;
	host.scan.report = report;
	host.scan.armed = true;
}

void
child_trailing_completion(void)
{
	CHECK(host.scan.armed && !host.scan.trailing);
	host.scan.trailing = true;
}

void
child_scanned(void)
{
	CHECK(host.scan.armed && !host.scan.trailing && host.scan.index == 128);
	CHECK(host.scan.phase == PEER_REPORT);
	CHECK(!host.disk.calls && !host.disk.count && !host.disk.notify);
	host.scan.armed = false;
}

/* Runtime probes use the first frame of the existing I/O mapping.
 * Explicit QIO expectations take precedence between probe batches. */
static void
inventory_step(void)
{
	struct disk_request *req = &host.disk.request[0];
	unsigned index = host.scan.index;
	bool present = index < 2 && (host.scan.mask & (1U << index));

	CHECK(index < 128 && !host.disk.count && !host.disk.calls && !host.disk.notify);
	memset(req, 0, sizeof(*req));
	req->command = host.scan.phase;
	req->target = index / 64;
	req->lun = index % 64;
	req->blocks = present ? 4096 : 0;
	req->sector = 512;
	req->reply = DISK_OK;
	if (req->command == PEER_REPORT && index == 0) {
		req->listed = host.scan.mask;
		req->reply = host.scan.report;
	} else if (req->command == PEER_RC10)
		req->lba = req->blocks - 1;
	host.disk.count = 1;
	disk_step(&host.storage, &host.disk, &host.control);
	CHECK(host.disk.calls == 1);
	host.disk.count = host.disk.calls = 0;
	if (req->command == PEER_REPORT) {
		if (index == 64) {
			/* Target one has become empty since the boot scan. */
			host.scan.index = 128;
			if (host.scan.trailing) {
				/* A second completion shares the final REPORT LUNS edge. */
				disk_notify(&host.storage, 1);
				host.scan.trailing = false;
			}
			return;
		}
		CHECK(index == 0);
	} else if (present && req->command == PEER_INQUIRY) {
		host.scan.phase = PEER_DEVICE_ID;
		return;
	} else if (req->command == PEER_DEVICE_ID && !host.disk.identity[index].truncated) {
		host.scan.phase = host.disk.identity[index].naa ? PEER_TUR : PEER_SERIAL;
		return;
	} else if (req->command == PEER_SERIAL) {
		host.scan.phase = PEER_TUR;
		return;
	} else if (req->command == PEER_TUR) {
		host.scan.phase = PEER_RC10;
		return;
	} else
		index++;

	/* A bad report must probe every slot on this target, even if
	 * the first entry looked plausible. Otherwise expect only listed LUNs. */
	if (host.scan.report == DISK_OK) {
		while (index < 2 && !(host.scan.mask & (1U << index)))
			index++;
		if (index >= 2)
			index = 64;
	}
	host.scan.index = index;
	host.scan.phase = index == 64 ? PEER_REPORT : PEER_INQUIRY;
}

/* A failed CLOSE leaves both the ring and the command data exposed to
 * the host. Check our marks until a matching disconnect is returned. */
#define RETAINED_MARK 0x5a5a5a5a5a5a5a5aULL
static void
check_retained(void)
{
	if (host.retained)
		CHECK(host.rings[FRAME / 8] == RETAINED_MARK && host.disk.data[0][0] == RETAINED_MARK);
}

static uint64_t
hypercall(void *arg, uint64_t code, uint64_t input)
{
	struct hypercall_postmsg_in *post = (void *)host.page[5];
	uint8_t *p = post->hc_data;

	CHECK(input == host.t->input.paddr);
	check_retained();
	if (code == HYPERCALL_SIGNAL_EVENT) {
		CHECK(word((uint8_t *)post) == 0x123 && host.opened && !host.frees);
		if (host.disk.mapped) {
			/* The same pages back the peer's RX view across opens.
			 * Observe the request even if we return a stale reply. */
			uint64_t header[2];

			CHECK(!vmbus_rxbr_peek(&host.storage.rx, header, sizeof(header)));
			CHECK(header[1] > host.last_request);
			host.last_request = header[1];
		}
		if (host.storage.next)
			CHECK(host_step(&host.storage) == 0);
		else if (host.probing)
			CHECK(lun_step(&host.storage, &host.lun) == 0);
		else if (host.scan.armed && !host.disk.count)
			inventory_step();
		else
			disk_step(&host.storage, &host.disk, &host.control);
		return (0);
	}
	CHECK(code == HYPERCALL_POST_MESSAGE && post->hc_connid == 1);
	switch (word(p)) {
	case 14:
		CHECK(++host.contacts == 1);
		if (host.scenario != CONTACT_TIMEOUT)
			response(15);
		break;
	case 16:
		CHECK(!host.control.reply);
		CHECK(!host.probing && !host.disk.mapped);
		CHECK(host.allocations == host.frees && ++host.unloads == 1);
		if (host.scenario != CONTACT_TIMEOUT)
			response(17);
		break;
	default:
		if (word(p) == 3)
			CHECK(!host.control.offer);
		if (word(p) == 8 && host.control.handle) {
			/* Only a matching disconnect frees the old mapping. */
			CHECK(host.disk.mapped && host.released == host.control.handle);
			CHECK(word(p + 12) != host.control.handle);
			CHECK(!host.rings[0] && !host.rings[64 * FRAME / 8] && !host.rings[FRAME / 8]);
		}
		if (post_message(&host.control, p, post->hc_dsize))
			return (5);
		if (word(p) == 7)
			host.opened = false;
		if (word(p) == 3 && host.scenario == EMPTY)
			host.control.offer = 3;
	}
	return (0);
}

static void
prepare(struct vmbus_transport *t, enum scenario scenario)
{
	struct hyperv_dma *pages[] = {
		&t->msg, &t->event, &t->shared, &t->mnf1, &t->mnf2, &t->input
	};
	unsigned i;

	CHECK(!host.t && !t->owner);
	memset(&host, 0, sizeof(host));
	host.t = t;
	host.scenario = scenario;
	vmbus_rxbr_init(&host.storage.rx);
	vmbus_txbr_init(&host.storage.tx);
	host.storage.target = 0x0600;
	host.control.tx_pages = 64;
	host.control.pages = 128;
	if (scenario == RETAIN_PROBE) {
		host.lun.fail_io = true;
		host.control.fault = WRONG_DISCONNECT;
	}
	if (scenario == RETAIN_RINGS) {
		host.storage.response = REJECT_END;
		host.control.fault = WRONG_DISCONNECT;
	}
	for (i = 0; i < 6; i++) {
		pages[i]->vaddr = host.page[i];
		pages[i]->paddr = (base_pfn + i) * FRAME;
		pages[i]->size = FRAME;
	}
	t->arg = &host;
	t->hypercall = hypercall;
	t->eom = poll_peer;
	t->poll = poll_peer;
	t->polls = 8;
}

/* The controller drives four attempts through its registered callbacks. */
void
child_test_start(struct vmbus_transport *t, unsigned attempt, bool sparse)
{
	prepare(t, attempt == 1 ? CONTACT_TIMEOUT : attempt == 2 ? RETAIN_RINGS :
	    attempt == 3 ? RETAIN_PROBE : NORMAL);
	host.lun.sparse = sparse && attempt == 4;
}

void
child_test_stop(struct vmbus_transport *t)
{
	CHECK(t == host.t && !t->owner && host.unloads == 1);
	CHECK(host.allocations == host.frees);
	if (host.scenario == RETAIN_RINGS || host.scenario == RETAIN_PROBE)
		CHECK(strcmp(host.control.trace, "QGSSSSOCDD") == 0);
	vmbus_rxbr_deinit(&host.storage.rx);
	vmbus_txbr_deinit(&host.storage.tx);
	t->arg = NULL;
	t->hypercall = NULL;
	t->poll = t->eom = NULL;
	host.t = NULL;
}

void
child_test_stage(unsigned attempt)
{
	struct vmbus_softc *bus = host.t->owner;

	CHECK(bus && host.contacts == 1 && !host.frees);
	if (attempt == 1) {
		CHECK(host.unloads == 1 && host.t->unloading && !host.allocations);
		response(17);	/* delayed UNLOAD_RESPONSE */
		return;
	}
	CHECK(!host.unloads && host.allocations == 1 && bus->primary);
	CHECK(host.storage.accepted == 0x0600 && host.storage.calls == 5);
	if (attempt == 2 || attempt == 3) {
		if (attempt == 3)
			CHECK(host.probing && host.lun.reports == 1 && host.lun.inquiries == 2 &&
			    host.lun.capacities == 1);
		CHECK(!bus->primary->ch_opened && bus->primary->ch_bufring_gpadl);
		CHECK(strcmp(host.control.trace, "QGSSSSOCD") == 0);
		host.control.fault = OK;
	} else {
		CHECK(!host.probing && scan_complete());
		CHECK(host.disk.mapped);
		CHECK(bus->primary->ch_opened && bus->event_id == RELID);
		CHECK(strcmp(host.control.trace, "QGSSSSO") == 0);
	}
}

void
child_retry(enum fault fault, enum response response, unsigned limit)
{
	CHECK(host.disk.mapped && !host.probing && !host.control.reply);
	host.control.fault = fault;
	host.storage.response = response;
	host.storage.limit = limit;
}

void
child_trace(const char *expected)
{
	check_retained();
	CHECK(host.contacts == 1 && !host.unloads && host.allocations == 1 && !host.frees);
	CHECK(host.disk.mapped && !host.control.reply);
	CHECK(!strcmp(host.control.trace, expected));
}

/* Set up a bounded piece of writable media. A zero length restores the
 * generated read pattern. None of these requests reaches a real disk. */
uint8_t *
disk_image(uint64_t first, uint32_t bytes)
{
	CHECK(host.disk.mapped && !host.disk.count && bytes <= sizeof(host.disk.image));
	host.disk.cached = false;
	host.disk.first = first;
	host.disk.bytes = bytes;
	return (host.disk.image);
}

/* Return the stable view. Ordinary writes initially change only the
 * volatile image. A successful sync commits this LUN's entire window. */
const uint8_t *
disk_cache(unsigned target, unsigned lun, uint32_t bytes)
{
	memset(disk_image(0, bytes), 0, bytes);
	memset(host.disk.stable, 0, bytes);
	host.disk.cache_target = target;
	host.disk.cache_lun = lun;
	host.disk.cached = true;
	return (host.disk.stable);
}

static struct disk_request *
next_command(unsigned target, unsigned lun, enum disk_command command, enum disk_reply reply)
{
	struct disk_request *req;

	CHECK(host.disk.mapped && !host.disk.calls && host.control.fault == OK);
	CHECK(host.disk.count < sizeof(host.disk.request) / sizeof(host.disk.request[0]));
	req = &host.disk.request[host.disk.count++];
	memset(req, 0, sizeof(*req));
	req->target = target;
	req->lun = lun;
	req->command = command;
	req->reply = reply;
	return (req);
}

void
child_stale_report(void)
{
	next_command(0, 0, PEER_REPORT, DISK_STALE);
}

void
disk_expect_reset(unsigned target, unsigned lun, enum disk_reply reply)
{
	CHECK(reply == DISK_OK || reply == DISK_UNSUPPORTED);
	next_command(target, lun, PEER_RESET, reply);
}

void
disk_expect_flush(unsigned target, unsigned lun, enum disk_reply reply)
{
	next_command(target, lun, PEER_FLUSH, reply);
}

void
disk_expect_tur(unsigned target, unsigned lun, enum disk_reply reply)
{
	next_command(target, lun, PEER_TUR, reply);
}

void
disk_expect_sense(unsigned target, unsigned lun, enum disk_reply reply)
{
	next_command(target, lun, PEER_SENSE, reply);
}

void
disk_expect_capacity(unsigned target, unsigned lun, uint64_t blocks, unsigned sector,
    enum disk_reply reply)
{
	struct disk_request *req;

	CHECK(blocks || reply != DISK_OK);
	req = next_command(target, lun, PEER_RC10, reply);
	req->sector = sector;
	if (blocks > UINT32_MAX) {
		req->reply = DISK_OK;
		req->lba = UINT32_MAX;
		req = next_command(target, lun, PEER_RC16, reply);
		req->sector = sector;
	}
	req->lba = blocks ? blocks - 1 : 0;
	/* On these two 512-byte disks, successful PACKACK geometry checks
	 * always require one more command to confirm the recorded identity. */
	if (!target && lun < 2 && reply == DISK_OK)
		next_command(target, lun, host.disk.identity[lun].naa ?
		    PEER_DEVICE_ID : PEER_SERIAL, DISK_OK);
}

void
disk_expect(unsigned target, unsigned lun, bool writing, uint64_t first,
    uint32_t blocks, enum disk_reply reply)
{
	uint64_t capacity;
	uint32_t sector, limit;

	if (target == 0 && (lun == 0 || lun == 1)) {
		sector = 512;
		capacity = 4096;
	} else if (target == 0 && (lun == 4 || lun == 7)) {
		CHECK(!writing);
		sector = 2048;
		capacity = 2048;
	} else if (target == 0 && (lun == 8 || lun == 13)) {
		sector = 512;
		capacity = lun == 8 ? 0x100001234ULL : 0x100000000ULL;
	} else if (target == 0 && (lun == 10 || lun == 14)) {
		sector = 4096;
		capacity = lun == 10 ? 0x100000044ULL : 0x0100000000000100ULL;
	} else {
		CHECK(target == 1 && lun == 63);
		sector = 4096;
		capacity = 0x30000000;
	}
	CHECK(blocks && first < capacity && blocks <= capacity - first);
	limit = host.storage.limit;
	if (!limit || limit > 128 * 1024)
		limit = 128 * 1024;
	limit /= sector;
	CHECK(limit);
	while (blocks) {
		struct disk_request *req = next_command(target, lun, PEER_RW,
		    blocks > limit ? DISK_OK : reply);

		req->sector = sector;
		req->lba = first;
		req->writing = writing;
		req->blocks = blocks > limit ? limit : blocks;
		first += req->blocks;
		blocks -= req->blocks;
	}
}

void
disk_expect_fua(unsigned target, unsigned lun, bool writing, uint64_t first,
    uint32_t blocks, enum disk_reply reply)
{
	unsigned n = host.disk.count;

	disk_expect(target, lun, writing, first, blocks, reply);
	while (n < host.disk.count)
		host.disk.request[n++].fua = true;
}

void
disk_done(unsigned calls)
{
	/* Include the extra PACKACK probe in the peer's wire count. */
	if (host.disk.count && (host.disk.request[host.disk.count - 1].command == PEER_DEVICE_ID ||
	    host.disk.request[host.disk.count - 1].command == PEER_SERIAL))
		calls++;
	CHECK(host.disk.calls == calls && host.disk.count == calls && !host.control.reply);
	CHECK(!host.disk.notify);
	if (host.storage.calls) {
		CHECK(vmbus_rxbr_empty(&host.storage.rx));
		CHECK(vmbus_txbr_empty(&host.storage.tx));
	}
	if (host.control.fault == FAIL_CLOSE) {
		struct vmbus_channel *ch = host.t->owner->primary;

		CHECK(ch && ch->ch_opened && ch->ch_bufring_gpadl == host.control.handle);
		CHECK(host.disk.mapped && !host.frees && !host.unloads);
		CHECK(strchr(host.control.trace, 'C'));
		check_retained();
		host.rings[FRAME / 8] = host.disk.data[0][0] = RETAINED_MARK;
		host.retained = true;
	}
	host.disk.calls = host.disk.count = 0;
}

static void
exercise(enum scenario scenario, enum fault fault, int expected)
{
	static struct vms_children children;
	struct vmbus_inventory *inv = &children.devices;
	struct vmbus_transport t = { 0 };
	struct vmbus_softc bus = { 0 };

	prepare(&t, scenario);
	host.control.fault = fault;
	CHECK(vmbus_transport_connect(&bus, &t) == 0);
	CHECK(vms_children_attach(&children, &t) == expected);
	if (scenario == NO_MEMORY || fault == NEGATIVE_OPEN) {
		CHECK(inv->complete && !children.attached && bus.primary);
		CHECK(host.allocations == (fault == NEGATIVE_OPEN));
	} else if (expected) {
		CHECK(!inv->complete && !inv->count && !children.attached);
		CHECK(!host.allocations && !bus.primary && !bus.event_id);
		CHECK(strcmp(host.control.trace, "Q") == 0);
	} else if (scenario == FULL) {
		CHECK(inv->complete && inv->count == 2047 && !inv->subchannels);
		CHECK(inv->child[2046].id == 2047 && !children.attached && !host.allocations);
	} else if (scenario == EMPTY || fault == NO_PRIMARY) {
		CHECK(inv->complete && inv->count == (scenario == EMPTY ? 0 : 2));
		CHECK(!children.attached && !host.allocations && !bus.primary);
		CHECK(vms_children_attach(&children, &t) == EBUSY);
	} else {
		struct storvsc_softc *stor = &children.storage;
		struct vmbus_channel again = { 0 };

		CHECK(inv->complete && inv->count == 3 && inv->subchannels == 1);
		CHECK(inv->child[0].id == RELID - 2 && inv->child[1].id == RELID);
		CHECK(inv->child[2].id == RELID + 1 && inv->child[2].instance.hv_guid[0] == 0x5b);
		CHECK(children.attached == &inv->child[1]);
		CHECK(!memcmp(&children.attached->type, &storage, sizeof(storage)));
		CHECK(stor->hs_chan == bus.primary && stor->hs_wait_arg == bus.primary);
		CHECK(stor->hs_wait == vmbus_transport_wait && bus.event_id == RELID);
		CHECK(stor->vmstor_proto_version == 0x0600 && stor->hs_props.port == 42);
		CHECK(vms_children_attach(&children, &t) == EBUSY);
		CHECK(vmbus_scan(&bus, &storage, &again) == EBUSY);
		CHECK(!strcmp(host.control.trace, "QGSSSSO"));
		host.control.fault = FAIL_CLOSE;
		CHECK(vms_children_detach(&children) == EISCONN);
		CHECK(!children.attached && children.channel.ch_opened && !host.frees);
		CHECK(vmbus_transport_disconnect(&bus) == EBUSY);
		host.control.fault = OK;
	}
	CHECK(!vms_children_detach(&children) && !vms_children_detach(&children));
	CHECK(!inv->complete && !inv->count && !bus.primary && !bus.event_id);
	CHECK(!children.rings.vaddr && !children.storage.hs_chan);
	CHECK(!vmbus_transport_disconnect(&bus));
	child_test_stop(&t);
}

void
test_vmbus_children(void)
{
	exercise(EMPTY, OK, 0);
	exercise(FULL, OK, 0);
	exercise(NORMAL, NO_PRIMARY, 0);
	exercise(NORMAL, SCAN_TIMEOUT, ETIMEDOUT);
	exercise(NORMAL, SHORT_OFFER, EIO);
	exercise(NORMAL, BAD_ID, EINVAL);
	exercise(REPEATED_ID, OK, EIO);
	exercise(REPEATED_DEVICE, OK, EIO);
	puts("PASS  empty and full inventories, unsupported children, duplicate and incomplete offers");
	exercise(NO_MEMORY, OK, ENOMEM);
	exercise(NORMAL, NEGATIVE_OPEN, ENXIO);
	exercise(MULTIPLE, OK, 0);
	puts("PASS  primary inventory, 128-frame StorVSC attach, VSTOR fallback and close retry");
}
