/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 *
 * Simulate the storage service on the far ends of the two VMBus rings.
 * Check the bytes independently of the driver's packet and version table.
 */
#include "channel_peer.h"
#include "storvsc.h"
#include "hyperv_busdma.h"

enum response {
	ACCEPT, TEST_SCSI, REJECT_BEGIN, REJECT_PROPERTIES, REJECT_END, BAD_OPERATION,
	BAD_TYPE, BAD_LENGTH, TRUNCATED, STALE_ID, HIGH_ID, LOST_REPLY,
	LOST_TEARDOWN, OPEN_FAILURE
};

struct storage_peer {
	struct vmbus_rxbr rx;
	struct vmbus_txbr tx;
	struct vmbus_chan_br rings;
	enum response response;
	unsigned target, queries, accepted, next, calls;
	uint64_t last_id;
};

static int
host_step(void *arg)
{
	static const unsigned versions[] = { 0x0602, 0x0600, 0x0501, 0x0402, 0x0200 };
	struct storage_peer *host = arg;
	uint8_t packet[80];
	struct iovec iov;
	boolean_t signal;
	uint64_t id, previous;
	unsigned length, op, status, i;

	if (host->calls++ == 0) {
		struct vmbus_chan_br *rings = &host->rings;

		vmbus_rxbr_setup(&host->rx, rings->cbr, rings->cbr_txsz);
		vmbus_txbr_setup(&host->tx, (uint8_t *)rings->cbr + rings->cbr_txsz,
		    rings->cbr_rxsz);
	}

	/* Header plus 48 bytes up to and including the accepted version. */
	length = host->accepted >= 0x0501 ? 80 : 64;
	CHECK(vmbus_rxbr_available(&host->rx) == length + 8);
	CHECK(vmbus_rxbr_read(&host->rx, packet, length, 0, &signal) == 0);
	CHECK(word(packet) == 0x00020006);
	CHECK(word(packet + 4) == (0x00010000 | (length / 8)));
	previous = host->last_id;
	memcpy(&id, packet + 8, sizeof(id));
	CHECK(id != 0 && id != previous);
	host->last_id = id;
	op = word(packet + 16);
	CHECK(op == host->next && word(packet + 20) == 1);
	CHECK(word(packet + 24) == 0);
	for (i = op == 9 ? 32 : 28; i < length; ++i)
		CHECK(packet[i] == 0);

	/* Each request has exactly one completion. The channel header keeps
	 * its 64-bit transaction ID. Compose the reply in little-endian words. */
	put(packet, 0x0002000b);
	put(packet + 4, length / 8);
	status = 0;
	switch (op) {
	case 7: /* BEGININITIALIZATION */
		status = host->response == REJECT_BEGIN;
		host->next = 9;
		break;
	case 9: /* QUERYPROTOCOLVERSION, including the zero revision */
		CHECK(host->queries < sizeof(versions) / sizeof(versions[0]));
		CHECK(word(packet + 28) == versions[host->queries]);
		++host->queries;
		if (word(packet + 28) == host->target) {
			host->accepted = host->target;
			host->next = 10;
		} else {
			status = 1;
		}
		break;
	case 10: /* QUERYPROPERTIES */
		status = host->response == REJECT_PROPERTIES;
		put(packet + 28, 0x05020000); /* target 5, path 2 */
		put(packet + 32, 0x002a0003); /* port 42, three subchannels */
		put(packet + 36, host->accepted >= 0x0501 ? 1 : 0);
		put(packet + 40, 8 * 1024 * 1024);
		put(packet + 44, 0x76543210);
		put(packet + 48, 0xfedcba98);
		host->next = 8;
		break;
	case 8: /* ENDINITIALIZATION */
		status = host->response == REJECT_END ||
		    host->response == LOST_TEARDOWN;
		host->next = 0;
		break;
	default:
		CHECK(0);
		return EIO;
	}

	put(packet + 16, 1); /* COMPLETEIO */
	put(packet + 20, 0);
	put(packet + 24, status);
	if (op == 9) {
		switch (host->response) {
		case BAD_OPERATION:
			put(packet + 16, 9);
			break;
		case BAD_TYPE:
			put(packet, 0x00020006);
			break;
		case BAD_LENGTH:
			put(packet + 4, length / 8 - 1);
			break;
		case TRUNCATED:
			length -= 8; /* Header still claims the original length. */
			break;
		case STALE_ID:
			memcpy(packet + 8, &previous, sizeof(previous));
			break;
		case HIGH_ID:
			packet[15] ^= 0x80;
			break;
		case LOST_REPLY:
			return ETIMEDOUT;
		default:
			break;
		}
	}

	iov.iov_base = (char *)packet;
	iov.iov_len = length;
	CHECK(vmbus_txbr_write(&host->tx, &iov, 1, &signal) == 0 && signal);
	return 0;
}

/* The storage service sees only the packet and its own guest frame map. */
enum io_reply {
	GOOD_IO, SHORT_IO, SHORT_ADDITIONAL, LARGE_DISK, ZERO_SIZE, SENSE,
	NO_LUN, BUSY_IO, VSTOR_ERROR, OVERRUN, BAD_SENSE, BAD_SRB, OLD_IO, NO_IO
};

enum { FRAMES = 33, OFFSET = FRAME - 3, MAX_READ = 128 * 1024 };

struct scsi_peer {
	struct storage_peer *host;
	uint8_t *frames;
	uint64_t pages[FRAMES];
	const uint8_t *cdb;
	unsigned lun, length;
	enum io_reply reply;
};

/* Scatter the payload by frame number, including split INQUIRY fields. */
static void
scatter(struct scsi_peer *disk, const uint8_t *packet, const uint8_t *data,
    unsigned length)
{
	unsigned offset = word(packet + 28), index, chunk, i;
	uint64_t pfn;

	for (i = 0; length != 0; i++) {
		memcpy(&pfn, packet + 32 + 8 * i, sizeof(pfn));
		for (index = 0; index < FRAMES && disk->pages[index] != pfn; index++)
			;
		CHECK(index < FRAMES);
		chunk = FRAME - offset;
		if (chunk > length)
			chunk = length;
		memcpy(disk->frames + index * FRAME + offset, data, chunk);
		offset = 0;
		data += chunk;
		length -= chunk;
	}
}

static int
scsi_step(void *arg)
{
	static uint8_t data[MAX_READ];
	struct scsi_peer *disk = arg;
	struct storage_peer *host = disk->host;
	unsigned modern = host->accepted >= 0x0501, size = modern ? 64 : 48;
	uint8_t packet[32 + 8 * FRAMES + 64], reply[80] = { 0 };
	unsigned i, hlen, count, cdb_len, actual = disk->length;
	const uint8_t *vstor, *cdb;
	uint64_t id, pfn;
	struct iovec iov;
	boolean_t signal;

	/* One GPA range followed by EXECUTESRB. No data in the ring. */
	count = (OFFSET + actual + FRAME - 1) / FRAME;
	CHECK(count <= FRAMES && actual <= MAX_READ);
	hlen = 32 + 8 * count;
	CHECK(vmbus_rxbr_available(&host->rx) == hlen + size + 8);
	CHECK(vmbus_rxbr_read(&host->rx, packet, hlen + size, 0, &signal) == 0);
	CHECK(word(packet) == (9 | ((hlen / 8) << 16)));
	CHECK(word(packet + 4) == (0x10000 | ((hlen + size) / 8)));
	memcpy(&id, packet + 8, sizeof(id));
	CHECK(id != 0 && id != host->last_id);
	CHECK(word(packet + 16) == 0 && word(packet + 20) == 1);
	CHECK(word(packet + 24) == actual && word(packet + 28) == OFFSET);
	for (i = 0; i < count; i++) {
		memcpy(&pfn, packet + 32 + 8 * i, sizeof(pfn));
		CHECK(pfn == disk->pages[i]);
	}

	vstor = packet + hlen;
	cdb = vstor + 28;
	cdb_len = disk->cdb[0] == 0x12 ? 6 : 10;
	CHECK(word(vstor) == 3 && word(vstor + 4) == 1 && word(vstor + 8) == 0);
	CHECK(word(vstor + 12) == size - 12);
	CHECK(word(vstor + 16) == (0x0005022a | (disk->lun << 24)));
	CHECK(vstor[20] == cdb_len && vstor[21] == (modern ? 20 : 18));
	CHECK(vstor[22] == 1 && vstor[23] == 0 && word(vstor + 24) == actual);
	CHECK(memcmp(cdb, disk->cdb, cdb_len) == 0);
	for (i = cdb_len; i < 20; i++)
		CHECK(cdb[i] == 0);
	if (modern) {
		CHECK(word(vstor + 48) == 0 && word(vstor + 52) == 0x48);
		CHECK(word(vstor + 56) == 60 && word(vstor + 60) == 0);
	}

	put(reply, 0x0002000b);
	put(reply + 4, (16 + size) / 8);
	if (disk->reply == OLD_IO)
		id = host->last_id;
	memcpy(reply + 8, &id, sizeof(id));
	host->last_id = id;
	put(reply + 16, 1);
	reply[28] = size - 12;
	reply[30] = 1;
	memset(data, 0, actual);
	switch (cdb[0]) {
	case 0x12:
		CHECK(actual == cdb[4] && actual >= 36);
		data[0] = disk->lun ? 5 : 0;
		data[1] = disk->lun ? 0x80 : 0;
		data[2] = disk->lun ? 0 : 6;
		data[4] = disk->reply == SHORT_ADDITIONAL ? 30 : 31;
		memcpy(data + 8, "Msft    ", 8);
		memcpy(data + 16, disk->lun ? "Virtual DVD-ROM " : "Virtual Disk    ", 16);
		memcpy(data + 32, "1.0 ", 4);
		actual = 36;
		break;
	case 0x25:
		CHECK(actual == 8);
		memcpy(data, disk->lun ? "\x00\x00\x03\xff\x00\x00\x08\x00" :
		    "\x89\xab\xcd\xef\x00\x00\x02\x00", 8);
		if (disk->reply == LARGE_DISK)
			memset(data, 0xff, 4);
		if (disk->reply == ZERO_SIZE)
			memset(data + 4, 0, 4);
		break;
	case 0x28:
		for (i = 0; i < actual; i++)
			data[i] = (uint8_t)(i + (i / FRAME));
		if (disk->lun)
			memcpy(data, "\001CD001\001", 7);
		break;
	default:
		CHECK(0);
	}

	switch (disk->reply) {
	case SHORT_IO:
		actual--;
		break;
	case SENSE:
	case BAD_SENSE:
		reply[30] = 0x84;
		reply[31] = 2;
		reply[37] = vstor[21] + (disk->reply == BAD_SENSE);
		reply[44] = 0x70;
		reply[46] = 2;
		reply[56] = 0x3a;
		actual = 0;
		break;
	case BUSY_IO:
	case NO_LUN:
		reply[30] = disk->reply == BUSY_IO ? 5 : 0x20;
		actual = 0;
		break;
	case VSTOR_ERROR:
		put(reply + 24, 0xc0000001);
		actual = 0;
		break;
	case BAD_SRB:
		reply[28]--;
		break;
	case NO_IO:
		return ETIMEDOUT;
	default:
		break;
	}
	scatter(disk, packet, data, actual);
	put(reply + 40, actual + (disk->reply == OVERRUN));
	iov.iov_base = (char *)reply;
	iov.iov_len = 16 + size;
	CHECK(vmbus_txbr_write(&host->tx, &iov, 1, &signal) == 0 && signal);
	return 0;
}

static void
exercise_scsi(struct storvsc_softc *sc, struct storage_peer *host,
    struct peer *control)
{
	static const uint8_t inquiry[6] = { 0x12, 0, 0, 0, 96, 0 };
	static const uint8_t short_inquiry[6] = { 0x12, 0, 0, 0, 36, 0 };
	static const uint8_t capacity[10] = { 0x25 };
	static const uint8_t read_disk[10] = {
	    0x28, 0, 0x12, 0x34, 0x56, 0x78, 0, 1, 0, 0 };
	static const uint8_t read_dvd[10] = { 0x28, 0, 0, 0, 0, 16, 0, 0, 1, 0 };
	struct storvsc_lun dev = { 42, 2, 5, 0 };
	struct storvsc_io io = { 0 };
	struct scsi_peer disk = { 0 };
	struct hyperv_segment segs[FRAMES];
	struct hyperv_dma dma = { 0 };
	uint64_t pages[FRAMES];
	uint8_t *allocation;
	unsigned i;
	uint64_t id;

	disk.host = host;
	allocation = malloc((FRAMES + 1) * FRAME);
	CHECK(allocation != NULL);
	disk.frames = (uint8_t *)(((uintptr_t)allocation + FRAME - 1) &
	    ~(uintptr_t)(FRAME - 1));
	for (i = 0; i < FRAMES; i++) {
		disk.pages[i] = ((uint64_t)1 << 34) + 7 * i;
		segs[i].ds_addr = disk.pages[i] * FRAME;
		segs[i].ds_len = FRAME;
	}
	CHECK(hyperv_dma_load(&dma, disk.frames, FRAMES * FRAME, segs,
	    FRAMES, pages, FRAMES) == 0);
	CHECK(hyperv_dma_io(&dma, OFFSET, MAX_READ, &io) == 0);
	CHECK(io.offset == OFFSET && io.page_count == FRAMES);
	sc->hs_wait = scsi_step;
	sc->hs_wait_arg = &disk;

	for (disk.lun = 0; disk.lun <= 1; disk.lun++) {
		dev.lun = disk.lun;
		disk.cdb = inquiry;
		disk.length = 96;
		disk.reply = SHORT_ADDITIONAL;
		CHECK(hv_storvsc_inquiry(sc, &dev, &io) == EIO);
		CHECK(dev.vendor[0] == 0 && dev.block_size == 0 && dev.blocks == 0);
		CHECK(hv_storvsc_read_10(sc, &dev, &io, 0, 1) == EINVAL);
		disk.reply = SHORT_IO;
		CHECK(hv_storvsc_inquiry(sc, &dev, &io) == EIO);
		disk.reply = GOOD_IO;
		disk.cdb = short_inquiry;
		disk.length = io.length = 36;
		CHECK(hv_storvsc_inquiry(sc, &dev, &io) == 0);
		CHECK(io.result.transferred == 36 && io.result.residual == 0);
		disk.cdb = inquiry;
		disk.length = 96;
		io.length = MAX_READ;
		CHECK(hv_storvsc_inquiry(sc, &dev, &io) == 0);
		CHECK(dev.type == (disk.lun ? 5 : 0) && dev.removable == disk.lun);
		CHECK(strcmp(dev.vendor, "Msft") == 0 && strcmp(dev.revision, "1.0") == 0);
		CHECK(strcmp(dev.product, disk.lun ? "Virtual DVD-ROM" : "Virtual Disk") == 0);
		CHECK(io.result.transferred == 36 && io.result.residual == 60);
		CHECK(hv_storvsc_read_10(sc, &dev, &io, 0, 1) == EINVAL);

		disk.cdb = capacity;
		disk.length = 8;
		disk.reply = SHORT_IO;
		CHECK(hv_storvsc_read_capacity(sc, &dev, &io) == EIO);
		CHECK(dev.blocks == 0 && dev.block_size == 0);
		disk.reply = ZERO_SIZE;
		CHECK(hv_storvsc_read_capacity(sc, &dev, &io) == EIO);
		disk.reply = LARGE_DISK;
		CHECK(hv_storvsc_read_capacity(sc, &dev, &io) == EOPNOTSUPP);
		CHECK(hv_storvsc_read_10(sc, &dev, &io, 0, 1) == EINVAL);
		disk.reply = GOOD_IO;
		CHECK(hv_storvsc_read_capacity(sc, &dev, &io) == 0);
		CHECK(dev.blocks == (disk.lun ? 1024 : 0x89abcdf0));
		CHECK(dev.block_size == (disk.lun ? 2048 : 512));

		if (disk.lun == 0) {
			/* A full, unaligned 128 KiB read spans all 33 frames. */
			disk.cdb = read_disk;
			disk.length = MAX_READ;
			memset(disk.frames, 0xa5, FRAMES * FRAME);
			CHECK(hv_storvsc_read_10(sc, &dev, &io, 0x12345678, 256) == 0);
			CHECK(io.result.transferred == MAX_READ && io.result.residual == 0);
			for (i = 0; i < MAX_READ; i++)
				CHECK(io.data[i] == (uint8_t)(i + (i / FRAME)));
			CHECK(io.data[-1] == 0xa5 && io.data[MAX_READ] == 0xa5);
		}
	}

	/* Refuse invalid CDBs, geometry, buffer limits and mappings locally. */
	id = sc->hs_xactid;
	CHECK(hv_storvsc_read_10(sc, &dev, &io, 0, 0) == EINVAL);
	CHECK(hv_storvsc_read_10(sc, &dev, &io, 0, 65536) == EINVAL);
	CHECK(hv_storvsc_read_10(sc, &dev, &io, 1023, 2) == EINVAL);
	CHECK(hv_storvsc_read_10(sc, &dev, &io, UINT32_MAX, 2) == EINVAL);
	CHECK(hv_storvsc_read_10(sc, &dev, &io, 0, 65) == EINVAL);
	io.length = 2047;
	CHECK(hv_storvsc_read_10(sc, &dev, &io, 16, 1) == EINVAL);
	io.length = MAX_READ;
	sc->hs_props.max_transfer_bytes = 1024;
	CHECK(hv_storvsc_read_10(sc, &dev, &io, 16, 1) == EINVAL);
	sc->hs_props.max_transfer_bytes = 8 * 1024 * 1024;
	io.page_count = 1;
	CHECK(hv_storvsc_read_10(sc, &dev, &io, 16, 1) == EINVAL);
	io.page_count = FRAMES;
	io.offset = FRAME;
	CHECK(hv_storvsc_read_10(sc, &dev, &io, 16, 1) == EINVAL);
	io.offset = OFFSET;
	pages[1] = disk.pages[0];
	CHECK(hv_storvsc_read_10(sc, &dev, &io, 16, 1) == EINVAL);
	pages[1] = UINT64_MAX;
	CHECK(hv_storvsc_read_10(sc, &dev, &io, 16, 1) == EINVAL);
	pages[1] = disk.pages[0] + 7;
	CHECK(sc->hs_xactid == id && vmbus_rxbr_empty(&host->rx));

	disk.lun = 1;
	disk.cdb = read_dvd;
	disk.length = 2048;
	disk.reply = VSTOR_ERROR;
	CHECK(hv_storvsc_read_10(sc, &dev, &io, 16, 1) == EIO);
	CHECK(io.result.vstor_status == 0xc0000001);
	disk.reply = BUSY_IO;
	CHECK(hv_storvsc_read_10(sc, &dev, &io, 16, 1) == EBUSY);
	disk.reply = NO_LUN;
	CHECK(hv_storvsc_read_10(sc, &dev, &io, 16, 1) == ENXIO);
	disk.reply = SHORT_IO;
	CHECK(hv_storvsc_read_10(sc, &dev, &io, 16, 1) == EIO);
	CHECK(io.result.transferred == 2047 && io.result.residual == 1);
	disk.reply = SENSE;
	CHECK(hv_storvsc_read_10(sc, &dev, &io, 16, 1) == EIO);
	CHECK(io.result.scsi_status == 2 && io.result.srb_status == 0x84);
	CHECK(io.result.sense_len == sc->sense_buffer_size && io.result.residual == 2048);
	CHECK(io.result.sense[2] == 2 && io.result.sense[12] == 0x3a);
	disk.reply = GOOD_IO;
	CHECK(hv_storvsc_read_10(sc, &dev, &io, 16, 1) == 0);
	CHECK(memcmp(io.data, "\001CD001\001", 7) == 0);
	CHECK(io.result.sense_len == 0 && io.result.sense[12] == 0);
	CHECK(io.result.transferred == 2048 && io.result.residual == 0);

	/* Use a different fatal completion for each negotiated version. */
	switch (host->accepted) {
	case 0x0602: disk.reply = OVERRUN; break;
	case 0x0600: disk.reply = NO_IO; break;
	case 0x0501: disk.reply = BAD_SRB; break;
	case 0x0402: disk.reply = OLD_IO; break;
	default: disk.reply = BAD_SENSE; break;
	}
	if (disk.reply == BAD_SRB) {
		puts("Injecting a channel close failure after a malformed SRB.");
		control->fault = FAIL_CLOSE;
		CHECK(hv_storvsc_read_10(sc, &dev, &io, 16, 1) == EISCONN);
		CHECK(sc->hs_chan->ch_opened && sc->hs_chan->ch_bufring_gpadl != 0);
		CHECK(hv_storvsc_read_10(sc, &dev, &io, 16, 1) == EINVAL);
		control->fault = OK;
		CHECK(vmbus_chan_close_direct(sc->hs_chan) == 0);
	} else {
		CHECK(hv_storvsc_read_10(sc, &dev, &io, 16, 1) ==
		    (disk.reply == NO_IO ? ETIMEDOUT : EIO));
	}
	CHECK(!sc->hs_chan->ch_opened && sc->hs_chan->ch_bufring_gpadl == 0);
	CHECK(sc->vmstor_proto_version == VMSTOR_INVALID_PROTOCOL_VERSION);
	CHECK(hv_storvsc_read_10(sc, &dev, &io, 16, 1) == EINVAL);
	free(allocation);
	sc->hs_wait = host_step;
	sc->hs_wait_arg = host;
}

static void
exercise(struct storvsc_softc *sc, unsigned version, unsigned queries,
    enum response response, int expected, unsigned calls)
{
	struct vmbus_softc bus = { 0 };
	struct vmbus_channel ch = { 0 };
	struct peer control = { 0 };
	struct storage_peer host = { 0 };
	const struct vmstor_chan_props *props = &sc->hs_props;
	int error;

	control.pages = 4;
	control.vp = VP;
	if (response == LOST_TEARDOWN)
		control.fault = WRONG_DISCONNECT;
	if (response == OPEN_FAILURE)
		control.fault = NEGATIVE_OPEN;
	bus.arg = &control;
	bus.post = post_message;
	bus.receive = receive_message;
	CHECK(vmbus_scan(&bus, &gStorVscDeviceType, &ch) == 0);
	ch.ch_vcpuid = VP;

	host.target = version;
	host.response = response;
	host.next = 7;
	host.rings.cbr = malloc(control.pages * FRAME);
	CHECK(host.rings.cbr != NULL);
	host.rings.cbr_paddr = base_pfn * FRAME;
	host.rings.cbr_txsz = TX_PAGES * FRAME;
	host.rings.cbr_rxsz = (control.pages - TX_PAGES) * FRAME;
	vmbus_rxbr_init(&host.rx);
	vmbus_txbr_init(&host.tx);

	sc->hs_chan = &ch;
	sc->hs_wait = host_step;
	sc->hs_wait_arg = &host;
	host.last_id = sc->hs_xactid;
	if (response == ACCEPT && version == 0x0602) {
		/* No GPADL or channel open for a wrong class or subchannel. */
		ch.ch_guid_type.hv_guid[0] ^= 1;
		CHECK(hv_storvsc_connect_vsp(sc, &host.rings) == EINVAL);
		ch.ch_guid_type = storage;
		ch.ch_subidx = 1;
		CHECK(hv_storvsc_connect_vsp(sc, &host.rings) == EINVAL);
		ch.ch_subidx = 0;
		CHECK(strcmp(control.trace, "Q") == 0 && host.calls == 0);
	}
	error = hv_storvsc_connect_vsp(sc, &host.rings);
	CHECK(error == expected && host.calls == calls && host.queries == queries);
	if (error == 0) {
		CHECK(host.next == 0 && host.accepted == version);
		CHECK(ch.ch_opened && strcmp(control.trace, "QGO") == 0);
		CHECK(vmbus_rxbr_empty(&ch.ch_rxbr) && vmbus_txbr_empty(&ch.ch_txbr));
		CHECK(hv_storvsc_connect_vsp(sc, &host.rings) == EBUSY);
		CHECK(sc->vmstor_proto_version == version);
		CHECK(sc->sense_buffer_size == (version >= 0x0501 ? 20 : 18));
		CHECK(sc->vmscsi_size_delta == (version >= 0x0501 ? 0 : 16));
		CHECK(props->max_transfer_bytes == 8 * 1024 * 1024);
		CHECK(props->path_id == 2 && props->target_id == 5 && props->port == 42);
		CHECK(props->max_channel_cnt == 3 && props->flags == (version >= 0x0501));
		CHECK((props->unique_id >> 32) == 0xfedcba98);
		CHECK((uint32_t)props->unique_id == 0x76543210);
		if (response == TEST_SCSI)
			exercise_scsi(sc, &host, &control);
		else
			CHECK(vmbus_chan_close_direct(&ch) == 0);
	} else {
		CHECK(sc->vmstor_proto_version == VMSTOR_INVALID_PROTOCOL_VERSION);
		CHECK(sc->sense_buffer_size == 0 && sc->vmscsi_size_delta == 0);
		CHECK(props->max_transfer_bytes == 0 && props->unique_id == 0);
		if (error == EISCONN) {
			CHECK(!ch.ch_opened && ch.ch_bufring_gpadl == control.handle);
			CHECK(vmbus_chan_free(&ch) == EBUSY);
			control.fault = OK;
			CHECK(vmbus_chan_close_direct(&ch) == 0);
		}
	}
	CHECK(!ch.ch_opened && ch.ch_bufring_gpadl == 0);
	CHECK(strcmp(control.trace, response == LOST_TEARDOWN ? "QGOCDD" :
	    response == TEST_SCSI && version == 0x0501 ? "QGOCCD" :
	    response == OPEN_FAILURE ? "QGOD" : "QGOCD") == 0);
	vmbus_txbr_deinit(&host.tx);
	vmbus_rxbr_deinit(&host.rx);
	CHECK(vmbus_chan_free(&ch) == 0);
	free(host.rings.cbr);
	sc->hs_chan = NULL;
	sc->hs_wait_arg = NULL;
}

int
main(void)
{
	struct storvsc_softc sc = { 0 };

	/* Reuse the same client to catch size or version leakage on reconnect. */
	sc.hs_xactid = (uint64_t)1 << 32;
	exercise(&sc, 0x0602, 1, TEST_SCSI, 0, 4);
	exercise(&sc, 0x0600, 2, TEST_SCSI, 0, 5);
	exercise(&sc, 0x0501, 3, TEST_SCSI, 0, 6);
	exercise(&sc, 0x0402, 4, TEST_SCSI, 0, 7);
	exercise(&sc, 0x0200, 5, TEST_SCSI, 0, 8);
	puts("PASS  VSTOR 6.2, 6.0, 5.1, 4.2 and 2.0 with channel properties");
	puts("PASS  INQUIRY, READ CAPACITY(10) and READ(10) on disk and DVD");
	puts("PASS  33-frame reads, transfer limits, sense and failed completions");

	exercise(&sc, 0, 5, ACCEPT, EINVAL, 6);
	exercise(&sc, 0x0602, 0, REJECT_BEGIN, EIO, 1);
	exercise(&sc, 0x0602, 1, REJECT_PROPERTIES, EIO, 3);
	exercise(&sc, 0x0602, 1, REJECT_END, EIO, 4);
	exercise(&sc, 0x0602, 1, BAD_OPERATION, EINVAL, 2);
	exercise(&sc, 0x0602, 1, BAD_TYPE, EIO, 2);
	exercise(&sc, 0x0602, 1, BAD_LENGTH, EIO, 2);
	exercise(&sc, 0x0602, 1, TRUNCATED, EIO, 2);
	exercise(&sc, 0x0602, 1, STALE_ID, EIO, 2);
	exercise(&sc, 0x0602, 1, HIGH_ID, EIO, 2);
	exercise(&sc, 0x0602, 1, LOST_REPLY, ETIMEDOUT, 2);
	puts("PASS  VSTOR rejection, timeout and invalid completions");

	puts("Injecting a rejected channel open. A diagnostic is expected.");
	exercise(&sc, 0x0602, 0, OPEN_FAILURE, ENXIO, 0);
	exercise(&sc, 0x0602, 1, LOST_TEARDOWN, EISCONN, 4);
	sc.hs_xactid = UINT64_MAX;
	exercise(&sc, 0x0602, 1, ACCEPT, 0, 4);
	CHECK(sc.hs_xactid == 4); /* 0 is reserved even on wraparound. */
	puts("PASS  StorVSC cleanup, teardown retry and reconnect");
	return EXIT_SUCCESS;
}
