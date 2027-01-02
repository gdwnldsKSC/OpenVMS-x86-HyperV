/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 *
 * Simulate the storage service on the far ends of the two VMBus rings.
 * Check the bytes independently of the driver's packet and version table.
 */
#include "storage_peer.h"
#include "hyperv_busdma.h"
#include "scsi_all.h"

/* The storage service sees only the packet and its own guest frame map. */
enum io_reply {
	GOOD_IO, SHORT_IO, SHORT_ADDITIONAL, LARGE_DISK, ZERO_SIZE, PROTECTED_DISK, SENSE,
	CHECK_ONLY, DESC_SENSE, SHORT_DESC, SHORT_HEADER, FULL_OVERRUN, UNKNOWN_SENSE,
	NO_LUN, BUSY_IO, VSTOR_ERROR, OVERRUN, BAD_SENSE, BAD_SRB, OLD_IO, NO_IO,
	NOTIFY_BURST, NOTIFY_ONLY, RESET_OK, RESET_REJECT, ABORTED_IO,
	RESET_FIRST, ORIGINAL_FIRST, DUPLICATE_RESET
};

enum { FRAMES = 33, OFFSET = FRAME - 3, MAX_IO = 128 * 1024 };

struct scsi_peer {
	struct storage_peer *host;
	uint8_t *frames;
	uint64_t pages[FRAMES];
	const uint8_t *cdb;
	unsigned lun, length;
	const uint8_t *vpd;
	unsigned vpd_bytes;
	const uint8_t *report;
	unsigned report_bytes;
	enum io_reply reply;
	unsigned recovery;
	uint64_t delayed_id;
};

/* Resolve each guest frame from the packet for both data directions. */
static void
transfer(struct scsi_peer *disk, const uint8_t *packet, uint8_t *data,
    unsigned length, bool data_out)
{
	unsigned offset = word(packet + 28), index, chunk, i;
	uint8_t *guest;
	uint64_t pfn;

	for (i = 0; length != 0; i++) {
		memcpy(&pfn, packet + 32 + 8 * i, sizeof(pfn));
		for (index = 0; index < FRAMES && disk->pages[index] != pfn; index++)
			;
		CHECK(index < FRAMES);
		chunk = FRAME - offset;
		if (chunk > length)
			chunk = length;
		guest = disk->frames + index * FRAME + offset;
		if (data_out)
			memcpy(data, guest, chunk);
		else
			memcpy(guest, data, chunk);
		offset = 0;
		data += chunk;
		length -= chunk;
	}
}

static uint8_t
write_byte(unsigned i)
{
	return (uint8_t)(0x6d + 13 * i + i / FRAME);
}

/* Only the first packet in a burst signals the receiver. The VMBus
 * header and VSTOR operation are distinct, even when both equal 11. */
static void
post_notice(struct storage_peer *host, unsigned type, unsigned op, uint64_t id,
    bool truncated)
{
	uint8_t packet[80] = { 0 };
	unsigned length = host->accepted >= 0x0501 ? 80 : 64;
	bool empty = vmbus_txbr_empty(&host->tx);
	struct iovec iov;
	boolean_t signal;

	put(packet, 0x00020000 | type);
	put(packet + 4, length / 8);
	memcpy(packet + 8, &id, sizeof(id));
	put(packet + 16, op);
	iov.iov_base = (char *)packet;
	iov.iov_len = truncated ? length - 8 : length;
	CHECK(vmbus_txbr_write(&host->tx, &iov, 1, &signal) == 0);
	CHECK(!!signal == empty);
}

/* The first recovery wait consumes the single RESETLUN. The second
 * must never find another command, including a replayed write. */
static int
reset_step(struct scsi_peer *disk)
{
	struct storage_peer *host = disk->host;
	unsigned size = host->accepted >= 0x0501 ? 64 : 48;
	uint8_t packet[80], reply[80] = { 0 };
	uint64_t id;
	struct iovec iov;
	boolean_t signal;
	bool original;
	unsigned i;

	CHECK(disk->recovery == 1 || disk->recovery == 2);
	if (disk->recovery++ == 1) {
		CHECK(vmbus_rxbr_available(&host->rx) == size + 24);
		CHECK(!vmbus_rxbr_read(&host->rx, packet, size + 16, 0, &signal));
		CHECK(word(packet) == 0x00020006 && word(packet + 4) == (0x10000 | ((size + 16) / 8)));
		memcpy(&id, packet + 8, sizeof(id));
		CHECK(id && id != host->last_id);
		host->last_id = id;
		CHECK(word(packet + 16) == 4 && word(packet + 20) == 1);
		CHECK(!word(packet + 24) && !word(packet + 28));
		CHECK(word(packet + 32) == (0x0005022a | (disk->lun << 24)));
		for (i = 36; i < size + 16; i++)
			CHECK(!packet[i]);
		original = disk->reply == ORIGINAL_FIRST;
	} else {
		CHECK(vmbus_rxbr_empty(&host->rx));
		if (disk->reply == NO_IO)
			return (ETIMEDOUT);	/* reset ACK alone is insufficient */
		CHECK(disk->reply == RESET_FIRST || disk->reply == ORIGINAL_FIRST ||
		    disk->reply == DUPLICATE_RESET);
		original = disk->reply == RESET_FIRST;
	}
	id = original ? disk->delayed_id : host->last_id;
	put(reply, 0x0002000b);
	put(reply + 4, (size + 16) / 8);
	memcpy(reply + 8, &id, sizeof(id));
	put(reply + 16, 1);
	if (original) {
		reply[28] = size - 12;
		reply[30] = 1;
		put(reply + 40, disk->length);
	} else if (disk->reply == RESET_REJECT)
		put(reply + 24, 0xc000000d);
	if (disk->reply == ORIGINAL_FIRST && !original)
		post_notice(host, 6, 11, 0, false);
	iov.iov_base = (char *)reply;
	iov.iov_len = size + 16;
	CHECK(!vmbus_txbr_write(&host->tx, &iov, 1, &signal));
	return (0);
}

static int
scsi_step(void *arg)
{
	static uint8_t data[MAX_IO];
	struct scsi_peer *disk = arg;
	struct storage_peer *host = disk->host;
	bool data_out = disk->cdb[0] == 0x2a || disk->cdb[0] == 0x8a;
	bool no_data = disk->cdb[0] == 0x00 || disk->cdb[0] == 0x35;
	unsigned modern = host->accepted >= 0x0501, size = modern ? 64 : 48;
	uint8_t packet[32 + 8 * FRAMES + 64], reply[80] = { 0 };
	unsigned i, hlen, count, cdb_len, actual = disk->length;
	const uint8_t *vstor, *cdb;
	uint64_t id, pfn;
	struct iovec iov;
	boolean_t signal;

	if (disk->recovery)
		return (reset_step(disk));
	/* TEST UNIT READY and SYNCHRONIZE CACHE travel in-band without a GPA list. */
	count = no_data ? 0 : (OFFSET + actual + FRAME - 1) / FRAME;
	CHECK(count <= FRAMES && actual <= MAX_IO);
	hlen = no_data ? 16 : 32 + 8 * count;
	CHECK(vmbus_rxbr_available(&host->rx) == hlen + size + 8);
	if (disk->reply == NOTIFY_ONLY) {
		/* Leave the request in place until the second wait. */
		post_notice(host, 6, 2, 0, false);
		disk->reply = GOOD_IO;
		return 0;
	}
	CHECK(vmbus_rxbr_read(&host->rx, packet, hlen + size, 0, &signal) == 0);
	CHECK(word(packet) == ((no_data ? 6 : 9) | ((hlen / 8) << 16)));
	CHECK(word(packet + 4) == (0x10000 | ((hlen + size) / 8)));
	memcpy(&id, packet + 8, sizeof(id));
	CHECK(id != 0 && id != host->last_id);
	if (!no_data) {
		CHECK(word(packet + 16) == 0 && word(packet + 20) == 1);
		CHECK(word(packet + 24) == actual && word(packet + 28) == OFFSET);
	}
	for (i = 0; i < count; i++) {
		memcpy(&pfn, packet + 32 + 8 * i, sizeof(pfn));
		CHECK(pfn == disk->pages[i]);
	}

	vstor = packet + hlen;
	cdb = vstor + 28;
	cdb_len = (disk->cdb[0] >> 5) == 0 ? 6 : (disk->cdb[0] >> 5) == 4 ? 16 :
	    disk->cdb[0] == 0xa0 ? 12 : 10;
	CHECK(word(vstor) == 3 && word(vstor + 4) == 1 && word(vstor + 8) == 0);
	CHECK(word(vstor + 12) == size - 12);
	CHECK(word(vstor + 16) == (0x0005022a | (disk->lun << 24)));
	CHECK(vstor[20] == cdb_len && vstor[21] == (modern ? 20 : 18));
	CHECK(vstor[22] == (no_data ? 2 : data_out ? 0 : 1));
	CHECK(vstor[23] == 0 && word(vstor + 24) == actual);
	CHECK(memcmp(cdb, disk->cdb, cdb_len) == 0);
	for (i = cdb_len; i < 20; i++)
		CHECK(cdb[i] == 0);
	if (modern) {
		CHECK(word(vstor + 48) == 0 && word(vstor + 52) == (no_data ? 8 : data_out ? 0x88 : 0x48));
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
	case 0x00:
		CHECK(!actual);
		break;
	case 0x03:
		CHECK(actual == 18 && cdb[4] == actual);
		if (disk->reply == DESC_SENSE || disk->reply == SHORT_DESC ||
		    disk->reply == SHORT_HEADER) {
			data[0] = 0x72;	/* descriptor format, no medium */
			data[1] = 2;
			data[2] = 0x3a;
			actual = disk->reply == SHORT_HEADER ? 7 : 8;
		} else {
			data[0] = disk->reply == UNKNOWN_SENSE ? 0x74 : 0x70;
			data[2] = 6;	/* fixed format, medium changed */
			data[7] = 10;
			data[12] = 0x28;
		}
		break;
	case 0xa0:
		CHECK(!disk->lun && actual == 520 && disk->report && disk->report_bytes <= actual);
		actual = disk->report_bytes;
		memcpy(data, disk->report, actual);
		break;
	case 0x12:
		if (cdb[1] == 1) {
			CHECK(actual == 512 && disk->vpd && disk->vpd_bytes <= actual);
			actual = disk->vpd_bytes;
			memcpy(data, disk->vpd, actual);
			break;
		}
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
	case 0x9e:
		CHECK(actual == 32 && cdb[1] == 0x10);
		memcpy(data, "\x00\x01\x02\x03\x04\x05\x06\x07\x00\x00\x02\x00", 12);
		if (disk->reply == LARGE_DISK)
			memset(data, 0xff, 8);
		if (disk->reply == ZERO_SIZE)
			memset(data + 8, 0, 4);
		if (disk->reply == PROTECTED_DISK)
			data[12] = 1;
		break;
	case 0x88:
	case 0x28:
		for (i = 0; i < actual; i++)
			data[i] = (uint8_t)(i + (i / FRAME));
		if (disk->lun)
			memcpy(data, "\001CD001\001", 7);
		break;
	case 0x8a:
	case 0x2a:
		CHECK(!disk->lun);
		transfer(disk, packet, data, actual, true);
		for (i = 0; i < actual; i++)
			CHECK(data[i] == write_byte(i));
		break;
	case 0x35:
		CHECK(!disk->lun && !actual);
		break;
	default:
		CHECK(0);
	}
	if (cdb[0] == 0x2a)
		CHECK(actual == ((cdb[7] << 8) | cdb[8]) * 512);
	if (cdb[0] == 0x88 || cdb[0] == 0x8a)
		CHECK(!cdb[10] && !cdb[11] && actual == ((cdb[12] << 8) | cdb[13]) * 512);

	switch (disk->reply) {
	case CHECK_ONLY:
		reply[30] = 4;		/* no autosense */
		reply[31] = 2;
		actual = 0;
		break;
	case SHORT_DESC:
	case FULL_OVERRUN:
		reply[30] = 0x12;	/* SRB_STATUS_DATA_OVERRUN */
		break;
	case SHORT_IO:
		CHECK(actual);
		actual--;
		break;
	case SENSE:
	case BAD_SENSE:
		reply[30] = 0x84;
		reply[31] = 2;
		reply[37] = vstor[21] + (disk->reply == BAD_SENSE);
		reply[44] = 0x70;
		reply[46] = data_out ? 7 : 2;
		reply[51] = 10;
		reply[56] = data_out ? 0x27 : 0x3a;
		if (cdb[0] == 0x35 || cdb[0] == 0xa0 || (cdb[1] & 8)) {
			reply[46] = 5;	/* ILLEGAL REQUEST */
			reply[56] = (cdb[1] & 8) ? 0x24 : 0x20;
		}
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
	case ABORTED_IO:
		reply[30] = 2;	/* SRB_STATUS_ABORTED */
		actual = 0;
		break;
	case NO_IO:
	case RESET_FIRST:
	case ORIGINAL_FIRST:
	case DUPLICATE_RESET:
		disk->delayed_id = id;
		disk->recovery = 1;
		return (disk->reply == ORIGINAL_FIRST ? EINTR : ETIMEDOUT);
	default:
		break;
	}
	if (!data_out && !no_data)
		transfer(disk, packet, data, actual, false);
	if (disk->reply == NOTIFY_BURST) {
		post_notice(host, 6, 11, 0, false);	/* ENUMERATE_BUS */
		post_notice(host, 6, 2, 0, false);	/* REMOVEDEVICE */
	}
	put(reply + 40, actual + (disk->reply == OVERRUN));
	iov.iov_base = (char *)reply;
	iov.iov_len = 16 + size;
	CHECK(vmbus_txbr_write(&host->tx, &iov, 1, &signal) == 0);
	CHECK(!!signal == (disk->reply != NOTIFY_BURST));
	if (disk->reply == NOTIFY_BURST)
		post_notice(host, 6, 11, 0, false);	/* follows the completion */
	return 0;
}

static void
exercise_notices(struct storvsc_softc *sc, struct scsi_peer *disk,
    const struct storvsc_lun *dev)
{
	static const uint8_t ready[6] = { 0 };
	struct storage_peer *host = disk->host;
	struct storvsc_result result;
	uint64_t id = sc->hs_xactid;

	CHECK(!sc->hs_rescan && !hv_storvsc_poll(sc));
	/* The host can signal a configuration change without a command. */
	post_notice(host, 6, 11, 0, false);
	post_notice(host, 6, 11, 0, false);
	post_notice(host, 6, 2, 0, false);
	CHECK(!hv_storvsc_poll(sc) && sc->hs_rescan == 1);
	CHECK(vmbus_txbr_empty(&host->tx) && vmbus_rxbr_empty(&host->rx));
	CHECK(!hv_storvsc_poll(sc) && sc->hs_rescan == 1 && sc->hs_xactid == id);
	sc->hs_rescan = 0;

	/* Drain through the matching completion without waiting twice for
	 * one signal. The trailing notice belongs to the idle consumer. */
	disk->cdb = ready;
	disk->length = 0;
	disk->reply = NOTIFY_BURST;
	CHECK(!hv_storvsc_test_unit_ready(sc, dev, &result));
	CHECK(result.srb_status == 1 && !result.scsi_status && !result.transferred);
	CHECK(sc->hs_xactid == id + 1 && sc->hs_rescan == 1);
	CHECK(!vmbus_txbr_empty(&host->tx) && vmbus_rxbr_empty(&host->rx));
	sc->hs_rescan = 0;
	CHECK(!hv_storvsc_poll(sc) && sc->hs_rescan == 1);
	CHECK(vmbus_txbr_empty(&host->tx) && sc->hs_xactid == id + 1);
	sc->hs_rescan = 0;

	/* A notice with no completion requires another wait,
	 * never another SCSI command or transaction ID. */
	disk->reply = NOTIFY_ONLY;
	CHECK(!hv_storvsc_test_unit_ready(sc, dev, &result));
	CHECK(result.srb_status == 1 && sc->hs_rescan == 1 && sc->hs_xactid == id + 2);
	CHECK(vmbus_txbr_empty(&host->tx) && vmbus_rxbr_empty(&host->rx));
	sc->hs_rescan = 0;
}

static void
exercise_report_luns(struct storvsc_softc *sc, struct scsi_peer *disk,
    struct storvsc_lun *dev, struct storvsc_io *io)
{
	static const uint8_t report[12] = { 0xa0, 0, 0, 0, 0, 0, 0, 0, 2, 8, 0, 0 };
	uint8_t data[520] = { 0 };
	uint64_t start = sc->hs_xactid, mask = UINT64_MAX;
	unsigned i;

	disk->cdb = report;
	disk->length = sizeof(data);
	disk->report = data;
	disk->report_bytes = 8;
	disk->reply = GOOD_IO;
	CHECK(hv_storvsc_report_luns(sc, NULL, io, &mask) == EINVAL && !mask);
	CHECK(hv_storvsc_report_luns(sc, dev, NULL, &mask) == EINVAL);
	CHECK(hv_storvsc_report_luns(sc, dev, io, NULL) == EINVAL);
	dev->lun = 1;
	CHECK(hv_storvsc_report_luns(sc, dev, io, &mask) == EINVAL);
	dev->lun = 0;
	io->length = 519;
	CHECK(hv_storvsc_report_luns(sc, dev, io, &mask) == EINVAL);
	io->length = MAX_IO;
	io->page_count = 1;
	CHECK(hv_storvsc_report_luns(sc, dev, io, &mask) == EINVAL);
	io->page_count = FRAMES;
	CHECK(sc->hs_xactid == start && vmbus_rxbr_empty(&disk->host->rx));

	/* An empty report still requires the complete eight-byte header. */
	CHECK(!hv_storvsc_report_luns(sc, dev, io, &mask) && !mask);
	disk->report_bytes = 7;
	CHECK(hv_storvsc_report_luns(sc, dev, io, &mask) == EIO && !mask);

	/* Out of order, both peripheral and flat addressing, no LUN zero. */
	data[3] = 24;
	data[9] = 63;
	data[16] = 0x40;
	data[17] = 2;
	data[25] = 32;
	disk->report_bytes = 32;
	disk->reply = SHORT_DESC;
	CHECK(!hv_storvsc_report_luns(sc, dev, io, &mask));
	CHECK(mask == 0x8000000100000004ULL && io->result.srb_status == 0x12);
	CHECK(io->result.transferred == 32 && io->result.residual == 488);
	disk->report_bytes--;
	CHECK(hv_storvsc_report_luns(sc, dev, io, &mask) == EIO && !mask);
	disk->report_bytes++;
	disk->reply = GOOD_IO;
	data[3] = 23;
	CHECK(hv_storvsc_report_luns(sc, dev, io, &mask) == EIO && !mask);
	data[3] = 24;
	data[7] = 1;
	CHECK(hv_storvsc_report_luns(sc, dev, io, &mask) == EIO && !mask);
	data[7] = 0;

	/* A bad last entry must discard the entire list, including valid
	 * earlier entries. Duplicate encodings can name the same LUN. */
	data[25] = 2;
	CHECK(hv_storvsc_report_luns(sc, dev, io, &mask) == EIO && !mask);
	data[25] = 64;
	CHECK(hv_storvsc_report_luns(sc, dev, io, &mask) == EIO && !mask);
	data[25] = 1;
	data[24] = 1;		/* nonzero bus */
	CHECK(hv_storvsc_report_luns(sc, dev, io, &mask) == EIO && !mask);
	data[24] = 0x41;	/* flat address beyond the supported range */
	CHECK(hv_storvsc_report_luns(sc, dev, io, &mask) == EIO && !mask);
	data[24] = 0x80;
	CHECK(hv_storvsc_report_luns(sc, dev, io, &mask) == EIO && !mask);
	data[24] = 0;
	data[31] = 1;
	CHECK(hv_storvsc_report_luns(sc, dev, io, &mask) == EIO && !mask);

	memset(data, 0, sizeof(data));
	data[2] = 2;	/* big-endian list length, excluding the header */
	for (i = 0; i < 64; i++)
		data[9 + 8 * i] = i;
	disk->report_bytes = sizeof(data);
	memset(io->data - 1, 0xa5, sizeof(data) + 2);
	CHECK(!hv_storvsc_report_luns(sc, dev, io, &mask) && mask == UINT64_MAX);
	CHECK(io->data[-1] == 0xa5 && io->data[520] == 0xa5);
	data[3] = 8;	/* 65 entries cannot fit this allocation */
	CHECK(hv_storvsc_report_luns(sc, dev, io, &mask) == EIO && !mask);
	data[3] = 0;
	disk->reply = SENSE;
	CHECK(hv_storvsc_report_luns(sc, dev, io, &mask) == EIO && !mask);
	CHECK(io->result.scsi_status == 2 && io->result.sense[2] == 5 &&
	    io->result.sense[12] == 0x20 && !io->result.transferred);
	disk->report = NULL;
}

static void
exercise_vpd(struct storvsc_softc *sc, struct scsi_peer *disk,
    const struct storvsc_lun *dev, struct storvsc_io *io)
{
	static const uint8_t serial[6] = { 0x12, 1, 0x80, 2, 0, 0 };
	static const uint8_t device[6] = { 0x12, 1, 0x83, 2, 0, 0 };
	/* Binary vendor ID plus GUID followed by a 16-byte NAA. */
	static const uint8_t virtual_disk[] = {
		1, 1, 0, 24, 'M', 's', 'f', 't', ' ', ' ', ' ', ' ',
		1, 2, 3, 4, 5, 6, 7, 8, 0, 0, 0, 0, 0, 0, 0, 42,
		1, 3, 0, 16, 0x60, 0x02, 0x24, 0x80, 1, 2, 3, 4,
		0, 0, 0, 0, 0, 0, 0, 42
	};
	/* Start with two non-LU associations. Append stronger LU identifiers
	 * one at a time, then a larger NAA which must lose the lexical tie. */
	static const struct {
		uint8_t code, kind, length, value[24];
	} tags[] = {
		{ 1, 0x13, 8, { 0x50, 1, 2, 3, 0, 0, 0, 1 } },
		{ 1, 0x23, 8, { 0x50, 1, 2, 3, 0, 0, 0, 2 } },
		{ 2, 1, 12, "VENDOR  4242" },
		{ 3, 8, 20, "naa.5001020300000042" },
		{ 1, 2, 8, { 0, 1, 2, 3, 4, 5, 6, 7 } },
		{ 1, 3, 8, { 0x50, 1, 2, 3, 0, 0, 0, 0x42 } },
		{ 1, 3, 8, { 0x50, 1, 2, 3, 0, 0, 0, 0x43 } }
	};
	uint8_t data[512] = { 0 };
	struct storvsc_id id;
	uint64_t start = sc->hs_xactid;
	unsigned i, best, used;

	disk->cdb = serial;
	disk->length = 512;
	disk->vpd = data;
	disk->reply = GOOD_IO;
	CHECK(hv_storvsc_vpd(sc, NULL, io, 0x80, &id) == EINVAL);
	CHECK(hv_storvsc_vpd(sc, dev, NULL, 0x80, &id) == EINVAL);
	CHECK(hv_storvsc_vpd(sc, dev, io, 0x80, NULL) == EINVAL);
	CHECK(hv_storvsc_vpd(sc, dev, io, 0x81, &id) == EINVAL);
	io->length = 511;
	CHECK(hv_storvsc_vpd(sc, dev, io, 0x80, &id) == EINVAL);
	io->length = MAX_IO;
	io->page_count = 1;	/* only three mapped bytes before the next PFN */
	CHECK(hv_storvsc_vpd(sc, dev, io, 0x80, &id) == EINVAL);
	io->page_count = FRAMES;
	CHECK(sc->hs_xactid == start && vmbus_rxbr_empty(&disk->host->rx));

	data[0] = dev->type;
	data[1] = 0x80;
	data[3] = 9;
	memcpy(data + 4, "  SN 42  ", 9);
	disk->vpd_bytes = 13;
	disk->reply = SHORT_DESC;	/* SRB underrun with a complete page */
	memset(io->data - 1, 0xa5, 514);
	CHECK(!hv_storvsc_vpd(sc, dev, io, 0x80, &id));
	CHECK(io->result.srb_status == 0x12 && io->result.transferred == 13 &&
	    io->result.residual == 499);
	CHECK(id.type == 0x80 && id.length == 5 && !memcmp(id.value, "SN 42", 5));
	CHECK(io->data[-1] == 0xa5 && io->data[512] == 0xa5);
	disk->vpd_bytes--;
	CHECK(hv_storvsc_vpd(sc, dev, io, 0x80, &id) == EIO && !id.length);
	disk->reply = GOOD_IO;
	disk->vpd_bytes = 3;
	CHECK(hv_storvsc_vpd(sc, dev, io, 0x80, &id) == EIO && !id.length);
	disk->vpd_bytes = 259;
	data[3] = 255;
	memset(data + 4, 'X', 255);
	CHECK(!hv_storvsc_vpd(sc, dev, io, 0x80, &id));
	CHECK(id.length == 255 && !memcmp(id.value, data + 4, 255));
	memset(data + 4, ' ', 255);
	CHECK(hv_storvsc_vpd(sc, dev, io, 0x80, &id) == EOPNOTSUPP && !id.length);

	disk->cdb = device;
	disk->vpd_bytes = 4;
	data[3] = 0;
	CHECK(hv_storvsc_vpd(sc, dev, io, 0x83, &id) == EIO);	/* wrong page */
	data[1] = 0x83;
	data[0] ^= 5;	/* disk versus DVD */
	CHECK(hv_storvsc_vpd(sc, dev, io, 0x83, &id) == EIO);
	data[0] = 0x20 | dev->type;
	CHECK(hv_storvsc_vpd(sc, dev, io, 0x83, &id) == EIO);
	data[0] = dev->type;
	CHECK(hv_storvsc_vpd(sc, dev, io, 0x83, &id) == EOPNOTSUPP && !id.length);
	data[3] = 12;
	data[4] = 1;
	data[5] = 2;
	data[6] = 0;
	data[7] = 8;
	memset(data + 8, 0, 8);	/* all-zero EUI */
	disk->vpd_bytes = 16;
	CHECK(hv_storvsc_vpd(sc, dev, io, 0x83, &id) == EOPNOTSUPP && !id.length);
	used = 4;
	for (i = 0; i < sizeof(tags) / sizeof(tags[0]); i++) {
		data[used++] = tags[i].code;
		data[used++] = tags[i].kind;
		data[used++] = 0;
		data[used++] = tags[i].length;
		memcpy(data + used, tags[i].value, tags[i].length);
		used += tags[i].length;
		disk->vpd_bytes = used;
		data[3] = used - 4;
		if (i < 2) {
			CHECK(hv_storvsc_vpd(sc, dev, io, 0x83, &id) == EOPNOTSUPP && !id.length);
			continue;
		}
		best = i < 6 ? i : 5;
		CHECK(!hv_storvsc_vpd(sc, dev, io, 0x83, &id));
		CHECK(id.type == tags[best].kind && id.length == tags[best].length);
		CHECK(!memcmp(id.value, tags[best].value, id.length));
	}
	data[used - 13] = 0x43;
	data[used - 1] = 0x42;
	CHECK(!hv_storvsc_vpd(sc, dev, io, 0x83, &id));
	CHECK(id.type == 3 && id.length == 8 && !memcmp(id.value, tags[5].value, 8));

	/* Even a good first identifier cannot excuse a broken page tail. */
	data[2] = 1;
	CHECK(hv_storvsc_vpd(sc, dev, io, 0x83, &id) == EIO && !id.length);
	data[2] = 0;
	data[used - 9] = 9;
	CHECK(hv_storvsc_vpd(sc, dev, io, 0x83, &id) == EIO && !id.length);
	data[3] -= 9;	/* three bytes left in the last descriptor header */
	CHECK(hv_storvsc_vpd(sc, dev, io, 0x83, &id) == EIO && !id.length);

	memcpy(data + 4, virtual_disk, sizeof(virtual_disk));
	data[3] = 28;
	disk->vpd_bytes = 32;
	CHECK(!hv_storvsc_vpd(sc, dev, io, 0x83, &id));
	CHECK(id.type == 1 && id.length == 24 && !memcmp(id.value, virtual_disk + 4, 24));
	data[3] = sizeof(virtual_disk);
	disk->vpd_bytes = 4 + sizeof(virtual_disk);
	CHECK(!hv_storvsc_vpd(sc, dev, io, 0x83, &id));
	CHECK(id.type == 3 && id.length == 16 && !memcmp(id.value, virtual_disk + 32, 16));
	disk->reply = SENSE;
	CHECK(hv_storvsc_vpd(sc, dev, io, 0x83, &id) == EIO && !id.length);
	CHECK(io->result.scsi_status == 2 && io->result.sense[12] == 0x3a);
	disk->reply = GOOD_IO;
	disk->vpd = NULL;
}

static void
exercise_ready(struct storvsc_softc *sc, struct scsi_peer *disk,
    const struct storvsc_lun *dev, struct storvsc_io *io)
{
	static const uint8_t ready[6] = { 0 };
	static const uint8_t sense[6] = { 3, 0, 0, 0, 18, 0 };
	struct storvsc_result result;
	uint64_t id = sc->hs_xactid;

	CHECK(hv_storvsc_test_unit_ready(sc, dev, NULL) == EINVAL);
	CHECK(hv_storvsc_test_unit_ready(sc, NULL, &result) == EINVAL);
	CHECK(hv_storvsc_request_sense(sc, dev, NULL) == EINVAL);
	CHECK(hv_storvsc_request_sense(sc, NULL, io) == EINVAL);
	io->length = 17;
	CHECK(hv_storvsc_request_sense(sc, dev, io) == EINVAL);
	io->length = 18;
	io->page_count = 1;	/* the mapping starts three bytes before a frame boundary */
	CHECK(hv_storvsc_request_sense(sc, dev, io) == EINVAL);
	io->page_count = FRAMES;
	CHECK(sc->hs_xactid == id && vmbus_rxbr_empty(&disk->host->rx));

	disk->cdb = ready;
	disk->length = 0;
	disk->reply = NO_LUN;
	CHECK(hv_storvsc_test_unit_ready(sc, dev, &result) == ENXIO);
	disk->reply = BUSY_IO;
	CHECK(hv_storvsc_test_unit_ready(sc, dev, &result) == EBUSY);
	disk->reply = SENSE;
	CHECK(hv_storvsc_test_unit_ready(sc, dev, &result) == EIO);
	CHECK(result.scsi_status == 2 && result.sense_len == sc->sense_buffer_size);
	CHECK(result.sense[2] == 2 && result.sense[12] == 0x3a);
	disk->reply = CHECK_ONLY;
	CHECK(hv_storvsc_test_unit_ready(sc, dev, &result) == EIO);
	CHECK(result.scsi_status == 2 && !result.sense_len && !result.sense[12]);
	CHECK(sc->hs_xactid == id + 4 && !result.residual && !result.transferred);

	/* Explicit sense arrives as data, independent of the SRB autosense area. */
	disk->cdb = sense;
	disk->length = 18;
	disk->reply = GOOD_IO;
	memset(io->data - 1, 0xa5, 20);
	CHECK(hv_storvsc_request_sense(sc, dev, io) == 0);
	CHECK(!io->result.sense_len && io->result.transferred == 18 && !io->result.residual);
	CHECK(io->data[0] == 0x70 && io->data[2] == 6 && io->data[12] == 0x28);
	CHECK(io->data[-1] == 0xa5 && io->data[18] == 0xa5);
	io->length = MAX_IO;
	disk->reply = DESC_SENSE;
	CHECK(hv_storvsc_request_sense(sc, dev, io) == 0);
	CHECK(io->result.transferred == 8 && io->result.residual == 10);
	CHECK(io->data[0] == 0x72 && io->data[1] == 2 && io->data[2] == 0x3a);
	disk->reply = SHORT_DESC;
	CHECK(hv_storvsc_request_sense(sc, dev, io) == 0);
	CHECK(io->result.srb_status == 0x12 && io->result.transferred == 8 && io->result.residual == 10);
	disk->reply = FULL_OVERRUN;
	CHECK(hv_storvsc_request_sense(sc, dev, io) == EIO);
	disk->reply = SHORT_HEADER;
	CHECK(hv_storvsc_request_sense(sc, dev, io) == EIO);
	CHECK(io->result.transferred == 7 && io->result.residual == 11);
	disk->reply = SHORT_IO;	/* fixed header declares one more byte than received */
	CHECK(hv_storvsc_request_sense(sc, dev, io) == EIO);
	CHECK(io->result.transferred == 17 && io->result.residual == 1);
	disk->reply = UNKNOWN_SENSE;
	CHECK(hv_storvsc_request_sense(sc, dev, io) == EIO);
	disk->reply = CHECK_ONLY;
	CHECK(hv_storvsc_request_sense(sc, dev, io) == EIO);
	CHECK(io->result.scsi_status == 2 && !io->result.sense_len && io->result.residual == 18);
	CHECK(sc->hs_xactid == id + 12);	/* no recursive REQUEST SENSE */

	disk->cdb = ready;
	disk->length = 0;
	disk->reply = GOOD_IO;
	CHECK(hv_storvsc_test_unit_ready(sc, dev, &result) == 0);
	CHECK(result.srb_status == 1 && !result.scsi_status && !result.sense_len);
	CHECK(!result.transferred && !result.residual && !dev->blocks && !dev->block_size);
	CHECK(sc->hs_xactid == id + 13 && vmbus_rxbr_empty(&disk->host->rx));
}

static void
exercise_writes(struct storvsc_softc *sc, struct scsi_peer *disk,
    const struct storvsc_lun *dev, struct storvsc_io *io)
{
	static const uint8_t full[10] = { 0x2a, 0, 0x81, 0x23, 0x45, 0x67, 0, 1, 0, 0 };
	static const uint8_t last[10] = { 0x2a, 0, 0x89, 0xab, 0xcd, 0xef, 0, 0, 1, 0 };
	uint32_t limit = sc->hs_props.max_transfer_bytes;
	uint64_t id = sc->hs_xactid;
	unsigned i;

	CHECK(hv_storvsc_write_10(sc, dev, io, 0, 0) == EINVAL);
	CHECK(hv_storvsc_write_10(sc, dev, io, 0, 65536) == EINVAL);
	CHECK(hv_storvsc_write_10(sc, dev, io, 0x89abcdef, 2) == EINVAL);
	io->length = 511;
	CHECK(hv_storvsc_write_10(sc, dev, io, 0, 1) == EINVAL);
	io->length = MAX_IO;
	io->page_count = FRAMES - 1;
	CHECK(hv_storvsc_write_10(sc, dev, io, 0, 256) == EINVAL);
	io->page_count = FRAMES;
	sc->hs_props.max_transfer_bytes = 512;
	CHECK(hv_storvsc_write_10(sc, dev, io, 0, 2) == EINVAL);
	sc->hs_props.max_transfer_bytes = limit;
	CHECK(sc->hs_xactid == id && vmbus_rxbr_empty(&disk->host->rx));

	/* Start three bytes before a frame boundary and use all 33 PFNs. */
	for (i = 0; i < MAX_IO; i++)
		io->data[i] = write_byte(i);
	disk->cdb = full;
	disk->length = MAX_IO;
	CHECK(hv_storvsc_write_10(sc, dev, io, 0x81234567, 256) == 0);
	CHECK(io->result.transferred == MAX_IO && !io->result.residual);
	CHECK(sc->hs_xactid == id + 1);

	/* Report the residual and sense data without replaying a write. */
	disk->cdb = last;
	disk->length = 512;
	disk->reply = SHORT_IO;
	CHECK(hv_storvsc_write_10(sc, dev, io, 0x89abcdef, 1) == EIO);
	CHECK(io->result.transferred == 511 && io->result.residual == 1);
	CHECK(sc->hs_xactid == id + 2);
	disk->reply = SENSE;
	CHECK(hv_storvsc_write_10(sc, dev, io, 0x89abcdef, 1) == EIO);
	CHECK(io->result.sense_len == sc->sense_buffer_size && io->result.residual == 512);
	CHECK(io->result.sense[2] == 7 && io->result.sense[12] == 0x27);
	CHECK(sc->hs_xactid == id + 3);
	disk->reply = GOOD_IO;
	CHECK(hv_storvsc_write_10(sc, dev, io, 0x89abcdef, 1) == 0);
	CHECK(io->result.transferred == 512 && !io->result.residual && !io->result.sense_len);
	CHECK(sc->hs_xactid == id + 4 && vmbus_rxbr_empty(&disk->host->rx));
	for (i = 0; i < MAX_IO; i++)
		CHECK(io->data[i] == write_byte(i));
	CHECK(io->data[-1] == 0xa5 && io->data[MAX_IO] == 0xa5);
}

static void
exercise_cache(struct storvsc_softc *sc, struct scsi_peer *disk,
    const struct storvsc_lun *dev, struct storvsc_io *io)
{
	static const uint8_t write_fua[10] = { 0x2a, 8, 0x81, 0x23, 0x45, 0x67, 0, 1, 0, 0 };
	static const uint8_t read_fua[10] = { 0x28, 8, 0x81, 0x23, 0x45, 0x67, 0, 1, 0, 0 };
	static const uint8_t flush[10] = { 0x35 };
	struct storvsc_result result;
	uint64_t id = sc->hs_xactid;
	unsigned i;

	CHECK(hv_storvsc_sync_cache_10(sc, dev, NULL) == EINVAL);
	CHECK(hv_storvsc_sync_cache_10(sc, NULL, &result) == EINVAL);
	CHECK(sc->hs_xactid == id && vmbus_rxbr_empty(&disk->host->rx));

	/* Reuse the 33-frame payload. A rejected FUA must not be silently
	 * reissued as an ordinary write or converted to a later flush. */
	disk->cdb = write_fua;
	disk->length = MAX_IO;
	disk->reply = SENSE;
	CHECK(hv_storvsc_write_10_fua(sc, dev, io, 0x81234567, 256, true) == EIO);
	CHECK(io->result.sense[2] == 5 && io->result.sense[12] == 0x24);
	CHECK(sc->hs_xactid == id + 1 && io->result.residual == MAX_IO);
	disk->reply = GOOD_IO;
	CHECK(hv_storvsc_write_10_fua(sc, dev, io, 0x81234567, 256, true) == 0);
	CHECK(sc->hs_xactid == id + 2 && io->result.transferred == MAX_IO);

	/* IMMED, LBA and block count must all be zero. A failed command
	 * reports its own status even though it transferred no data. */
	disk->cdb = flush;
	disk->length = 0;
	disk->reply = VSTOR_ERROR;
	CHECK(hv_storvsc_sync_cache_10(sc, dev, &result) == EIO);
	CHECK(result.vstor_status == 0xc0000001 && sc->hs_xactid == id + 3);
	disk->reply = BUSY_IO;
	CHECK(hv_storvsc_sync_cache_10(sc, dev, &result) == EBUSY);
	CHECK(result.srb_status == 5 && sc->hs_xactid == id + 4);
	disk->reply = SENSE;
	CHECK(hv_storvsc_sync_cache_10(sc, dev, &result) == EIO);
	CHECK(result.scsi_status == 2 && result.sense_len == sc->sense_buffer_size);
	CHECK(result.sense[2] == 5 && result.sense[12] == 0x20 && sc->hs_xactid == id + 5);
	disk->reply = GOOD_IO;
	CHECK(hv_storvsc_sync_cache_10(sc, dev, &result) == 0);
	CHECK(result.srb_status == 1 && !result.transferred && !result.residual);
	CHECK(!result.scsi_status && !result.sense_len && !result.sense[12]);
	CHECK(sc->hs_xactid == id + 6 && vmbus_rxbr_empty(&disk->host->rx));
	for (i = 0; i < MAX_IO; i++)
		CHECK(io->data[i] == write_byte(i));

	disk->cdb = read_fua;
	disk->length = MAX_IO;
	CHECK(hv_storvsc_read_10_fua(sc, dev, io, 0x81234567, 256, true) == 0);
	CHECK(sc->hs_xactid == id + 7 && io->result.transferred == MAX_IO);
	for (i = 0; i < MAX_IO; i++)
		CHECK(io->data[i] == (uint8_t)(i + i / FRAME));
	CHECK(io->data[-1] == 0xa5 && io->data[MAX_IO] == 0xa5);
}

static void
exercise_large_disk(struct storvsc_softc *sc, struct scsi_peer *disk,
    struct storvsc_lun *dev, struct storvsc_io *io)
{
	static const uint8_t capacity[16] = {
	    0x9e, 0x10, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 32, 0, 0 };
	static const uint8_t crossing[16] = {
	    0x88, 0, 0, 0, 0, 0, 0xff, 0xff, 0xff, 0xff, 0, 0, 0, 2, 0, 0 };
	static const uint8_t read_fua[16] = {
	    0x88, 8, 0, 1, 2, 3, 4, 5, 5, 8, 0, 0, 1, 0, 0, 0 };
	static const uint8_t write_fua[16] = {
	    0x8a, 8, 0, 1, 2, 3, 4, 5, 5, 8, 0, 0, 1, 0, 0, 0 };
	static const uint8_t last[16] = {
	    0x8a, 0, 0, 1, 2, 3, 4, 5, 6, 7, 0, 0, 0, 1, 0, 0 };
	const uint64_t end = 0x0001020304050607ULL;
	uint64_t id = sc->hs_xactid;
	unsigned i;

	/* The old capacity sentinel is not a usable geometry. Reject
	 * undersized mappings locally and discard stale results on errors. */
	CHECK(!dev->blocks && !dev->block_size);
	disk->cdb = capacity;
	disk->length = 32;
	io->length = 31;
	CHECK(hv_storvsc_read_capacity_16(sc, dev, io) == EINVAL);
	CHECK(sc->hs_xactid == id);
	io->length = MAX_IO;
	disk->reply = GOOD_IO;
	CHECK(!hv_storvsc_read_capacity_16(sc, dev, io));
	CHECK(dev->blocks == end + 1 && dev->block_size == 512);
	CHECK(io->result.transferred == 32 && !io->result.residual);
	disk->reply = SHORT_IO;
	CHECK(hv_storvsc_read_capacity_16(sc, dev, io) == EIO);
	CHECK(!dev->blocks && !dev->block_size && io->result.residual == 1);
	disk->reply = ZERO_SIZE;
	CHECK(hv_storvsc_read_capacity_16(sc, dev, io) == EIO);
	CHECK(!dev->blocks && !dev->block_size);
	disk->reply = LARGE_DISK;
	CHECK(hv_storvsc_read_capacity_16(sc, dev, io) == EOPNOTSUPP);
	CHECK(!dev->blocks && !dev->block_size);
	disk->reply = PROTECTED_DISK;
	CHECK(hv_storvsc_read_capacity_16(sc, dev, io) == EOPNOTSUPP);
	CHECK(!dev->blocks && !dev->block_size);
	disk->reply = GOOD_IO;
	CHECK(!hv_storvsc_read_capacity_16(sc, dev, io));
	CHECK(dev->blocks == end + 1 && dev->block_size == 512);

	id = sc->hs_xactid;
	CHECK(hv_storvsc_read_10(sc, dev, io, UINT32_MAX, 2) == EINVAL);
	CHECK(hv_storvsc_write_10(sc, dev, io, UINT32_MAX, 2) == EINVAL);
	CHECK(hv_storvsc_read_16(sc, dev, io, end, 0, false) == EINVAL);
	CHECK(hv_storvsc_write_16(sc, dev, io, end, 2, true) == EINVAL);
	CHECK(hv_storvsc_read_16(sc, dev, io, UINT64_MAX, 2, true) == EINVAL);
	CHECK(hv_storvsc_write_16(sc, dev, io, 0, UINT32_MAX, false) == EINVAL);
	CHECK(hv_storvsc_read_16(sc, dev, io, 0, 257, false) == EINVAL);
	io->page_count = FRAMES - 1;
	CHECK(hv_storvsc_write_16(sc, dev, io, end - 255, 256, true) == EINVAL);
	io->page_count = FRAMES;
	CHECK(sc->hs_xactid == id && vmbus_rxbr_empty(&disk->host->rx));

	/* Cross 2^32, then address the last 256 blocks of a much larger disk. */
	memset(disk->frames, 0xa5, FRAMES * FRAME);
	disk->cdb = crossing;
	disk->length = 1024;
	CHECK(!hv_storvsc_read_16(sc, dev, io, UINT32_MAX, 2, false));
	CHECK(io->result.transferred == 1024 && io->data[1024] == 0xa5);
	disk->cdb = read_fua;
	disk->length = MAX_IO;
	CHECK(!hv_storvsc_read_16(sc, dev, io, end - 255, 256, true));
	CHECK(io->result.transferred == MAX_IO && !io->result.residual);
	for (i = 0; i < MAX_IO; i++) {
		CHECK(io->data[i] == (uint8_t)(i + i / FRAME));
		io->data[i] = write_byte(i);
	}
	disk->cdb = write_fua;
	disk->reply = SENSE;
	CHECK(hv_storvsc_write_16(sc, dev, io, end - 255, 256, true) == EIO);
	CHECK(io->result.sense[2] == 5 && io->result.sense[12] == 0x24);
	CHECK(sc->hs_xactid == id + 3 && io->result.residual == MAX_IO);
	disk->reply = GOOD_IO;
	CHECK(!hv_storvsc_write_16(sc, dev, io, end - 255, 256, true));
	CHECK(io->result.transferred == MAX_IO && !io->result.residual);
	disk->cdb = last;
	disk->length = 512;
	disk->reply = SHORT_IO;
	CHECK(hv_storvsc_write_16(sc, dev, io, end, 1, false) == EIO);
	CHECK(io->result.transferred == 511 && io->result.residual == 1);
	disk->reply = GOOD_IO;
	CHECK(!hv_storvsc_write_16(sc, dev, io, end, 1, false));
	CHECK(sc->hs_xactid == id + 6 && vmbus_rxbr_empty(&disk->host->rx));
	CHECK(io->data[-1] == 0xa5 && io->data[MAX_IO] == 0xa5);
}

static void
exercise_recovery(struct storvsc_softc *sc, struct scsi_peer *disk,
    const struct storvsc_lun *dev, struct storvsc_io *io)
{
	static const uint8_t read[10] = { 0x28, 0, 0, 0, 0, 16, 0, 0, 1, 0 };
	static const uint8_t write[10] = { 0x2a, 0, 0, 0, 0, 16, 0, 0, 1, 0 };
	uint64_t id = sc->hs_xactid;
	unsigned i;

	disk->length = dev->block_size;
	disk->cdb = read;
	CHECK(hv_storvsc_reset_lun(sc, NULL) == EINVAL);
	CHECK(hv_storvsc_reset_lun(NULL, dev) == EINVAL);
	CHECK(sc->hs_xactid == id && vmbus_rxbr_empty(&disk->host->rx));
	disk->recovery = 1;
	disk->reply = RESET_REJECT;
	CHECK(hv_storvsc_reset_lun(sc, dev) == EIO && disk->recovery == 2);
	CHECK(sc->hs_chan->ch_opened && sc->hs_xactid == id + 1);
	disk->recovery = 1;
	disk->reply = RESET_OK;
	CHECK(!hv_storvsc_reset_lun(sc, dev) && disk->recovery == 2);
	CHECK(sc->hs_xactid == id + 2);
	disk->recovery = 0;
	disk->reply = ABORTED_IO;
	CHECK(hv_storvsc_read_10(sc, dev, io, 16, 1) == ECANCELED);
	CHECK(!io->result.reset && !io->result.transferred && io->result.srb_status == 2);
	CHECK(sc->hs_xactid == id + 3);

	/* Complete late in both orders. The late success cannot change the
	 * failed request's byte count or become the next request's reply. */
	sc->hs_rescan = 0;
	if (!disk->lun) {
		disk->cdb = write;
		disk->reply = RESET_FIRST;
		for (i = 0; i < disk->length; i++)
			io->data[i] = write_byte(i);
		CHECK(hv_storvsc_write_10(sc, dev, io, 16, 1) == ETIMEDOUT);
	} else {
		disk->reply = ORIGINAL_FIRST;
		CHECK(hv_storvsc_read_10(sc, dev, io, 16, 1) == EINTR);
		CHECK(sc->hs_rescan);
		sc->hs_rescan = 0;
	}
	CHECK(io->result.reset && !io->result.transferred && io->result.residual == disk->length);
	CHECK(sc->hs_chan->ch_opened && disk->recovery == 3 && sc->hs_xactid == id + 5);
	CHECK(vmbus_rxbr_empty(&disk->host->rx) && vmbus_txbr_empty(&disk->host->tx));
	disk->recovery = 0;
	disk->cdb = read;
	disk->reply = GOOD_IO;
	CHECK(!hv_storvsc_read_10(sc, dev, io, 16, 1));
	CHECK(sc->hs_xactid == id + 6 && !io->result.reset && io->result.transferred == disk->length);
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
	CHECK(hyperv_dma_io(&dma, OFFSET, MAX_IO, &io) == 0);
	CHECK(io.offset == OFFSET && io.page_count == FRAMES);
	sc->hs_wait = scsi_step;
	sc->hs_wait_arg = &disk;
	exercise_notices(sc, &disk, &dev);
	exercise_report_luns(sc, &disk, &dev, &io);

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
		io.length = MAX_IO;
		CHECK(hv_storvsc_inquiry(sc, &dev, &io) == 0);
		CHECK(dev.type == (disk.lun ? 5 : 0) && dev.removable == disk.lun);
		CHECK(strcmp(dev.vendor, "Msft") == 0 && strcmp(dev.revision, "1.0") == 0);
		CHECK(strcmp(dev.product, disk.lun ? "Virtual DVD-ROM" : "Virtual Disk") == 0);
		CHECK(io.result.transferred == 36 && io.result.residual == 60);
		CHECK(hv_storvsc_read_10(sc, &dev, &io, 0, 1) == EINVAL);
		exercise_vpd(sc, &disk, &dev, &io);
		exercise_ready(sc, &disk, &dev, &io);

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
		if (!disk.lun) {
			exercise_large_disk(sc, &disk, &dev, &io);
			disk.cdb = capacity;
			disk.length = 8;
		}
		disk.reply = GOOD_IO;
		CHECK(hv_storvsc_read_capacity(sc, &dev, &io) == 0);
		CHECK(dev.blocks == (disk.lun ? 1024 : 0x89abcdf0));
		CHECK(dev.block_size == (disk.lun ? 2048 : 512));

		if (disk.lun == 0) {
			/* A full, unaligned 128 KiB read spans all 33 frames. */
			disk.cdb = read_disk;
			disk.length = MAX_IO;
			memset(disk.frames, 0xa5, FRAMES * FRAME);
			CHECK(hv_storvsc_read_10(sc, &dev, &io, 0x12345678, 256) == 0);
			CHECK(io.result.transferred == MAX_IO && io.result.residual == 0);
			for (i = 0; i < MAX_IO; i++)
				CHECK(io.data[i] == (uint8_t)(i + (i / FRAME)));
			CHECK(io.data[-1] == 0xa5 && io.data[MAX_IO] == 0xa5);
			exercise_writes(sc, &disk, &dev, &io);
			exercise_cache(sc, &disk, &dev, &io);
		}
		exercise_recovery(sc, &disk, &dev, &io);
	}

	/* Refuse invalid CDBs, geometry, buffer limits and mappings locally. */
	id = sc->hs_xactid;
	CHECK(hv_storvsc_sync_cache_10(sc, &dev, &io.result) == EOPNOTSUPP);
	CHECK(hv_storvsc_write_10_fua(sc, &dev, &io, 16, 1, true) == EOPNOTSUPP);
	CHECK(hv_storvsc_write_10(sc, &dev, &io, 16, 1) == EOPNOTSUPP);
	CHECK(hv_storvsc_write_16(sc, &dev, &io, 16, 1, true) == EOPNOTSUPP);
	CHECK(hv_storvsc_read_10(sc, &dev, &io, 0, 0) == EINVAL);
	CHECK(hv_storvsc_read_10(sc, &dev, &io, 0, 65536) == EINVAL);
	CHECK(hv_storvsc_read_10(sc, &dev, &io, 1023, 2) == EINVAL);
	CHECK(hv_storvsc_read_10(sc, &dev, &io, UINT32_MAX, 2) == EINVAL);
	CHECK(hv_storvsc_read_10(sc, &dev, &io, 0, 65) == EINVAL);
	io.length = 2047;
	CHECK(hv_storvsc_read_10(sc, &dev, &io, 16, 1) == EINVAL);
	io.length = MAX_IO;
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
		if (disk.reply == NO_IO)
			CHECK(disk.recovery == 3 && io.result.reset && !io.result.transferred);
	}
	CHECK(!sc->hs_chan->ch_opened && sc->hs_chan->ch_bufring_gpadl == 0);
	CHECK(sc->vmstor_proto_version == VMSTOR_INVALID_PROTOCOL_VERSION);
	CHECK(hv_storvsc_read_10(sc, &dev, &io, 16, 1) == EINVAL);
	free(allocation);
	sc->hs_wait = host_step;
	sc->hs_wait_arg = host;
}

static void
bad_flush(struct storvsc_softc *sc, struct storage_peer *host)
{
	static const uint8_t flush[10] = { 0x35 };
	struct storvsc_lun dev = { 42, 2, 5, 0 };
	struct scsi_peer disk = { 0 };
	struct storvsc_result result;
	uint64_t id = sc->hs_xactid;

	/* A no-data completion claiming even one transferred byte cannot
	 * confirm a flush. Reject the channel and refuse a second request. */
	dev.blocks = 4096;
	dev.block_size = 512;
	disk.cdb = flush;
	disk.host = host;
	disk.reply = OVERRUN;
	sc->hs_wait = scsi_step;
	sc->hs_wait_arg = &disk;
	CHECK(hv_storvsc_sync_cache_10(sc, &dev, &result) == EIO);
	CHECK(!result.transferred && !sc->hs_chan->ch_opened);
	CHECK(sc->vmstor_proto_version == VMSTOR_INVALID_PROTOCOL_VERSION);
	CHECK(hv_storvsc_sync_cache_10(sc, &dev, &result) == EINVAL);
	CHECK(sc->hs_xactid == id + 1);
	sc->hs_wait = host_step;
	sc->hs_wait_arg = host;
}

enum final_test {
	NORMAL_CLOSE, BAD_FLUSH, UNKNOWN_NOTICE, SHORT_NOTICE, TAGGED_NOTICE, IDLE_COMPLETION,
	BAD_RECOVERY, WRONG_SIZE_NOTICE
};

static void
bad_recovery(struct storvsc_softc *sc, struct storage_peer *host)
{
	static const uint8_t ready[6] = { 0 };
	struct storvsc_lun dev = { 42, 2, 5, 0 };
	struct scsi_peer disk = { 0 };
	struct storvsc_result result;
	uint64_t id = sc->hs_xactid;

	disk.host = host;
	disk.cdb = ready;
	disk.reply = DUPLICATE_RESET;
	sc->hs_wait = scsi_step;
	sc->hs_wait_arg = &disk;
	CHECK(hv_storvsc_test_unit_ready(sc, &dev, &result) == ETIMEDOUT);
	CHECK(disk.recovery == 3 && result.reset && !sc->hs_chan->ch_opened);
	CHECK(sc->hs_xactid == id + 2 && sc->vmstor_proto_version == VMSTOR_INVALID_PROTOCOL_VERSION);
	sc->hs_wait = host_step;
	sc->hs_wait_arg = host;
}

static void
bad_notice(struct storvsc_softc *sc, struct storage_peer *host, enum final_test test)
{
	uint64_t id = sc->hs_xactid;

	switch (test) {
	case UNKNOWN_NOTICE:
		post_notice(host, 6, 0xff, 0, false);
		break;
	case SHORT_NOTICE:
		post_notice(host, 6, 11, 0, true);
		break;
	case WRONG_SIZE_NOTICE:
		/* Send a complete ENUMERATE_BUS using the other protocol layout. */
		host->accepted = host->target >= 0x0501 ? 0x0402 : 0x0501;
		post_notice(host, 6, 11, 0, false);
		host->accepted = host->target;
		break;
	case TAGGED_NOTICE:
		post_notice(host, 6, 2, id, false);
		break;
	case IDLE_COMPLETION:
		post_notice(host, 11, 1, id, false);
		break;
	default:
		CHECK(0);
	}
	CHECK(hv_storvsc_poll(sc) == EIO);
	CHECK(!sc->hs_chan->ch_opened && !sc->hs_rescan && sc->hs_xactid == id);
	CHECK(sc->vmstor_proto_version == VMSTOR_INVALID_PROTOCOL_VERSION);
	CHECK(hv_storvsc_poll(sc) == EINVAL);
}

static void
exercise_connection(struct storvsc_softc *sc, unsigned version, unsigned queries,
    enum response response, int expected, unsigned calls, enum final_test test)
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
		else if (test == BAD_RECOVERY)
			bad_recovery(sc, &host);
		else if (test == BAD_FLUSH)
			bad_flush(sc, &host);
		else if (test != NORMAL_CLOSE)
			bad_notice(sc, &host, test);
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

static void
exercise(struct storvsc_softc *sc, unsigned version, unsigned queries,
    enum response response, int expected, unsigned calls)
{
	exercise_connection(sc, version, queries, response, expected, calls, NORMAL_CLOSE);
}

/* Exercise fields wider than the transport's transfer limit. Start with
 * dirty command buffers to catch stale reserved and control bytes. */
static void
check_command_buffers(void)
{
	static const uint8_t read10[] = {
		0x28, 0, 0x81, 0x23, 0x45, 0x67, 0, 0xab, 0xcd, 0
	};
	static const uint8_t write16[] = {
		0x8a, 8, 0x81, 0x23, 0x45, 0x67, 0x89, 0xab,
		0xcd, 0xef, 0x89, 0xab, 0xcd, 0xef, 0, 0
	};
	static const uint8_t sync10[] = {
		0x35, 0, 0x81, 0x23, 0x45, 0x67, 0, 0xab, 0xcd, 0
	};
	struct scsi_rw_10 r;
	struct scsi_rw_16 w;
	struct scsi_sync_cache sync;

	memset(&r, 0xa5, sizeof(r));
	scsi_read_write_10(&r, 1, 0, 0x81234567U, 0xabcd);
	CHECK(sizeof(r) == sizeof(read10) && !memcmp(&r, read10, sizeof(r)));
	memset(&w, 0xa5, sizeof(w));
	scsi_read_write_16(&w, 0, 8, 0x8123456789abcdefULL, 0x89abcdefU);
	CHECK(sizeof(w) == sizeof(write16) && !memcmp(&w, write16, sizeof(w)));
	memset(&sync, 0xa5, sizeof(sync));
	scsi_synchronize_cache(&sync, 0x81234567U, 0xabcd);
	CHECK(sizeof(sync) == sizeof(sync10) && !memcmp(&sync, sync10, sizeof(sync)));
}

int
main(void)
{
	struct storvsc_softc sc = { 0 };

	check_command_buffers();
	puts("PASS  SCSI command buffers, full-width block counts and cache ranges");

	/* Reuse the same client to catch size or version leakage on reconnect. */
	sc.hs_xactid = (uint64_t)1 << 32;
	exercise(&sc, 0x0602, 1, TEST_SCSI, 0, 4);
	exercise(&sc, 0x0600, 2, TEST_SCSI, 0, 5);
	exercise(&sc, 0x0501, 3, TEST_SCSI, 0, 6);
	exercise(&sc, 0x0402, 4, TEST_SCSI, 0, 7);
	exercise(&sc, 0x0200, 5, TEST_SCSI, 0, 8);
	puts("PASS  VSTOR 6.2, 6.0, 5.1, 4.2 and 2.0 with channel properties");
	puts("PASS  REPORT LUNS empty, sparse and full lists, malformed entries and rejection");
	puts("PASS  INQUIRY, READ CAPACITY(10) and READ(10) on disk and DVD");
	puts("PASS  VPD serial numbers, LU designator ranking, short replies and malformed pages");
	puts("PASS  TEST UNIT READY, autosense, explicit REQUEST SENSE and short replies on disk and DVD");
	puts("PASS  33-frame reads, transfer limits, sense and failed completions");
	puts("PASS  WRITE(10) data-out, 33-frame payload, limits, write protection and short completion");
	puts("PASS  READ CAPACITY(16), READ(16) and WRITE(16), high LBAs, FUA and overflow checks");
	puts("PASS  LUN reset addressing, rejection and terminal host abort");
	puts("PASS  late read and write completions in either reset order, notices and no replay");
	exercise_connection(&sc, 0x0602, 1, ACCEPT, 0, 4, BAD_RECOVERY);
	puts("PASS  bounded recovery closes on missing original completion or duplicate reset ACK");
	exercise_connection(&sc, 0x0602, 1, ACCEPT, 0, 4, BAD_FLUSH);
	exercise_connection(&sc, 0x0200, 5, ACCEPT, 0, 8, BAD_FLUSH);
	puts("PASS  SYNCHRONIZE CACHE(10), FUA reads and writes, cache errors and no silent retries");
	exercise_connection(&sc, 0x0602, 1, ACCEPT, 0, 4, UNKNOWN_NOTICE);
	exercise_connection(&sc, 0x0501, 3, ACCEPT, 0, 6, TAGGED_NOTICE);
	exercise_connection(&sc, 0x0402, 4, ACCEPT, 0, 7, SHORT_NOTICE);
	exercise_connection(&sc, 0x0501, 3, ACCEPT, 0, 6, WRONG_SIZE_NOTICE);
	exercise_connection(&sc, 0x0402, 4, ACCEPT, 0, 7, WRONG_SIZE_NOTICE);
	exercise_connection(&sc, 0x0200, 5, ACCEPT, 0, 8, IDLE_COMPLETION);
	puts("PASS  ENUMERATE_BUS and REMOVEDEVICE, idle and interleaved notices, malformed packets");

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
