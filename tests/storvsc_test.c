/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 *
 * Simulate the storage service on the far ends of the two VMBus rings.
 * Check the bytes independently of the driver's packet and version table.
 */
#include "channel_peer.h"
#include "storvsc.h"

enum response {
	ACCEPT, REJECT_BEGIN, REJECT_PROPERTIES, REJECT_END, BAD_OPERATION,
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
	exercise(&sc, 0x0602, 1, ACCEPT, 0, 4);
	exercise(&sc, 0x0600, 2, ACCEPT, 0, 5);
	exercise(&sc, 0x0501, 3, ACCEPT, 0, 6);
	exercise(&sc, 0x0402, 4, ACCEPT, 0, 7);
	exercise(&sc, 0x0200, 5, ACCEPT, 0, 8);
	puts("PASS  VSTOR 6.2, 6.0, 5.1, 4.2 and 2.0 with channel properties");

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
