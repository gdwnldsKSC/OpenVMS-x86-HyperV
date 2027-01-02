/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 *
 * One simulated primary channel. Decode posts by byte offset to avoid
 * reproducing a packing error in both the guest and its test peer.
 */
#include "channel_peer.h"

const uint64_t base_pfn = ((uint64_t)1 << 32) + 5;
const struct hyperv_guid storage = {{
	0xd9, 0x63, 0x61, 0xba, 0xa1, 0x04, 0x29, 0x4d,
	0xb6, 0x05, 0x72, 0xe2, 0xff, 0xb1, 0xdc, 0x7f
}};

uint32_t
word(const uint8_t *p)
{
	uint32_t value;

	memcpy(&value, p, sizeof(value));
	return value;
}

void
put(uint8_t *p, uint32_t value)
{
	memcpy(p, &value, sizeof(value));
}

int
post_message(void *arg, const void *data, size_t length)
{
	struct peer *host = arg;
	const uint8_t *p = data;
	unsigned n, limit, i;
	uint64_t pfn;
	size_t step = strlen(host->trace);

	CHECK(step + 1 < sizeof(host->trace) && host->reply == 0);
	CHECK(length >= 8 && length <= 240 && word(p + 4) == 0);
	switch (word(p)) {
	case 3: /* request offers */
		CHECK(length == 8);
		host->trace[step] = 'Q';
		host->reply = 1;
		host->offer = 0;
		return 0;
	case 8: /* one GPA range, ordered by ring offset */
		host->trace[step] = 'G';
		CHECK(length >= 28 && word(p + 8) == RELID);
		host->handle = word(p + 12);
		CHECK(host->handle != 0);
		CHECK(word(p + 16) == 0x10000 + 8 + 8 * host->pages);
		CHECK(word(p + 20) == FRAME * host->pages && word(p + 24) == 0);
		host->sent = 0;
		p += 28;
		length -= 28;
		limit = 26;
		break;
	case 9: /* continuation */
		host->trace[step] = 'S';
		CHECK(length >= 16 && word(p + 8) == 0);
		CHECK(word(p + 12) == host->handle && host->sent >= 26);
		if (host->fault == FAIL_CONTINUATION)
			return EIO;
		p += 16;
		length -= 16;
		limit = 28;
		break;
	case 5: /* open */
		host->trace[step] = 'O';
		CHECK(length == 148 && host->sent == host->pages);
		CHECK(word(p + 8) == RELID && word(p + 12) == host->handle);
		CHECK(word(p + 16) == host->handle && word(p + 20) == host->vp);
		CHECK(word(p + 24) == (host->tx_pages ? host->tx_pages : TX_PAGES));
		CHECK(memcmp(p + 28, host->open_data, sizeof(host->open_data)) == 0);
		host->reply = 6;
		return 0;
	case 7: /* close */
		host->trace[step] = 'C';
		CHECK(length == 12 && word(p + 8) == RELID);
		if (host->fail_first_close) {
			host->fail_first_close = false;
			return EIO;
		}
		return host->fault == FAIL_CLOSE ? EIO : 0;
	case 11: /* disconnect */
		host->trace[step] = 'D';
		CHECK(length == 16 && word(p + 8) == RELID);
		CHECK(word(p + 12) == host->handle);
		host->reply = 12;
		return 0;
	default:
		CHECK(0);
		return EIO;
	}

	n = host->pages - host->sent;
	if (n > limit)
		n = limit;
	CHECK(n > 0 && length == n * 8);
	for (i = 0; i < n; ++i) {
		memcpy(&pfn, p + 8 * i, sizeof(pfn));
		CHECK(pfn == (host->pfns ? host->pfns[host->sent] : base_pfn + host->sent));
		++host->sent;
	}
	if (host->sent == host->pages)
		host->reply = 10;
	return 0;
}

int
receive_message(void *arg, struct vmbus_message *msg)
{
	struct peer *host = arg;
	uint8_t *p = msg->msg_data;
	enum fault fault = host->fault;
	unsigned reply = host->reply;

	host->reply = 0;
	msg->msg_type = 1;
	msg->msg_dsize = 20;
	put(p, reply);
	switch (reply) {
	case 1:
		/* Unrelated device, matching subchannel, then primary. */
		if (++host->offer == 4) {
			if (fault == SCAN_TIMEOUT)
				return ETIMEDOUT;
			put(p, 4);
			msg->msg_dsize = 8;
			return 0;
		}
		host->reply = 1;
		msg->msg_dsize = fault == SHORT_OFFER ? 195 : 196;
		if (host->offer != 1 && fault != NO_PRIMARY)
			memcpy(p + 8, &storage, 16);
		p[24] = host->offer == 1 ? 0x59 : 0x5a;
		p[180] = (host->offer == 2);
		put(p + 184, fault == BAD_ID && host->offer == 3 ?
		    2048 : RELID - 3 + host->offer);
		put(p + 192, 0x123);
		return 0;
	case 10:
		put(p + 8, RELID);
		put(p + 12, host->handle + (fault == BAD_HANDLE));
		put(p + 16, fault == NEGATIVE_CONNECT);
		return 0;
	case 6:
		if (fault == LOST_OPEN)
			return ETIMEDOUT;
		if (fault == SHORT_OPEN)
			msg->msg_dsize = 16;
		put(p + 8, RELID + (fault == WRONG_CHANNEL));
		put(p + 12, host->handle - (fault == WRONG_OPEN_ID));
		put(p + 16, fault == NEGATIVE_OPEN || fault == FAILED_ROLLBACK);
		return 0;
	case 12:
		if (fault == FAILED_ROLLBACK)
			return ETIMEDOUT;
		msg->msg_dsize = host->disconnect_size ? host->disconnect_size : 12;
		put(p + 8, host->handle + (fault == WRONG_DISCONNECT));
		return 0;
	default:
		CHECK(0);
		return EIO;
	}
}
