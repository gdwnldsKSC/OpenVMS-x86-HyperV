/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */
#ifndef VMBUS_LOOPBACK_H
#define VMBUS_LOOPBACK_H

#include <stdio.h>
#include "vmbus_brvar.h"

/* Only the two rings and their observable notification requests. */
struct vmbus_channel {
	struct vmbus_txbr ch_txbr;
	struct vmbus_rxbr ch_rxbr;
	unsigned tx_events;
	unsigned rx_events;
};

#define vmbus_chan_signal_tx(c) ((c)->tx_events++)
#define vmbus_chan_signal_rx(c) ((c)->rx_events++)
#define vmbus_chan_printf(c, ...) fprintf(stderr, __VA_ARGS__)
#define __predict_false(condition) (condition)

#endif /* VMBUS_LOOPBACK_H */
