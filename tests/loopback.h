/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */
#ifndef VMBUS_LOOPBACK_H
#define VMBUS_LOOPBACK_H

#include <stdio.h>
#include "vmbus_chanvar.h"

#define vmbus_chan_signal_tx(c) ((c)->tx_events++)
#define vmbus_chan_signal_rx(c) ((c)->rx_events++)
#define vmbus_chan_printf(c, ...) fprintf(stderr, __VA_ARGS__)
#define __predict_false(condition) (condition)

#endif /* VMBUS_LOOPBACK_H */
