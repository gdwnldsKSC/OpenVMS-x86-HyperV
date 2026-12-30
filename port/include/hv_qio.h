/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */
#ifndef HV_QIO_H
#define HV_QIO_H

/* HVDRIVER extension for IO$_READLBLK, IO$_READPBLK, IO$_WRITELBLK
 * and IO$_WRITEPBLK. Pass by value in P4, or pass zero for normal I/O.
 * FUA applies to this transfer. Use IO$_FLUSH for the entire LUN. */
#define HV_QIO_FUA 1U

#endif /* HV_QIO_H */
