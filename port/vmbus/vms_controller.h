/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */
#ifndef VMS_CONTROLLER_H
#define VMS_CONTROLLER_H

#include <vms_macros.h>
#include <cbbdef.h>
#include <busarraydef.h>
#include <crbdef.h>
#include <ddbdef.h>
#include <idbdef.h>
#include <orbdef.h>
#include <ucbdef.h>
#include "vms_vector.h"
#include "vmbus_platform.h"

int driver$init_tables(void);

void hv_structure(CRB *, DDB *, IDB *, ORB *, UCB *);
void hv_reinit(CRB *, DDB *, IDB *, ORB *, UCB *);
int hv_ctrlinit(IDB *, DDB *, CRB *);
int hv_unitinit(IDB *, UCB *);
int hv_discover(BUSARRAYENTRY *);

#endif
