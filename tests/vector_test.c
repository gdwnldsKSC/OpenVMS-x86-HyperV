/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/* Fixed inputs only. Inspect the current guest's DIDT without allocating
 * a system vector. All changes below are to private test records. */
#include <vms_macros.h>
#include <cbbdef.h>
#include <busarraydef.h>
#include <crbdef.h>
#include <idbdef.h>
#include <vecdef.h>
#include <didtdef.h>
#include <hwscbdef.h>
#include "vms_vector.h"

#ifndef VMBUS_PRIVATE_ISR
#error The test vector provider must never be linked into the driver
#endif

extern unsigned char *EXE$GL_SCB;

static BUSARRAYENTRY bae;
static struct vms_vector grant;
static DIDT slot;
static int reply, result, requests;

static int
check_layout(void)
{
	const volatile DIDT *table;
	unsigned i, offset, seen = 0;

	if ((intptr_t)EXE$GL_SCB >= 0 || sizeof(DIDT) != DIDT$K_SIZE)
		return (EIO);
	table = (const volatile DIDT *)(EXE$GL_SCB + HWSCB$Q_IO_INTERRUPT_BASE);
	for (i = DIDT$K_MIN_DEV_VEC; i <= DIDT$K_MAX_DEV_VEC; ++i) {
		offset = table[i].didt$l_scb_offset;
		if (offset == 0)
			continue;
		if (offset != HWSCB$Q_IO_INTERRUPT_BASE + i * DIDT$K_SIZE)
			return (EIO);
		seen++;
	}
	return (seen ? 0 : EIO);
}

int
vms_test_next_vector(BUSARRAYENTRY *entry, int *number)
{
	requests++;
	if (entry != &bae)
		return (0);
	*number = reply;
	return (result);
}

const volatile DIDT *
vms_test_entry(unsigned number)
{
	return (number == reply ? &slot : NULL);
}

/* A rejected grant must not modify the BAE or issue a second request. */
static int
bad_grant(int vector, int status)
{
	struct vms_vector v = { 0 };
	int before = requests;

	reply = vector;
	result = status;
	if (vms_vector_alloc(&v, &bae) != EISCONN || v.bae != &bae ||
	    vms_vector_alloc(&v, &bae) != EISCONN || requests != before + 1 ||
	    v.published || bae.busarray$l_ivec || bae.busarray$l_scb_offset)
		return (EIO);
	return (0);
}

int
test_vector_install(struct vms_irq *irq, CRB *crb, IDB *idb)
{
	struct vms_vector second = { 0 };
	VEC *vec = (VEC *)&crb->crb$l_intd[0];
	int before;

	if (check_layout())
		return (EIO);
	bae.busarray$l_gsin = 1;
	if (vms_vector_alloc(&grant, &bae) != EBUSY)
		return (EIO);
	bae.busarray$l_gsin = 0;
	bae.busarray$v_msi = 1;
	if (vms_vector_alloc(&grant, &bae) != EBUSY)
		return (EIO);
	bae.busarray$v_msi = 0;
	bae.busarray$l_ivec = 96;
	if (vms_vector_alloc(&grant, &bae) != EBUSY || requests != 0)
		return (EIO);
	bae.busarray$l_ivec = 0;
	reply = -1;
	result = 0;
	if (vms_vector_alloc(&grant, &bae) != ENOSPC || grant.bae || requests != 1)
		return (EIO);

	if (bad_grant(31, 1) || bad_grant(224, 1) || bad_grant(80, 0))
		return (EIO);
	slot.didt$l_vec = (int)(intptr_t)vec;
	if (bad_grant(64, 1))
		return (EIO);
	slot.didt$l_vec = 0;
	slot.didt$q_isr = 1;
	if (bad_grant(64, 1))
		return (EIO);
	slot.didt$q_isr = 0;
	slot.didt$l_scb_offset = 0x1240;
	if (bad_grant(64, 1))
		return (EIO);
	slot.didt$l_scb_offset = 0;

	/* One fresh allocation before the executive connects the controller. */
	reply = 0x91;
	result = 1;
	before = requests;
	if (vms_vector_alloc(&grant, &bae) || !grant.published ||
	    bae.busarray$l_ivec != reply || bae.busarray$l_scb_offset != 0x1110 ||
	    vms_vector_alloc(&grant, &bae) || requests != before + 1 ||
	    vms_vector_alloc(&second, &bae) != EBUSY || requests != before + 1)
		return (EIO);
	if (vms_vector_install(&grant, irq, crb, idb) != EBUSY)
		return (EIO);

	/* Simulate only the executive's controller connection. */
	bae.busarray$ps_crb = crb;
	idb->idb$l_vector = bae.busarray$l_scb_offset;
	slot.didt$l_scb_offset = idb->idb$l_vector;
	if (vms_vector_install(&grant, irq, crb, idb) != EBUSY)
		return (EIO);
	slot.didt$l_vec = (int)(intptr_t)vec;
	if (vms_vector_install(&grant, irq, crb, idb))
		return (EIO);
	return (0);
}

int
test_vector_remove(struct vms_irq *irq, CRB *crb, IDB *idb)
{
	unsigned number;
	int before = requests;

	/* The controller could have lost its route while SynIC was down. */
	slot.didt$l_vec = 0;
	if (irq->ops.bind(irq, vmbus_handle_intr, irq, &number) != EBUSY ||
	    vms_irq_remove(irq) != EBUSY)
		return (EIO);
	slot.didt$l_vec = (int)(intptr_t)&crb->crb$l_intd[0];
	idb->idb$l_vector += 16;
	if (vms_irq_remove(irq) != EBUSY)
		return (EIO);
	idb->idb$l_vector -= 16;
	bae.busarray$l_ivec++;
	if (vms_vector_alloc(&grant, &bae) != EISCONN ||
	    vms_irq_remove(irq) != EBUSY)
		return (EIO);
	bae.busarray$l_ivec--;
	if (vms_irq_remove(irq) || vms_vector_alloc(&grant, &bae) ||
	    vms_vector_install(&grant, irq, crb, idb) || vms_irq_remove(irq) ||
	    !grant.published || requests != before)
		return (EIO);
	return (0);
}
