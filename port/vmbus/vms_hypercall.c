/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/* Driver-resident executable storage for the hypervisor's overlay.
 * PSECT_ATTR in the link options isolates this entire 8 KiB VMS page.
 * Only the first 4 KiB belongs to the hypercall interface. */
#include <vms_macros.h>
#include <iobddef.h>
#include <extdef.h>
#include <ioc_routines.h>
#include "vmbus_platform.h"

#ifndef VMBUS_KERNEL
#error Build with the executive headers on OpenVMS
#endif

#pragma extern_model save
#pragma extern_model strict_refdef "HV_CALL_PAGE" noshr
const unsigned char hv_call_page[8192] = { 1 };
#pragma extern_model restore

#pragma pointer_size save
#pragma pointer_size 64
uint64_t
vms_hypercall_address(void)
{
	return ((uint64_t)hv_call_page);
}
#pragma pointer_size restore

/* The caller supplies an isolated, resident system page. The temporary
 * IOBD describes just the 4 KiB used by the hypervisor. */
int
vms_hypercall_gpa(uint64_t va, uint64_t *gpa)
{
	IOBD_PQ iobd = NULL;
	EXT_PQ ext = NULL;
	int status, offset, error = EIO;

	if (gpa == NULL || (int64_t)va >= 0 ||
	    (va & (sizeof(hv_call_page) - 1)) != 0)
		return (EINVAL);
	status = ioc$create_iobd((VOID_PQ)va, VMBUS_PAGE_SIZE,
	    IOBD$M_NORESWAIT, &iobd);
	if (!(status & 1))
		return (EIO);
	status = ioc$first_extent(iobd, &ext, &offset);
	if ((status & 1) && offset == 0 && ext != NULL &&
	    ext->ext$l_mbz == 0 && ext->ext$l_length == VMBUS_PAGE_SIZE &&
	    (ext->ext$q_address & VMBUS_PAGE_MASK) == 0) {
		*gpa = ext->ext$q_address;
		error = 0;
	}
	ioc$release_iobd(iobd);
	return (error);
}

int
vmbus_vms_start(struct vmbus_platform *p, struct vmbus_transport *t,
    const struct vmbus_intr_ops *ops, void *arg, uint64_t guest_id)
{
	uint64_t va = vms_hypercall_address(), gpa = 0;
	int error;

	/* Process images are suitable for link and alignment tests only.
	 * Require an isolated, nonpaged system-space section in a driver. */
	if (!hyperv_identify())
		return (ENXIO);
	error = vms_hypercall_gpa(va, &gpa);
	if (error)
		return (error);

	return (vmbus_platform_start(p, t, ops, arg, va, gpa, guest_id));
}
