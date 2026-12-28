/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/* Driver-owned nonpaged memory. The executive headers are supplied on
 * the build machine. Never translate pageable process addresses here. */
#include <vms_macros.h>
#include <iobddef.h>
#include <extdef.h>
#include <exe_routines.h>
#include <ioc_routines.h>
#include "vmbus_transport.h"

#ifndef VMBUS_KERNEL
#error This module requires the kernel binding
#endif

/* Limit each allocation to the largest single VMBus GPA range. */
#define HV_MAX_FRAMES ((UINT16_MAX - sizeof(struct vmbus_gpa_range)) / 8)

static int
vms_dma_map(struct hyperv_dma *dma, void *va, uint32_t size, uint64_t *pfns,
    struct hyperv_segment *segs, uint32_t count)
{
	IOBD_PQ iobd = NULL;
	EXT_PQ ext = NULL;
	uint32_t n = 0, left = size;
	int status, offset, error = EIO;

	status = ioc$create_iobd(va, size, IOBD$M_NORESWAIT, &iobd);
	if (!(status & 1))
		return (ENOMEM);
	status = ioc$first_extent(iobd, &ext, &offset);
	if (!(status & 1) || offset != 0 || ext == NULL)
		goto out;

	/* Each extent already starts at the first mapped byte. An extent can
	 * span several OpenVMS pages. Bound the walk by both count and bytes. */
	while (left != 0) {
		if (n == count || ext->ext$l_mbz != 0 || ext->ext$l_length <= 0 ||
		    ext->ext$l_length > left)
			goto out;
		segs[n].ds_addr = ext->ext$q_address;
		segs[n].ds_len = ext->ext$l_length;
		left -= segs[n++].ds_len;
		ext++;
	}
	error = hyperv_dma_load(dma, va, size, segs, n, pfns, count);
out:
	ioc$release_iobd(iobd);
	return (error);
}

int
hyperv_dma_alloc(struct hyperv_dma *dma, uint32_t size)
{
	struct hyperv_segment *segs;
	uint64_t *pfns;
	uint32_t count, metadata, bytes;
	int32 actual;
	int error;
	void *pool, *va;

	if (dma == NULL || size == 0 || size > HV_MAX_FRAMES * VMBUS_PAGE_SIZE)
		return (EINVAL);
	if (dma->vaddr != NULL || dma->pool != NULL)
		return (EBUSY);
	count = (size + VMBUS_PAGE_MASK) >> VMBUS_PAGE_SHIFT;
	metadata = count * (sizeof(*pfns) + sizeof(*segs));
	bytes = metadata + VMBUS_PAGE_MASK + count * VMBUS_PAGE_SIZE;
	if (!(exe_std$alononpaged(bytes, &actual, &pool) & 1))
		return (ENOMEM);

	/* Keep metadata outside of every frame that the host can access. */
	pfns = pool;
	segs = (struct hyperv_segment *)(pfns + count);
	va = (void *)(((uintptr_t)pool + metadata + VMBUS_PAGE_MASK) &
	    ~(uintptr_t)VMBUS_PAGE_MASK);
	error = vms_dma_map(dma, va, size, pfns, segs, count);
	if (error != 0) {
		exe_std$deanonpgdsiz(pool, actual);
		return (error);
	}
	dma->pool = pool;
	dma->allocated = actual;
	memset(va, 0, count * VMBUS_PAGE_SIZE);
	return (0);
}

void
hyperv_dma_free(struct hyperv_dma *dma)
{
	if (dma != NULL && dma->pool != NULL) {
		exe_std$deanonpgdsiz(dma->pool, dma->allocated);
		memset(dma, 0, sizeof(*dma));
	}
}

/* FreeBSD vmbus_dma_alloc layout for one VP plus the post/signal input.
 * Release in reverse order on partial allocation or confirmed teardown. */
int
vmbus_dma_alloc(struct vmbus_transport *t)
{
	unsigned i;
	int error;

	if (t == NULL)
		return (EINVAL);
	if (t->owner != NULL || t->hypercall != NULL || t->intr != NULL)
		return (EBUSY);
	{
		struct hyperv_dma *pages[] = {
		    &t->msg, &t->event, &t->shared, &t->mnf1, &t->mnf2, &t->input
		};

		for (i = 0; i < sizeof(pages) / sizeof(pages[0]); i++) {
			error = hyperv_dma_alloc(pages[i], VMBUS_PAGE_SIZE);
			if (error) {
				while (i > 0)
					hyperv_dma_free(pages[--i]);
				return (error);
			}
		}
	}
	return (0);
}

int
vmbus_dma_free(struct vmbus_transport *t)
{
	if (t == NULL)
		return (EINVAL);
	if (t->owner != NULL || t->hypercall != NULL || t->intr != NULL)
		return (EBUSY);
	hyperv_dma_free(&t->input);
	hyperv_dma_free(&t->mnf2);
	hyperv_dma_free(&t->mnf1);
	hyperv_dma_free(&t->shared);
	hyperv_dma_free(&t->event);
	hyperv_dma_free(&t->msg);
	return (0);
}
