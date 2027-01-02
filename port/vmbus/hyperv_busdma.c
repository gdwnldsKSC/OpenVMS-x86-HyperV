/*-
 * Copyright (c) 2016 Microsoft Corp.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice unmodified, this list of conditions, and the following
 *    disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 * IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT
 * NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 * THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#ifdef __VMS
#include <hyperv_busdma.h>
#include "storvsc.h"
#else
#include <sys/cdefs.h>
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>

#include <machine/bus.h>

#include <dev/hyperv/include/hyperv_busdma.h>

#define HYPERV_DMA_MASK	(BUS_DMA_WAITOK | BUS_DMA_NOWAIT | BUS_DMA_ZERO)
#endif

#ifdef __VMS
/* OpenVMS supplies all IOBD extents synchronously. Validate the full
 * frame list before publishing the address of the first byte. */
int
hyperv_dma_load(struct hyperv_dma *dma, void *va, uint32_t size,
    const struct hyperv_segment *segs, uint32_t nseg, uint64_t *pages,
    uint32_t capacity)
#else
void
hyperv_dma_map_paddr(void *arg, bus_dma_segment_t *segs, int nseg, int error)
#endif
{
#ifdef __VMS
	uint32_t i, j, left, count = 0, used = 0;
	bus_addr_t addr, *paddr;

	if (dma == NULL || va == NULL || size == 0 || segs == NULL ||
	    nseg == 0 || pages == NULL || dma->vaddr != NULL ||
	    ((segs[0].ds_addr ^ (uintptr_t)va) & VMBUS_PAGE_MASK) != 0 ||
	    (uintptr_t)va > UINTPTR_MAX - (size - 1))
		return (EINVAL);

	for (i = 0; i < nseg; i++) {
		addr = segs[i].ds_addr;
		left = segs[i].ds_len;
		if (left == 0 || left > size - used || addr > UINT64_MAX - (left - 1))
			return (EINVAL);
		/* A physical discontinuity is representable only between frames. */
		if (i != 0 && ((addr | (segs[0].ds_addr + used)) & VMBUS_PAGE_MASK))
			return (EINVAL);
		used += left;
		while (left != 0) {
			uint32_t bytes = VMBUS_PAGE_SIZE - (addr & VMBUS_PAGE_MASK);
			uint64_t pfn = addr >> VMBUS_PAGE_SHIFT;

			if (count == capacity)
				return (ENOBUFS);
			for (j = 0; j < count; j++)
				if (pages[j] == pfn)
					return (EINVAL);
			pages[count++] = pfn;
			if (bytes >= left)
				break;
			addr += bytes;
			left -= bytes;
		}
	}
	if (used != size)
		return (EINVAL);

	dma->vaddr = va;
	paddr = &dma->paddr;
#else
	bus_addr_t *paddr = arg;

	if (error)
		return;

	KASSERT(nseg == 1, ("too many segments %d!", nseg));
#endif /* __VMS */
	*paddr = segs->ds_addr;
#ifdef __VMS
	dma->size = size;
	dma->pages = pages;
	dma->page_count = count;
	return (0);
#endif
}

#ifdef __VMS
int
hyperv_dma_rings(const struct hyperv_dma *dma, uint32_t txsize,
    struct vmbus_chan_br *rings)
{
	if (dma == NULL || rings == NULL || dma->vaddr == NULL ||
	    dma->pages == NULL || dma->size > INT32_MAX ||
	    ((txsize | dma->size | dma->paddr) & VMBUS_PAGE_MASK) != 0 ||
	    txsize < 2 * VMBUS_PAGE_SIZE || txsize > dma->size ||
	    dma->size - txsize < 2 * VMBUS_PAGE_SIZE ||
	    dma->page_count != (dma->size >> VMBUS_PAGE_SHIFT))
		return (EINVAL);
	rings->cbr = dma->vaddr;
	rings->cbr_paddr = dma->paddr;
	rings->cbr_txsz = txsize;
	rings->cbr_rxsz = dma->size - txsize;
	rings->cbr_pages = dma->pages;
	rings->cbr_page_count = dma->page_count;
	return (0);
}

int
hyperv_dma_io(const struct hyperv_dma *dma, uint32_t offset, uint32_t length,
    struct storvsc_io *io)
{
	uint64_t start, end;
	uint32_t first, last;

	if (dma == NULL || io == NULL || dma->vaddr == NULL || dma->pages == NULL ||
	    length == 0 || offset >= dma->size || length > dma->size - offset)
		return (EINVAL);

	start = (dma->paddr & VMBUS_PAGE_MASK) + (uint64_t)offset;
	end = start + length - 1;
	/* At most UINT32_MAX bytes plus the initial offset, so indexes fit in 21 bits. */
	first = (uint32_t)(start >> VMBUS_PAGE_SHIFT);
	last = (uint32_t)(end >> VMBUS_PAGE_SHIFT);
	if (last >= dma->page_count)
		return (EINVAL);
	io->data = (uint8_t *)dma->vaddr + offset;
	io->length = length;
	io->pages = dma->pages + first;
	io->page_count = last - first + 1;
	io->offset = start & VMBUS_PAGE_MASK;
	return (0);
}
#endif /* __VMS */
