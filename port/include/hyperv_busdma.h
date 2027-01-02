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

#ifndef _HYPERV_BUSDMA_H_
#define _HYPERV_BUSDMA_H_

#ifdef __VMS
#include "vmbus_reg.h"
#else
#include <sys/param.h>
#include <sys/bus.h>
#include <machine/bus.h>
#endif

struct hyperv_dma {
#ifdef __VMS
	/* One linear virtual range. paddr identifies its first byte only. */
	void		*vaddr;
	bus_addr_t	paddr;
	uint32_t	size;
	uint32_t	page_count;
	uint64_t	*pages;

	/* Original nonpaged allocation, retained until final release. */
	void		*pool;
	uint32_t	allocated;
#else
	bus_addr_t	hv_paddr;
	bus_dma_tag_t	hv_dtag;
	bus_dmamap_t	hv_dmap;
#endif
};

#ifdef __VMS
struct hyperv_segment {
	bus_addr_t	ds_addr;
	uint32_t	ds_len;
};

struct storvsc_io;
struct vmbus_transport;

/* A borrowed mapping never takes ownership of the buffer or PFN array. */
int hyperv_dma_load(struct hyperv_dma *, void *, uint32_t,
    const struct hyperv_segment *, uint32_t, uint64_t *, uint32_t);
int hyperv_dma_rings(const struct hyperv_dma *, uint32_t, struct vmbus_chan_br *);
int hyperv_dma_io(const struct hyperv_dma *, uint32_t, uint32_t, struct storvsc_io *);

#if defined(VMBUS_KERNEL) || (defined(VMBUS_USER_TEST) && defined(HV_BOOT_CONTACT))
/* Zero before allocation. Free only after the last host reference is gone. */
int hyperv_dma_alloc(struct hyperv_dma *, uint32_t);
void hyperv_dma_free(struct hyperv_dma *);
#endif
#ifdef VMBUS_KERNEL
int vmbus_dma_alloc(struct vmbus_transport *);
int vmbus_dma_free(struct vmbus_transport *);
#endif
#else
void		hyperv_dma_map_paddr(void *arg, bus_dma_segment_t *segs,
		    int nseg, int error);
#endif /* __VMS */

#endif	/* !_HYPERV_BUSDMA_H_ */
