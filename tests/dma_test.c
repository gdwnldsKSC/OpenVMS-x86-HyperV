/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

#include "channel_peer.h"
#include "hyperv_busdma.h"
#include "storvsc.h"

int
main(void)
{
	uint8_t *buffer = malloc(5 * FRAME), *va;
	struct hyperv_segment segs[2] = { { 0, 8192 }, { 0, 8192 } };
	struct hyperv_dma dma = { 0 };
	struct vmbus_chan_br br = { 0 };
	struct storvsc_io io = { 0 };
	uint64_t pages[4];

	CHECK(buffer != NULL);
	va = (uint8_t *)(((uintptr_t)buffer + FRAME - 1) & ~(uintptr_t)(FRAME - 1));
	segs[0].ds_addr = (uint64_t)1 << 44;
	segs[1].ds_addr = (uint64_t)1 << 36;
	CHECK(hyperv_dma_load(&dma, va, 16384, segs, 2, pages, 3) == ENOBUFS);
	CHECK(hyperv_dma_load(&dma, va, 16384, segs, 1, pages, 4) == EINVAL);
	segs[1].ds_addr++;
	CHECK(hyperv_dma_load(&dma, va, 16384, segs, 2, pages, 4) == EINVAL);
	segs[1].ds_addr = UINT64_MAX - 4095;
	CHECK(hyperv_dma_load(&dma, va, 16384, segs, 2, pages, 4) == EINVAL);
	segs[1].ds_addr = segs[0].ds_addr + FRAME;
	CHECK(hyperv_dma_load(&dma, va, 16384, segs, 2, pages, 4) == EINVAL);
	CHECK(dma.vaddr == NULL);
	segs[1].ds_addr = (uint64_t)1 << 36;
	CHECK(hyperv_dma_load(&dma, va, 16384, segs, 2, pages, 4) == 0);
	/* Reject a second load before it can overwrite the borrowed PFN list. */
	CHECK(hyperv_dma_load(&dma, va + 8192, 8192, segs + 1, 1, pages, 4) == EINVAL);
	CHECK(dma.pool == NULL && dma.allocated == 0);
	CHECK(hyperv_dma_rings(&dma, FRAME, &br) == EINVAL);
	CHECK(hyperv_dma_rings(&dma, 8192, &br) == 0);
	CHECK(br.cbr == va && br.cbr_page_count == 4 && br.cbr_pages == pages);
	CHECK(br.cbr_txsz == 8192 && br.cbr_rxsz == 8192 && br.cbr_paddr == segs[0].ds_addr);
	CHECK(pages[0] == ((uint64_t)1 << 32) && pages[1] == pages[0] + 1);
	CHECK(pages[2] == ((uint64_t)1 << 24) && pages[3] == pages[2] + 1);
	CHECK(hyperv_dma_io(&dma, 8191, 8194, &io) == EINVAL);
	CHECK(hyperv_dma_io(&dma, 1, UINT32_MAX, &io) == EINVAL);
	CHECK(hyperv_dma_io(&dma, 8191, 8193, &io) == 0);
	CHECK(io.data == va + 8191 && io.pages == pages + 1 && io.length == 8193);
	CHECK(io.page_count == 3 && io.offset == 4095);

	/* Borrow a subrange that begins partway into a frame. */
	memset(&dma, 0, sizeof(dma));
	segs[0].ds_addr += 4095;
	segs[0].ds_len -= 4095;
	CHECK(hyperv_dma_load(&dma, va + 4095, 12289, segs, 2, pages, 4) == 0);
	CHECK(hyperv_dma_rings(&dma, 8192, &br) == EINVAL);
	CHECK(hyperv_dma_io(&dma, 1, 4096, &io) == 0);
	CHECK(io.page_count == 1 && io.offset == 0 && io.pages == pages + 1);
	free(buffer);
	puts("PASS  physical extents, 4 KiB frames, ring and SCSI mappings");
	return EXIT_SUCCESS;
}
