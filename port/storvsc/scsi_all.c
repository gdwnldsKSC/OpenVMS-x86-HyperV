/*-
 * Implementation of Utility functions for all SCSI device types.
 *
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 1997, 1998, 1999 Justin T. Gibbs.
 * Copyright (c) 1997, 1998, 2003 Kenneth D. Merry.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions, and the following disclaimer,
 *    without modification, immediately at the beginning of the file.
 * 2. The name of the author may not be used to endorse or promote products
 *    derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE FOR
 * ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

/* FreeBSD 14.3 sys/cam/scsi/scsi_all.c. The caller supplies the CDB
 * directly in place of a CAM CCB. */
#include <string.h>
#include "scsi_all.h"

void
scsi_test_unit_ready(struct scsi_test_unit_ready *scsi_cmd)
{
	memset(scsi_cmd, 0, sizeof(*scsi_cmd));
	scsi_cmd->opcode = TEST_UNIT_READY;
}

void
scsi_request_sense(struct scsi_request_sense *scsi_cmd, uint8_t dxfer_len)
{
	memset(scsi_cmd, 0, sizeof(*scsi_cmd));
	scsi_cmd->opcode = REQUEST_SENSE;
	scsi_cmd->length = dxfer_len;
}

void
scsi_inquiry(struct scsi_inquiry *scsi_cmd, uint16_t inq_len, int evpd,
    uint8_t page_code)
{
	memset(scsi_cmd, 0, sizeof(*scsi_cmd));
	scsi_cmd->opcode = INQUIRY;
	if (evpd) {
		scsi_cmd->byte2 |= SI_EVPD;
		scsi_cmd->page_code = page_code;
	}
	scsi_ulto2b(inq_len, scsi_cmd->length);
}

void
scsi_read_capacity(struct scsi_read_capacity *scsi_cmd)
{
	memset(scsi_cmd, 0, sizeof(*scsi_cmd));
	scsi_cmd->opcode = READ_CAPACITY;
}

void
scsi_read_capacity_16(struct scsi_read_capacity_16 *scsi_cmd, uint32_t rcap_buf_len)
{
	memset(scsi_cmd, 0, sizeof(*scsi_cmd));
	scsi_cmd->opcode = SERVICE_ACTION_IN;
	scsi_cmd->service_action = SRC16_SERVICE_ACTION;
	scsi_ulto4b(rcap_buf_len, scsi_cmd->alloc_len);
}

void
scsi_report_luns(struct scsi_report_luns *scsi_cmd, uint8_t select_report,
    uint32_t alloc_len)
{
	memset(scsi_cmd, 0, sizeof(*scsi_cmd));
	scsi_cmd->opcode = REPORT_LUNS;
	scsi_cmd->select_report = select_report;
	scsi_ulto4b(alloc_len, scsi_cmd->length);
}

void
scsi_synchronize_cache(struct scsi_sync_cache *scsi_cmd, uint32_t begin_lba,
    uint16_t lb_count)
{
	memset(scsi_cmd, 0, sizeof(*scsi_cmd));
	scsi_cmd->opcode = SYNCHRONIZE_CACHE;
	scsi_ulto4b(begin_lba, scsi_cmd->begin_lba);
	scsi_ulto2b(lb_count, scsi_cmd->lb_count);
}

/* Ten-byte branch of scsi_read_write. */
void
scsi_read_write_10(struct scsi_rw_10 *scsi_cmd, int read, uint8_t byte2,
    uint32_t lba, uint16_t block_count)
{
	scsi_cmd->opcode = read ? READ_10 : WRITE_10;
	scsi_cmd->byte2 = byte2;
	scsi_ulto4b(lba, scsi_cmd->addr);
	scsi_cmd->reserved = 0;
	scsi_ulto2b(block_count, scsi_cmd->length);
	scsi_cmd->control = 0;
}

/* Sixteen-byte branch of scsi_read_write. */
void
scsi_read_write_16(struct scsi_rw_16 *scsi_cmd, int read, uint8_t byte2,
    uint64_t lba, uint32_t block_count)
{
	scsi_cmd->opcode = read ? READ_16 : WRITE_16;
	scsi_cmd->byte2 = byte2;
	scsi_u64to8b(lba, scsi_cmd->addr);
	scsi_cmd->reserved = 0;
	scsi_ulto4b(block_count, scsi_cmd->length);
	scsi_cmd->control = 0;
}
