/*-
 * Largely written by Julian Elischer (julian@tfs.com)
 * for TRW Financial Systems.
 *
 * TRW Financial Systems, in accordance with their agreement with Carnegie
 * Mellon University, makes this software available to CMU to distribute
 * or use in any manner that they see fit as long as this message is kept with
 * the software. For this reason TFS also grants any other persons or
 * organisations permission to use or modify this software.
 *
 * TFS supplies this software to be publicly redistributed
 * on the understanding that TFS is not responsible for the correct
 * functioning of this software in any circumstances.
 *
 * Ported to run under 386BSD by Julian Elischer (julian@tfs.com) Sept 1992
 */

/* FreeBSD 14.3 sys/cam/scsi/scsi_all.h, disk CDB subset. */
#ifndef VMS_SCSI_ALL_H
#define VMS_SCSI_ALL_H

#include <stdint.h>

struct scsi_request_sense
{
	uint8_t opcode;
	uint8_t byte2;
#define	SRS_DESC	0x01
	uint8_t unused[2];
	uint8_t length;
	uint8_t control;
};

struct scsi_test_unit_ready
{
	uint8_t opcode;
	uint8_t byte2;
	uint8_t unused[3];
	uint8_t control;
};

struct scsi_inquiry
{
	uint8_t opcode;
	uint8_t byte2;
#define	SI_EVPD		0x01
	uint8_t page_code;
	uint8_t length[2];
	uint8_t control;
};

/* FreeBSD sys/cam/scsi/scsi_all.h, Vital Product Data subset. */
#define	SVPD_UNIT_SERIAL_NUMBER	0x80
#define	SVPD_DEVICE_ID		0x83
#define	SVPD_ID_CODESET_BINARY	0x01
#define	SVPD_ID_CODESET_ASCII	0x02
#define	SVPD_ID_CODESET_UTF8	0x03
#define	SVPD_ID_CODESET_MASK	0x0f
#define	SVPD_ID_ASSOC_LUN	0x00
#define	SVPD_ID_ASSOC_MASK	0x30
#define	SVPD_ID_TYPE_T10	0x01
#define	SVPD_ID_TYPE_EUI64	0x02
#define	SVPD_ID_TYPE_NAA	0x03
#define	SVPD_ID_TYPE_SCSI_NAME	0x08
#define	SVPD_ID_TYPE_MASK	0x0f
#define	SVPD_ID_NAA_IEEE_EXT		0x02
#define	SVPD_ID_NAA_LOCAL_REG		0x03
#define	SVPD_ID_NAA_IEEE_REG		0x05
#define	SVPD_ID_NAA_IEEE_REG_EXT	0x06

struct scsi_report_luns
{
	uint8_t opcode;
	uint8_t reserved1;
#define	RPL_REPORT_DEFAULT	0x00
	uint8_t select_report;
	uint8_t reserved2[3];
	uint8_t length[4];
	uint8_t reserved3;
	uint8_t control;
};

#define	RPL_LUNDATA_ATYP_PERIPH	0x00
#define	RPL_LUNDATA_ATYP_FLAT	0x40

struct scsi_sync_cache
{
	uint8_t opcode;
	uint8_t byte2;
	uint8_t begin_lba[4];
	uint8_t reserved;
	uint8_t lb_count[2];
	uint8_t control;
};

struct scsi_rw_10
{
	uint8_t opcode;
	uint8_t byte2;
#define	SRW10_FUA	0x08
	uint8_t addr[4];
	uint8_t reserved;
	uint8_t length[2];
	uint8_t control;
};

struct scsi_rw_16
{
	uint8_t opcode;
#define	SRW16_FUA	0x08
	uint8_t byte2;
	uint8_t addr[8];
	uint8_t length[4];
	uint8_t reserved;
	uint8_t control;
};

struct scsi_read_capacity
{
	uint8_t opcode;
	uint8_t byte2;
	uint8_t addr[4];
	uint8_t unused[2];
	uint8_t pmi;
	uint8_t control;
};

struct scsi_read_capacity_16
{
	uint8_t opcode;
#define	SRC16_SERVICE_ACTION	0x10
	uint8_t service_action;
	uint8_t addr[8];
	uint8_t alloc_len[4];
	uint8_t reladr;
	uint8_t control;
};

struct scsi_read_capacity_data
{
	uint8_t addr[4];
	uint8_t length[4];
};

struct scsi_read_capacity_data_long
{
	uint8_t addr[8];
	uint8_t length[4];
#define	SRC16_PROT_EN		0x01
	uint8_t prot;
	uint8_t prot_lbppbe;
	uint8_t lalba_lbp[2];
	uint8_t reserved[16];
};

typedef char check_report_luns[sizeof(struct scsi_report_luns) == 12 ? 1 : -1];
typedef char check_request_sense[sizeof(struct scsi_request_sense) == 6 ? 1 : -1];
typedef char check_test_unit_ready[sizeof(struct scsi_test_unit_ready) == 6 ? 1 : -1];
typedef char check_rw_16[sizeof(struct scsi_rw_16) == 16 ? 1 : -1];
typedef char check_capacity_16[sizeof(struct scsi_read_capacity_16) == 16 ? 1 : -1];
typedef char check_capacity_long[sizeof(struct scsi_read_capacity_data_long) == 32 ? 1 : -1];

#define	TEST_UNIT_READY		0x00
#define	REQUEST_SENSE		0x03
#define	INQUIRY			0x12
#define	READ_CAPACITY		0x25
#define	READ_10			0x28
#define	WRITE_10		0x2A
#define	SYNCHRONIZE_CACHE	0x35
#define	READ_16			0x88
#define	WRITE_16		0x8A
#define	SERVICE_ACTION_IN	0x9E
#define	REPORT_LUNS		0xA0
#define	SHORT_INQUIRY_LENGTH	36
#define	SCSI_STATUS_OK			0x00
#define	SCSI_STATUS_CHECK_COND		0x02
#define	SSD_ERRCODE			0x7F
#define	SSD_CURRENT_ERROR		0x70
#define	SSD_DEFERRED_ERROR		0x71
#define	SSD_DESC_CURRENT_ERROR		0x72
#define	SSD_DESC_DEFERRED_ERROR		0x73

static __inline void
scsi_ulto2b(uint32_t val, uint8_t *bytes)
{

	bytes[0] = (val >> 8) & 0xff;
	bytes[1] = val & 0xff;
}

static __inline void
scsi_ulto4b(uint32_t val, uint8_t *bytes)
{

	bytes[0] = (val >> 24) & 0xff;
	bytes[1] = (val >> 16) & 0xff;
	bytes[2] = (val >> 8) & 0xff;
	bytes[3] = val & 0xff;
}

static __inline void
scsi_u64to8b(uint64_t val, uint8_t *bytes)
{
	scsi_ulto4b((uint32_t)(val >> 32), bytes);
	scsi_ulto4b((uint32_t)val, bytes + 4);
}

static __inline uint32_t
scsi_4btoul(const uint8_t *bytes)
{
	uint32_t rv;

	rv = ((uint32_t)bytes[0] << 24) |
	     (bytes[1] << 16) |
	     (bytes[2] << 8) |
	     bytes[3];
	return (rv);
}

static __inline uint64_t
scsi_8btou64(const uint8_t *bytes)
{
	return (((uint64_t)scsi_4btoul(bytes) << 32) | scsi_4btoul(bytes + 4));
}

void scsi_test_unit_ready(struct scsi_test_unit_ready *);
void scsi_request_sense(struct scsi_request_sense *, uint8_t);
void scsi_inquiry(struct scsi_inquiry *, uint16_t, int, uint8_t);
void scsi_read_capacity(struct scsi_read_capacity *);
void scsi_read_capacity_16(struct scsi_read_capacity_16 *, uint32_t);
void scsi_report_luns(struct scsi_report_luns *, uint8_t, uint32_t);
void scsi_synchronize_cache(struct scsi_sync_cache *, uint32_t, uint16_t);
void scsi_read_write_10(struct scsi_rw_10 *, int, uint8_t, uint32_t, uint16_t);
void scsi_read_write_16(struct scsi_rw_16 *, int, uint8_t, uint64_t, uint32_t);

#endif /* VMS_SCSI_ALL_H */
