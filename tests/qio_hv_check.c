/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/* Run manually on the diagnostic DVD. Use physical names to bypass
 * logical name translation. Never mount a volume or display disk data. */
#include <descrip.h>
#include <efndef.h>
#include <iodef.h>
#include <iosbdef.h>
#include <starlet.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static $DESCRIPTOR(disk, "_HVA1:");
static $DESCRIPTOR(dvd, "_HVA2:");
/* Compare three overlapping reads against a full page from the same LUN.
 * The last two DVD reads include the ISO boot record at sector 17. */
#define PAGE_BYTES 4096
#define READS 4
struct sample {
	unsigned lbn, bytes;
};
static const struct sample disk_reads[READS] = {
	{ 0, PAGE_BYTES }, { 0, 512 }, { 1, 1024 }, { 7, 512 }
};
static const struct sample dvd_reads[READS] = {
	{ 64, PAGE_BYTES }, { 64, 2048 }, { 67, 1024 }, { 68, 512 }
};
static unsigned char buffer[PAGE_BYTES + 16], reference[PAGE_BYTES];

/* The kernel's diagnostic output shares the serial console. Print the
 * service results together after the last driver trace has finished. */
struct operation {
	unsigned service, status, count;
	int issued;
};

struct result {
	unsigned assign, deassign;
	struct operation ack, read[READS], release;
	int pvd, boot_record, matched;
};

static int
request(unsigned short channel, struct operation *op, unsigned function,
    unsigned bytes, unsigned lbn)
{
	iosb completion = { 0 };

	op->issued = 1;
	op->service = sys$qiow(EFN$C_ENF, channel, function, &completion, 0, 0,
	    bytes ? buffer : NULL, bytes, lbn, 0, 0, 0);
	op->status = completion.iosb$w_status;
	memcpy(&op->count, (unsigned char *)&completion + 2, sizeof(op->count));
	return ((op->service & 1) && (op->status & 1) && op->count == bytes);
}

static int
check_reads(unsigned short channel, struct result *r, const struct sample *samples)
{
	unsigned i, j;

	for (i = 0; i < READS; ++i) {
		unsigned bytes = samples[i].bytes, lbn = samples[i].lbn;
		unsigned offset = (lbn - samples[0].lbn) * 512;

		if (offset >= PAGE_BYTES || bytes > PAGE_BYTES - offset)
			return (0);
		/* Different fill on every read catches an untouched buffer even
		 * on a new disk whose entire first page contains zeroes. */
		memset(buffer, 0xa5 + i, sizeof(buffer));
		if (!request(channel, &r->read[i], IO$_READLBLK, bytes, lbn))
			return (0);
		for (j = bytes; j < sizeof(buffer); ++j)
			if (buffer[j] != 0xa5 + i)
				return (0);
		if (!i) {
			memcpy(reference, buffer, PAGE_BYTES);
			if (samples == dvd_reads) {
				r->pvd = !memcmp(reference, "\001CD001\001", 7);
				r->boot_record = !memcmp(reference + 2048, "\000CD001\001", 7);
				if (!r->pvd || !r->boot_record)
					return (0);
			}
		} else {
			if (memcmp(reference + offset, buffer, bytes))
				return (0);
			r->matched++;
		}
	}
	return (1);
}

static int
check(struct dsc$descriptor_s *device, struct result *r, const struct sample *samples)
{
	unsigned short channel = 0;
	int ok;

	r->assign = sys$assign(device, &channel, 0, 0);
	if (!(r->assign & 1))
		return (0);
	ok = request(channel, &r->ack, IO$_PACKACK, 0, 0);
	if (ok) {
		ok = check_reads(channel, r, samples);
		memset(buffer, 0, sizeof(buffer));
		memset(reference, 0, sizeof(reference));
		if (!request(channel, &r->release, IO$_AVAILABLE, 0, 0))
			ok = 0;
	}
	r->deassign = sys$dassgn(channel);
	return (ok && (r->deassign & 1));
}

static void
report(unsigned unit, const char *name, const struct operation *op)
{
	if (op->issued)
		printf("HVD15 HVA%u %s service=%08X iosb=%04X count=%u\n",
		    unit, name, op->service, op->status, op->count);
}

static void
summary(unsigned unit, const struct result *r, const struct sample *samples)
{
	unsigned i;

	printf("HVD15 HVA%u ASSIGN status=%08X\n", unit, r->assign);
	if (!(r->assign & 1))
		return;
	report(unit, "PACKACK", &r->ack);
	for (i = 0; i < READS && r->read[i].issued; ++i) {
		const struct operation *op = &r->read[i];

		printf("HVD15 HVA%u READLBLK lbn=%u bytes=%u service=%08X iosb=%04X count=%u\n",
		    unit, samples[i].lbn, samples[i].bytes, op->service, op->status, op->count);
	}
	if (i)
		printf("HVD15 HVA%u matched=%d/%d\n", unit, r->matched, READS - 1);
	if (unit == 2 && i)
		printf("HVD15 HVA2 dvd-pvd=%d boot-record=%d\n", r->pvd, r->boot_record);
	report(unit, "AVAILABLE", &r->release);
	printf("HVD15 HVA%u DASSGN status=%08X\n", unit, r->deassign);
}

int
main(void)
{
	struct result a = { 0 }, b = { 0 };
	int disk_ok, dvd_ok;

	puts("HVD15 QIO_HV_CHECK");
	disk_ok = check(&disk, &a, disk_reads);
	dvd_ok = check(&dvd, &b, dvd_reads);
	summary(1, &a, disk_reads);
	summary(2, &b, dvd_reads);
	printf("HVD15 QIO_HV_CHECK disk=%d dvd=%d\n", disk_ok, dvd_ok);
	return (disk_ok && dvd_ok ? EXIT_SUCCESS : EXIT_FAILURE);
}
