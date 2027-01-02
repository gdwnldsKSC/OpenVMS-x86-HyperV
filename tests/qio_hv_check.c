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
static unsigned char buffer[2048];

/* The kernel's diagnostic output shares the serial console. Print the
 * service results together after the last driver trace has finished. */
struct operation {
	unsigned service, status, count;
	int issued;
};

struct result {
	unsigned assign, deassign;
	struct operation ack, read, release;
	int pvd;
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
check(struct dsc$descriptor_s *device, struct result *r, unsigned bytes, unsigned lbn)
{
	unsigned short channel = 0;
	int ok;

	r->assign = sys$assign(device, &channel, 0, 0);
	if (!(r->assign & 1))
		return (0);
	ok = request(channel, &r->ack, IO$_PACKACK, 0, 0);
	if (ok) {
		memset(buffer, 0, sizeof(buffer));
		ok = request(channel, &r->read, IO$_READLBLK, bytes, lbn);
		if (device == &dvd) {
			/* On an IOSB failure a signature is evidence of a copy only. */
			r->pvd = !memcmp(buffer, "\001CD001\001", 7);
			ok = ok && r->pvd;
		}
		memset(buffer, 0, sizeof(buffer));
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
		printf("HVD14 HVA%u %s service=%08X iosb=%04X count=%u\n",
		    unit, name, op->service, op->status, op->count);
}

static void
summary(unsigned unit, const struct result *r)
{
	printf("HVD14 HVA%u ASSIGN status=%08X\n", unit, r->assign);
	if (!(r->assign & 1))
		return;
	report(unit, "PACKACK", &r->ack);
	report(unit, "READLBLK", &r->read);
	if (unit == 2 && r->read.issued)
		printf("HVD14 HVA2 dvd-pvd=%d\n", r->pvd);
	report(unit, "AVAILABLE", &r->release);
	printf("HVD14 HVA%u DASSGN status=%08X\n", unit, r->deassign);
}

int
main(void)
{
	struct result a = { 0 }, b = { 0 };
	int disk_ok, dvd_ok;

	puts("HVD14 QIO_HV_CHECK");
	disk_ok = check(&disk, &a, 512, 0);
	dvd_ok = check(&dvd, &b, 2048, 64);
	summary(1, &a);
	summary(2, &b);
	printf("HVD14 QIO_HV_CHECK disk=%d dvd=%d\n", disk_ok, dvd_ok);
	return (disk_ok && dvd_ok ? EXIT_SUCCESS : EXIT_FAILURE);
}
