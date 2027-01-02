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

static int
request(unsigned short channel, unsigned unit, const char *name,
    unsigned function, unsigned bytes, unsigned lbn)
{
	iosb completion = { 0 };
	unsigned status, count = 0;

	status = sys$qiow(EFN$C_ENF, channel, function, &completion, 0, 0,
	    bytes ? buffer : NULL, bytes, lbn, 0, 0, 0);
	memcpy(&count, (unsigned char *)&completion + 2, sizeof(count));
	printf("HVD13 HVA%u %s service=%08X iosb=%04X count=%u\n",
	    unit, name, status, (unsigned)completion.iosb$w_status, count);
	return ((status & 1) && (completion.iosb$w_status & 1) && count == bytes);
}

static int
check(struct dsc$descriptor_s *device, unsigned unit, unsigned bytes, unsigned lbn)
{
	unsigned short channel = 0;
	unsigned status;
	int ok;

	status = sys$assign(device, &channel, 0, 0);
	printf("HVD13 HVA%u ASSIGN status=%08X\n", unit, status);
	if (!(status & 1))
		return (0);
	ok = request(channel, unit, "PACKACK", IO$_PACKACK, 0, 0);
	if (ok) {
		memset(buffer, 0, sizeof(buffer));
		ok = request(channel, unit, "READLBLK", IO$_READLBLK, bytes, lbn);
		if (ok && unit == 2) {
			ok = !memcmp(buffer, "\001CD001\001", 7);
			printf("HVD13 HVA2 dvd-pvd=%d\n", ok);
		}
		memset(buffer, 0, sizeof(buffer));
		if (!request(channel, unit, "AVAILABLE", IO$_AVAILABLE, 0, 0))
			ok = 0;
	}
	status = sys$dassgn(channel);
	printf("HVD13 HVA%u DASSGN status=%08X\n", unit, status);
	return (ok && (status & 1));
}

int
main(void)
{
	int a, b;

	puts("HVD13 QIO_HV_CHECK");
	a = check(&disk, 1, 512, 0);
	b = check(&dvd, 2, 2048, 64);
	printf("HVD13 QIO_HV_CHECK disk=%d dvd=%d\n", a, b);
	return (a && b ? EXIT_SUCCESS : EXIT_FAILURE);
}
