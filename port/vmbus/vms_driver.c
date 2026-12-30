/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */

/* Unit zero controls XBUS. Only discovered disks accept direct I/O. */
#include "vms_disk.h"
#include <adpdef.h>
#include <ssdef.h>
#include <spldef.h>
#include <dcdef.h>
#include <ddtdef.h>
#include <dptdef.h>
#include <fdtdef.h>
#include <iodef.h>
#include <vms_drivers.h>

extern DPT driver$dpt;
extern DDT driver$ddt;
extern FDT driver$fdt;

void
hv_reinit(CRB *crb, DDB *ddb, IDB *idb, ORB *orb, UCB *ucb)
{
	if (ddb != NULL)
		ddb->ddb$ps_ddt = &driver$ddt;
}

void
hv_structure(CRB *crb, DDB *ddb, IDB *idb, ORB *orb, UCB *ucb)
{
	hv_reinit(crb, ddb, idb, orb, ucb);
	if (ucb != NULL) {
		ucb->ucb$b_flck = SPL$C_IOLOCK8;
		ucb->ucb$b_dipl = 21;
		ucb->ucb$b_devclass = ucb->ucb$w_unit ? DC$_MISC : DC$_BUS;
		ucb->ucb$v_online = 0;
	}
}

int
driver$init_tables(void)
{
	ini_dpt_name(&driver$dpt, "HVDRIVER");
	ini_dpt_adapt(&driver$dpt, AT$_XBUS);
	ini_dpt_flags(&driver$dpt, DPT$M_NOUNLOAD);
	ini_dpt_defunits(&driver$dpt, HV_UNITS);
	ini_dpt_maxunits(&driver$dpt, HV_UNITS);
	ini_dpt_ucbsize(&driver$dpt, sizeof(struct hv_unit));
	ini_dpt_struc_init(&driver$dpt, hv_structure);
	ini_dpt_struc_reinit(&driver$dpt, hv_reinit);
	ini_dpt_end(&driver$dpt);
	ini_ddt_ctrlinit(&driver$ddt, hv_ctrlinit);
	ini_ddt_unitinit(&driver$ddt, hv_unitinit);
	ini_ddt_start(&driver$ddt, hv_qio_start);
	ini_ddt_end(&driver$ddt);
	ini_fdt_act(&driver$fdt, IO$_READLBLK, hv_qio_fdt, DIRECT_64);
	ini_fdt_act(&driver$fdt, IO$_READPBLK, hv_qio_fdt, DIRECT_64);
	ini_fdt_act(&driver$fdt, IO$_WRITELBLK, hv_qio_fdt, DIRECT_64);
	ini_fdt_act(&driver$fdt, IO$_WRITEPBLK, hv_qio_fdt, DIRECT_64);
	ini_fdt_act(&driver$fdt, IO$_FLUSH, hv_qio_fdt, DIRECT);
	ini_fdt_act(&driver$fdt, IO$_PACKACK, hv_qio_fdt, DIRECT);
	ini_fdt_act(&driver$fdt, IO$_AVAILABLE, hv_qio_fdt, DIRECT);
	ini_fdt_end(&driver$fdt);
	return (SS$_NORMAL);
}
