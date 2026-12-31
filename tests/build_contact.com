$! SPDX-License-Identifier: BSD-2-Clause
$! Copyright (c) 2026, gdwnldsKSC
$! HVD6 protocol and register simulation. Never link the privileged backend.
$ on warning then exit $status
$ if f$search("[.tests]contact.dir") .eqs. "" then create/directory [.tests.contact]
$ options = "/standard=relaxed/define=(VMBUS_USER_TEST,HV_BOOT_DIAG,HV_BOOT_CONTACT)" + -
    "/include=([.port.include],[.port.vmbus],[.port.storvsc],[.tests]," + -
    "[.upstream.freebsd.sys.dev.hyperv.storvsc])"
$ cc 'options' /object=[.tests.contact]contact_test.obj [.tests]contact_test.c
$ cc 'options' /object=[.tests.contact]hyperv_machdep.obj [.port.vmbus]hyperv_machdep.c
$ cc 'options' /object=[.tests.contact]hyperv_x86.obj [.port.vmbus]hyperv_x86.c
$ cc 'options' /object=[.tests.contact]vmbus_platform.obj [.port.vmbus]vmbus_platform.c
$ cc 'options' /object=[.tests.contact]vmbus_transport.obj [.port.vmbus]vmbus_transport.c
$ cc 'options' /object=[.tests.contact]vmbus_intr.obj [.port.vmbus]vmbus_intr.c
$ cc 'options' /object=[.tests.contact]vmbus_br.obj [.port.vmbus]vmbus_br.c
$ link/executable=[.tests.contact]contact_test.exe -
    [.tests.contact]contact_test.obj,[.tests.contact]hyperv_machdep.obj, -
    [.tests.contact]hyperv_x86.obj,[.tests.contact]vmbus_platform.obj, -
    [.tests.contact]vmbus_transport.obj,[.tests.contact]vmbus_intr.obj, -
    [.tests.contact]vmbus_br.obj
$ run [.tests.contact]contact_test.exe
$ exit $status
