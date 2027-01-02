$! SPDX-License-Identifier: BSD-2-Clause
$! Copyright (c) 2026, gdwnldsKSC
$! HVD15 protocol and read-only SCSI simulation. No privileged backend.
$ on warning then exit $status
$ if f$search("[.tests]contact.dir") .eqs. "" then create/directory [.tests.contact]
$ options = "/standard=relaxed/define=(VMBUS_USER_TEST,HV_BOOT_DIAG,HV_BOOT_CONTACT)" + -
    "/include=([.port.include],[.port.vmbus],[.port.vmbus.x86],[.port.storvsc],[.tests]," + -
    "[.upstream.freebsd.sys.dev.hyperv.storvsc])"
$ cc 'options' /object=[.tests.contact]contact_test.obj [.tests]contact_test.c
$ cc 'options' /object=[.tests.contact]hyperv_machdep.obj [.port.vmbus]hyperv_machdep.c
$ cc 'options' /object=[.tests.contact]hyperv_x86.obj [.port.vmbus]hyperv_x86.c
$ cc 'options' /object=[.tests.contact]vmbus_platform.obj [.port.vmbus]vmbus_platform.c
$ cc 'options' /object=[.tests.contact]vmbus_transport.obj [.port.vmbus]vmbus_transport.c
$ cc 'options' /object=[.tests.contact]vmbus_intr.obj [.port.vmbus]vmbus_intr.c
$ cc 'options' /object=[.tests.contact]vmbus_br.obj [.port.vmbus]vmbus_br.c
$ cc 'options' /object=[.tests.contact]vmbus.obj [.port.vmbus]vmbus.c
$ cc 'options' /object=[.tests.contact]vmbus_chan.obj [.port.vmbus]vmbus_chan.c
$ cc 'options' /object=[.tests.contact]hyperv_busdma.obj [.port.vmbus]hyperv_busdma.c
$ cc 'options' /object=[.tests.contact]vms_children.obj [.port.vmbus]vms_children.c
$ cc 'options' /object=[.tests.contact]channel_peer.obj [.tests]channel_peer.c
$ cc 'options' /object=[.tests.contact]scsi_all.obj [.port.storvsc]scsi_all.c
$ cc 'options' /object=[.tests.contact]hv_storvsc_drv_freebsd.obj -
    [.port.storvsc]hv_storvsc_drv_freebsd.c
$ link/executable=[.tests.contact]contact_test.exe -
    [.tests.contact]contact_test.obj,[.tests.contact]hyperv_machdep.obj, -
    [.tests.contact]hyperv_x86.obj,[.tests.contact]vmbus_platform.obj, -
    [.tests.contact]vmbus_transport.obj,[.tests.contact]vmbus_intr.obj, -
    [.tests.contact]vmbus_br.obj,[.tests.contact]vmbus.obj,[.tests.contact]vmbus_chan.obj, -
    [.tests.contact]hyperv_busdma.obj,[.tests.contact]vms_children.obj,[.tests.contact]channel_peer.obj, -
    [.tests.contact]scsi_all.obj,[.tests.contact]hv_storvsc_drv_freebsd.obj
$ run [.tests.contact]contact_test.exe
$ exit $status
