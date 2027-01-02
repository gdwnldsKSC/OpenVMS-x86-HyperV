$! SPDX-License-Identifier: BSD-2-Clause
$! Copyright (c) 2026, gdwnldsKSC
$! Process-private controller simulation. No kernel or hardware objects.
$ on warning then exit $status
$ if f$search("[.tests]controller.dir") .eqs. "" then create/directory [.tests.controller]
$ defs = "(VMBUS_KERNEL,VMBUS_PRIVATE_ISR)"
$ if p1 .eqs. "DIAG" then defs = "(VMBUS_KERNEL,VMBUS_PRIVATE_ISR,HV_BOOT_DIAG)"
$ if p1 .eqs. "CONTACT" then defs = "(VMBUS_KERNEL,VMBUS_PRIVATE_ISR,HV_BOOT_DIAG,HV_BOOT_CONTACT)"
$ if (p1 .nes. "") .and. (p1 .nes. "DIAG") .and. (p1 .nes. "CONTACT") then exit 44
$ options = "/standard=relaxed/define=" + defs + -
    "/assume=noclean_parameters/instruction=nofloat/pointer_size=32/names=shortened" + -
    "/include=([.port.include],[.port.vmbus],[.port.vmbus.x86],[.port.storvsc],[.tests])"
$ cc 'options' /object=[.tests.controller]vms_driver.obj -
    [.port.vmbus]vms_driver.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.controller]vms_disk.obj -
    [.port.vmbus]vms_disk.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.controller]vms_qio.obj -
    [.port.vmbus]vms_qio.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.controller]qio_test.obj -
    [.tests]qio_test.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.controller]vms_controller.obj -
    [.port.vmbus]vms_controller.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.controller]vms_dispatch.obj -
    [.port.vmbus]vms_dispatch.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.controller]vms_vector.obj -
    [.port.vmbus]vms_vector.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.controller]controller_test.obj -
    [.tests]controller_test.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.controller]vms_children.obj -
    [.port.vmbus]vms_children.c
$ cc 'options' /object=[.tests.controller]scsi_all.obj -
    [.port.storvsc]scsi_all.c
$ cc 'options' /object=[.tests.controller]hv_storvsc_drv_freebsd.obj -
    [.port.storvsc]hv_storvsc_drv_freebsd.c
$ cc 'options' /object=[.tests.controller]channel_peer.obj -
    [.tests]channel_peer.c
$ cc 'options' /object=[.tests.controller]child_test.obj -
    [.tests]child_test.c
$ cc 'options' /object=[.tests.controller]vmbus.obj -
    [.port.vmbus]vmbus.c
$ cc 'options' /object=[.tests.controller]synic_unavailable.obj -
    [.tests]synic_unavailable.c
$ cc 'options' /object=[.tests.controller]vmbus_chan.obj -
    [.port.vmbus]vmbus_chan.c
$ cc 'options' /object=[.tests.controller]vmbus_br.obj -
    [.port.vmbus]vmbus_br.c
$ cc 'options' /object=[.tests.controller]vmbus_intr.obj -
    [.port.vmbus]vmbus_intr.c
$ cc 'options' /object=[.tests.controller]vmbus_transport.obj -
    [.port.vmbus]vmbus_transport.c
$ cc 'options' /object=[.tests.controller]hyperv_busdma.obj -
    [.port.vmbus]hyperv_busdma.c
$ link/executable=[.tests.controller]controller_test.exe/map=[.tests.controller]controller_test.map/full -
    [.tests.controller]controller_test.obj,[.tests.controller]vms_driver.obj, -
    [.tests.controller]vms_controller.obj,[.tests.controller]vms_dispatch.obj, -
    [.tests.controller]vms_disk.obj,[.tests.controller]vms_qio.obj,[.tests.controller]qio_test.obj, -
    [.tests.controller]vms_vector.obj, -
    [.tests.controller]vms_children.obj, -
    [.tests.controller]scsi_all.obj, -
    [.tests.controller]hv_storvsc_drv_freebsd.obj, -
    [.tests.controller]channel_peer.obj, -
    [.tests.controller]child_test.obj, -
    [.tests.controller]vmbus.obj, -
    [.tests.controller]synic_unavailable.obj, -
    [.tests.controller]vmbus_chan.obj, -
    [.tests.controller]vmbus_br.obj, -
    [.tests.controller]vmbus_intr.obj, -
    [.tests.controller]vmbus_transport.obj, -
    [.tests.controller]hyperv_busdma.obj, -
    sys$library:vms$volatile_private_interfaces.olb/include=(driver_tables,driver_table_init,bugcheck_codes)
$ run [.tests.controller]controller_test.exe
$ if p1 .eqs. "CONTACT"
$ then
$   define/user hv_test_retry_unit 1
$   run [.tests.controller]controller_test.exe
$   define/user hv_test_partial 1
$   run [.tests.controller]controller_test.exe
$   define/user hv_test_partial_release 1
$   run [.tests.controller]controller_test.exe
$   define/user hv_test_contact_error 1
$   run [.tests.controller]controller_test.exe
$   define/user hv_test_release_error 1
$   run [.tests.controller]controller_test.exe
$   define/user hv_test_retained 1
$   run [.tests.controller]controller_test.exe
$   define/user hv_test_read_error 1
$   run [.tests.controller]controller_test.exe
$   define/user hv_test_read_release 1
$   run [.tests.controller]controller_test.exe
$   define/user hv_test_read_retained 1
$   run [.tests.controller]controller_test.exe
$   define/user hv_test_short_read 1
$   run [.tests.controller]controller_test.exe
$   exit 1
$ endif
$ define/user hv_test_discover 1
$ run [.tests.controller]controller_test.exe
$ if p1 .eqs. "DIAG"
$ then
$   define/user hv_test_preflight 1
$   run [.tests.controller]controller_test.exe
$   exit 1
$ endif
$ define/user hv_test_cache_loss 1
$ run [.tests.controller]controller_test.exe
$ define/user hv_test_sense_loss 1
$ run [.tests.controller]controller_test.exe
$ define/user hv_test_hotplug 1
$ run [.tests.controller]controller_test.exe
$ define/user hv_test_recovery 1
$ run [.tests.controller]controller_test.exe
