$! SPDX-License-Identifier: BSD-2-Clause
$! Copyright (c) 2026, gdwnldsKSC
$! Process-private controller simulation. No kernel or hardware objects.
$ on warning then exit $status
$ if f$search("[.tests]controller.dir") .eqs. "" then create/directory [.tests.controller]
$ options = "/standard=relaxed/define=(VMBUS_KERNEL,VMBUS_PRIVATE_ISR)" + -
    "/assume=noclean_parameters/instruction=nofloat/pointer_size=32/names=shortened" + -
    "/include=([.port.include],[.port.vmbus])"
$ cc 'options' /object=[.tests.controller]vms_driver.obj -
    [.port.vmbus]vms_driver.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.controller]vms_controller.obj -
    [.port.vmbus]vms_controller.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.controller]vms_dispatch.obj -
    [.port.vmbus]vms_dispatch.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.controller]vms_vector.obj -
    [.port.vmbus]vms_vector.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.controller]controller_test.obj -
    [.tests]controller_test.c+sys$library:sys$lib_c.tlb/library
$ link/executable=[.tests.controller]controller_test.exe/map=[.tests.controller]controller_test.map/full -
    [.tests.controller]controller_test.obj,[.tests.controller]vms_driver.obj, -
    [.tests.controller]vms_controller.obj,[.tests.controller]vms_dispatch.obj, -
    [.tests.controller]vms_vector.obj, -
    sys$library:vms$volatile_private_interfaces.olb/include=(driver_tables,driver_table_init,bugcheck_codes)
$ run [.tests.controller]controller_test.exe
$ define/user hv_test_discover 1
$ run [.tests.controller]controller_test.exe
