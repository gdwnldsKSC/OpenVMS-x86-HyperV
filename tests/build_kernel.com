$! SPDX-License-Identifier: BSD-2-Clause
$! Copyright (c) 2026, gdwnldsKSC
$! Compile the kernel objects and link the fixed-input test. Does not run it.
$ on warning then exit $status
$ if f$search("[.tests]kernel.dir") .eqs. "" then create/directory [.tests.kernel]
$ options = "/standard=relaxed/define=VMBUS_KERNEL/assume=noclean_parameters" + -
    "/instruction=nofloat/pointer_size=32/names=shortened" + -
    "/include=([.port.include],[.port.vmbus],[.port.vmbus.x86],[.port.storvsc]," + -
    "[.upstream.freebsd.sys.dev.hyperv.storvsc])"
$ clang := $sys$system:clang
$ clang -c -mno-red-zone -o [.tests.kernel]hyperv_machdep.obj [.port.vmbus.amd64]hyperv_machdep.c
$ cc 'options' /object=[.tests.kernel]vmbus_intr.obj [.port.vmbus]vmbus_intr.c
$ cc 'options' /object=[.tests.kernel]vmbus_platform.obj [.port.vmbus]vmbus_platform.c
$ cc 'options' /object=[.tests.kernel]hyperv_x86.obj [.port.vmbus.x86]hyperv_x86.c
$ cc 'options' /object=[.tests.kernel]vms_hypercall.obj -
    [.port.vmbus]vms_hypercall.c+sys$library:sys$lib_c.tlb/library
$! Bind the worker in process context before entering the kernel.
$ worker = "/standard=relaxed/define=__NEW_STARLET/include=([.port.vmbus])"
$ cc 'worker' /object=[.tests.kernel]vms_affinity.obj [.port.vmbus]vms_affinity.c
$ cc 'worker' /object=[.tests.kernel]affinity_test.obj [.tests]affinity_test.c
$ link/executable=[.tests.kernel]affinity_test.exe -
    [.tests.kernel]affinity_test.obj,[.tests.kernel]vms_affinity.obj
$ cc 'options' /object=[.tests.kernel]vms_busdma.obj -
    [.port.vmbus]vms_busdma.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.kernel]hyperv_busdma.obj [.port.vmbus]hyperv_busdma.c
$ cc 'options' /object=[.tests.kernel]vms_synic.obj [.port.vmbus]vms_synic.c
$ cc 'options' /object=[.tests.kernel]vmbus_transport.obj [.port.vmbus]vmbus_transport.c
$ cc 'options' /object=[.tests.kernel]vmbus_br.obj [.port.vmbus]vmbus_br.c
$ cc 'options' /object=[.tests.kernel]vmbus.obj [.port.vmbus]vmbus.c
$ cc 'options' /object=[.tests.kernel]vmbus_chan.obj [.port.vmbus]vmbus_chan.c
$ cc 'options' /object=[.tests.kernel]scsi_all.obj [.port.storvsc]scsi_all.c
$ cc 'options' /object=[.tests.kernel]hv_storvsc_drv_freebsd.obj -
    [.port.storvsc]hv_storvsc_drv_freebsd.c
$! The private dispatcher must reject real controller addresses.
$ private = options - "/define=VMBUS_KERNEL" + "/define=(VMBUS_KERNEL,VMBUS_PRIVATE_ISR)"
$ cc 'private' /object=[.tests.kernel]vms_vector.obj -
    [.port.vmbus]vms_vector.c+sys$library:sys$lib_c.tlb/library
$ cc 'private' /object=[.tests.kernel]vector_test.obj -
    [.tests]vector_test.c+sys$library:sys$lib_c.tlb/library
$ cc 'private' /object=[.tests.kernel]vms_dispatch.obj -
    [.port.vmbus]vms_dispatch.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.kernel]kernel_test.obj -
    [.tests]kernel_test.c+sys$library:sys$lib_c.tlb/library
$! Include all kernel objects to check cross-compiler and executive references.
$ link/sysexe/full/map=[.tests.kernel]kernel_test.map -
    /executable=[.tests.kernel]kernel_test.exe -
    [.tests.kernel]kernel_test.obj,[.tests.kernel]vms_busdma.obj, -
    [.tests.kernel]hyperv_busdma.obj,[.tests.kernel]vmbus_transport.obj, -
    [.tests.kernel]vms_synic.obj,[.tests.kernel]hyperv_machdep.obj, -
    [.tests.kernel]vmbus.obj,[.tests.kernel]vmbus_br.obj,[.tests.kernel]vmbus_chan.obj, -
    [.tests.kernel]scsi_all.obj,[.tests.kernel]hv_storvsc_drv_freebsd.obj, -
    [.tests.kernel]vmbus_intr.obj,[.tests.kernel]vmbus_platform.obj, -
    [.tests.kernel]hyperv_x86.obj,[.tests.kernel]vms_affinity.obj, -
    [.tests.kernel]vms_vector.obj,[.tests.kernel]vector_test.obj, -
    [.tests.kernel]vms_dispatch.obj,[.tests.kernel]vms_hypercall.obj, -
    [.port.vmbus]vms_hypercall.opt/options
$! Fail if a future build resolves the host allocator into the private test.
$ open/read vector_map [.tests.kernel]kernel_test.map
$ mock = 0
$ scan:
$ read/end=done vector_map line
$ if f$locate("IRQ$$GET_NEXT_VECTOR",line) .lt. f$length(line) then goto bad
$ if f$locate("VMS_TEST_NEXT_VECTOR",line) .lt. f$length(line) then mock = 1
$ goto scan
$ done:
$ if .not. mock then goto bad
$ close vector_map
$ exit 1
$ bad:
$ close vector_map
$ write sys$error "Cannot verify private vector provider in KERNEL_TEST.MAP"
$ exit 44
