$! SPDX-License-Identifier: BSD-2-Clause
$! Copyright (c) 2026, gdwnldsKSC
$! Run from the repository root on OpenVMS x86-64.
$ on warning then exit $status
$ options = "/standard=relaxed/define=VMBUS_USER_TEST" + -
    "/include=([.port.include],[.port.vmbus],[.port.vmbus.x86],[.port.storvsc],[.tests])"
$ cc 'options' /object=[.tests]vmbus_br.obj [.port.vmbus]vmbus_br.c
$ cc 'options' /object=[.tests]vmbus.obj [.port.vmbus]vmbus.c
$ cc 'options' /object=[.tests]vmbus_chan.obj [.port.vmbus]vmbus_chan.c
$ cc 'options' /object=[.tests]vmbus_transport.obj [.port.vmbus]vmbus_transport.c
$ cc 'options' /object=[.tests]vmbus_intr.obj [.port.vmbus]vmbus_intr.c
$ cc 'options' /object=[.tests]vmbus_platform.obj [.port.vmbus]vmbus_platform.c
$ cc 'options' /object=[.tests]hyperv_x86.obj [.port.vmbus.x86]hyperv_x86.c
$ cc 'options' /object=[.tests]hypercall_test.obj [.tests]hypercall_test.c
$ cc 'options' /object=[.tests]interrupt_test.obj [.tests]interrupt_test.c
$ cc 'options' /object=[.tests]vms_synic.obj [.port.vmbus]vms_synic.c
$ cc 'options' /object=[.tests]hyperv_busdma.obj [.port.vmbus]hyperv_busdma.c
$ cc 'options' /object=[.tests]dma_test.obj [.tests]dma_test.c
$ cc 'options' /object=[.tests]transport_test.obj [.tests]transport_test.c
$ cc 'options' /object=[.tests]synic_test.obj [.tests]synic_test.c
$ cc 'options' /object=[.tests]scsi_all.obj [.port.storvsc]scsi_all.c
$ cc 'options' /object=[.tests]hv_storvsc_drv_freebsd.obj -
    [.port.storvsc]hv_storvsc_drv_freebsd.c
$ cc 'options' /object=[.tests]channel_peer.obj [.tests]channel_peer.c
$ cc 'options' /object=[.tests]storvsc_test.obj [.tests]storvsc_test.c
$ cc 'options' /object=[.tests]ring_test.obj [.tests]ring_test.c
$ cc 'options' /object=[.tests]channel_test.obj [.tests]channel_test.c
$ link/executable=[.tests]ring_test.exe -
    [.tests]ring_test.obj,[.tests]vmbus_intr.obj, -
    [.tests]vmbus_br.obj,[.tests]vmbus_chan.obj,[.tests]vmbus.obj
$ link/executable=[.tests]channel_test.exe -
    [.tests]channel_test.obj,[.tests]channel_peer.obj,[.tests]vmbus_intr.obj, -
    [.tests]vmbus_br.obj,[.tests]vmbus_chan.obj,[.tests]vmbus.obj
$ link/executable=[.tests]dma_test.exe [.tests]dma_test.obj,[.tests]hyperv_busdma.obj
$ link/executable=[.tests]hypercall_test.exe -
    [.tests]hypercall_test.obj,[.tests]hyperv_x86.obj,[.tests]vms_synic.obj
$ link/executable=[.tests]interrupt_test.exe -
    [.tests]interrupt_test.obj,[.tests]vmbus_intr.obj, -
    [.tests]vmbus_br.obj,[.tests]vmbus_chan.obj,[.tests]vmbus.obj
$ link/executable=[.tests]synic_test.exe -
    [.tests]synic_test.obj,[.tests]vms_synic.obj,[.tests]hyperv_x86.obj, -
    [.tests]vmbus_platform.obj,[.tests]vmbus_intr.obj, -
    [.tests]vmbus_br.obj,[.tests]vmbus_chan.obj,[.tests]vmbus.obj
$ link/executable=[.tests]transport_test.exe -
    [.tests]transport_test.obj,[.tests]channel_peer.obj, -
    [.tests]vmbus_transport.obj,[.tests]vmbus_intr.obj, -
    [.tests]vmbus_br.obj,[.tests]vmbus_chan.obj,[.tests]vmbus.obj
$ link/executable=[.tests]storvsc_test.exe -
    [.tests]storvsc_test.obj,[.tests]channel_peer.obj,[.tests]hyperv_busdma.obj, -
    [.tests]hv_storvsc_drv_freebsd.obj,[.tests]scsi_all.obj,[.tests]vmbus_intr.obj, -
    [.tests]vmbus_br.obj,[.tests]vmbus_chan.obj,[.tests]vmbus.obj
$ run [.tests]ring_test.exe
$ run [.tests]channel_test.exe
$ run [.tests]dma_test.exe
$ run [.tests]hypercall_test.exe
$ run [.tests]interrupt_test.exe
$ run [.tests]synic_test.exe
$ run [.tests]transport_test.exe
$ run [.tests]storvsc_test.exe
$ exit $status
