$! SPDX-License-Identifier: BSD-2-Clause
$! Copyright (c) 2026, gdwnldsKSC
$! Run from the repository root on OpenVMS x86-64.
$ on warning then exit $status
$ options = "/standard=relaxed/define=VMBUS_USER_TEST" + -
    "/include=([.port.include],[.port.vmbus],[.tests]," + -
    "[.upstream.freebsd.sys.dev.hyperv.storvsc])"
$ cc 'options' /object=[.tests]vmbus_br.obj [.port.vmbus]vmbus_br.c
$ cc 'options' /object=[.tests]vmbus.obj [.port.vmbus]vmbus.c
$ cc 'options' /object=[.tests]vmbus_chan.obj [.port.vmbus]vmbus_chan.c
$ cc 'options' /object=[.tests]ring_test.obj [.tests]ring_test.c
$ cc 'options' /object=[.tests]channel_test.obj [.tests]channel_test.c
$ link/executable=[.tests]ring_test.exe -
    [.tests]ring_test.obj,[.tests]vmbus_br.obj,[.tests]vmbus_chan.obj,[.tests]vmbus.obj
$ link/executable=[.tests]channel_test.exe -
    [.tests]channel_test.obj,[.tests]vmbus_br.obj,[.tests]vmbus_chan.obj,[.tests]vmbus.obj
$ run [.tests]ring_test.exe
$ run [.tests]channel_test.exe
$ exit $status
