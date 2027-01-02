$! SPDX-License-Identifier: BSD-2-Clause
$! Copyright (c) 2026, gdwnldsKSC
$! Link check for the resident dispatcher. Never loads or installs an image.
$ on warning then exit $status
$ if f$search("[.tests]resident.dir") .eqs. "" then create/directory [.tests.resident]
$ options = "/standard=relaxed/define=VMBUS_KERNEL/assume=noclean_parameters" + -
    "/instruction=nofloat/pointer_size=32/names=shortened/extern_model=strict_refdef" + -
    "/first_include=[.port.vmbus]vms_resident.h/include=([.port.include],[.port.vmbus],[.port.vmbus.x86])"
$ cc 'options' /object=[.tests.resident]vms_vector.obj -
    [.port.vmbus]vms_vector.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.resident]vms_dispatch.obj -
    [.port.vmbus]vms_dispatch.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.resident]vmbus_intr.obj [.port.vmbus]vmbus_intr.c
$ cc 'options' /object=[.tests.resident]vmbus.obj [.port.vmbus]vmbus.c
$ cc 'options' /object=[.tests.resident]vms_synic.obj [.port.vmbus]vms_synic.c
$ cc 'options' /object=[.tests.resident]vmbus_chan.obj [.port.vmbus]vmbus_chan.c
$ cc 'options' /object=[.tests.resident]vmbus_br.obj [.port.vmbus]vmbus_br.c
$ clang := $sys$system:clang
$ clang -c -mno-red-zone -o [.tests.resident]hyperv_machdep.obj [.port.vmbus.amd64]hyperv_machdep.c
$! Direct 32-bit entries avoid P2 procedure trampolines in DEFAULT_CLUSTER.
$ link/vms_exec/bpage=13/segment_attributes=(code=p0)/nodemand_zero/nosyslib/nouserlibrary -
    /shareable=[.tests.resident]hvirq_check.exe/map=[.tests.resident]hvirq_check.map/full/cross_reference -
    sys$library:vms_execlet_lnk.opt/options,[.tests]resident.opt/options
$ analyze/image/output=[.tests.resident]hvirq_check.lis [.tests.resident]hvirq_check.exe
$! Check direct entry points across the dispatcher, bus and channel objects.
$ first = 0
$ last = 0
$ entry = 0
$ handler = 0
$ events = 0
$ dispatch = 0
$ prepare = 0
$ setup = 0
$ teardown = 0
$ allocator = 0
$ platform = 0
$ lo = 0
$ hi = 0
$ open/read mapfile [.tests.resident]hvirq_check.map
$ scan:
$ read/end=done mapfile record
$ line = f$edit(record,"UPCASE,TRIM,COMPRESS")
$ name = f$element(0," ",line)
$ value = f$element(1," ",line)
$ if f$locate("DECC$SHR",line) .lt. f$length(line) then goto bad
$ if name .eqs. "VMS_TEST_NEXT_VECTOR" then goto bad
$ if (name .eqs. "IRQ$$GET_NEXT_VECTOR") .and. (f$element(2," ",line) .eqs. "SYS$PLATFORM_SUPPORT") then platform = 1
$ if value .eqs. "LOAD"
$ then
$   if (lo .ne. 0) .and. (hi .eq. 0) then hi = f$integer("%X"+f$element(3," ",line))
$   if f$locate("EXECUTABLE,RESIDENT",line) .lt. f$length(line) then lo = f$integer("%X"+f$element(3," ",line))
$ endif
$ if name .eqs. "EXEC$NONPAGED_CODE"
$ then
$   first = f$integer("%X"+value)
$   last = f$integer("%X"+f$element(2," ",line))
$ endif
$ if (name .eqs. "VMS_IRQ_DISPATCH") .or. (name .eqs. "VMBUS_HANDLE_INTR") .or. -
     (name .eqs. "VMBUS_EVENT_PROC") .or. (name .eqs. "VMBUS_INTR_DISPATCH") .or. -
     (name .eqs. "VMBUS_SYNIC_PREPARE") .or. (name .eqs. "VMBUS_SYNIC_SETUP") .or. -
     (name .eqs. "VMBUS_SYNIC_TEARDOWN") .or. -
     (name .eqs. "VMS_VECTOR_ALLOC")
$ then
$   if f$extract(8,3,value) .nes. "-RC" then goto bad
$   address = f$integer("%X"+f$extract(0,8,value))
$   if name .eqs. "VMS_VECTOR_ALLOC" then allocator = address
$   if name .eqs. "VMS_IRQ_DISPATCH" then entry = address
$   if name .eqs. "VMBUS_HANDLE_INTR" then handler = address
$   if name .eqs. "VMBUS_EVENT_PROC" then events = address
$   if name .eqs. "VMBUS_INTR_DISPATCH" then dispatch = address
$   if name .eqs. "VMBUS_SYNIC_PREPARE" then prepare = address
$   if name .eqs. "VMBUS_SYNIC_SETUP" then setup = address
$   if name .eqs. "VMBUS_SYNIC_TEARDOWN" then teardown = address
$ endif
$ goto scan
$ done:
$ if (lo .eq. 0) .or. (first .lt. lo) .or. (last .ge. hi) then goto bad
$ if (entry .lt. first) .or. (entry .gt. last) then goto bad
$ if (handler .lt. first) .or. (handler .gt. last) then goto bad
$ if (events .lt. first) .or. (events .gt. last) then goto bad
$ if (dispatch .lt. first) .or. (dispatch .gt. last) then goto bad
$ if (prepare .lt. first) .or. (prepare .gt. last) then goto bad
$ if (setup .lt. first) .or. (setup .gt. last) then goto bad
$ if (teardown .lt. first) .or. (teardown .gt. last) then goto bad
$ if (allocator .lt. first) .or. (allocator .gt. last) .or. (.not. platform) then goto bad
$ close mapfile
$ write sys$output "PASS  resident vector allocator linked to SYS$PLATFORM_SUPPORT"
$ write sys$output "PASS  resident ISR and SINT2 handler with direct entry points"
$ exit 1
$ bad:
$ close mapfile
$ write sys$error "Cannot verify resident IRQ placement in HVIRQ_CHECK.MAP"
$ exit 44
