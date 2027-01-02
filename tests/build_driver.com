$! SPDX-License-Identifier: BSD-2-Clause
$! Copyright (c) 2026, gdwnldsKSC
$! Build the executive image in a private directory. Do not load it.
$ on warning then exit $status
$ if f$search("[.tests]driver.dir") .eqs. "" then create/directory [.tests.driver]
$ contact = p1 .eqs. "CONTACT"
$ diag = (p1 .eqs. "DIAG") .or. contact
$ if (p1 .nes. "") .and. (.not. diag) then exit 44
$ defs = "VMBUS_KERNEL"
$ if diag then defs = "(VMBUS_KERNEL,HV_BOOT_DIAG)"
$ if contact then defs = "(VMBUS_KERNEL,HV_BOOT_DIAG,HV_BOOT_CONTACT)"
$ options = "/standard=relaxed/define=" + defs + "/assume=noclean_parameters" + -
    "/instruction=nofloat/pointer_size=32/names=shortened/extern_model=strict_refdef" + -
    "/first_include=[.port.vmbus]vms_resident.h" + -
    "/include=([.port.include],[.port.vmbus],[.port.vmbus.x86],[.port.storvsc])"
$ cc 'options' /object=[.tests.driver]vms_driver.obj -
    [.port.vmbus]vms_driver.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.driver]vms_disk.obj -
    [.port.vmbus]vms_disk.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.driver]vms_qio.obj -
    [.port.vmbus]vms_qio.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.driver]vms_controller.obj -
    [.port.vmbus]vms_controller.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.driver]vms_dispatch.obj -
    [.port.vmbus]vms_dispatch.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.driver]vms_vector.obj -
    [.port.vmbus]vms_vector.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.driver]vms_busdma.obj -
    [.port.vmbus]vms_busdma.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.driver]vms_hypercall.obj -
    [.port.vmbus]vms_hypercall.c+sys$library:sys$lib_c.tlb/library
$ cc 'options' /object=[.tests.driver]vmbus_intr.obj -
    [.port.vmbus]vmbus_intr.c
$ cc 'options' /object=[.tests.driver]vmbus_br.obj -
    [.port.vmbus]vmbus_br.c
$ cc 'options' /object=[.tests.driver]vmbus_chan.obj -
    [.port.vmbus]vmbus_chan.c
$ cc 'options' /object=[.tests.driver]vmbus.obj -
    [.port.vmbus]vmbus.c
$ cc 'options' /object=[.tests.driver]vmbus_transport.obj -
    [.port.vmbus]vmbus_transport.c
$ cc 'options' /object=[.tests.driver]hyperv_busdma.obj -
    [.port.vmbus]hyperv_busdma.c
$ cc 'options' /object=[.tests.driver]vms_synic.obj -
    [.port.vmbus]vms_synic.c
$ cc 'options' /object=[.tests.driver]hyperv_x86.obj -
    [.port.vmbus.x86]hyperv_x86.c
$ cc 'options' /object=[.tests.driver]vmbus_platform.obj -
    [.port.vmbus]vmbus_platform.c
$ cc 'options' /object=[.tests.driver]vms_children.obj -
    [.port.vmbus]vms_children.c
$ cc 'options' /object=[.tests.driver]scsi_all.obj -
    [.port.storvsc]scsi_all.c
$ cc 'options' /object=[.tests.driver]hv_storvsc_drv_freebsd.obj -
    [.port.storvsc]hv_storvsc_drv_freebsd.c
$ clang := $sys$system:clang
$ clang -c -mno-red-zone -o [.tests.driver]hyperv_machdep.obj [.port.vmbus.amd64]hyperv_machdep.c
$! Direct 32-bit entries avoid P2 procedure trampolines in DEFAULT_CLUSTER.
$ link/vms_exec/bpage=13/segment_attributes=(code=p0)/nodemand_zero/nosyslib/nouserlibrary -
    /shareable=[.tests.driver]sys$hvdriver.exe/map=[.tests.driver]sys$hvdriver.map/full/cross_reference -
    sys$library:vms_execlet_lnk.opt/options,[.tests]driver.opt/options
$ analyze/image/output=[.tests.driver]sys$hvdriver.lis [.tests.driver]sys$hvdriver.exe
$! Verify the direct procedure values used by the executive, writable
$! resident tables and state, and the isolated 8 KiB executable page.
$ code = "|DRIVER$INIT_TABLES|HV_STRUCTURE|HV_REINIT|HV_CTRLINIT|HV_UNITINIT|HV_START|" + -
    "HV_DISCOVER|VMS_VECTOR_ALLOC|VMS_IRQ_DISPATCH|VMBUS_HANDLE_INTR|HV_VMBUS_CALL|" + -
    "VMBUS_EVENT_PROC|VMBUS_INTR_DISPATCH|VMBUS_SIGNAL|" + -
    "VMBUS_SYNIC_PREPARE|VMBUS_SYNIC_SETUP|VMBUS_SYNIC_TEARDOWN|" + -
    "HV_QIO_FDT|HV_QIO_START|HV_QIO_FORK|HV_QIO_TARGET|HV_QIO_READY|HV_STORVSC_READ_10|HV_STORVSC_WRITE_10|" + -
    "HV_STORVSC_SYNC_CACHE_10|HV_STORVSC_READ_10_FUA|HV_STORVSC_WRITE_10_FUA|" + -
    "HV_STORVSC_READ_CAPACITY_16|HV_STORVSC_READ_16|HV_STORVSC_WRITE_16|" + -
    "HV_STORVSC_RESET_LUN|VMBUS_TRANSPORT_WAIT_IO|" + -
    "HV_STORVSC_REPORT_LUNS|HV_STORVSC_TEST_UNIT_READY|HV_STORVSC_REQUEST_SENSE|" + -
    "HV_NOTIFY|HV_RESCAN|HV_RESCAN_NEEDED|HV_DISK_SHUTDOWN|HV_STORVSC_POLL|" + -
    "HV_DISK_OWNER|HV_DISK_ERROR|HV_DISK_PACKACK|HV_DISK_RELEASE|" + -
    "HV_DISK_UNIT|HV_DISK_SCAN|HV_STORVSC_INQUIRY|HV_STORVSC_VPD|HV_STORVSC_READ_CAPACITY|" + -
    "VMBUS_ENUMERATE|VMS_CHILDREN_ATTACH|VMS_CHILDREN_RECONNECT|VMS_CHILDREN_DETACH|HV_STORVSC_CONNECT_VSP|" + -
    "VMBUS_DMA_ALLOC|VMBUS_VMS_START|VMBUS_TRANSPORT_CONNECT|VMBUS_TRANSPORT_DISCONNECT|"
$ data = "|DRIVER$DPT|DRIVER$DDT|DRIVER$FDT|HV_CONTROLLER|"
$ if diag then code = code + "HV_BOOT_TRACE|HV_PREFLIGHT|VMS_HYPERCALL_GPA|VMBUS_SYNIC_PROBE|"
$ if contact then code = code + "VMBUS_BOOT_CONTACT|VMBUS_MASKED_PROBE|VMBUS_MASKED_SETUP|HYPERCALL_PAGE_SETUP|HYPERCALL_DISABLE|"
$ if contact then code = code + "VMBUS_CHAN_OPEN_BR|VMBUS_CHAN_CLOSE_DIRECT|HYPERV_DMA_RINGS|VMBUS_TRANSPORT_WAIT|"
$ if contact then code = code + "VMS_BOOT_SCSI|HYPERV_DMA_IO|HV_DISK_SNAPSHOT|"
$ if contact then code = code + "HV_BOOT_READ_BLOCK|HV_BOOT_CLEAR_BLOCK|"
$ if contact then code = code + "VMBUS_READ_BEGIN|VMBUS_READ_END|"
$ if diag then data = data + "HV_BOOT_FORMAT|HV_BOOT_IRQS|"
$ printer = 0
$ clow = 0
$ chigh = 0
$ dlow = 0
$ dhigh = 0
$ page = 0
$ isolated = 0
$ allocator = 0
$ fork = 0
$ open/read mapfile [.tests.driver]sys$hvdriver.map
$ scan:
$ read/end=done mapfile record
$ line = f$edit(record,"UPCASE,TRIM,COMPRESS")
$ name = f$element(0," ",line)
$ value = f$element(1," ",line)
$ provider = f$element(2," ",line)
$ if f$locate("DECC$SHR",line) .lt. f$length(line) then goto bad
$ if f$extract(0,9,name) .eqs. "VMS_TEST_" then goto bad
$ if (.not. diag) .and. (name .eqs. "HV_BOOT_TRACE") then goto bad
$ if (.not. contact) .and. (name .eqs. "VMBUS_BOOT_CONTACT") then goto bad
$ if (name .eqs. "EXE$KPRINTF") .and. (provider .eqs. "SYS$BASE_IMAGE") then printer = 1
$ if (name .eqs. "IRQ$$GET_NEXT_VECTOR") .and. (provider .eqs. "SYS$PLATFORM_SUPPORT") then allocator = 1
$ if (name .eqs. "EXE_STD$PRIMITIVE_FORK") .and. (provider .eqs. "SYS$BASE_IMAGE") then fork = 1
$ if value .eqs. "LOAD"
$ then
$   start = f$integer("%X"+f$element(3," ",line))
$   if (clow .ne. 0) .and. (chigh .eq. 0) then chigh = start
$   if (dlow .ne. 0) .and. (dhigh .eq. 0) then dhigh = start
$   if f$locate("EXECUTABLE,RESIDENT",line) .lt. f$length(line) then clow = start
$   if f$locate("READ WRITE RESIDENT",line) .lt. f$length(line) then dlow = start
$ endif
$ if (value .eqs. "HV_PAGE") .and. (provider .eqs. "LOAD")
$ then
$   if f$locate("READ ONLY EXECUTABLE,RESIDENT",line) .eq. f$length(line) then goto bad
$   if f$element(3," ",line) .nes. "16" then goto bad
$   page = f$integer("%X"+f$element(4," ",line))
$ endif
$ if (name .eqs. "HV_CALL_PAGE") .and. (f$element(3," ",line) .eqs. "00002000")
$ then
$   if (page .eq. 0) .or. ((page .and. 8191) .ne. 0) then goto bad
$   if f$integer("%X"+value) .ne. page then goto bad
$   isolated = 1
$ endif
$ if f$locate("|"+name+"|",code) .lt. f$length(code)
$ then
$   if f$extract(8,3,value) .nes. "-RC" then goto bad
$   address = f$integer("%X"+f$extract(0,8,value))
$   if (address .lt. clow) .or. (address .ge. chigh) then goto bad
$   code = code - (name+"|")
$ endif
$ if f$locate("|"+name+"|",data) .lt. f$length(data)
$ then
$   if f$extract(8,3,value) .nes. "-R" then goto bad
$   address = f$integer("%X"+f$extract(0,8,value))
$   if (address .lt. dlow) .or. (address .ge. dhigh) then goto bad
$   data = data - (name+"|")
$ endif
$ goto scan
$ done:
$ if (code .nes. "|") .or. (data .nes. "|") then goto bad
$ if .not. (isolated .and. allocator .and. fork) then goto bad
$! SYS$DOINIT may itself reference EXE$KPRINTF in an ordinary image.
$ if diag .and. .not. printer then goto bad
$ close mapfile
$ if diag .and. (.not. contact) then write sys$output "PASS  HVD5 diagnostic console, resident preflight and trace data"
$ if contact then write sys$output "PASS  HVD15 resident polling, timed SCSI and read-only QIO routines"
$ write sys$output "PASS  resident controller tables, callbacks, fork and transport"
$ write sys$output "PASS  dedicated 8 KiB resident hypercall page"
$ exit 1
$ bad:
$ close mapfile
$ write sys$error "Cannot verify SYS$HVDRIVER.MAP at ",line
$ write sys$error "isolated ",isolated," allocator ",allocator," fork ",fork," diag ",diag," printer ",printer
$ write sys$error "Outstanding code ",code," and data ",data
$ exit 44
