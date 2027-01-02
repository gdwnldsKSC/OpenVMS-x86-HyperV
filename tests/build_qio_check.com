$! SPDX-License-Identifier: BSD-2-Clause
$! Copyright (c) 2026, gdwnldsKSC
$! Build only. Run by hand on the diagnostic Hyper-V guest.
$ on warning then exit $status
$ cc/standard=relaxed/pointer_size=32/object=[.tests]qio_hv_check.obj [.tests]qio_hv_check.c
$ link/executable=[.tests]qio_hv_check.exe [.tests]qio_hv_check.obj
$ analyze/image/output=[.tests]qio_hv_check.lis [.tests]qio_hv_check.exe
$ exit 1
