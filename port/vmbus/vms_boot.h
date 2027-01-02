/* SPDX-License-Identifier: BSD-2-Clause
 * Copyright (c) 2026, gdwnldsKSC
 */
#ifndef VMS_BOOT_H
#define VMS_BOOT_H

/* Three unsigned fields per event. No pointers, disk IDs or data. */
#ifdef HV_BOOT_DIAG
#ifdef HV_BOOT_CONTACT
#define HV_DATA_EVENTS(X) \
	X(DATA_WAIT, "data wait error=%u polls=%u elapsed_us=%u") \
	X(DATA_LIMIT, "data limit=%u tx_empty=%u event=%u") \
	X(PARTIAL, "partial disk=%u skipped_lun=%u error=%u")
#define HV_CONTACT_EVENTS(X) \
	X(GUARD, "contact guard=%u active_cpus=%u polls=%u") \
	X(OVERLAY, "overlay error=%u id_owned=%u borrowed=%u") \
	X(MASKED, "SynIC setup error=%u installed=%u") \
	X(POLLING, "SINT2 polling=%u masked=%u advertised=%u") \
	X(RECEIVE, "receive expect=%u error=%u slots=%x") \
	X(WAIT, "wait polls=%u timed=%u elapsed_us=%u") \
	X(FRAME, "frame outer=%x bytes=%u inner=%u") \
	X(VERSION, "request version=%x reply_bytes=%u accepted=%u") \
	X(POST, "post status=%x owner=%u") \
	X(STREAM, "offer frames=%u last_bytes=%u polls=%u") \
	X(INVENTORY, "inventory error=%u primary=%u storage=%u") \
	X(SELECTION, "selection complete=%u subchannels=%u channel=%u") \
	X(CONTROL, "control reply=%u status=%x matched=%u") \
	X(NOTIFY, "storage monitor=%u channel=%u vp=%u") \
	X(EXCHANGE, "VSTOR request=%u version=%x error=%u") \
	X(COMPLETION, "VSTOR reply=%u bytes=%u status=%x") \
	X(RING, "ring type=%u header=%u bytes=%u") \
	X(STORAGE_OPEN, "storage open=%u gpadl=%u error=%u") \
	X(PROBE_PAGE, "SCSI page error=%u frames=%u target=%u") \
	X(REPORT, "SCSI report error=%u listed=%u fallback=%u") \
	X(SCSI_CMD, "SCSI lun=%u opcode=%x error=%u") \
	X(SCSI_SRB, "SRB length=%u status=%x bytes=%u") \
	X(SCSI_SENSE, "sense key=%x asc=%x ascq=%x") \
	X(SCSI_DONE, "SCSI done error=%u reads=%u dvd-pvd=%u") \
	X(NATIVE_SLOT, "native slot=%u accepted=%u size=%u") \
	X(NATIVE_DISK, "native disk=%u type=%u sector=%u") \
	X(NATIVE_FLAGS, "native offline=%u locked=%u available=%u") \
	X(NATIVE_SCAN, "native sampled=%u slots=%u bound=%u") \
	X(QIO, "QIO unit=%u func=%x bytes=%u") \
	X(RANGE, "range unit=%u blocks=%u skip=%u") \
	X(START_IO, "start unit=%u func=%x bytes=%u") \
	X(COUNTS, "counts original=%u accumulated=%u current=%u") \
	X(QIO_DONE, "QIO status=%x moved=%u unit=%u") \
	X(QIO_READ, "QIO read error=%u release=%u bytes=%u") \
	X(STORAGE_DETACH, "storage detach=%u open=%u gpadl=%u") \
	X(DRAIN, "unload drained=%u") \
	X(UNLOAD, "unload error=%u status=%x ack=%u") \
	X(RESTORE, "restore error=%u retained=%u irqs=%u")
#else
#define HV_CONTACT_EVENTS(X)
#define HV_DATA_EVENTS(X)
#endif
#define HV_EVENTS(X) \
	HV_CONTACT_EVENTS(X) \
	X(START, "READ ONLY ctrlinit idb=%u ddb=%u crb=%u") \
	X(BLOCKS, "sizes idb=%u crb=%u valid=%u") \
	X(ADAPTER, "adapter present=%u type=%u xbus=%u") \
	X(ARRAY, "array present=%u parent_ok=%u bus_ok=%u") \
	X(INDEX, "index node=%u count=%u in_range=%u") \
	X(ENTRY, "entry valid=%u hid_ok=%u crb_link=%u") \
	X(WIRING, "wiring gsin=%u ioapic=%u msi=%u") \
	X(IRQ, "interrupt enabled=%u shared=%u idb_scb=%x") \
	X(MODE, "route shared_queue=%u distributed=%u vle=%u") \
	X(NOVECTOR, "NOVECTOR sentinel=%u offset_ok=%u eligible=%u") \
	X(PREFLIGHT, "preflight stage=%u crb_link=%u valid=%u") \
	X(UCHECK, "unit present=%u same=%u idb_ok=%u") \
	X(USTATE, "unit number=%u online=%u power=%u") \
	X(ULINK, "unit tim=%u ddb_ok=%u crb_ok=%u") \
	X(SOURCES, "SINT unmasked=%x polling=%x configured=%x") \
	X(MAPPING, "mapping error=%u aligned=%u") \
	X(PROBED, "preflight result=%u synic_probe=%u release=%u") \
	X(HOST, "host hyperv=%u vp=%u sint_masked=%u") \
	X(SYNIC, "synic enabled=%u message_page=%u event_page=%u") \
	X(REJECT, "controller match=0 errno=%u vector_checked=%u installed=%u") \
	X(ROUTE, "XBUS node=%u vector=%x scb=%x") \
	X(BIND, "controller match=%u vector_error=%u installed=%u") \
	X(UNIT, "unit zero valid=%u busy=%u ready=%u") \
	X(WORK, "worker owner=%u vp=%u polls=%u") \
	X(DMA, "transport pages error=%u") \
	X(STATE, "guest-id-present=%u hypercall-enabled=%u locked=%u") \
	X(STARTUP, "platform step=%u error=%u vector=%x") \
	X(PLATFORM, "platform result=%u vector=%x irqs=%u") \
	X(BUS, "contact error=%u version=%x irqs=%u") \
	X(OFFERS, "offers error=%u primary-count=%u selected=%u") \
	X(CHANNEL, "channel=%u ring-frames=%u opening") \
	X(VSTOR, "VSTOR error=%u version=%x max-transfer=%u") \
	X(SCAN, "scan start=%u target=%u irqs=%u") \
	X(LUN, "unit=%u type=%u sector=%u") \
	X(READ, "READ10 unit=%u lba=%u bytes=%u") \
	HV_DATA_EVENTS(X) \
	X(RESULT, "read error=%u transferred=%u dvd-pvd=%u") \
	X(SENSE, "status vstor=%x srb=%x scsi=%x") \
	X(ABORT, "abort error=%u next=%u gpadl-held=%u") \
	X(DONE, "init result=%u found=%u irqs=%u") \
	X(RETRY, "reconnect attempt=%u error=%u irqs=%u")

#define HV_NUMBER(name, text) HV_EVT_##name,
enum hv_event { HV_EVENTS(HV_NUMBER) HV_EVT_COUNT };
#undef HV_NUMBER
extern volatile unsigned hv_boot_irqs;
void hv_boot_trace(enum hv_event, unsigned, unsigned, unsigned);
#define HV_TRACE(name,a,b,c) \
	hv_boot_trace(HV_EVT_##name, (unsigned)(a), (unsigned)(b), (unsigned)(c))
#else
#define HV_TRACE(name,a,b,c) ((void)0)
#endif
#endif /* VMS_BOOT_H */
