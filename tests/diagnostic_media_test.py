# SPDX-License-Identifier: BSD-2-Clause
# Copyright (c) 2026, gdwnldsKSC
"""Read-only tests using the operator's BM160-fixed input, DIAG image and DVD."""
import argparse
import mmap
from pathlib import Path
import re
import struct
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import e924_diagnostic as dvd


def rejected(function, *args, **kwargs):
    try:
        function(*args, **kwargs)
    except ValueError:
        return
    raise AssertionError(f"{function.__name__} accepted invalid input")


def records(data, start, header):
    length = (dvd.word(data, header+30)-1)*512 + dvd.word(data, header+32)
    rows = []
    offset = 0
    while offset < length:
        p = start+offset
        size, = struct.unpack_from("<H", data, p)
        rows.append(data[p+2:p+2+size])
        offset += 2+size+(size & 1)
    dvd.require(offset == length, "Bad VAR record boundary")
    return rows


def relabel(image, version, other, count=0):
    # Borrow padding from each trace string so a longer prefix cannot cause
    # an unrelated failure of the ELF size or section table checks.
    def replace(match):
        row = match.group()
        text = other + row[len(version):].rstrip(b"\0")
        dvd.require(len(text) < len(row), "Insufficient trace padding")
        return text.ljust(len(row), b"\0")

    changed = re.sub(version + rb" [^\0]*\0+", replace, image, count=count)
    dvd.require(changed != image and len(changed) == len(image), "Bad version mutation")
    dvd.require((version+b" " in changed) == (count == 1), "Incomplete version mutation")
    return changed


def check_markers(image):
    version = dvd.validate_driver(image)
    generation = int(version[3:])
    for other in (b"HVD1", b"HVD3", b"HVD4", b"HVD5", b"HVD6", b"HVD7",
                  b"HVD8", b"HVD9", b"HVD10", b"HVD11", b"HVD12", b"HVD13", b"HVD14", b"HVD15"):
        if other != version:
            rejected(dvd.validate_driver, relabel(image, version, other, count=1))
            rejected(dvd.validate_driver, relabel(image, version, other))
    markers = [b" READ ONLY"]
    if generation >= 3:
        markers += [b" entry valid="]
    if generation >= 4:
        markers += [b" preflight stage=", b" mapping error=", b" preflight result="]
    if generation >= 5:
        markers += [b" NOVECTOR sentinel=", b" route shared_queue=", b" unit present="]
    if generation >= 6:
        markers += [b" contact guard=", b" contact error=", b" unload error=", b" restore error="]
    if generation >= 7:
        markers += [b" SINT2 polling=", b" receive expect=", b" wait polls=", b" frame outer="]
    if generation >= 8:
        markers += [b" inventory error=%u primary=%u storage=%u",
                    b" selection complete=%u subchannels=%u channel=%u"]
    if generation >= 9:
        markers += [b" storage open=%u gpadl=%u error=%u", b" storage detach=%u open=%u gpadl=%u",
                    b" VSTOR error=%u version=%x max-transfer=%u"]
    if generation >= 10:
        markers += [b" SCSI report error=%u listed=%u fallback=%u",
                    b" SCSI done error=%u reads=%u dvd-pvd=%u",
                    b" read error=%u transferred=%u dvd-pvd=%u"]
    if generation >= 11:
        markers += [b" native slot=%u accepted=%u size=%u", b" native disk=%u type=%u sector=%u"]
    if generation >= 12:
        markers += [b" QIO unit=%u func=%x bytes=%u", b" QIO status=%x moved=%u unit=%u"]
    if generation >= 13:
        markers += [b" data wait error=%u polls=%u elapsed_us=%u"]
    if generation >= 14:
        markers += [b" start unit=%u func=%x bytes=%u"]
    if generation >= 15:
        markers += [b" range unit=%u blocks=%u skip=%u"]
    for mark in markers:
        text = version+mark
        rejected(dvd.validate_driver, image.replace(text, b" " * len(text)))
        if mark.endswith(b"%u"):
            rejected(dvd.validate_driver, image.replace(text, text[:-1]+b"x"))
    return version


def test(source, driver, output, embedded=False, qio_test=None):
    digest = dvd.build(source, driver, output, verify_only=True, embedded=embedded, qio_test=qio_test)
    print(f"PASS  complete DVD readback {digest}")
    image = driver.read_bytes()
    rejected(dvd.build, source, driver, output, embedded=embedded, qio_test=qio_test)
    rejected(dvd.validate_driver, image[:-512])
    version = check_markers(image)
    program = qio_test.read_bytes() if qio_test is not None else None
    rejected(dvd.plan, bytes(512), image, embedded=embedded, qio_test=program)
    print("PASS  output protection, wrong kit, truncated image and missing diagnostic marker")

    with source.open("rb") as src, output.open("rb") as dst, \
            mmap.mmap(src.fileno(), 0, access=mmap.ACCESS_READ) as old, \
            mmap.mmap(dst.fileno(), 0, access=mmap.ACCESS_COPY) as new:
        cfg = (dvd.MD+115841*512, dvd.MD+236*512)
        startup = (1397584*512, 2647688*512)
        lines = records(new, *cfg)
        dvd.require(lines[:-8] == records(old, *cfg) and
                    sum(dvd.NAME in row for row in lines) == 1, "Bad configuration merge")
        if version in (b"HVD11", b"HVD12", b"HVD13", b"HVD14", b"HVD15"):
            expected = [b"units = 3", b"flags = NOVECTOR"]
        elif version in (b"HVD4", b"HVD5", b"HVD6", b"HVD7", b"HVD8", b"HVD9", b"HVD10"):
            expected = [b"units = 1", b"flags = NOVECTOR"]
        else:
            expected = [b"units = 129", b"num_vectors = 1"]
        dvd.require([s.strip() for s in lines[-8:]] == [
            b'device = "Hyper-V VMBus controller"', b"name = HV", b"driver = SYS$HVDRIVER.EXE",
            b"adapter = XBUS", b'id = "MSFT1000"', *expected, b"end_device"
        ], "Wrong controller configuration for this driver")
        lines = records(new, *startup)
        banner = dvd.EMBEDDED_BANNER if embedded else dvd.BANNER
        if version != b"HVD1":
            dvd.require(embedded, "Controller probe must reach the embedded handler")
            banner = dvd.BANNER.replace(b"HVD1", version)
            rejected(dvd.plan, old, image, qio_test=program)
        if version == b"HVD6":
            banner = b'$ write sys$output "HVD6 starting XBUS autoconfiguration (VMBus contact test)"'
        elif version == b"HVD7":
            banner = b'$ write sys$output "HVD7 starting XBUS autoconfiguration (VMBus reply test)"'
        elif version == b"HVD8":
            banner = b'$ write sys$output "HVD8 starting XBUS autoconfiguration (VMBus offer test)"'
        elif version == b"HVD9":
            banner = b'$ write sys$output "HVD9 starting XBUS autoconfiguration (StorVSC negotiation test)"'
        elif version == b"HVD10":
            banner = b'$ write sys$output "HVD10 starting XBUS autoconfiguration (SCSI read test)"'
        elif version == b"HVD11":
            banner = b'$ write sys$output "HVD11 starting XBUS autoconfiguration (offline disk test)"'
        elif version == b"HVD12":
            banner = b'$ write sys$output "HVD12 starting XBUS autoconfiguration (read-only QIO test)"'
        elif version == b"HVD13":
            banner = b'$ write sys$output "HVD13 starting XBUS autoconfiguration (timed QIO test)"'
        elif version == b"HVD14":
            banner = b'$ write sys$output "HVD14 starting XBUS autoconfiguration (QIO completion test)"'
        elif version == b"HVD15":
            banner = b'$ write sys$output "HVD15 starting XBUS autoconfiguration (read range test)"'
        dvd.require(lines.pop(278) == dvd.SELECT and lines.pop(273) == banner and
                    lines == records(old, *startup), "Startup records lost or reordered")
        print("PASS  original configuration and startup records preserved in order")

        # Parse the platform file independently of the builder's absolute offset.
        platform = (dvd.MD+63899*512, dvd.MD+181*512)
        expected = records(old, *platform)
        if embedded:
            dvd.require(expected[131].strip() == b"ALIAS {" and expected[187].strip() == b"}"
                        and expected[183].strip().startswith(b"//"), "Unexpected ALIAS section")
            expected[183] = b" MSFT1000 , __VMS$_EMBEDDED".ljust(79)
            rejected(dvd.embedded_alias, new)
        dvd.require(records(new, *platform) == expected, "Unexpected platform mapping")
        print("PASS  platform aliases and variant-specific startup banner")

        files = [(dvd.INNER, dvd.NAME, image), (dvd.OUTER, dvd.NAME, image)]
        if version in (b"HVD12", b"HVD13", b"HVD14", b"HVD15"):
            rejected(dvd.plan, old, image, embedded=True)
            rejected(dvd.validate_qio, image)
            rejected(dvd.validate_driver, program)
            rejected(dvd.validate_qio, program[:-512])
            rejected(dvd.validate_qio, program.replace(version+b" QIO_HV_CHECK", b"HVD11 QIO_HV_CHECK"))
            rejected(dvd.validate_qio, program.replace(b"QIO_HV_CHECK", b"QIO_HV_WRONG"))
            if version == b"HVD15":
                for mark in (b" QIO_HV_CHECK disk=%d dvd=%d", b" HVA%u READLBLK lbn=%u bytes=%u",
                             b" HVA%u matched=%d/%d", b" HVA2 dvd-pvd=%d boot-record=%d"):
                    text = version+mark
                    rejected(dvd.validate_qio, program.replace(text, text[:-1]+b"x"))
            # HVD15 has distinct range checks. Earlier versions share a format.
            for other in (b"HVD12", b"HVD13", b"HVD14", b"HVD15"):
                if other != version:
                    mismatched = program.replace(version+b" ", other+b" ")
                    if b"HVD15" in (version, other):
                        rejected(dvd.validate_qio, mismatched)
                    else:
                        dvd.require(dvd.validate_qio(mismatched) == other, "Bad QIO version mutation")
                    rejected(dvd.plan, old, image, embedded=True, qio_test=mismatched)
            # Check the exact insertion on the outer SYSEXE page, including
            # the original records on both sides and all their version lists.
            start = 1265194*512
            before = old[start:start+512]
            name = b"QIO_HV_CHECK.EXE"
            entry = struct.pack("<HHBB16sHHHH", 28, 32767, 0, 16, name, 1, 2201, 1, 0)
            dvd.require(new[start:start+512] == before[:52]+entry+before[52:-len(entry)],
                        "Unexpected SYSEXE directory change")
            files.append((dvd.QIO, name, program))
            print("PASS  matched QIO image, cross-version rejection and outer SYSEXE directory")
        else:
            rejected(dvd.plan, old, image, embedded=embedded, qio_test=image)
        for layout, name, contents in files:
            base, ibmap, bmap, cluster, fid, lbn, _, page, at, runs = layout
            # Mutations are private to this process. Check each fault in isolation.
            fid_pos = base+ibmap*512+(fid-1)//8
            for p in (fid_pos, base+lbn*512+510, base+page*512+at+6):
                saved = new[p]
                new[p] ^= 1 << ((fid-1) % 8) if p == fid_pos else 1
                rejected(dvd.read_driver, new, layout, name)
                new[p] = saved
            bit = runs[0][0]//cluster
            p = base+bmap*512+bit//8
            saved = new[p]
            new[p] |= 1 << (bit % 8)
            rejected(dvd.read_driver, new, layout, name)
            new[p] = saved
            dvd.require(dvd.read_driver(new, layout, name) == contents, "Image readback mismatch")
        print("PASS  both volumes reject free headers, bad checksums, wrong names and free clusters")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("source", "driver", "output"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--embedded", action="store_true", help="Check an HVD2 through HVD15 image")
    parser.add_argument("--qio-test", type=Path, help="Matching QIO_HV_CHECK.EXE for HVD12 through HVD15")
    test(**vars(parser.parse_args()))
