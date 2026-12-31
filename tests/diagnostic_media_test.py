# SPDX-License-Identifier: BSD-2-Clause
# Copyright (c) 2026, gdwnldsKSC
"""Read-only tests using the operator's BM160-fixed input, DIAG image and DVD."""
import argparse
import mmap
from pathlib import Path
import struct
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import e924_diagnostic as dvd


def rejected(function, *args):
    try:
        function(*args)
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


def test(source, driver, output, embedded=False):
    digest = dvd.build(source, driver, output, verify_only=True, embedded=embedded)
    print(f"PASS  complete DVD readback {digest}")
    image = driver.read_bytes()
    rejected(dvd.build, source, driver, output)
    rejected(dvd.validate_driver, image[:-512])
    version = dvd.validate_driver(image)
    rejected(dvd.validate_driver, image.replace(version+b" READ ONLY", b" " * 14))
    other = b"HVD3" if version == b"HVD1" else b"HVD1"
    rejected(dvd.validate_driver, image.replace(version+b" XBUS", other+b" XBUS"))
    if version != b"HVD1":
        rejected(dvd.validate_driver, image.replace(version+b" entry valid=", b" " * 17))
    if version in (b"HVD4", b"HVD5", b"HVD6", b"HVD7", b"HVD8"):
        for mark in (b" preflight stage=", b" mapping error=", b" preflight result="):
            rejected(dvd.validate_driver, image.replace(version+mark, b" " * (4+len(mark))))
        rejected(dvd.validate_driver, image.replace(version, b"HVD3"))
    if version in (b"HVD5", b"HVD6", b"HVD7", b"HVD8"):
        for mark in (b" NOVECTOR sentinel=", b" route shared_queue=", b" unit present="):
            rejected(dvd.validate_driver, image.replace(version+mark, b" " * (4+len(mark))))
        rejected(dvd.validate_driver, image.replace(version, b"HVD4"))
        for other in (b"HVD5", b"HVD6", b"HVD7", b"HVD8"):
            if other != version:
                rejected(dvd.validate_driver, image.replace(version+b" XBUS", other+b" XBUS"))
                rejected(dvd.validate_driver, image.replace(version, other))
    if version in (b"HVD6", b"HVD7", b"HVD8"):
        for mark in (b" contact guard=", b" contact error=", b" unload error=", b" restore error="):
            rejected(dvd.validate_driver, image.replace(version+mark, b" " * (4+len(mark))))
    if version in (b"HVD7", b"HVD8"):
        for mark in (b" SINT2 polling=", b" receive expect=", b" wait polls=", b" frame outer="):
            rejected(dvd.validate_driver, image.replace(version+mark, b" " * (4+len(mark))))
    if version == b"HVD8":
        for mark in (b" inventory error=%u primary=%u storage=%u",
                     b" selection complete=%u subchannels=%u channel=%u"):
            rejected(dvd.validate_driver, image.replace(version+mark, b" " * (4+len(mark))))
            rejected(dvd.validate_driver, image.replace(version+mark, version+mark[:-1]+b"x"))
    if version == b"HVD4":
        rejected(dvd.validate_driver, image.replace(version, b"HVD5"))
    rejected(dvd.plan, bytes(512), image)
    print("PASS  output protection, wrong kit, truncated image and missing diagnostic marker")

    with source.open("rb") as src, output.open("rb") as dst, \
            mmap.mmap(src.fileno(), 0, access=mmap.ACCESS_READ) as old, \
            mmap.mmap(dst.fileno(), 0, access=mmap.ACCESS_COPY) as new:
        cfg = (dvd.MD+115841*512, dvd.MD+236*512)
        startup = (1397584*512, 2647688*512)
        lines = records(new, *cfg)
        dvd.require(lines[:-8] == records(old, *cfg) and
                    sum(dvd.NAME in row for row in lines) == 1, "Bad configuration merge")
        novector = version in (b"HVD4", b"HVD5", b"HVD6", b"HVD7", b"HVD8")
        expected = ([b"units = 1", b"flags = NOVECTOR"] if novector else
                    [b"units = 129", b"num_vectors = 1"])
        dvd.require([s.strip() for s in lines[-8:]] == [
            b'device = "Hyper-V VMBus controller"', b"name = HV", b"driver = SYS$HVDRIVER.EXE",
            b"adapter = XBUS", b'id = "MSFT1000"', *expected, b"end_device"
        ], "Wrong controller configuration for this driver")
        lines = records(new, *startup)
        banner = dvd.EMBEDDED_BANNER if embedded else dvd.BANNER
        if version != b"HVD1":
            dvd.require(embedded, "Controller probe must reach the embedded handler")
            banner = dvd.BANNER.replace(b"HVD1", version)
            rejected(dvd.plan, old, image)
        if version == b"HVD6":
            banner = b'$ write sys$output "HVD6 starting XBUS autoconfiguration (VMBus contact test)"'
        elif version == b"HVD7":
            banner = b'$ write sys$output "HVD7 starting XBUS autoconfiguration (VMBus reply test)"'
        elif version == b"HVD8":
            banner = b'$ write sys$output "HVD8 starting XBUS autoconfiguration (VMBus offer test)"'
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

        for layout in (dvd.INNER, dvd.OUTER):
            base, ibmap, bmap, cluster, fid, lbn, _, page, at, runs = layout
            # Mutations are private to this process. Check each fault in isolation.
            fid_pos = base+ibmap*512+(fid-1)//8
            for p in (fid_pos, base+lbn*512+510, base+page*512+at+6):
                saved = new[p]
                new[p] ^= 1 << ((fid-1) % 8) if p == fid_pos else 1
                rejected(dvd.read_driver, new, layout)
                new[p] = saved
            bit = runs[0][0]//cluster
            p = base+bmap*512+bit//8
            saved = new[p]
            new[p] |= 1 << (bit % 8)
            rejected(dvd.read_driver, new, layout)
            new[p] = saved
            dvd.require(dvd.read_driver(new, layout) == image, "Driver readback mismatch")
        print("PASS  both volumes reject free headers, bad checksums, wrong names and free clusters")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("source", "driver", "output"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--embedded", action="store_true", help="Check an HVD2 through HVD8 image")
    test(**vars(parser.parse_args()))
