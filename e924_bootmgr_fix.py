# OpenVMS-HyperV -- E9.2-4 Build 160 Boot Manager patch
# Copyright (C) 2026 by gdwnldsKSC
# All rights reserved.
#
# SPDX-License-Identifier: BSD-1-Clause
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
# 1. Redistributions of source code must retain the above copyright notice,
#    this list of conditions and the following disclaimer.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS AND CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""Make an unsigned Hyper-V test loader or ISO from stock X86E924OE.ISO.

Choose a .EFI or .ISO output path. 

Use the test media with Secure Boot off.

The ISO changes only the two Build 160 copies on the El Torito FAT16 volume.

The installed-system EFI payload and the DVD's BOOTX64.EFI shim stay stock.
"""

import argparse
import hashlib
import mmap
import os
from pathlib import Path
import struct
import tempfile


SOURCE_ISO = "33215209333307f439cb9dc330507b55d6abc67094c415b7e11e2cb4cc0bdfa2"
SOURCE_EFI = "1f70261bbaacaf1993f3ce4a5a8c804a8501633c15b5ad1a4a7ebab605bfe238"
RESULT_EFI = "6dd1dad90d1eef9e7eedbd58181283da2c7ffea290867ee022d2ac9261c8d3f2"
RESULT_ISO = "f7b6a556c4b5f834ad8c878daf323d7d8d05192c274b5971d0d4a79dbc030e59"

# Absolute offsets in this exact image. Both file chains are contiguous.
DIRECTORY_ENTRIES = (0x51320, 0x522A0)  # VMS_BOOTMGR.EFI and grubx64.efi
FAT_COPIES = (0xDA00, 0x2CE00)
DATA_START = 0x50200
CLUSTER = 2048


def digest(data):
    return hashlib.sha256(data).hexdigest()


def early_detection():
    """Fit the existing CPUID check and original LocateProtocol call in 40 bytes."""
    start = 0x676A
    code = bytearray()

    def relative(opcode, target):
        code.extend(bytes.fromhex(opcode))
        code.extend(struct.pack("<i", target - (start + len(code) + 4)))

    relative("e8", 0x214A8)      # Call Build 160's Hyper-V detector.
    relative("488b05", 0x2A6268)  # Load the EFI boot services table into RAX.
    code.extend(bytes.fromhex("4c8d4590 33d2"))  # R8 = &interface, RDX = NULL.
    relative("488d0d", 0xE26E0)  # RCX = original shell protocol GUID address.
    code.extend(bytes.fromhex("ff9040010000"))  # Call [RAX + 0x140] directly.
    # R14 = EFI_ERROR_MASK. The original CMP at 0x6792 sets the branch flags.
    code.extend(bytes.fromhex("4533f6 490fbaee3f 90"))  # XOR, BTS 63, NOP.
    if len(code) != 40:
        raise ValueError("Unexpected device initialization length")
    return code


def patch_loader(stock):
    if digest(stock) != SOURCE_EFI:
        raise ValueError("Expected the stock E9.2-4 Build 160 loader")
    optional = struct.unpack_from("<I", stock, 0x3C)[0] + 24
    checksum = optional + 64
    security = optional + 144  # PE32+ certificate directory uses a file offset.
    cert, size = struct.unpack_from("<II", stock, security)
    if cert + size != len(stock) or not size:
        raise ValueError("Expected a trailing PE certificate table")
    image = bytearray(stock[:cert])
    struct.pack_into("<II", image, security, 0, 0)
    offset = 0x676A - 0x1000 + 0x400  # .text RVA to file offset
    image[offset:offset + 40] = early_detection()
    struct.pack_into("<I", image, checksum, 0)
    total = sum(word for (word,) in struct.iter_unpack("<H", image))
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    struct.pack_into("<I", image, checksum, total + len(image))
    if digest(image) != RESULT_EFI:
        raise ValueError("Unexpected patched Boot Manager digest")
    return image


def optical_edits(iso, image):
    for entry in DIRECTORY_ENTRIES:
        first, size = struct.unpack_from("<HI", iso, entry + 26)
        offset = DATA_START + (first - 2) * CLUSTER
        if digest(iso[offset:offset + size]) != SOURCE_EFI:
            raise ValueError(f"Unexpected optical loader at {offset:#x}")
        old_count = (size + CLUSTER - 1) // CLUSTER
        new_count = (len(image) + CLUSTER - 1) // CLUSTER
        # Removing the obsolete signature frees three clusters per file.
        tail = struct.pack("<H", 0xFFFF) + bytes(2 * (old_count - new_count))
        for fat in FAT_COPIES:
            yield fat + 2 * (first + new_count - 1), tail
        yield entry + 28, struct.pack("<I", len(image))
        yield offset, image.ljust(new_count * CLUSTER, b"\0")


def build(source, destination):
    extension = destination.suffix.lower()
    if extension not in (".iso", ".efi"):
        raise ValueError("Choose a new .ISO or .EFI output file")
    if destination.exists():
        raise FileExistsError(destination)
    expected = RESULT_ISO if extension == ".iso" else RESULT_EFI
    with source.open("rb") as f, mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ) as iso:
        if digest(iso) != SOURCE_ISO:
            raise ValueError("Needs original X86E924OE.ISO")
        first, size = struct.unpack_from("<HI", iso, DIRECTORY_ENTRIES[0] + 26)
        start = DATA_START + (first - 2) * CLUSTER
        image = patch_loader(iso[start:start + size])
        out = tempfile.NamedTemporaryFile(dir=destination.parent, delete=False)
        temporary = Path(out.name)
        try:
            with out:
                if extension == ".efi":
                    out.write(image)
                else:
                    with memoryview(iso) as original:
                        cursor = 0
                        for pos, data in sorted(optical_edits(iso, image)):
                            out.write(original[cursor:pos])
                            out.write(data)
                            cursor = pos + len(data)
                        out.write(original[cursor:])
                out.flush()
                os.fsync(out.fileno())
            with temporary.open("rb") as check:
                if hashlib.file_digest(check, "sha256").hexdigest() != expected:
                    raise ValueError("Output readback failed")
            if os.name == "nt":
                temporary.rename(destination)  # Windows refuses an existing file.
            else:
                os.link(temporary, destination)
        finally:
            temporary.unlink(missing_ok=True)
    return expected


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="Stock X86E924OE.ISO")
    parser.add_argument("output", type=Path, help="New .ISO or standalone .EFI")
    args = parser.parse_args()
    try:
        print(f"{build(args.source, args.output)}  {args.output}")
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")
