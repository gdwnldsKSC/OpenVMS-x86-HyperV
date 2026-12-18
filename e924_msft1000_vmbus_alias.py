# OpenVMS-HyperV -- E9.2-4 MSFT1000 VMBus alias patch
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

"""Add the MSFT1000 VMBus alias to an E9.2-4 installation memory disk.

Use the bootmgr patched E9.2-4 iso as source. 

This changes one ALIAS record in SYS$PLATFORM_INFO.DAT and verifies output ISO.
"""

import argparse
import hashlib
import os
from pathlib import Path
import shutil
import tempfile


SOURCE_ISO = "f7b6a556c4b5f834ad8c878daf323d7d8d05192c274b5971d0d4a79dbc030e59"
RESULT_ISO = "77606b02284e78ee4e8dadec9fd600157d13fda8c2a493768a64ba126d0192df"

# SYS$MD.DSK / [VMS$COMMON.SYS$LDR]SYS$PLATFORM_INFO.DAT, FID 101.
# Reuse separator inside ALIAS, retain RMS length and pad byte.
RECORD_OFFSET = 0x2347470E
SEPARATOR = b" " * 32 + b"// " + b"-" * 44
ALIAS = b" MSFT1000 , VMBUS_SUPPORT".ljust(len(SEPARATOR))


def build(source, destination):
    if destination.suffix.lower() != ".iso":
        raise ValueError("Choose a new .ISO output file")
    if destination.exists():
        raise FileExistsError(destination)
    with source.open("rb") as original:
        if hashlib.file_digest(original, "sha256").hexdigest() != SOURCE_ISO:
            raise ValueError("Expected the bootmgr patched E9.2-4 ISO")
        original.seek(RECORD_OFFSET)
        record = len(SEPARATOR).to_bytes(2, "little") + SEPARATOR
        if original.read(len(record)) != record:
            raise ValueError("Unexpected platform alias record on the E9.2-4 memory disk")

        original.seek(0)
        out = tempfile.NamedTemporaryFile(dir=destination.parent, delete=False)
        temporary = Path(out.name)
        try:
            with out:
                shutil.copyfileobj(original, out, 4 * 1024 * 1024)
                out.seek(RECORD_OFFSET + 2)
                out.write(ALIAS)
                out.flush()
                os.fsync(out.fileno())
            with temporary.open("rb") as check:
                if hashlib.file_digest(check, "sha256").hexdigest() != RESULT_ISO:
                    raise ValueError("Output readback failed")
            if os.name == "nt":
                temporary.rename(destination)  # Windows refuses an existing file.
            else:
                os.link(temporary, destination)
        finally:
            temporary.unlink(missing_ok=True)
    return RESULT_ISO


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="E9.2-4 ISO with the Build 160 Hyper-V fix")
    parser.add_argument("output", type=Path, help="New E9.2-4 ISO with the MSFT1000 alias")
    args = parser.parse_args()
    try:
        print(f"{build(args.source, args.output)}  {args.output}")
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")
