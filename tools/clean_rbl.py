#!/usr/bin/env python3
"""Clean an OpenBeken .rbl image for the LSC HDMI Sync Box OTA endpoint.

The stock bootloader of the box rejects RBL images whose header still holds
build-tool residues in the app-partition name / download-version fields (it
then erases the OTA sector and silently stays on the previous firmware).
This script zeroes those fields, writes the app name and recomputes the
header CRC (CRC32 over the first 0x5C bytes, stored at 0x5C).

Usage:  clean_rbl.py <in.rbl> <out.rbl> [NAME]
        NAME defaults to the input file name without extension (max 23 chars).
"""
import os
import struct
import sys
import zlib


def clean_rbl(src_path: str, dst_path: str, name: str | None = None) -> int:
    with open(src_path, "rb") as f:
        b = bytearray(f.read())

    if b[:4] != b"RBL\x00":
        raise SystemExit(f"{src_path}: not an RBL image")

    if name is None:
        name = os.path.splitext(os.path.basename(src_path))[0]

    nm = name.encode("ascii", "ignore")[:23]
    b[0x10:0x1C] = b"\x00" * 12                      # app partition field
    b[0x1C:0x34] = nm + b"\x00" * (24 - len(nm))     # download version (app name)
    struct.pack_into("<I", b, 0x5C, zlib.crc32(bytes(b[:0x5C])) & 0xFFFFFFFF)

    with open(dst_path, "wb") as f:
        f.write(b)
    print(f"{dst_path}: {len(b)} bytes, name {nm.decode()!r}")
    return len(b)


def main() -> None:
    if len(sys.argv) < 3:
        raise SystemExit(__doc__)
    clean_rbl(sys.argv[1], sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else None)


if __name__ == "__main__":
    main()
