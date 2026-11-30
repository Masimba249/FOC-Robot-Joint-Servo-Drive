#!/usr/bin/env python3
"""Patch size and CRC32 into the firmware image header.

The header (firmware/common/image_header.h) sits at offset 0x200 of the
application binary. This script pads the image to a multiple of 8 bytes
(flash programming unit), writes image_size and build_time, then the zlib
CRC-32 of the whole image computed with the crc32 field set to zero, which
is exactly what the bootloader's image_validate() checks.

    python tools/sign_image.py build-arm/firmware/foc_app.bin
    python tools/sign_image.py --verify foc_app.bin
"""
from __future__ import annotations

import argparse
import os
import struct
import sys
import zlib
from pathlib import Path

HEADER_OFFSET = 0x200
MAGIC = 0x53434F46            # "FOCS"
HEADER_VERSION = 1
# magic, header_version, header_size, fw_version, image_size, crc32, build_time, git_hash[16]
HEADER_FMT = "<IHHIIII16s"
CRC_OFFSET = HEADER_OFFSET + 16
SIZE_OFFSET = HEADER_OFFSET + 12
TIME_OFFSET = HEADER_OFFSET + 20
SLOT_SIZE = 224 * 1024


def parse_header(img: bytes) -> dict:
    fields = struct.unpack_from(HEADER_FMT, img, HEADER_OFFSET)
    keys = ("magic", "header_version", "header_size", "fw_version", "image_size", "crc32",
            "build_time", "git_hash")
    h = dict(zip(keys, fields))
    h["git_hash"] = h["git_hash"].split(b"\0", 1)[0].decode(errors="replace")
    v = h["fw_version"]
    h["version_str"] = f"{v >> 16}.{(v >> 8) & 0xFF}.{v & 0xFF}"
    return h


def image_crc(img: bytes | bytearray) -> int:
    buf = bytearray(img)
    buf[CRC_OFFSET:CRC_OFFSET + 4] = b"\0\0\0\0"
    return zlib.crc32(bytes(buf)) & 0xFFFFFFFF


def sign(img: bytes) -> bytearray:
    buf = bytearray(img)
    if len(buf) < HEADER_OFFSET + struct.calcsize(HEADER_FMT):
        raise ValueError("image too small to contain a header")
    h = parse_header(buf)
    if h["magic"] != MAGIC or h["header_version"] != HEADER_VERSION:
        raise ValueError(f"no image header at {HEADER_OFFSET:#x} (magic {h['magic']:#010x})")
    while len(buf) % 8:
        buf.append(0xFF)
    if len(buf) > SLOT_SIZE:
        raise ValueError(f"image {len(buf)} B exceeds the {SLOT_SIZE} B slot")
    build_time = int(os.environ.get("SOURCE_DATE_EPOCH", "0"))
    struct.pack_into("<I", buf, SIZE_OFFSET, len(buf))
    struct.pack_into("<I", buf, TIME_OFFSET, build_time)
    struct.pack_into("<I", buf, CRC_OFFSET, image_crc(buf))
    return buf


def verify(img: bytes) -> tuple[bool, dict]:
    h = parse_header(img)
    ok = (h["magic"] == MAGIC and h["image_size"] <= len(img)
          and image_crc(img[:h["image_size"]]) == h["crc32"])
    return ok, h


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("image", type=Path)
    ap.add_argument("--verify", action="store_true", help="only check an already signed image")
    args = ap.parse_args()
    data = args.image.read_bytes()
    if args.verify:
        ok, h = verify(data)
        print(f"{args.image}: v{h['version_str']} ({h['git_hash']}) size {h['image_size']} "
              f"crc {h['crc32']:#010x} -> {'OK' if ok else 'INVALID'}")
        return 0 if ok else 1
    signed = sign(data)
    args.image.write_bytes(signed)
    h = parse_header(signed)
    print(f"signed {args.image}: v{h['version_str']} size {h['image_size']} crc {h['crc32']:#010x}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
