"""Consistency checks between the C object dictionary, the EDS generator and
the committed EDS file, plus the image-signing tool."""
from __future__ import annotations

import re
import struct
import sys
import zlib
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

import gen_eds  # noqa: E402
import sign_image  # noqa: E402

CO_APP = ROOT / "firmware" / "app" / "co_app.c"


def c_od_keys() -> set[tuple[int, int]]:
    """Extract (index, sub) pairs from the s_entries[] table in co_app.c."""
    src = CO_APP.read_text()
    table = src[src.index("static const co_od_entry_t s_entries[]"):src.index("static const co_od_t s_od_table")]
    keys: set[tuple[int, int]] = set()
    for m in re.finditer(r"\b(?:CO_ENTRY\w*|P_F32)\((0x[0-9A-Fa-f]+)U,\s*(\d+)U", table):
        keys.add((int(m.group(1), 16), int(m.group(2))))
    for m in re.finditer(r"\bSUB0\((0x[0-9A-Fa-f]+)U", table):
        keys.add((int(m.group(1), 16), 0))
    for m in re.finditer(r"\bRPDO_COMM\((\d)\)", table):
        keys |= {(0x1400 + int(m.group(1)), s) for s in (0, 1, 2)}
    for m in re.finditer(r"\bTPDO_COMM\((\d)\)", table):
        keys |= {(0x1800 + int(m.group(1)), s) for s in (0, 1, 2, 3, 5)}
    for m in re.finditer(r"\bPDO_MAP\((0x[0-9A-Fa-f]+)U,\s*\w+,\s*(\d)\)", table):
        keys |= {(int(m.group(1), 16) + int(m.group(2)), s) for s in range(9)}
    return keys


def test_c_od_and_eds_generator_match():
    c_keys = c_od_keys()
    eds_keys = gen_eds.od_keys()
    assert len(c_keys) > 150
    missing_in_eds = sorted(c_keys - eds_keys)
    missing_in_c = sorted(eds_keys - c_keys)
    assert not missing_in_eds, f"in co_app.c but not in gen_eds.py: {[(hex(i), s) for i, s in missing_in_eds]}"
    assert not missing_in_c, f"in gen_eds.py but not in co_app.c: {[(hex(i), s) for i, s in missing_in_c]}"


def test_committed_eds_is_up_to_date():
    committed = gen_eds.OUT.read_bytes().decode("ascii")
    assert committed == gen_eds.render(), "run: python tools/gen_eds.py"


def test_eds_parses_with_python_canopen():
    canopen = pytest.importorskip("canopen")
    od = canopen.import_od(str(gen_eds.OUT), node_id=1)
    assert od[0x6041].data_type == canopen.objectdictionary.UNSIGNED16
    assert od[0x1018][1] is not None
    assert od[0x6060].default == 8


def _fake_image(size: int = 4096) -> bytes:
    img = bytearray((i * 13 + 1) & 0xFF for i in range(size - 3))   # not a multiple of 8
    hdr = struct.pack("<IHHIIII16s", sign_image.MAGIC, 1, 56, 0x000102, 0, 0, 0, b"abc123")
    img[sign_image.HEADER_OFFSET:sign_image.HEADER_OFFSET + len(hdr)] = hdr
    return bytes(img)


def test_sign_image_matches_firmware_crc_definition():
    signed = sign_image.sign(_fake_image())
    assert len(signed) % 8 == 0
    h = sign_image.parse_header(signed)
    assert h["image_size"] == len(signed)
    # firmware definition: zlib CRC-32 over the image with the crc field zeroed
    tmp = bytearray(signed)
    tmp[sign_image.CRC_OFFSET:sign_image.CRC_OFFSET + 4] = b"\0" * 4
    assert h["crc32"] == zlib.crc32(bytes(tmp))
    ok, _ = sign_image.verify(bytes(signed))
    assert ok
    bad = bytearray(signed)
    bad[1000] ^= 0xFF
    assert not sign_image.verify(bytes(bad))[0]


def test_sign_image_rejects_missing_header():
    with pytest.raises(ValueError):
        sign_image.sign(bytes(4096))
