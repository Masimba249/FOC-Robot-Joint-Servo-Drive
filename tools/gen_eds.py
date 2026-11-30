#!/usr/bin/env python3
"""Generate the CiA 306 EDS file for the drive.

The object list below mirrors the C object dictionary in
firmware/app/co_app.c; tests/tools/test_eds.py checks that both contain
exactly the same (index, sub-index) pairs, so they cannot drift apart.

    python tools/gen_eds.py            # writes tools/eds/foc_servo_drive.eds
"""
from __future__ import annotations

import datetime as _dt
from dataclasses import dataclass, field
from pathlib import Path

OUT = Path(__file__).resolve().parent / "eds" / "foc_servo_drive.eds"

BOOL, I8, I16, I32, U8, U16, U32, F32, VSTR, DOMAIN = (
    0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0F)


@dataclass
class Var:
    sub: int
    name: str
    dtype: int
    access: str            # ro, wo, rw, rww (RPDO-mappable), rwr/ro (TPDO-mappable)
    default: str = ""
    pdo: bool = False


@dataclass
class Obj:
    index: int
    name: str
    subs: list = field(default_factory=list)   # list[Var]
    record: bool = False                       # False: single VAR (sub 0 only)


def var(index, name, dtype, access, default="", pdo=False) -> Obj:
    return Obj(index, name, [Var(0, name, dtype, access, default, pdo)])


def rec(index, name, *subs: Var) -> Obj:
    highest = max(s.sub for s in subs)
    return Obj(index, name, [Var(0, "Highest sub-index supported", U8, "ro", str(highest))] + list(subs),
               record=True)


def pdo_comm(index, n, tx: bool) -> Obj:
    cob = (0x180 if tx else 0x200) + 0x100 * n
    valid = "$NODEID+" + hex(cob)
    if (tx and n >= 2) or (not tx and n == 3):
        valid = f"$NODEID+{0x80000000 + cob:#x}"
    subs = [Var(1, "COB-ID used by PDO", U32, "rw", valid),
            Var(2, "Transmission type", U8, "rw", "1" if tx else "255")]
    if tx:
        subs += [Var(3, "Inhibit time", U16, "rw", "0"),
                 Var(5, "Event timer", U16, "rw", "100" if n == 3 else "0")]
        if n == 3:
            subs[1] = Var(2, "Transmission type", U8, "rw", "254")
    return rec(index, f"{'TPDO' if tx else 'RPDO'}{n + 1} communication parameter", *subs)


DEFAULT_MAPS = {
    0x1600: ["0x60400010", "0x60600008", "0x60710010"],
    0x1601: ["0x607A0020", "0x60FF0020"],
    0x1602: ["0x60B10020", "0x60B20010"],
    0x1603: [],
    0x1A00: ["0x60410010", "0x60610008", "0x603F0010", "0x60770010"],
    0x1A01: ["0x60640020", "0x606C0020"],
    0x1A02: ["0x60F40020", "0x10010008"],
    0x1A03: ["0x20300120", "0x20300420"],
}


def pdo_map(index, n, tx: bool) -> Obj:
    m = DEFAULT_MAPS[index]
    subs = [Var(i + 1, f"Mapped object {i + 1}", U32, "rw", m[i] if i < len(m) else "0x00000000")
            for i in range(8)]
    o = Obj(index, f"{'TPDO' if tx else 'RPDO'}{n + 1} mapping parameter",
            [Var(0, "Number of mapped objects", U8, "rw", str(len(m)))] + subs, record=True)
    return o


def f32(index, sub, name, default="0") -> Var:
    return Var(sub, name, F32, "rw", default)


OBJECTS: list[Obj] = [
    var(0x1000, "Device type", U32, "ro", "0x00020192"),
    var(0x1001, "Error register", U8, "ro", "0", pdo=True),
    var(0x1005, "COB-ID SYNC", U32, "rw", "0x00000080"),
    var(0x1008, "Manufacturer device name", VSTR, "ro", "FOC Servo Drive"),
    var(0x1009, "Manufacturer hardware version", VSTR, "ro", "rev A"),
    var(0x100A, "Manufacturer software version", VSTR, "ro", "0.1.0"),
    rec(0x1010, "Store parameters", Var(1, "Save all parameters", U32, "rw", "1")),
    rec(0x1011, "Restore default parameters", Var(1, "Restore all default parameters", U32, "rw", "1")),
    rec(0x1016, "Consumer heartbeat time", Var(1, "Consumer heartbeat time 1", U32, "rw", "0")),
    var(0x1017, "Producer heartbeat time", U16, "rw", "100"),
    rec(0x1018, "Identity object",
        Var(1, "Vendor-ID", U32, "ro", "0x00000000"),
        Var(2, "Product code", U32, "ro", "0x00000402"),
        Var(3, "Revision number", U32, "ro", "0x00000001"),
        Var(4, "Serial number", U32, "ro", "0")),
    *[pdo_comm(0x1400 + n, n, False) for n in range(4)],
    *[pdo_map(0x1600 + n, n, False) for n in range(4)],
    *[pdo_comm(0x1800 + n, n, True) for n in range(4)],
    *[pdo_map(0x1A00 + n, n, True) for n in range(4)],
    rec(0x1F51, "Program control", Var(1, "Program control 1", U8, "rw", "1")),
    rec(0x1F56, "Program software identification", Var(1, "Application software CRC", U32, "ro", "0")),
    # manufacturer
    rec(0x2000, "Current loop", f32(0x2000, 1, "Bandwidth Hz", "1500")),
    rec(0x2001, "Speed loop", f32(0x2001, 1, "Kp A per rad/s", "0.5"), f32(0x2001, 2, "Ki A per rad", "120"),
        f32(0x2001, 3, "Speed filter Hz", "800"), f32(0x2001, 4, "Acceleration feed-forward J/Kt", "0")),
    rec(0x2002, "Position loop", f32(0x2002, 1, "Bandwidth Hz", "20"), f32(0x2002, 2, "Velocity limit rad/s", "100")),
    rec(0x2003, "Observer", f32(0x2003, 1, "PLL bandwidth Hz", "300")),
    rec(0x2010, "Motor parameters",
        f32(0x2010, 1, "Phase resistance ohm", "0.15"), f32(0x2010, 2, "Ld H", "8e-05"),
        f32(0x2010, 3, "Lq H", "8e-05"), f32(0x2010, 4, "Flux linkage Vs", "0.008"),
        Var(5, "Pole pairs", U8, "rw", "7"), f32(0x2010, 6, "Rated current A", "10"),
        f32(0x2010, 7, "Iq limit A", "20"), f32(0x2010, 8, "Software trip A", "30")),
    rec(0x2011, "Encoder", f32(0x2011, 1, "Electrical offset rad", "0"),
        Var(2, "Direction", I8, "rw", "1"), Var(3, "Counts per revolution", U16, "ro", "16384")),
    rec(0x2012, "Protection",
        f32(0x2012, 1, "Bus over-voltage V", "56"), f32(0x2012, 2, "Bus under-voltage V", "10"),
        f32(0x2012, 3, "Over-temperature C", "100"), f32(0x2012, 4, "Continuous current A rms", "10"),
        f32(0x2012, 5, "Peak current A rms", "14.14"), f32(0x2012, 6, "Peak time s", "1")),
    rec(0x2020, "Commissioning",
        Var(1, "Calibration procedures", U8, "rw", "15"), Var(2, "Calibrated", U8, "ro", "0"),
        Var(3, "Calibration status", U8, "ro", "0"), Var(4, "Calibration error", U8, "ro", "0")),
    rec(0x2030, "Measurements",
        Var(1, "Bus voltage V", F32, "ro", "0", pdo=True), Var(2, "Temperature C", F32, "ro", "0", pdo=True),
        Var(3, "Id A", F32, "ro", "0", pdo=True), Var(4, "Iq A", F32, "ro", "0", pdo=True),
        Var(5, "I2t load percent", F32, "ro", "0", pdo=True), Var(6, "CPU load percent", F32, "ro", "0", pdo=True),
        Var(7, "Active faults", U32, "ro", "0", pdo=True), Var(8, "Calibration status", U8, "ro", "0"),
        Var(9, "Calibration error", U8, "ro", "0")),
    rec(0x2040, "Communication",
        Var(1, "Node-ID", U8, "rw", "1"), Var(2, "CAN-FD bit-rate switching", U8, "rw", "0"),
        Var(3, "SYNC timeout ms", U16, "rw", "10")),
    # CiA 402
    var(0x603F, "Error code", U16, "ro", "0", pdo=True),
    var(0x6040, "Controlword", U16, "rww", "0", pdo=True),
    var(0x6041, "Statusword", U16, "ro", "0", pdo=True),
    var(0x605A, "Quick stop option code", I16, "ro", "2"),
    var(0x6060, "Modes of operation", I8, "rww", "8", pdo=True),
    var(0x6061, "Modes of operation display", I8, "ro", "0", pdo=True),
    var(0x6064, "Position actual value", I32, "ro", "0", pdo=True),
    var(0x6065, "Following error window", U32, "rw", "4096"),
    var(0x6067, "Position window", U32, "rw", "20"),
    var(0x606C, "Velocity actual value", I32, "ro", "0", pdo=True),
    var(0x606D, "Velocity window", U32, "rw", "200"),
    var(0x6071, "Target torque", I16, "rww", "0", pdo=True),
    var(0x6072, "Max torque", U16, "rww", "2000", pdo=True),
    var(0x6075, "Motor rated current", U32, "rw", "10000"),
    var(0x6077, "Torque actual value", I16, "ro", "0", pdo=True),
    var(0x607A, "Target position", I32, "rww", "0", pdo=True),
    var(0x607C, "Home offset", I32, "rw", "0"),
    var(0x6081, "Profile velocity", U32, "rww", "32768", pdo=True),
    var(0x6083, "Profile acceleration", U32, "rww", "327680", pdo=True),
    var(0x6084, "Profile deceleration", U32, "rww", "327680", pdo=True),
    var(0x6085, "Quick stop deceleration", U32, "rw", "819200"),
    var(0x6098, "Homing method", I8, "rw", "37"),
    rec(0x6099, "Homing speeds", Var(1, "Speed during search for switch", U32, "rw", "4096"),
        Var(2, "Speed during search for zero", U32, "rw", "512")),
    var(0x609A, "Homing acceleration", U32, "rw", "65536"),
    var(0x60B1, "Velocity offset", I32, "rww", "0", pdo=True),
    var(0x60B2, "Torque offset", I16, "rww", "0", pdo=True),
    var(0x60F4, "Following error actual value", I32, "ro", "0", pdo=True),
    var(0x60FF, "Target velocity", I32, "rww", "0", pdo=True),
    var(0x6502, "Supported drive modes", U32, "ro", "0x000103A5"),
]


def od_keys() -> set[tuple[int, int]]:
    return {(o.index, s.sub) for o in OBJECTS for s in o.subs}


def _var_lines(v: Var) -> list[str]:
    lines = [f"ParameterName={v.name}", "ObjectType=0x7", f"DataType=0x{v.dtype:04X}",
             f"AccessType={v.access}"]
    if v.default != "":
        lines.append(f"DefaultValue={v.default}")
    lines.append(f"PDOMapping={1 if (v.pdo or v.access == 'rww') else 0}")
    return lines


def render() -> str:
    now = _dt.datetime(2026, 1, 1, 12, 0)   # fixed: reproducible output
    out: list[str] = []
    w = out.append
    w("[FileInfo]")
    for k, v in (("FileName", "foc_servo_drive.eds"), ("FileVersion", "1"), ("FileRevision", "1"),
                 ("EDSVersion", "4.0"), ("Description", "Single-axis FOC servo drive, CiA 402"),
                 ("CreationTime", now.strftime("%I:%M%p")), ("CreationDate", now.strftime("%m-%d-%Y")),
                 ("CreatedBy", "tools/gen_eds.py"), ("ModificationTime", now.strftime("%I:%M%p")),
                 ("ModificationDate", now.strftime("%m-%d-%Y")), ("ModifiedBy", "tools/gen_eds.py")):
        w(f"{k}={v}")
    w("")
    w("[DeviceInfo]")
    for k, v in (("VendorName", "Open hardware"), ("VendorNumber", "0x00000000"),
                 ("ProductName", "FOC Servo Drive"), ("ProductNumber", "0x00000402"),
                 ("RevisionNumber", "0x00000001"), ("OrderCode", "FOC-SD-48V-10A"),
                 ("BaudRate_10", "0"), ("BaudRate_20", "0"), ("BaudRate_50", "0"), ("BaudRate_125", "0"),
                 ("BaudRate_250", "0"), ("BaudRate_500", "0"), ("BaudRate_800", "0"), ("BaudRate_1000", "1"),
                 ("SimpleBootUpMaster", "0"), ("SimpleBootUpSlave", "1"), ("Granularity", "8"),
                 ("DynamicChannelsSupported", "0"), ("CompactPDO", "0"), ("GroupMessaging", "0"),
                 ("NrOfRxPDO", "4"), ("NrOfTxPDO", "4"), ("LSS_Supported", "0")):
        w(f"{k}={v}")
    w("")
    w("[DummyUsage]")
    for i in range(1, 8):
        w(f"Dummy{i:04X}=0")
    w("")
    w("[Comments]")
    w("Lines=2")
    w("Line1=Generated from tools/gen_eds.py; mirrors firmware/app/co_app.c.")
    w("Line2=Objects 0x2000-0x2040 are manufacturer specific (tuning and commissioning).")
    w("")

    mandatory = [o for o in OBJECTS if o.index in (0x1000, 0x1001, 0x1018)]
    optional = [o for o in OBJECTS if o not in mandatory and not (0x2000 <= o.index < 0x6000)]
    manuf = [o for o in OBJECTS if 0x2000 <= o.index < 0x6000]
    for title, group in (("MandatoryObjects", mandatory), ("OptionalObjects", optional),
                         ("ManufacturerObjects", manuf)):
        w(f"[{title}]")
        w(f"SupportedObjects={len(group)}")
        for i, o in enumerate(group, 1):
            w(f"{i}=0x{o.index:04X}")
        w("")

    for o in OBJECTS:
        if not o.record:
            w(f"[{o.index:04X}]")
            out.extend(_var_lines(o.subs[0]))
            w("")
            continue
        w(f"[{o.index:04X}]")
        w(f"ParameterName={o.name}")
        w("ObjectType=0x9")
        w(f"SubNumber={len(o.subs)}")
        w("")
        for s in o.subs:
            w(f"[{o.index:04X}sub{s.sub:X}]")
            out.extend(_var_lines(s))
            w("")
    return "\r\n".join(out) + "\r\n"


def main() -> None:
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_bytes(render().encode("ascii"))
    print(f"wrote {OUT} ({len(OBJECTS)} objects, {len(od_keys())} entries)")


if __name__ == "__main__":
    main()
