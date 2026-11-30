#!/usr/bin/env python3
"""Commissioning and tuning CLI for the FOC servo drive (python-canopen).

  info                         identity, version, state, measurements
  calibrate [--procs 0x0F]     run Rs/Ls/pole-pair/encoder-offset identification, save
  gains [--current-bw HZ] [--speed-kp X] [--speed-ki X] [--pos-bw HZ]
  save                         store parameters in flash (0x1010)
  reset-fault                  CiA 402 fault reset
  move POS [--vel V --acc A]   profile-position move (increments), waits for target reached
  step {velocity,torque} VALUE [--time S] [--csv FILE]
                               setpoint step in CSV/CST with TPDO capture

Common options: --interface pcan --channel PCAN_USBBUS1 --node 1
Requires: pip install python-can canopen
"""
from __future__ import annotations

import argparse
import csv
import struct
import sys
import time
from pathlib import Path

EDS = Path(__file__).resolve().parent / "eds" / "foc_servo_drive.eds"

SW_FAULT = 1 << 3
SW_TARGET_REACHED = 1 << 10
SW_OMS12 = 1 << 12
MODES = {"pp": 1, "pv": 3, "homing": 6, "csp": 8, "csv": 9, "cst": 10, "calibration": -1}


class Drive:
    def __init__(self, args):
        import canopen
        self.canopen = canopen
        self.net = canopen.Network()
        self.net.connect(interface=args.interface, channel=args.channel, bitrate=args.bitrate)
        self.node = self.net.add_node(args.node, str(EDS))
        self.node.sdo.RESPONSE_TIMEOUT = 1.0

    def close(self):
        self.net.disconnect()

    # --- raw SDO helpers -------------------------------------------------
    def rd(self, idx, sub=0, fmt="<I"):
        return struct.unpack(fmt, self.node.sdo.upload(idx, sub))[0]

    def wr(self, idx, sub, value, fmt):
        self.node.sdo.download(idx, sub, struct.pack(fmt, value))

    def statusword(self):
        return self.rd(0x6041, 0, "<H")

    def controlword(self, cw):
        self.wr(0x6040, 0, cw, "<H")

    def mode(self, name):
        self.wr(0x6060, 0, MODES[name], "<b")

    # --- CiA 402 ---------------------------------------------------------
    def enable(self, mode):
        self.mode(mode)
        for cw in (0x06, 0x07, 0x0F):
            self.controlword(cw)
            time.sleep(0.02)
        sw = self.statusword()
        if (sw & 0x6F) != 0x27:
            raise RuntimeError(f"enable failed, statusword {sw:#06x}, error {self.rd(0x603F, 0, '<H'):#06x}")

    def disable(self):
        self.controlword(0x06)

    def fault_reset(self):
        self.controlword(0x00)
        self.controlword(0x80)
        time.sleep(0.02)
        self.controlword(0x00)


def cmd_info(d: Drive, args):
    n = d.node.sdo
    print("device     :", n.upload(0x1008, 0).decode())
    print("hw / sw    :", n.upload(0x1009, 0).decode(), "/", n.upload(0x100A, 0).decode())
    print(f"identity   : vendor {d.rd(0x1018, 1):#010x} product {d.rd(0x1018, 2):#010x}")
    sw = d.statusword()
    print(f"statusword : {sw:#06x}  error {d.rd(0x603F, 0, '<H'):#06x}  mode {d.rd(0x6061, 0, '<b')}")
    print(f"position   : {d.rd(0x6064, 0, '<i')} inc   velocity {d.rd(0x606C, 0, '<i')} inc/s")
    print(f"vbus / temp: {d.rd(0x2030, 1, '<f'):.2f} V / {d.rd(0x2030, 2, '<f'):.1f} C")
    print(f"motor      : Rs {d.rd(0x2010, 1, '<f'):.4f} ohm  Ls {d.rd(0x2010, 2, '<f') * 1e6:.1f} uH  "
          f"pp {d.rd(0x2010, 5, '<B')}  enc offset {d.rd(0x2011, 1, '<f'):.3f} rad dir {d.rd(0x2011, 2, '<b')}")
    print(f"calibrated : {bool(d.rd(0x2020, 2, '<B'))}")


def cmd_calibrate(d: Drive, args):
    print("calibrating: the rotor will move one electrical revolution - keep the joint free")
    d.wr(0x2020, 1, args.procs, "<B")
    d.enable("calibration")
    d.controlword(0x1F)                         # bit 4: start
    t0 = time.time()
    while time.time() - t0 < 20.0:
        sw = d.statusword()
        if sw & SW_FAULT:
            raise RuntimeError(f"calibration fault {d.rd(0x603F, 0, '<H'):#06x}, "
                               f"cal error {d.rd(0x2020, 4, '<B')}")
        if sw & SW_OMS12:
            break
        time.sleep(0.1)
    else:
        raise RuntimeError("calibration timed out")
    d.controlword(0x0F)
    d.disable()
    print(f"Rs = {d.rd(0x2010, 1, '<f'):.4f} ohm, Ls = {d.rd(0x2010, 2, '<f') * 1e6:.1f} uH, "
          f"pole pairs = {d.rd(0x2010, 5, '<B')}, encoder offset = {d.rd(0x2011, 1, '<f'):.4f} rad, "
          f"dir = {d.rd(0x2011, 2, '<b')}")
    if not args.no_save:
        cmd_save(d, args)


def cmd_gains(d: Drive, args):
    for value, idx, sub in ((args.current_bw, 0x2000, 1), (args.speed_kp, 0x2001, 1),
                            (args.speed_ki, 0x2001, 2), (args.pos_bw, 0x2002, 1)):
        if value is not None:
            d.wr(idx, sub, value, "<f")
    print(f"current bw {d.rd(0x2000, 1, '<f'):.0f} Hz, speed kp {d.rd(0x2001, 1, '<f'):.4f} "
          f"ki {d.rd(0x2001, 2, '<f'):.2f}, position bw {d.rd(0x2002, 1, '<f'):.1f} Hz")


def cmd_save(d: Drive, args):
    d.node.sdo.download(0x1010, 1, b"save")
    print("parameters saved")


def cmd_reset_fault(d: Drive, args):
    d.fault_reset()
    print(f"statusword {d.statusword():#06x}")


def cmd_move(d: Drive, args):
    d.wr(0x6081, 0, args.vel, "<I")
    d.wr(0x6083, 0, args.acc, "<I")
    d.wr(0x6084, 0, args.acc, "<I")
    d.enable("pp")
    d.wr(0x607A, 0, args.position, "<i")
    d.controlword(0x1F)
    time.sleep(0.01)
    d.controlword(0x0F)
    t0 = time.time()
    while not d.statusword() & SW_TARGET_REACHED:
        if time.time() - t0 > 30:
            raise RuntimeError("move timed out")
        time.sleep(0.02)
    print(f"reached {d.rd(0x6064, 0, '<i')} inc in {time.time() - t0:.2f} s")


def cmd_step(d: Drive, args):
    """Step response captured from TPDO2 (position, velocity) and TPDO1 (torque)."""
    rows = []
    d.node.tpdo.read()
    d.node.nmt.state = "OPERATIONAL"
    d.net.sync.start(0.001)
    try:
        def on_tpdo(pdo):
            rows.append((time.perf_counter(), pdo.name,
                         *[v.raw for v in pdo]))
        for p in (1, 2):
            d.node.tpdo[p].add_callback(on_tpdo)
        mode = "csv" if args.kind == "velocity" else "cst"
        d.enable(mode)
        time.sleep(0.1)
        if args.kind == "velocity":
            d.wr(0x60FF, 0, int(args.value), "<i")
        else:
            d.wr(0x6071, 0, int(args.value), "<h")
        time.sleep(args.time)
        d.wr(0x60FF, 0, 0, "<i")
        d.wr(0x6071, 0, 0, "<h")
        time.sleep(0.2)
        d.disable()
    finally:
        d.net.sync.stop()
    out = args.csv or Path(f"step_{args.kind}.csv")
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "pdo", "values..."])
        t0 = rows[0][0] if rows else 0.0
        for r in rows:
            w.writerow([f"{r[0] - t0:.4f}", r[1], *r[2:]])
    print(f"{len(rows)} samples -> {out}")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--interface", default="socketcan")
    ap.add_argument("--channel", default="can0")
    ap.add_argument("--bitrate", type=int, default=1_000_000)
    ap.add_argument("--node", type=int, default=1)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("info")
    p = sub.add_parser("calibrate")
    p.add_argument("--procs", type=lambda s: int(s, 0), default=0x0F)
    p.add_argument("--no-save", action="store_true")
    p = sub.add_parser("gains")
    p.add_argument("--current-bw", type=float)
    p.add_argument("--speed-kp", type=float)
    p.add_argument("--speed-ki", type=float)
    p.add_argument("--pos-bw", type=float)
    sub.add_parser("save")
    sub.add_parser("reset-fault")
    p = sub.add_parser("move")
    p.add_argument("position", type=int)
    p.add_argument("--vel", type=int, default=16384)
    p.add_argument("--acc", type=int, default=16384 * 10)
    p = sub.add_parser("step")
    p.add_argument("kind", choices=("velocity", "torque"))
    p.add_argument("value", type=float, help="inc/s or per-mille of rated torque")
    p.add_argument("--time", type=float, default=0.5)
    p.add_argument("--csv", type=Path)
    args = ap.parse_args()

    d = Drive(args)
    try:
        {"info": cmd_info, "calibrate": cmd_calibrate, "gains": cmd_gains, "save": cmd_save,
         "reset-fault": cmd_reset_fault, "move": cmd_move, "step": cmd_step}[args.cmd](d, args)
    finally:
        d.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
