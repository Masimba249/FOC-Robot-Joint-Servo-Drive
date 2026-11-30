"""Model-in-the-loop harness: the firmware's control kernel and drive layer
(compiled from firmware/ as a shared library) closed around the Python PMSM
model.

    lib = load_library()          # builds with gcc on first use
    sim = ServoSim(lib, PMSM())
    sim.enable(mode=MODE_CSV)
    sim.run(0.2, target_velocity=16384)
"""
from __future__ import annotations

import ctypes
import os
import platform
import shutil
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Optional

from pmsm_model import PMSM, TWO_PI

ROOT = Path(__file__).resolve().parents[2]
FW = ROOT / "firmware"
BUILD = Path(__file__).resolve().parent / "_build"

MODE_PP, MODE_PV, MODE_HOMING, MODE_CSP, MODE_CSV, MODE_CST = 1, 3, 6, 8, 9, 10
MODE_CALIBRATION = -1
CAL_ALL = 0x0F

SOURCES = [
    "control/foc_math.c", "control/svpwm.c", "control/pi.c", "control/foc.c",
    "control/observer.c", "control/cascade.c", "control/trajectory.c",
    "control/calib.c", "control/servo_core.c",
    "app/drive.c", "app/params.c", "app/cia402.c", "services/fault.c",
]


def _lib_name() -> str:
    if sys.platform.startswith("win"):
        return "servo_sim.dll"
    if sys.platform == "darwin":
        return "libservo_sim.dylib"
    return "libservo_sim.so"


def build_library(force: bool = False) -> Path:
    """Compile the firmware control code + sim_api.c into a shared library."""
    out = BUILD / _lib_name()
    srcs = [FW / s for s in SOURCES] + [Path(__file__).resolve().parent / "sim_api.c"]
    if out.exists() and not force:
        newest = max(p.stat().st_mtime for p in srcs + list(FW.rglob("*.h")))
        if out.stat().st_mtime >= newest:
            return out
    BUILD.mkdir(parents=True, exist_ok=True)
    cc = os.environ.get("CC") or shutil.which("gcc") or shutil.which("cc")
    if cc is None:
        raise RuntimeError("no C compiler found (set CC)")
    incs = [f"-I{FW / d}" for d in ("control", "common", "services", "app", "canopen")]
    cmd = [cc, "-std=c11", "-O2", "-shared", "-fPIC", *incs, *map(str, srcs), "-lm", "-o", str(out)]
    if sys.platform.startswith("win"):
        cmd.insert(1, "-static-libgcc")
    subprocess.run(cmd, check=True)
    return out


def load_library(force_build: bool = False) -> ctypes.CDLL:
    path = build_library(force_build)
    lib = ctypes.CDLL(str(path))
    dbl3 = ctypes.c_double * 3
    lib.sim_init.argtypes = [ctypes.c_double, ctypes.c_uint32]
    lib.sim_set_motor.argtypes = [ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_int]
    lib.sim_set_encoder.argtypes = [ctypes.c_double, ctypes.c_int]
    lib.sim_set_speed_gains.argtypes = [ctypes.c_double] * 3
    lib.sim_set_current_bw.argtypes = [ctypes.c_double]
    lib.sim_set_position_bw.argtypes = [ctypes.c_double]
    lib.sim_set_profile.argtypes = [ctypes.c_uint32] * 3
    lib.sim_set_following_window.argtypes = [ctypes.c_uint32]
    lib.sim_command.argtypes = [ctypes.c_uint16, ctypes.c_int, ctypes.c_int32, ctypes.c_int32,
                                ctypes.c_int16, ctypes.c_uint8]
    lib.sim_isr.argtypes = [dbl3, ctypes.c_int, ctypes.c_double, dbl3]
    lib.sim_isr.restype = ctypes.c_int
    lib.sim_telemetry.argtypes = [ctypes.c_double * 13]
    lib.sim_status.argtypes = [ctypes.c_int32 * 6]
    lib.sim_params.argtypes = [ctypes.c_double * 7]
    return lib


@dataclass
class Command:
    controlword: int = 0
    mode: int = MODE_CSP
    target_position: int = 0
    target_velocity: int = 0
    target_torque: int = 0
    cal_procs: int = 0


@dataclass
class Trace:
    t: list = field(default_factory=list)
    id: list = field(default_factory=list)
    iq: list = field(default_factory=list)
    iq_ref: list = field(default_factory=list)
    omega: list = field(default_factory=list)       # true mechanical speed
    position: list = field(default_factory=list)    # drive position actual [inc]
    statusword: list = field(default_factory=list)
    enabled: list = field(default_factory=list)


class ServoSim:
    TS = 50e-6          # 20 kHz
    DIV = 20            # task_motion at 1 kHz

    def __init__(self, lib: ctypes.CDLL, motor: PMSM, *, configure_motor: bool = True):
        self.lib = lib
        self.m = motor
        self.cmd = Command()
        self.t = 0.0
        self._i = (ctypes.c_double * 3)()
        self._duty = (ctypes.c_double * 3)(0.5, 0.5, 0.5)
        self._duty_prev = (0.5, 0.5, 0.5)
        self._en_prev = False
        self._tel = (ctypes.c_double * 13)()
        self._st = (ctypes.c_int32 * 6)()
        self._par = (ctypes.c_double * 7)()
        self.encoder_fault = False
        self.current_override: Optional[tuple] = None
        lib.sim_init(self.TS, self.DIV)
        if configure_motor:
            p = motor.p
            lib.sim_set_motor(p.rs, p.ls, p.psi_m, p.pole_pairs)
            # Ideal commissioning result. The encoder reads dir*theta + off;
            # with dir = -1 the firmware mirrors the raw angle first, so it
            # sees theta - off. Either way offset_e = dir * pp * off.
            d = 1 if p.encoder_dir >= 0 else -1
            lib.sim_set_encoder((d * p.pole_pairs * p.encoder_offset) % TWO_PI, d)
        self.apply_command()

    # ------------------------------------------------------------ commands
    def apply_command(self) -> None:
        c = self.cmd
        self.lib.sim_command(c.controlword & 0xFFFF, c.mode, c.target_position,
                             c.target_velocity, c.target_torque, c.cal_procs)

    def set(self, **kw) -> None:
        for k, v in kw.items():
            setattr(self.cmd, k, v)
        self.apply_command()

    def enable(self, mode: int) -> None:
        """CiA 402 power-up sequence: shutdown, switch on, enable operation."""
        self.set(mode=mode)
        for cw in (0x00, 0x06, 0x07, 0x0F):
            self.set(controlword=cw)
            self.run(0.003)

    # ------------------------------------------------------------ stepping
    def step(self) -> bool:
        m = self.m
        if self.current_override is not None:
            ia, ib, ic = self.current_override
        else:
            ia, ib, ic = m.phase_currents()
        self._i[0], self._i[1], self._i[2] = ia, ib, ic
        enc = -1 if self.encoder_fault else m.encoder_raw()
        en = bool(self.lib.sim_isr(self._i, enc, m.vbus, self._duty))
        new = (self._duty[0], self._duty[1], self._duty[2])
        # Sample at the counter peak; new duties take effect at the next valley.
        m.advance(self._duty_prev, self.TS / 2, self._en_prev)
        m.advance(new, self.TS / 2, en)
        self._duty_prev, self._en_prev = new, en
        self.t += self.TS
        return en

    def run(self, seconds: float, trace: Optional[Trace] = None,
            hook: Optional[Callable[["ServoSim"], None]] = None, decimate: int = 1) -> None:
        n = int(round(seconds / self.TS))
        for k in range(n):
            if hook is not None:
                hook(self)
            en = self.step()
            if trace is not None and (k % decimate) == 0:
                tel = self.telemetry()
                st = self.status()
                trace.t.append(self.t)
                trace.id.append(tel["id"])
                trace.iq.append(tel["iq"])
                trace.iq_ref.append(tel["iq_ref"])
                trace.omega.append(self.m.omega_m)
                trace.position.append(st["position"])
                trace.statusword.append(st["statusword"])
                trace.enabled.append(en)

    # ------------------------------------------------------------ readback
    def telemetry(self) -> dict:
        self.lib.sim_telemetry(self._tel)
        keys = ("id", "iq", "vd", "vq", "iq_ref", "theta_m", "theta_e", "omega_m", "vbus",
                "faults", "mode", "cal_status", "cal_error")
        return dict(zip(keys, list(self._tel)))

    def status(self) -> dict:
        self.lib.sim_status(self._st)
        keys = ("statusword", "mode_display", "position", "velocity", "torque", "error_code")
        return dict(zip(keys, list(self._st)))

    def params(self) -> dict:
        self.lib.sim_params(self._par)
        keys = ("rs", "ls", "psi_m", "pole_pairs", "encoder_offset", "encoder_dir", "calibrated")
        return dict(zip(keys, list(self._par)))


def time_to_fraction(t, y, final, frac) -> float:
    """First time y crosses frac * final (linear interpolation between samples)."""
    level = frac * final
    for k in range(1, len(y)):
        if y[k] >= level:
            t0, t1, y0, y1 = t[k - 1], t[k], y[k - 1], y[k]
            return t0 + (level - y0) / (y1 - y0) * (t1 - t0) if y1 != y0 else t1
    raise ValueError("level never reached")


def rise_time(t, y, final, lo=0.1, hi=0.9) -> float:
    """10-90 % rise time of a step response."""
    return time_to_fraction(t, y, final, hi) - time_to_fraction(t, y, final, lo)


if __name__ == "__main__":
    print("building", build_library(force=True), "on", platform.platform())
