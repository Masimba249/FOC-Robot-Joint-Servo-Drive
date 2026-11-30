"""Closed-loop model-in-the-loop tests: the firmware's control kernel and
CiA 402 drive layer (C, via ctypes) against a Python PMSM model.

Run:  pytest tests/sim -v
"""
from __future__ import annotations

import math

import pytest

from pmsm_model import PMSM, MotorParams, TWO_PI
from servo_sim import (CAL_ALL, MODE_CALIBRATION, MODE_CSP, MODE_CST, MODE_CSV, MODE_PP,
                       ServoSim, Trace, load_library, time_to_fraction)

CPR = 16384
INC_PER_RAD = CPR / TWO_PI


@pytest.fixture(scope="module")
def lib():
    return load_library()


def make(lib, **motor_kw) -> ServoSim:
    return ServoSim(lib, PMSM(MotorParams(**motor_kw), current_noise=0.01))


# --------------------------------------------------------------- current loop

def test_current_loop_bandwidth(lib):
    """iq step: >= 1.5 kHz closed-loop bandwidth target (10-90 % rise time)."""
    sim = make(lib)
    sim.m.locked = True                      # locked rotor: pure electrical response
    sim.enable(MODE_CST)
    tr = Trace()
    sim.set(target_torque=300)               # 30 % of 10 A = 3 A
    sim.run(0.004, tr)
    # The setpoint reaches the ISR at the next 1 kHz drive tick; measure from there.
    t0 = next(t for t, r in zip(tr.t, tr.iq_ref) if r > 0.0)
    t = [x - t0 for x in tr.t if x >= t0]
    iq = [y for x, y in zip(tr.t, tr.iq) if x >= t0]
    # The loop is designed as a first-order system with tau = 1 / wc, so the
    # time to 63 % (from the setpoint change, including the PWM delays)
    # gives the closed-loop bandwidth: f = 1 / (2 pi t63).
    t63 = time_to_fraction(t, iq, 3.0, 0.632)
    bw_hz = 1.0 / (TWO_PI * t63)
    overshoot = max(iq) / 3.0 - 1.0
    print(f"current loop: t63 {t63 * 1e6:.0f} us -> {bw_hz:.0f} Hz bandwidth, overshoot {overshoot:.1%}")
    assert bw_hz >= 1400.0
    assert overshoot < 0.20
    assert abs(iq[-1] - 3.0) < 0.1
    assert abs(sim.m.i_dq[1] - 3.0) < 0.1   # true (model) current agrees


def test_id_held_at_zero_while_spinning(lib):
    """Decoupling + PI keep id ~ 0 at speed (maximum torque per amp)."""
    sim = make(lib)
    sim.enable(MODE_CSV)
    sim.set(target_velocity=int(60.0 * INC_PER_RAD))   # 60 rad/s
    sim.run(0.3)
    id_true, iq_true = sim.m.i_dq
    assert abs(sim.m.omega_m - 60.0) < 1.5
    assert abs(id_true) < 0.15


# ----------------------------------------------------------------- speed loop

def test_speed_step(lib):
    sim = make(lib)
    sim.enable(MODE_CSV)
    tr = Trace()
    target = 50.0                                         # rad/s
    sim.set(target_velocity=int(target * INC_PER_RAD))
    sim.run(0.25, tr, decimate=10)
    peak = max(tr.omega)
    final = sum(tr.omega[-50:]) / 50
    t_settle = next(t for t, w in zip(reversed(tr.t), reversed(tr.omega)) if abs(w - target) > 0.02 * target)
    print(f"speed step: overshoot {peak / target - 1:.1%}, settled at {t_settle * 1e3:.1f} ms")
    assert abs(final - target) < 0.02 * target
    assert peak < 1.3 * target
    assert t_settle < 0.1


def test_speed_loop_rejects_load_step(lib):
    sim = make(lib)
    sim.enable(MODE_CSV)
    sim.set(target_velocity=int(30.0 * INC_PER_RAD))
    sim.run(0.15)
    sim.m.load_torque = 0.3                               # ~3.6 A at Kt = 0.084
    tr = Trace()
    sim.run(0.15, tr, decimate=10)
    dip = 30.0 - min(tr.omega)
    final = sum(tr.omega[-50:]) / 50
    print(f"load step: dip {dip:.2f} rad/s")
    assert abs(final - 30.0) < 0.5                        # integral action
    assert dip < 10.0


# -------------------------------------------------------------- position loop

def test_profile_position_move(lib):
    sim = make(lib)
    sim.enable(MODE_PP)
    target = 2 * CPR                                      # two revolutions
    sim.set(target_position=target, controlword=0x1F)     # new set-point
    sim.run(0.002)
    sim.set(controlword=0x0F)
    tr = Trace()
    sim.run(1.6, tr, decimate=20)
    st = sim.status()
    err = abs(st["position"] - target)
    over = max(p - target for p in tr.position)
    print(f"PP move: final error {err} inc, overshoot {over} inc")
    assert st["statusword"] & (1 << 10), "target reached"
    assert err <= 20
    assert over < 200


def test_csp_follows_sine(lib):
    """Cyclic synchronous position: the master streams a new target every 1 ms."""
    sim = make(lib)
    sim.enable(MODE_CSP)
    amp, f = 0.5 * CPR, 1.0
    max_err = 0
    start = sim.status()["position"]
    for k in range(1500):
        tgt = start + int(amp * math.sin(TWO_PI * f * k * 1e-3))
        sim.set(target_position=tgt)
        sim.run(1e-3)
        if k > 200:
            max_err = max(max_err, abs(sim.status()["position"] - tgt))
    print(f"CSP sine: max tracking error {max_err} inc ({max_err / CPR * 360:.2f} deg)")
    assert max_err < 150                                  # < 3.3 deg at 1 Hz, half-turn amplitude
    assert not sim.status()["statusword"] & 0x08


# ---------------------------------------------------------------- calibration

def test_commissioning_identifies_unknown_motor(lib):
    """Run the commissioning mode on a motor that differs from the defaults
    (pole pairs, R, L, reversed encoder) and check the drive then produces
    torque in the right direction."""
    true = dict(rs=0.25, ls=120e-6, pole_pairs=11, encoder_offset=2.0, encoder_dir=-1)
    sim = ServoSim(lib, PMSM(MotorParams(**true), current_noise=0.01), configure_motor=False)
    sim.enable(MODE_CALIBRATION)
    sim.set(cal_procs=CAL_ALL, controlword=0x1F)
    for _ in range(80):                                   # up to 8 s
        sim.run(0.1)
        if sim.status()["statusword"] & (1 << 12) or sim.status()["statusword"] & 0x08:
            break
    st = sim.status()
    assert not st["statusword"] & 0x08, f"fault {st['error_code']:#06x}"
    assert st["statusword"] & (1 << 12), "calibration done"
    p = sim.params()
    print("identified:", {k: round(v, 6) for k, v in p.items()})
    assert int(p["pole_pairs"]) == 11
    assert abs(p["rs"] - 0.25) < 0.03 * 0.25
    assert abs(p["ls"] - 120e-6) < 0.15 * 120e-6
    assert int(p["encoder_dir"]) == -1
    expected = (-11 * 2.0) % TWO_PI
    assert abs(math.remainder(p["encoder_offset"] - expected, TWO_PI)) < math.radians(8)
    assert p["calibrated"] == 1

    # Torque mode with the identified parameters: positive torque -> positive speed.
    sim.set(controlword=0x0F, mode=MODE_CST, target_torque=200)
    sim.run(0.01)
    sim.run(0.1)
    assert sim.status()["velocity"] > 0
    id_true, iq_true = sim.m.i_dq
    assert abs(iq_true - 2.0) < 0.2 and abs(id_true) < 0.3


# --------------------------------------------------------------------- faults

def test_overcurrent_disables_bridge_in_same_period(lib):
    sim = make(lib)
    sim.enable(MODE_CST)
    sim.set(target_torque=100)
    sim.run(0.005)
    sim.current_override = (40.0, -20.0, -20.0)          # above the 30 A software trip
    assert sim.step() is False                            # same ISR call
    sim.current_override = None
    sim.run(0.003)
    st = sim.status()
    assert st["statusword"] & 0x08
    assert st["error_code"] == 0x2320


def test_encoder_fault(lib):
    sim = make(lib)
    sim.enable(MODE_CSV)
    sim.set(target_velocity=int(20 * INC_PER_RAD))
    sim.run(0.05)
    sim.encoder_fault = True
    enabled = [sim.step() for _ in range(4)]
    assert enabled[:2] == [True, True]                    # coasts on the observer
    assert enabled[-1] is False
    sim.run(0.002)
    assert sim.status()["error_code"] == 0x7305
