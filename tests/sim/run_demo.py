#!/usr/bin/env python3
"""Run the closed-loop simulation and save step-response plots + a summary.

    python tests/sim/run_demo.py --out docs/sim

Produces current_step.png, speed_step.png, position_move.png and
summary.md with the measured performance numbers.
"""
from __future__ import annotations

import argparse
import math
from pathlib import Path

from pmsm_model import PMSM, MotorParams, TWO_PI
from servo_sim import (MODE_CSV, MODE_CST, MODE_PP, ServoSim, Trace, load_library,
                       time_to_fraction)

CPR = 16384


def current_step(lib):
    sim = ServoSim(lib, PMSM(MotorParams(), current_noise=0.01))
    sim.m.locked = True
    sim.enable(MODE_CST)
    tr = Trace()
    sim.set(target_torque=300)
    sim.run(0.003, tr)
    t0 = next(t for t, r in zip(tr.t, tr.iq_ref) if r > 0)
    t = [(x - t0) * 1e3 for x in tr.t]
    t63 = time_to_fraction([x - t0 for x in tr.t if x >= t0],
                           [y for x, y in zip(tr.t, tr.iq) if x >= t0], 3.0, 0.632)
    return t, tr, 1.0 / (TWO_PI * t63)


def speed_step(lib):
    sim = ServoSim(lib, PMSM(MotorParams(), current_noise=0.01))
    sim.enable(MODE_CSV)
    tr = Trace()
    sim.set(target_velocity=int(50 * CPR / TWO_PI))
    sim.run(0.15, tr, decimate=5)
    sim.m.load_torque = 0.3
    sim.run(0.15, tr, decimate=5)
    return tr


def position_move(lib):
    sim = ServoSim(lib, PMSM(MotorParams(), current_noise=0.01))
    sim.enable(MODE_PP)
    start = sim.status()["position"]
    sim.set(target_position=start + 2 * CPR, controlword=0x1F)
    sim.run(0.002)
    sim.set(controlword=0x0F)
    tr = Trace()
    sim.run(1.6, tr, decimate=20)
    return tr, start + 2 * CPR


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=Path("docs/sim"))
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    lib = load_library()

    t, tr_i, bw = current_step(lib)
    tr_w = speed_step(lib)
    tr_p, target = position_move(lib)
    final_err = abs(tr_p.position[-1] - target)
    w_final = sum(tr_w.omega[len(tr_w.omega) // 2 - 50:len(tr_w.omega) // 2]) / 50
    overshoot = max(tr_w.omega[: len(tr_w.omega) // 2]) / 50.0 - 1.0

    summary = args.out / "summary.md"
    summary.write_text(
        "# Simulated performance (model-in-the-loop)\n\n"
        "Firmware control kernel + CiA 402 drive layer (C) against a Python PMSM model\n"
        "(Rs 0.15 ohm, Ls 80 uH, 7 pole pairs, J 5e-5 kg m^2). Not hardware measurements.\n\n"
        "| Metric | Result | Target |\n|---|---|---|\n"
        f"| Current-loop bandwidth (from t63) | {bw:.0f} Hz | >= 1500 Hz |\n"
        f"| Speed step 50 rad/s: overshoot | {overshoot:.1%} | < 25 % |\n"
        f"| Speed before load step | {w_final:.2f} rad/s | 50 rad/s |\n"
        f"| PP move 2 rev: final error | {final_err} inc | <= 20 inc |\n")
    print(summary.read_text())

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed: skipping plots")
        return

    fig, ax = plt.subplots(figsize=(7, 3.5))
    ax.plot(t, tr_i.iq_ref, "--", label="iq*")
    ax.plot(t, tr_i.iq, label="iq")
    ax.plot(t, tr_i.id, label="id")
    ax.set_xlabel("time [ms]"), ax.set_ylabel("current [A]")
    ax.set_title(f"Current step, locked rotor (bandwidth ~{bw:.0f} Hz)")
    ax.grid(alpha=0.3), ax.legend()
    fig.tight_layout(), fig.savefig(args.out / "current_step.png", dpi=120)

    fig, ax = plt.subplots(figsize=(7, 3.5))
    ax.plot([x * 1e3 for x in tr_w.t], tr_w.omega)
    ax.axhline(50, ls="--", c="gray")
    ax.axvline(tr_w.t[len(tr_w.t) // 2] * 1e3, ls=":", c="r", label="0.3 Nm load step")
    ax.set_xlabel("time [ms]"), ax.set_ylabel("speed [rad/s]"), ax.set_title("Speed step and load step")
    ax.grid(alpha=0.3), ax.legend()
    fig.tight_layout(), fig.savefig(args.out / "speed_step.png", dpi=120)

    fig, ax = plt.subplots(figsize=(7, 3.5))
    ax.plot(tr_p.t, [p / CPR for p in tr_p.position])
    ax.axhline(target / CPR, ls="--", c="gray")
    ax.set_xlabel("time [s]"), ax.set_ylabel("position [rev]")
    ax.set_title("Profile position move (2 rev, 2 rev/s, 20 rev/s^2)")
    ax.grid(alpha=0.3)
    fig.tight_layout(), fig.savefig(args.out / "position_move.png", dpi=120)
    print(f"plots written to {args.out}")


if __name__ == "__main__":
    main()
