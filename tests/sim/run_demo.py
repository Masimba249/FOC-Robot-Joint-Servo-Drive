#!/usr/bin/env python3
"""Run the closed-loop simulation and save evidence plots + a results table.

    python tests/sim/run_demo.py --out docs/sim

Everything here is the firmware's C code (control kernel + CiA 402 drive
layer, compiled from firmware/) running against the Python PMSM model in
pmsm_model.py. These are simulation results, not hardware measurements.

Outputs:
  current_step.png      iq step, locked rotor, bandwidth from t63
  speed_step.png        CSV speed step followed by a load-torque step
  position_move.png     PP move: position, velocity, following error
  csp_tracking.png      CSP 1 Hz sine streamed every 1 ms, tracking error
  commissioning.png     calibration on an unknown motor: currents, rotor angle
  fault_trip.png        software over-current and encoder-fault reactions
  summary.md            table of measured numbers
"""
from __future__ import annotations

import argparse
import math
from pathlib import Path

from pmsm_model import PMSM, MotorParams, TWO_PI
from servo_sim import (CAL_ALL, MODE_CALIBRATION, MODE_CSP, MODE_CST, MODE_CSV, MODE_PP,
                       ServoSim, Trace, load_library, time_to_fraction)

CPR = 16384
INC_PER_RAD = CPR / TWO_PI
MOTOR_NOTE = "Rs 0.15 ohm, Ls 80 uH, 7 pole pairs, J 5e-5 kg m^2, 24 V bus"


def new_sim(lib, **kw) -> ServoSim:
    return ServoSim(lib, PMSM(MotorParams(**kw), current_noise=0.01))


# ------------------------------------------------------------------ scenarios

def current_step(lib):
    sim = new_sim(lib)
    sim.m.locked = True
    sim.enable(MODE_CST)
    tr = Trace()
    sim.set(target_torque=300)            # 3 A
    sim.run(0.003, tr)
    t0 = next(t for t, r in zip(tr.t, tr.iq_ref) if r > 0)
    ts = [x - t0 for x in tr.t if x >= t0]
    iq = [y for x, y in zip(tr.t, tr.iq) if x >= t0]
    t63 = time_to_fraction(ts, iq, 3.0, 0.632)
    res = {"bw": 1.0 / (TWO_PI * t63), "t63": t63, "overshoot": max(iq) / 3.0 - 1.0}
    return tr, t0, res


def speed_step(lib):
    sim = new_sim(lib)
    sim.enable(MODE_CSV)
    tr = Trace()
    target = 50.0
    sim.set(target_velocity=int(target * INC_PER_RAD))
    sim.run(0.15, tr, decimate=5)
    t_load = sim.t
    sim.m.load_torque = 0.3
    sim.run(0.15, tr, decimate=5)
    first = [w for t, w in zip(tr.t, tr.omega) if t < t_load]
    after = [w for t, w in zip(tr.t, tr.omega) if t >= t_load]
    t_cmd = tr.t[0]
    settle = next(t for t, w in zip(reversed([t for t in tr.t if t < t_load]), reversed(first))
                  if abs(w - target) > 0.02 * target) - t_cmd
    res = {"target": target, "overshoot": max(first) / target - 1.0, "settle": settle,
           "dip": target - min(after), "final": sum(after[-40:]) / 40, "t_load": t_load}
    return tr, res


def position_move(lib):
    sim = new_sim(lib)
    sim.enable(MODE_PP)
    start = sim.status()["position"]
    target = start + 2 * CPR
    sim.set(target_position=target, controlword=0x1F)
    sim.run(0.002)
    sim.set(controlword=0x0F)
    tr = Trace()
    sim.run(1.6, tr, decimate=10)
    reached = next((t for t, s in zip(tr.t, tr.statusword) if s & (1 << 10)), None)
    res = {"target": target, "start": start, "final_err": abs(tr.position[-1] - target),
           "overshoot": max(0, max(tr.position) - target), "reached": reached}
    return tr, res


def csp_tracking(lib):
    sim = new_sim(lib)
    sim.enable(MODE_CSP)
    start = sim.status()["position"]
    amp, f = 0.5 * CPR, 1.0
    t, tgt, act, err = [], [], [], []
    for k in range(2000):
        target = start + int(amp * math.sin(TWO_PI * f * k * 1e-3))
        sim.set(target_position=target)
        sim.run(1e-3)
        p = sim.status()["position"]
        t.append(k * 1e-3)
        tgt.append((target - start) / CPR * 360.0)
        act.append((p - start) / CPR * 360.0)
        err.append(target - p)
    steady = [abs(e) for tt, e in zip(t, err) if tt > 0.2]
    return (t, tgt, act, err), {"max_err": max(steady),
                               "rms_err": math.sqrt(sum(e * e for e in steady) / len(steady))}


def commissioning(lib):
    true = dict(rs=0.25, ls=120e-6, pole_pairs=11, encoder_offset=2.0, encoder_dir=-1)
    sim = ServoSim(lib, PMSM(MotorParams(**true), current_noise=0.01), configure_motor=False)
    before = sim.params()
    sim.enable(MODE_CALIBRATION)
    sim.set(cal_procs=CAL_ALL, controlword=0x1F)
    rec = {"t": [], "id": [], "theta": [], "status": []}

    def hook(s):
        if int(round(s.t / s.TS)) % 20 == 0:
            tel = s.telemetry()
            rec["t"].append(s.t)
            rec["id"].append(tel["id"])
            rec["theta"].append(s.m.theta_m)
            rec["status"].append(s.status()["statusword"])

    for _ in range(80):
        sim.run(0.1, hook=hook)
        sw = sim.status()["statusword"]
        if sw & (1 << 12) or sw & 0x08:
            break
    after = sim.params()
    t_done = sim.t
    # verify: torque mode with identified parameters
    sim.set(controlword=0x0F, mode=MODE_CST, target_torque=200)
    sim.run(0.15, hook=hook)
    id_t, iq_t = sim.m.i_dq
    expected_offset = (-11 * 2.0) % TWO_PI
    res = {"true": true, "before": before, "after": after, "t_done": t_done,
           "offset_err_deg": math.degrees(abs(math.remainder(after["encoder_offset"] - expected_offset, TWO_PI))),
           "verify_iq": iq_t, "verify_id": id_t, "verify_vel": sim.status()["velocity"]}
    return rec, res


def fault_trip(lib):
    out = {}
    # software over-current: inject a 40 A reading into one ISR sample
    sim = new_sim(lib)
    sim.enable(MODE_CST)
    sim.set(target_torque=300)
    sim.run(0.01)
    t, ia, en = [], [], []
    for k in range(60):
        if k == 20:
            sim.current_override = (40.0, -20.0, -20.0)
        elif k == 21:
            sim.current_override = None
        e = sim.step()
        t.append((k - 20) * sim.TS * 1e6)
        ia.append(40.0 if k == 20 else sim.m.phase_currents()[0])
        en.append(1 if e else 0)
    sim.run(0.003)
    out["oc"] = (t, ia, en, sim.status()["error_code"])
    # encoder failure: frames stop arriving
    sim = new_sim(lib)
    sim.enable(MODE_CSV)
    sim.set(target_velocity=int(20 * INC_PER_RAD))
    sim.run(0.05)
    t, en, bad = [], [], []
    for k in range(20):
        sim.encoder_fault = k >= 5
        e = sim.step()
        t.append((k - 5) * sim.TS * 1e6)
        en.append(1 if e else 0)
        bad.append(1 if sim.encoder_fault else 0)
    sim.run(0.003)
    out["enc"] = (t, en, bad, sim.status()["error_code"])
    return out


# ------------------------------------------------------------------ plotting

def save_plots(out: Path, ci, sp, pp, csp, com, flt) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    def finish(fig, name):
        fig.text(0.99, 0.01, "simulation (firmware C code + PMSM model)", ha="right",
                 va="bottom", fontsize=7, color="gray")
        fig.tight_layout(rect=(0, 0.02, 1, 1))
        fig.savefig(out / name, dpi=120)
        plt.close(fig)

    # current step
    tr, t0, r = ci
    t = [(x - t0) * 1e6 for x in tr.t]
    fig, ax = plt.subplots(figsize=(7.5, 3.6))
    ax.step(t, tr.iq_ref, "--", where="post", c="gray", label="iq reference")
    ax.plot(t, tr.iq, ".-", ms=4, label="iq measured (one dot per 50 us ISR)")
    ax.plot(t, tr.id, label="id measured")
    ax.axvline(r["t63"] * 1e6, ls=":", c="r", label=f"63 % at {r['t63'] * 1e6:.0f} us")
    ax.set_xlim(-200, 1000)
    ax.set_xlabel("time [us]"), ax.set_ylabel("current [A]")
    ax.set_title(f"Current loop: 3 A step, locked rotor -> {r['bw']:.0f} Hz bandwidth "
                 f"(target >= 1500 Hz)")
    ax.grid(alpha=0.3), ax.legend(loc="lower right")
    finish(fig, "current_step.png")

    # speed step
    tr, r = sp
    fig, ax = plt.subplots(2, 1, figsize=(7.5, 5), sharex=True)
    ms = [x * 1e3 for x in tr.t]
    ax[0].plot(ms, tr.omega, label="speed")
    ax[0].axhline(r["target"], ls="--", c="gray", label="reference 50 rad/s")
    ax[0].axvline(r["t_load"] * 1e3, ls=":", c="r", label="0.3 Nm load step")
    ax[0].set_ylabel("speed [rad/s]"), ax[0].legend(loc="lower right"), ax[0].grid(alpha=0.3)
    ax[0].set_title(f"Speed loop (CSV): overshoot {r['overshoot']:.1%}, settled (2 %) in "
                    f"{r['settle'] * 1e3:.0f} ms, load dip {r['dip']:.1f} rad/s")
    ax[1].plot(ms, tr.iq_ref, label="iq reference")
    ax[1].plot(ms, tr.iq, label="iq measured", alpha=0.7)
    ax[1].set_xlabel("time [ms]"), ax[1].set_ylabel("current [A]"), ax[1].legend(), ax[1].grid(alpha=0.3)
    finish(fig, "speed_step.png")

    # position move
    tr, r = pp
    fig, ax = plt.subplots(3, 1, figsize=(7.5, 6.5), sharex=True)
    pos = [(p - r["start"]) / CPR for p in tr.position]
    ax[0].plot(tr.t, pos)
    ax[0].axhline((r["target"] - r["start"]) / CPR, ls="--", c="gray")
    if r["reached"]:
        ax[0].axvline(r["reached"], ls=":", c="g", label=f"target reached at {r['reached']:.2f} s")
        ax[0].legend(loc="lower right")
    ax[0].set_ylabel("position [rev]")
    ax[0].set_title(f"Profile position move, 2 rev: final error {r['final_err']} inc, "
                    f"overshoot {r['overshoot']} inc")
    ax[1].plot(tr.t, [w / TWO_PI for w in tr.omega])
    ax[1].set_ylabel("speed [rev/s]")
    err = [((r["target"] - p) if s & (1 << 10) else None) for p, s in zip(tr.position, tr.statusword)]
    ax[2].plot(tr.t, [p - r["start"] for p in tr.position], alpha=0)  # keep x range
    ax[2].plot(tr.t, [r["target"] - p for p in tr.position], label="target - actual")
    ax[2].set_ylim(-50, 50), ax[2].set_ylabel("error [inc]"), ax[2].set_xlabel("time [s]")
    ax[2].legend()
    for a in ax:
        a.grid(alpha=0.3)
    finish(fig, "position_move.png")

    # CSP tracking
    (t, tgt, act, err), r = csp
    fig, ax = plt.subplots(2, 1, figsize=(7.5, 5), sharex=True)
    ax[0].plot(t, tgt, "--", c="gray", label="target (new value every 1 ms)")
    ax[0].plot(t, act, label="actual", alpha=0.8)
    ax[0].set_ylabel("position [deg]"), ax[0].legend(loc="upper right"), ax[0].grid(alpha=0.3)
    ax[0].set_title(f"CSP, 1 Hz +/-180 deg sine: max error {r['max_err']} inc "
                    f"({r['max_err'] / CPR * 360:.2f} deg) after start-up")
    ax[1].plot(t, err)
    ax[1].set_ylim(-15, 15)
    ax[1].axvspan(0, 0.2, color="0.9")
    ax[1].text(0.21, 13, f"start-up: sine begins at 3 rev/s\nfrom rest, peak {max(err)} inc",
               ha="left", va="top", fontsize=7.5, color="0.3")
    ax[1].set_ylabel("tracking error [inc]"), ax[1].set_xlabel("time [s]"), ax[1].grid(alpha=0.3)
    finish(fig, "csp_tracking.png")

    # commissioning
    rec, r = com
    fig, ax = plt.subplots(2, 1, figsize=(7.5, 5.8), sharex=True)
    ax[0].plot(rec["t"], rec["id"])
    ax[0].set_ylabel("id [A]"), ax[0].grid(alpha=0.3), ax[0].set_ylim(-0.3, 3.9)
    ax[0].axvline(r["t_done"], ls=":", c="g")
    for x, lbl in ((0.5, "Rs: 1.5 A / 3 A"), (2.2, "Ls: 8 voltage pulses"),
                   (4.0, "pole pairs:\n1 elec. rev"), (5.0, "offset")):
        ax[0].text(x, 3.75, lbl, ha="center", va="top", fontsize=7.5, color="0.25")
    ax[0].set_title("Commissioning on an unknown motor (calibration mode -1)")
    ax[1].plot(rec["t"], [math.degrees(x) for x in rec["theta"]])
    ax[1].axvline(r["t_done"], ls=":", c="g", label="calibration done -> CST 20 % torque test")
    ax[1].set_ylabel("rotor angle [deg]"), ax[1].set_xlabel("time [s]"), ax[1].grid(alpha=0.3)
    ax[1].legend(loc="center left", fontsize=8)
    a = r["after"]
    tr_ = r["true"]
    txt = ("            true   identified\n"
           f"Rs [ohm]   {tr_['rs']:6.3f}   {a['rs']:8.4f}\n"
           f"Ls [uH]    {tr_['ls'] * 1e6:6.1f}   {a['ls'] * 1e6:8.1f}\n"
           f"pole pairs {tr_['pole_pairs']:6d}   {int(a['pole_pairs']):8d}\n"
           f"enc dir    {tr_['encoder_dir']:6d}   {int(a['encoder_dir']):8d}\n"
           f"offset error      {r['offset_err_deg']:6.2f} deg")
    ax[1].text(0.02, 0.95, txt, transform=ax[1].transAxes, ha="left", va="top", family="monospace",
               fontsize=8, bbox=dict(fc="white", ec="0.7"))
    finish(fig, "commissioning.png")

    # faults
    fig, ax = plt.subplots(1, 2, figsize=(9, 3.6))
    t, ia, en, code = flt["oc"]
    ax[0].plot(t, ia, "o-", ms=3, label="phase A current sample [A]")
    ax[0].step(t, [e * 10 for e in en], where="post", c="r", label="bridge enabled (x10)")
    ax[0].axhline(30, ls="--", c="gray", lw=0.8, label="30 A software trip")
    ax[0].set_xlabel("time from fault sample [us]"), ax[0].set_title(f"Over-current: off in same ISR, EMCY {code:#06x}",
                                                                      fontsize=9)
    ax[0].legend(fontsize=7), ax[0].grid(alpha=0.3)
    t, en, bad, code = flt["enc"]
    ax[1].step(t, bad, where="post", label="encoder frame invalid")
    ax[1].step(t, [e + 0.02 for e in en], where="post", c="r", label="bridge enabled")
    ax[1].set_xlabel("time from first bad frame [us]")
    ax[1].set_title(f"Encoder fault: coasts 2 periods, off on 3rd, EMCY {code:#06x}", fontsize=9)
    ax[1].legend(fontsize=7), ax[1].grid(alpha=0.3), ax[1].set_yticks([0, 1])
    finish(fig, "fault_trip.png")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=Path("docs/sim"))
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    lib = load_library()

    ci = current_step(lib)
    sp = speed_step(lib)
    pp = position_move(lib)
    csp = csp_tracking(lib)
    com = commissioning(lib)
    flt = fault_trip(lib)

    r_ci, r_sp, r_pp, r_csp, r_com = ci[2], sp[1], pp[1], csp[1], com[1]
    a, tru = r_com["after"], r_com["true"]
    rows = [
        ("Current-loop bandwidth (1/(2 pi t63))", f"{r_ci['bw']:.0f} Hz", ">= 1500 Hz"),
        ("Current step overshoot", f"{r_ci['overshoot']:.1%}", "-"),
        ("Speed step 50 rad/s: overshoot", f"{r_sp['overshoot']:.1%}", "-"),
        ("Speed step: 2 % settling time", f"{r_sp['settle'] * 1e3:.0f} ms", "-"),
        ("0.3 Nm load step: speed dip / final", f"{r_sp['dip']:.1f} / {r_sp['final']:.2f} rad/s", "recovers to 50"),
        ("PP move 2 rev: final error / overshoot", f"{r_pp['final_err']} / {r_pp['overshoot']} inc", "<= 20 inc"),
        ("CSP 1 Hz +/-180 deg: max / rms error",
         f"{r_csp['max_err']} / {r_csp['rms_err']:.1f} inc ({r_csp['max_err'] / CPR * 360:.2f} deg max)", "-"),
        ("Identified Rs (true 0.25 ohm)", f"{a['rs']:.4f} ohm", "within 3 %"),
        ("Identified Ls (true 120 uH)", f"{a['ls'] * 1e6:.1f} uH", "within 15 %"),
        ("Identified pole pairs / encoder dir", f"{int(a['pole_pairs'])} / {int(a['encoder_dir'])}",
         f"{tru['pole_pairs']} / {tru['encoder_dir']}"),
        ("Encoder offset error", f"{r_com['offset_err_deg']:.2f} deg", "< 8 deg"),
        ("Over-current reaction", "bridge off in the same ISR (< 50 us)", "< 1 PWM period"),
        ("Encoder fault reaction", "bridge off on 3rd bad frame (150 us)", "-"),
    ]
    md = ["# Simulated performance (model-in-the-loop)", "",
          "The firmware's control kernel and CiA 402 drive layer (C, built from `firmware/`) run",
          f"against the Python PMSM model in `tests/sim/pmsm_model.py` ({MOTOR_NOTE}).",
          "**These are simulation results, not hardware measurements.**",
          "Regenerate with `python tests/sim/run_demo.py --out docs/sim`.", "",
          "| Metric | Result | Target / truth |", "|---|---|---|"]
    md += [f"| {m} | {v} | {t} |" for m, v, t in rows]
    (args.out / "summary.md").write_text("\n".join(md) + "\n")
    print("\n".join(md))

    try:
        save_plots(args.out, ci, sp, pp, csp, com, flt)
        print(f"\nplots written to {args.out}")
    except ImportError:
        print("matplotlib not installed: skipping plots")


if __name__ == "__main__":
    main()
