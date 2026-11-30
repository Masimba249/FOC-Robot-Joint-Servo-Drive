"""Surface-mount PMSM + average-value inverter model for closed-loop simulation.

Stationary-frame (alpha/beta) electrical model with back-EMF, a rigid
mechanical model with viscous and Coulomb friction, an AS5047P-like 14-bit
encoder with a mounting offset, and shunt measurement noise.

The inverter is modelled as an average-value source: each half PWM period
the phase voltages are duty * Vbus (relative to the star point). PWM ripple,
dead time and diode conduction are not modelled.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field

SQRT3 = math.sqrt(3.0)
TWO_PI = 2.0 * math.pi


@dataclass
class MotorParams:
    rs: float = 0.15            # phase resistance [ohm]
    ls: float = 80e-6           # phase (synchronous) inductance [H]
    psi_m: float = 0.008        # PM flux linkage [Vs]
    pole_pairs: int = 7
    inertia: float = 5e-5       # rotor + load inertia [kg m^2]
    viscous: float = 2e-3       # viscous friction [Nm/(rad/s)]
    coulomb: float = 0.005      # Coulomb friction [Nm]
    encoder_offset: float = 1.234  # mechanical mounting offset [rad]
    encoder_dir: int = 1        # +1 / -1 (sensor mounted on the other side)
    counts_per_rev: int = 16384


@dataclass
class PMSM:
    p: MotorParams = field(default_factory=MotorParams)
    vbus: float = 24.0
    current_noise: float = 0.0   # std dev of shunt noise [A]
    seed: int = 1
    substeps: int = 4            # integration steps per half PWM period

    def __post_init__(self) -> None:
        self.i_alpha = 0.0
        self.i_beta = 0.0
        self.theta_m = 0.0       # unwrapped mechanical angle [rad]
        self.omega_m = 0.0       # [rad/s]
        self.load_torque = 0.0   # [Nm], opposing positive torque
        self.locked = False      # hold the rotor (locked-rotor tests)
        self._rng = random.Random(self.seed)

    # ------------------------------------------------------------ sensors
    def phase_currents(self) -> tuple[float, float, float]:
        ia = self.i_alpha
        ib = -0.5 * self.i_alpha + 0.5 * SQRT3 * self.i_beta
        ic = -ia - ib
        if self.current_noise > 0.0:
            g = self._rng.gauss
            n = self.current_noise
            return ia + g(0.0, n), ib + g(0.0, n), ic + g(0.0, n)
        return ia, ib, ic

    def encoder_raw(self) -> int:
        cpr = self.p.counts_per_rev
        ang = (self.p.encoder_dir * self.theta_m + self.p.encoder_offset) % TWO_PI
        return int(ang / TWO_PI * cpr) % cpr

    @property
    def theta_e(self) -> float:
        return (self.p.pole_pairs * self.theta_m) % TWO_PI

    @property
    def torque(self) -> float:
        th = self.p.pole_pairs * self.theta_m
        return 1.5 * self.p.pole_pairs * self.p.psi_m * (
            self.i_beta * math.cos(th) - self.i_alpha * math.sin(th))

    @property
    def i_dq(self) -> tuple[float, float]:
        th = self.p.pole_pairs * self.theta_m
        c, s = math.cos(th), math.sin(th)
        return (self.i_alpha * c + self.i_beta * s, -self.i_alpha * s + self.i_beta * c)

    # ------------------------------------------------------------ dynamics
    def advance(self, duty: tuple[float, float, float], dt: float, enabled: bool) -> None:
        p = self.p
        if enabled:
            va, vb, vc = (d * self.vbus for d in duty)
            vn = (va + vb + vc) / 3.0
            va, vb, vc = va - vn, vb - vn, vc - vn
            v_alpha = (2.0 * va - vb - vc) / 3.0
            v_beta = (vb - vc) / SQRT3
        h = dt / self.substeps
        pp = p.pole_pairs
        for _ in range(self.substeps):
            th = pp * self.theta_m
            c, s = math.cos(th), math.sin(th)
            if enabled:
                w_e = pp * self.omega_m
                e_alpha = -w_e * p.psi_m * s
                e_beta = w_e * p.psi_m * c
                self.i_alpha += (v_alpha - p.rs * self.i_alpha - e_alpha) / p.ls * h
                self.i_beta += (v_beta - p.rs * self.i_beta - e_beta) / p.ls * h
            else:
                # All FETs off: current commutates into the body diodes and
                # decays to zero within a few microseconds (back-EMF < Vbus).
                self.i_alpha = 0.0
                self.i_beta = 0.0
            if self.locked:
                self.omega_m = 0.0
                continue
            te = 1.5 * pp * p.psi_m * (self.i_beta * c - self.i_alpha * s)
            drive = te - self.load_torque
            if abs(self.omega_m) < 1e-3 and abs(drive) <= p.coulomb:
                self.omega_m = 0.0          # stiction
                continue
            friction = p.viscous * self.omega_m + math.copysign(p.coulomb, self.omega_m
                                                                if self.omega_m != 0.0 else drive)
            self.omega_m += (drive - friction) / p.inertia * h
            self.theta_m += self.omega_m * h
