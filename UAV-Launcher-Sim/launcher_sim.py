#!/usr/bin/env python3
"""Longitudinal dynamics simulation of a belt-driven UAV launcher.

System (see docs/launcher-sketch.jpg):

  A closed belt runs around passive pulleys A, B, C and a drive drum D.
  A trolley is clamped into the belt loop and rides a track from its start
  position (near pulley C) toward pulley B.  The drum winds in belt on the
  "tension side" (drum -> B -> trolley) and pays out belt on the
  "slackening side" (trolley -> C -> A -> drum).  Belt segments are
  modelled as tension-only springs of stiffness EA / L(x), so the
  slackening side can go fully slack and stops contributing force; during
  braking it re-tensions and becomes the retarding side.

  A UAV rides on the trolley, driven through a cradle spring/buffer that
  can only push (compression-only contact with optional contact damping).
  When the trolley brakes, the cradle arms force drops to zero and the UAV
  separates and flies free.

  Drum torque T(t) has a softening S-curve onset (quintic smoothstep) whose
  rise time is the "jerk" knob, holds at T_max, then reverses along a
  second S-curve to -T_brake when the release trigger (target velocity or
  release position) is reached.

Degrees of freedom (all longitudinal, along the track):
  x_t  trolley position          v_t  trolley velocity
  x_u  UAV position              v_u  UAV velocity
  th   drum angle                om   drum angular velocity

Belt kinematics: s_d = r_drum * th is the belt length wound in at the drum.
  T1 = max(0, T_pre + EA/L1(x) * (s_d - x))   tension side (drives trolley)
  T2 = max(0, T_pre + EA/L2(x) * (x - s_d))   slackening side (retards)
  L1(x) = L1_0 - x  (shortens as trolley advances),  L2(x) = L2_0 + x

Outputs: time histories, peak accelerations / tensions / cradle arms force,
and a table of inertia-relief load cases (critical instants with the full set
of interface forces) for FEA of the trolley / cradle / UAV system.

Usage:
  python launcher_sim.py run --tune --plot baseline.png
  python launcher_sim.py run --set pretension=4000 --set t_rise=0.05
  python launcher_sim.py sweep --param pretension --values 500,1000,2000,4000 --tune
  python launcher_sim.py params
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
from dataclasses import dataclass, field, fields, replace

G = 9.80665

PHASE_ACCEL = "accel"
PHASE_BRAKE = "brake"
PHASE_DONE = "done"


def smoothstep(u: float) -> float:
    """Quintic smoothstep: 0 -> 1 with zero slope and curvature at both ends."""
    if u <= 0.0:
        return 0.0
    if u >= 1.0:
        return 1.0
    return u * u * u * (u * (6.0 * u - 15.0) + 10.0)


@dataclass
class Params:
    # Masses
    m_uav: float = 45.0          # kg, UAV mass
    m_trolley: float = 15.0      # kg, trolley structure (~10) + cradle (~5);
                                 # pulley inertia is negligible / lumped here

    # Cradle spring / buffer (push-only) between trolley and UAV
    k_cradle: float = 3.88e4     # N/m, cradle/buffer spring rate
                                 # (known hardware: 38.8 N/mm)
    zeta_cradle: float = 0.05    # -, contact damping ratio (vs. UAV mass)
    sep_clearance: float = 0.10  # m, UAV forward travel relative to trolley
                                 # at which it has physically left the cradle

    # Belt
    belt_EA: float = 8.0e5       # N, lineal stiffness (tension per unit strain)
    pretension: float = 2000.0   # N, belt pre-tension
    L1_0: float = 14.0           # m, tension-side length drum->B->trolley at x=0
    L2_0: float = 1.5            # m, slackening-side length trolley->C->A->drum at x=0
    m_belt: float = 8.0          # kg, belt mass -- moves with the trolley, so
                                 # it appears as a correction to the trolley's
                                 # apparent (inertial) mass, not its weight
    zeta_belt: float = 0.04      # -, belt material damping ratio per segment

    # Drum / drive
    r_drum: float = 0.10         # m, drum radius
    I_drum: float = 0.06         # kg m^2, drum + motor rotor inertia
    drum_visc: float = 0.0       # N m s, viscous loss at drum
    T_max: float = 913.0         # N m, peak drive torque (tuned baseline)
    t_rise: float = 0.32         # s, S-curve torque rise time (jerk knob);
                                 # ~1.1 periods of the low coupled mode, which
                                 # keeps cradle/belt ringing small
    T_brake: float = 898.6       # N m, braking torque magnitude (tuned)
    t_brake_rise: float = 0.02   # s, S-curve reversal time into braking
    drum_lock_visc: float = 3.0  # N m s, drum holding brake after trolley stops

    # Mission / track
    v_target_uav: float = 35.0   # m/s, required UAV speed at separation
    v_target: float = 31.95      # m/s, trolley speed that triggers braking
                                 # (auto_tune lowers this below v_target_uav to
                                 # exploit the cradle-spring payout at release)
    x_release: float = 4.5       # m, position at which braking is triggered
    track_length: float = 6.5    # m, total available travel
    stop_margin: float = 0.15    # m, brake tuner stops trolley this far short

    # Structural target: peak trolley acceleration during launch must stay
    # below a_limit_g + 1g*sin(track_angle)  [the gravity component rides on
    # top of the structural allowable].
    a_limit_g: float = 14.0      # g, trolley launch-acceleration limit (base)

    # Losses / environment
    mu_roll: float = 0.02        # -, trolley rolling resistance coefficient
    CdA_uav: float = 0.05        # m^2, UAV drag area
    rho_air: float = 1.225       # kg/m^3
    track_angle_deg: float = 20.0  # deg, track elevation (+ve = launching
                                   # uphill); 20 deg max is the worst case
    holdback_force: float = 0.0  # N, trolley held until belt force exceeds this

    # Integration
    dt: float = 2.0e-5           # s, fixed RK4 step
    t_max: float = 3.0           # s, hard time limit
    record_dt: float = 2.0e-4    # s, history sample interval

    @property
    def I_eff(self) -> float:
        """Drum + motor rotor inertia (belt mass is carried by the trolley)."""
        return self.I_drum

    @property
    def m_trolley_eff(self) -> float:
        """Apparent trolley mass: structure + cradle + belt correction.
        The belt's weight is excluded from gravity/friction terms because the
        loop's uphill and downhill runs cancel."""
        return self.m_trolley + self.m_belt

    @property
    def c_cradle(self) -> float:
        return 2.0 * self.zeta_cradle * math.sqrt(self.k_cradle * self.m_uav)

    @property
    def a_limit_total_g(self) -> float:
        """Trolley launch-acceleration allowable incl. the gravity component."""
        return self.a_limit_g + math.sin(math.radians(self.track_angle_deg))


@dataclass
class PhaseState:
    phase: str = PHASE_ACCEL
    t0: float = 0.0
    T_from: float = 0.0
    held: bool = True  # holdback engaged (immediately released if force is 0)


@dataclass
class SimResult:
    params: Params
    t: list = field(default_factory=list)
    x_t: list = field(default_factory=list)
    v_t: list = field(default_factory=list)
    a_t: list = field(default_factory=list)
    x_u: list = field(default_factory=list)
    v_u: list = field(default_factory=list)
    a_u: list = field(default_factory=list)
    T1: list = field(default_factory=list)
    T2: list = field(default_factory=list)
    F_buf: list = field(default_factory=list)
    torque: list = field(default_factory=list)
    phase: list = field(default_factory=list)
    peaks: dict = field(default_factory=dict)
    cases: list = field(default_factory=list)   # inertia-relief load cases
    warnings: list = field(default_factory=list)
    trigger_t: float | None = None
    trigger_x: float | None = None
    trigger_v: float | None = None
    trigger_by: str | None = None
    sep_t: float | None = None
    sep_v: float | None = None
    x_stop: float | None = None
    accel_contact_losses: int = 0
    energy_in: float = 0.0
    energy_diss: float = 0.0
    ringing_uav: float | None = None      # (peak-mean)/mean of a_uav on plateau
    ringing_trolley: float | None = None  # same for trolley accel
    f_mode_lo: float = 0.0                # Hz, slowest coupled mode at x=0
    f_mode_hi: float = 0.0                # Hz, fastest coupled mode at x=0

    @property
    def a_launch_peak_g(self) -> float:
        """Peak trolley acceleration during the launch (accel) phase, in g."""
        v = self.peaks.get("a_trolley_accel [m/s^2]")
        return (v[0] / G) if v else 0.0

    @property
    def limit_margin_g(self) -> float:
        """Margin to the trolley launch-acceleration limit (+ve = pass)."""
        return self.params.a_limit_total_g - self.a_launch_peak_g

    @property
    def limit_pass(self) -> bool:
        return self.limit_margin_g >= 0.0

    def summary(self) -> str:
        p = self.params
        lines = []
        lines.append("=== Launcher simulation summary ===")
        lines.append(f"  T_max = {p.T_max:8.1f} N m   t_rise = {p.t_rise*1e3:6.1f} ms   "
                     f"T_brake = {p.T_brake:8.1f} N m")
        lines.append(f"  pretension = {p.pretension:7.0f} N   belt EA = {p.belt_EA:9.0f} N   "
                     f"k_cradle = {p.k_cradle:9.0f} N/m")
        lines.append(f"  m_trolley = {p.m_trolley:5.1f} kg   m_uav = {p.m_uav:5.1f} kg")
        if self.trigger_t is not None:
            lines.append(f"  brake trigger: t = {self.trigger_t:.3f} s, x = {self.trigger_x:.3f} m, "
                         f"v = {self.trigger_v:.2f} m/s (by {self.trigger_by})")
        if self.sep_t is not None:
            lines.append(f"  UAV separation: t = {self.sep_t:.3f} s, v_uav = {self.sep_v:.2f} m/s")
        if self.x_stop is not None:
            lines.append(f"  trolley stop: x = {self.x_stop:.3f} m of {p.track_length:.2f} m available")
        if self.accel_contact_losses:
            lines.append(f"  NOTE: cradle arms contact chatter during accel: "
                         f"{self.accel_contact_losses} contact-loss event(s)")
        if self.ringing_uav is not None:
            lines.append(f"  ringing (plateau overshoot): UAV {self.ringing_uav*100:5.1f} %, "
                         f"trolley {self.ringing_trolley*100:5.1f} %   "
                         f"[modes at x=0: {self.f_mode_lo:.1f} / {self.f_mode_hi:.1f} Hz; "
                         f"t_rise covers {p.t_rise*self.f_mode_lo:.1f} low-mode periods]")
        lines.append(f"  trolley launch accel: {self.a_launch_peak_g:6.2f} g vs limit "
                     f"{p.a_limit_total_g:.2f} g ({p.a_limit_g:g}g + 1g*sin({p.track_angle_deg:g})) "
                     f"-> {'PASS' if self.limit_pass else 'FAIL'} "
                     f"(margin {self.limit_margin_g:+.2f} g)")
        lines.append("  Peaks:")
        for name, (val, t) in self.peaks.items():
            lines.append(f"    {name:28s} = {val:12.2f}   at t = {t:.4f} s")
        if self.energy_in > 0:
            ke = 0.0
            if self.v_u:
                ke = 0.5 * p.m_uav * max(self.v_u) ** 2
            lines.append(f"  drum work in = {self.energy_in/1e3:8.2f} kJ, "
                         f"dissipated = {self.energy_diss/1e3:6.2f} kJ, "
                         f"UAV peak KE = {ke/1e3:8.2f} kJ")
        for w in self.warnings:
            lines.append(f"  WARNING: {w}")
        return "\n".join(lines)

    def cases_table(self) -> str:
        """Inertia-relief load cases for FEA of the trolley/cradle/UAV system."""
        hdr = (f"{'case':30s} {'t [s]':>8s} {'a_trolley [g]':>14s} {'a_uav [g]':>10s} "
               f"{'F_cradle_arms [N]':>18s} {'T1 [N]':>9s} {'T2 [N]':>9s}")
        lines = ["=== Inertia-relief load cases (peak instants, full interface force set) ===",
                 hdr, "-" * len(hdr)]
        for c in self.cases:
            lines.append(f"{c['label']:30s} {c['t']:8.4f} {c['a_t']/G:14.2f} {c['a_u']/G:10.2f} "
                         f"{c['F_buf']:18.1f} {c['T1']:9.1f} {c['T2']:9.1f}")
        return "\n".join(lines)


def mode_frequencies(p: Params, x: float) -> tuple[float, float]:
    """Linearized coupled mode frequencies [Hz] at trolley position x during
    the drive phase (slackening side slack, tension side EA/L1 only).

    Two-mass chain: drum(fixed ref) --k_belt-- trolley --k_cradle-- UAV.
    The low mode is dominated by the UAV on the cradle spring, the high mode
    by the trolley on the belt; the torque-onset time should span ~2 periods
    of the LOW mode to avoid exciting either (quintic S-curve).
    """
    k_b = p.belt_EA / max(p.L1_0 - x, 0.3)
    k_c = p.k_cradle
    m_t, m_u = p.m_trolley_eff, p.m_uav
    # eigenvalues of [[ (k_b+k_c)/m_t, -k_c/m_t ], [ -k_c/m_u, k_c/m_u ]]
    a = (k_b + k_c) / m_t
    d = k_c / m_u
    bc = (k_c / m_t) * (k_c / m_u)
    disc = math.sqrt(max(0.0, (a - d) ** 2 / 4.0 + bc))
    w2_lo = (a + d) / 2.0 - disc
    w2_hi = (a + d) / 2.0 + disc
    return (math.sqrt(max(w2_lo, 0.0)) / (2 * math.pi),
            math.sqrt(w2_hi) / (2 * math.pi))


def suggested_t_rise(p: Params, periods: float = 2.0) -> float:
    """Torque onset time that spans `periods` of the slowest coupled mode at
    the start of the stroke -- a good starting point to minimise ringing."""
    f_lo, _ = mode_frequencies(p, 0.0)
    return periods / f_lo if f_lo > 0 else p.t_rise


def belt_tensions(p: Params, x: float, s_d: float,
                  v_x: float = 0.0, v_sd: float = 0.0) -> tuple[float, float]:
    L1 = max(p.L1_0 - x, 0.3)
    L2 = max(p.L2_0 + x, 0.3)
    k1 = p.belt_EA / L1
    k2 = p.belt_EA / L2
    c1 = 2.0 * p.zeta_belt * math.sqrt(k1 * p.m_trolley_eff)
    c2 = 2.0 * p.zeta_belt * math.sqrt(k2 * p.m_trolley_eff)
    T1 = p.pretension + k1 * (s_d - x) + c1 * (v_sd - v_x)
    T2 = p.pretension + k2 * (x - s_d) + c2 * (v_x - v_sd)
    return (T1 if T1 > 0.0 else 0.0), (T2 if T2 > 0.0 else 0.0)


def applied_torque(p: Params, ph: PhaseState, t: float) -> float:
    if ph.phase == PHASE_ACCEL:
        return ph.T_from + (p.T_max - ph.T_from) * smoothstep((t - ph.t0) / p.t_rise)
    if ph.phase == PHASE_BRAKE:
        return ph.T_from + (-p.T_brake - ph.T_from) * smoothstep((t - ph.t0) / p.t_brake_rise)
    return ph.T_from + (0.0 - ph.T_from) * smoothstep((t - ph.t0) / 0.05)


def forces(p: Params, ph: PhaseState, t: float, y: tuple, departed: bool):
    """Return (a_t, a_u, alpha, T1, T2, F_buf, Tq, P_diss)."""
    x_t, v_t, x_u, v_u, th, om = y[:6]
    s_d = p.r_drum * th
    T1, T2 = belt_tensions(p, x_t, s_d, v_t, p.r_drum * om)

    # Push-only cradle buffer: compression when trolley is 'behind' the UAV
    # by less than the spring's motion, i.e. delta = x_t - x_u > 0.
    delta = x_t - x_u
    ddelta = v_t - v_u
    if delta > 0.0 and not departed:
        F_buf = p.k_cradle * delta + p.c_cradle * ddelta
        if F_buf < 0.0:
            F_buf = 0.0
    else:
        F_buf = 0.0

    sin_a = math.sin(math.radians(p.track_angle_deg))
    cos_a = math.cos(math.radians(p.track_angle_deg))

    # Rolling resistance: trolley carries the UAV weight until separation.
    N = (p.m_trolley + (0.0 if departed else p.m_uav)) * G * cos_a
    F_fric = p.mu_roll * N * math.tanh(v_t / 0.1)

    F_drag = 0.5 * p.rho_air * p.CdA_uav * v_u * abs(v_u)

    Tq = applied_torque(p, ph, t)
    visc = p.drum_visc + (p.drum_lock_visc if ph.phase == PHASE_DONE else 0.0)

    if ph.held:
        a_t = 0.0
    else:
        a_t = (T1 - T2 - F_buf - F_fric - p.m_trolley * G * sin_a) / p.m_trolley_eff
    a_u = (F_buf - F_drag - p.m_uav * G * sin_a) / p.m_uav
    alpha = (Tq - p.r_drum * (T1 - T2) - visc * om) / p.I_eff

    P_diss = abs(F_fric * v_t) + abs(F_drag * v_u) + visc * om * om
    if F_buf > 0.0:
        P_diss += abs(p.c_cradle * ddelta * ddelta)
    return a_t, a_u, alpha, T1, T2, F_buf, Tq, P_diss


def _rhs(p: Params, ph: PhaseState, t: float, y: tuple, departed: bool) -> tuple:
    a_t, a_u, alpha, *_ = forces(p, ph, t, y, departed)
    v_t = 0.0 if ph.held else y[1]
    return (v_t, a_t, y[3], a_u, y[5], alpha)


def simulate(p: Params, end_at_trigger: bool = False,
             trigger_mode: str = "both", dt: float | None = None) -> SimResult:
    """Integrate the launch.  trigger_mode: 'both' | 'position' | 'velocity'."""
    h = dt if dt is not None else p.dt
    res = SimResult(params=p)
    ph = PhaseState(held=p.holdback_force > 0.0)
    y = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    t = 0.0
    departed = False
    in_contact = False
    done_t = None
    overrun_warned = False
    E_in = 0.0
    E_diss = 0.0

    peaks: dict[str, tuple[float, float]] = {}

    def peak(name, val, tt):
        if name not in peaks or val > peaks[name][0]:
            peaks[name] = (val, tt)

    rec_every = max(1, int(round(p.record_dt / h)))
    step = 0

    while t < p.t_max:
        f0 = forces(p, ph, t, y, departed)
        a_t, a_u, alpha, T1, T2, F_buf, Tq, P0 = f0

        # --- peak tracking (every step) ---
        peak("a_trolley_accel [m/s^2]" if ph.phase == PHASE_ACCEL
             else "a_trolley_brake [m/s^2]", abs(a_t), t)
        peak("a_uav [m/s^2]", abs(a_u), t)
        peak("F_cradle_arms [N]", F_buf, t)
        if F_buf > 0.0:
            peak("cradle_arms_compression [mm]", (y[0] - y[2]) * 1e3, t)
        peak("T1_tension_side [N]", T1, t)
        peak("T2_slack_side [N]", T2, t)
        peak("drum_torque [N m]", abs(Tq), t)

        # --- record history (decimated) ---
        if step % rec_every == 0:
            res.t.append(t); res.x_t.append(y[0]); res.v_t.append(y[1])
            res.a_t.append(a_t); res.x_u.append(y[2]); res.v_u.append(y[3])
            res.a_u.append(a_u); res.T1.append(T1); res.T2.append(T2)
            res.F_buf.append(F_buf); res.torque.append(Tq); res.phase.append(ph.phase)

        # --- contact-loss chatter during accel ---
        if ph.phase == PHASE_ACCEL and not ph.held:
            if in_contact and F_buf <= 0.0 and t > 5 * h:
                res.accel_contact_losses += 1
                in_contact = False
            elif not in_contact and F_buf > 0.0:
                in_contact = True

        # --- RK4 step (phase frozen within the step) ---
        k1 = _rhs(p, ph, t, y, departed)
        y2 = tuple(y[i] + 0.5 * h * k1[i] for i in range(6))
        k2 = _rhs(p, ph, t + 0.5 * h, y2, departed)
        y3 = tuple(y[i] + 0.5 * h * k2[i] for i in range(6))
        k3 = _rhs(p, ph, t + 0.5 * h, y3, departed)
        y4 = tuple(y[i] + h * k3[i] for i in range(6))
        k4 = _rhs(p, ph, t + h, y4, departed)
        y = tuple(y[i] + (h / 6.0) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i])
                  for i in range(6))
        E_in += Tq * y[5] * h          # drum work (torque * omega)
        E_diss += P0 * h
        t += h
        step += 1

        # --- phase / event transitions (per full step) ---
        if ph.held:
            T1n, T2n = belt_tensions(p, y[0], p.r_drum * y[4])
            if T1n - T2n >= p.holdback_force:
                ph.held = False
        if not departed and (y[2] - y[0]) > p.sep_clearance:
            departed = True
            res.sep_t = t
            res.sep_v = y[3]
        if ph.phase == PHASE_ACCEL:
            by = None
            if trigger_mode in ("both", "velocity") and y[1] >= p.v_target:
                by = "velocity"
            elif trigger_mode in ("both", "position") and y[0] >= p.x_release:
                by = "position"
            if by:
                res.trigger_t, res.trigger_x, res.trigger_v, res.trigger_by = \
                    t, y[0], y[1], by
                if end_at_trigger:
                    break
                ph = PhaseState(PHASE_BRAKE, t, applied_torque(p, ph, t), False)
        elif ph.phase == PHASE_BRAKE:
            if y[1] <= 0.0:
                res.x_stop = y[0]
                ph = PhaseState(PHASE_DONE, t, applied_torque(p, ph, t), False)
                done_t = t
        elif done_t is not None and t - done_t > 0.3:
            break
        if y[0] > p.track_length and not overrun_warned:
            res.warnings.append(
                f"trolley overran the track: x = {y[0]:.2f} m > {p.track_length:.2f} m")
            overrun_warned = True

    else:
        res.warnings.append(f"t_max = {p.t_max} s reached before the trolley stopped")

    if end_at_trigger and res.trigger_t is None:
        res.trigger_t, res.trigger_x, res.trigger_v, res.trigger_by = \
            t, y[0], y[1], "none (t_max)"

    res.peaks = peaks
    res.energy_in = E_in
    res.energy_diss = E_diss
    res.f_mode_lo, res.f_mode_hi = mode_frequencies(p, 0.0)
    _ringing_metrics(res)
    _build_cases(res)
    return res


def _ringing_metrics(res: SimResult) -> None:
    """Overshoot of accelerations on the constant-torque plateau relative to
    their mean -- the 'ringing' of the coupled cradle/belt modes."""
    p = res.params
    t_end = res.trigger_t if res.trigger_t is not None else (res.t[-1] if res.t else 0)
    t_start = p.t_rise * 1.1
    idx = [i for i in range(len(res.t)) if t_start <= res.t[i] <= t_end
           and res.phase[i] == PHASE_ACCEL]
    if len(idx) < 10:
        return
    for attr, series in (("ringing_uav", res.a_u), ("ringing_trolley", res.a_t)):
        vals = [series[i] for i in idx]
        mean = sum(vals) / len(vals)
        if mean > 1.0:
            setattr(res, attr, (max(vals) - mean) / mean)


def _build_cases(res: SimResult) -> None:
    """Extract the critical instants as inertia-relief load cases."""
    if not res.t:
        return

    def snapshot(label, idx):
        return {"label": label, "t": res.t[idx], "a_t": res.a_t[idx],
                "a_u": res.a_u[idx], "F_buf": res.F_buf[idx],
                "T1": res.T1[idx], "T2": res.T2[idx]}

    n = len(res.t)
    accel_idx = [i for i in range(n) if res.phase[i] == PHASE_ACCEL]
    brake_idx = [i for i in range(n) if res.phase[i] != PHASE_ACCEL]
    if accel_idx:
        i = max(accel_idx, key=lambda i: abs(res.a_t[i]))
        res.cases.append(snapshot("peak trolley accel (launch)", i))
        i = max(accel_idx, key=lambda i: abs(res.a_u[i]))
        res.cases.append(snapshot("peak UAV accel (launch)", i))
        i = max(accel_idx, key=lambda i: res.F_buf[i])
        res.cases.append(snapshot("peak cradle arms force", i))
        i = max(accel_idx, key=lambda i: res.T1[i])
        res.cases.append(snapshot("peak tension-side T1", i))
    if brake_idx:
        i = max(brake_idx, key=lambda i: abs(res.a_t[i]))
        res.cases.append(snapshot("peak trolley decel (brake)", i))
        i = max(brake_idx, key=lambda i: res.T2[i])
        res.cases.append(snapshot("peak slack-side T2 (brake)", i))


# ----------------------------------------------------------------------------
# Tuning
# ----------------------------------------------------------------------------

def tune_T_max(p: Params, tol: float = 0.05, dt: float = 1.0e-4,
               lo: float = 20.0, hi: float = 30000.0, verbose: bool = False) -> Params:
    """Bisect T_max so the trolley reaches v_target at x_release."""
    for _ in range(48):
        mid = 0.5 * (lo + hi)
        r = simulate(replace(p, T_max=mid), end_at_trigger=True,
                     trigger_mode="position", dt=dt)
        err = (r.trigger_v or 0.0) - p.v_target
        if verbose:
            print(f"  tune T_max: {mid:9.1f} N m -> v = {r.trigger_v:6.2f} m/s")
        if abs(err) < tol:
            break
        if err > 0.0:
            hi = mid
        else:
            lo = mid
    return replace(p, T_max=0.5 * (lo + hi))


def tune_T_brake(p: Params, tol: float = 0.02, dt: float = 1.0e-4,
                 lo: float = 20.0, hi: float = 60000.0, verbose: bool = False) -> Params:
    """Bisect T_brake so the trolley stops at track_length - stop_margin."""
    target = p.track_length - p.stop_margin
    for _ in range(48):
        mid = 0.5 * (lo + hi)
        r = simulate(replace(p, T_brake=mid), dt=dt)
        x_stop = r.x_stop if r.x_stop is not None else p.track_length * 2.0
        err = x_stop - target
        if verbose:
            print(f"  tune T_brake: {mid:9.1f} N m -> x_stop = {x_stop:6.3f} m")
        if abs(err) < tol:
            break
        if err > 0.0:
            lo = mid       # stopped too far: brake harder
        else:
            hi = mid
    return replace(p, T_brake=0.5 * (lo + hi))


def auto_tune(p: Params, verbose: bool = False) -> Params:
    """Tune T_max, T_brake and the brake-trigger velocity so the *UAV* is at
    v_target_uav when it separates.

    The push-only cradle spring stores energy during the launch and pays it
    back into the UAV as the trolley brakes, so the trolley can trigger
    braking below the UAV target speed.  Outer loop: adjust the trolley
    trigger velocity by the observed separation-speed error.
    """
    # The separation speed is not smoothly monotone in the trigger speed (it
    # samples the cradle-spring oscillation phase at the trigger instant), so
    # a grid search with local refinement is used instead of iteration.
    lo, hi = 0.70 * p.v_target_uav, 1.02 * p.v_target_uav
    candidates = [lo + (hi - lo) * i / 6 for i in range(7)]
    best = None
    for _ in range(3):
        for vt in candidates:
            pv = tune_T_max(replace(p, v_target=vt))
            pv = tune_T_brake(pv)
            r = simulate(pv, dt=1.0e-4)
            sep = r.sep_v if r.sep_v is not None else -1.0
            err = sep - p.v_target_uav
            if verbose:
                print(f"  tune v_target: trigger {vt:6.2f} m/s -> "
                      f"UAV separates at {sep:6.2f} m/s (err {err:+.2f})")
            if best is None or abs(err) < abs(best[0]):
                best = (err, vt, pv)
        if abs(best[0]) < 0.05:
            break
        span = (hi - lo) / 6.0
        lo = max(0.5 * p.v_target_uav, best[1] - span)
        hi = min(1.05 * p.v_target_uav, best[1] + span)
        candidates = [lo + (hi - lo) * i / 4 for i in range(5)]
    return best[2]


# ----------------------------------------------------------------------------
# Sweeps
# ----------------------------------------------------------------------------

SWEEP_COLS = ["a_trolley_accel [m/s^2]", "a_trolley_brake [m/s^2]",
              "a_uav [m/s^2]", "F_cradle_arms [N]", "cradle_arms_compression [mm]",
              "T1_tension_side [N]", "T2_slack_side [N]"]


def sweep(p: Params, param: str, values: list[float],
          tune: bool = False, verbose: bool = True) -> list[dict]:
    rows = []
    for v in values:
        pv = replace(p, **{param: v})
        if tune:
            pv = auto_tune(pv)
        r = simulate(pv)
        row = {param: v, "T_max": pv.T_max, "T_brake": pv.T_brake,
               "v_sep [m/s]": r.sep_v, "x_stop [m]": r.x_stop,
               "a_launch [g]": r.a_launch_peak_g,
               "limit_margin [g]": r.limit_margin_g,
               "limit": "Pass" if r.limit_pass else "Fail",
               "chatter": r.accel_contact_losses}
        for c in SWEEP_COLS:
            row[c] = r.peaks.get(c, (float("nan"), 0.0))[0]
        rows.append(row)
        if verbose:
            print(f"{param} = {v:12g}: "
                  f"a_t,acc = {row['a_trolley_accel [m/s^2]']/G:6.2f} g, "
                  f"a_t,brk = {row['a_trolley_brake [m/s^2]']/G:6.2f} g, "
                  f"a_uav = {row['a_uav [m/s^2]']/G:6.2f} g, "
                  f"F_arms = {row['F_cradle_arms [N]']:9.1f} N, "
                  f"T1 = {row['T1_tension_side [N]']:9.1f} N")
    return rows


# ----------------------------------------------------------------------------
# Plotting
# ----------------------------------------------------------------------------

def plot_result(res: SimResult, path: str) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = res.t
    fig, ax = plt.subplots(3, 2, figsize=(13, 10), sharex=False)
    fig.suptitle("UAV launcher longitudinal dynamics", fontsize=14)

    ax[0, 0].plot(t, res.x_t, label="trolley")
    ax[0, 0].plot(t, res.x_u, "--", label="UAV")
    ax[0, 0].axhline(res.params.track_length, color="r", lw=0.8, ls=":",
                     label="track end")
    ax[0, 0].set_ylabel("position [m]"); ax[0, 0].legend()

    ax[0, 1].plot(t, res.v_t, label="trolley")
    ax[0, 1].plot(t, res.v_u, "--", label="UAV")
    ax[0, 1].axhline(res.params.v_target, color="g", lw=0.8, ls=":",
                     label="v target")
    ax[0, 1].set_ylabel("velocity [m/s]"); ax[0, 1].legend()

    ax[1, 0].plot(t, [a / G for a in res.a_t], label="trolley")
    ax[1, 0].plot(t, [a / G for a in res.a_u], "--", label="UAV")
    ax[1, 0].set_ylabel("acceleration [g]"); ax[1, 0].legend()

    ax[1, 1].plot(t, res.T1, label="T1 tension side")
    ax[1, 1].plot(t, res.T2, "--", label="T2 slackening side")
    ax[1, 1].axhline(res.params.pretension, color="k", lw=0.8, ls=":",
                     label="pre-tension")
    ax[1, 1].set_ylabel("belt tension [N]"); ax[1, 1].legend()

    ax[2, 0].plot(t, res.F_buf, color="tab:purple")
    ax[2, 0].set_ylabel("cradle arms force [N]"); ax[2, 0].set_xlabel("time [s]")

    ax[2, 1].plot(t, res.torque, color="tab:orange")
    ax[2, 1].set_ylabel("drum torque [N m]"); ax[2, 1].set_xlabel("time [s]")

    for a in ax.flat:
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


# ----------------------------------------------------------------------------
# CLI
# ----------------------------------------------------------------------------

def _apply_sets(p: Params, sets: list[str]) -> Params:
    valid = {f.name for f in fields(Params)}
    for s in sets:
        if "=" not in s:
            raise SystemExit(f"--set expects name=value, got: {s}")
        name, val = s.split("=", 1)
        if name not in valid:
            raise SystemExit(f"unknown parameter '{name}'; "
                             f"run 'params' to list them")
        p = replace(p, **{name: float(val)})
    return p


def _write_csv(path: str, rows: list[dict]) -> None:
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"wrote {path}")


def main(argv: list[str] | None = None) -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)

    run = sub.add_parser("run", help="run one launch simulation")
    run.add_argument("--set", action="append", default=[], metavar="NAME=VALUE",
                     help="override a parameter (repeatable)")
    run.add_argument("--tune", action="store_true",
                     help="auto-tune T_max and T_brake for the mission")
    run.add_argument("--plot", metavar="PNG", help="save time-history plots")
    run.add_argument("--csv", metavar="CSV", help="save time history to CSV")
    run.add_argument("--xlsx", metavar="XLSX",
                     help="write the EA-branded Excel loads report")

    sw = sub.add_parser("sweep", help="sweep one parameter, report peaks")
    sw.add_argument("--param", required=True)
    sw.add_argument("--values", required=True,
                    help="comma-separated values, e.g. 500,1000,2000")
    sw.add_argument("--set", action="append", default=[], metavar="NAME=VALUE")
    sw.add_argument("--tune", action="store_true",
                    help="re-tune torques for each value")
    sw.add_argument("--csv", metavar="CSV")
    sw.add_argument("--xlsx", metavar="XLSX",
                    help="write the EA-branded Excel report incl. sweep sheet")

    sub.add_parser("params", help="list all parameters and defaults")

    args = ap.parse_args(argv)

    if args.cmd == "params":
        p = Params()
        for f in fields(Params):
            print(f"  {f.name:16s} = {getattr(p, f.name)}")
        return

    p = _apply_sets(Params(), args.set)

    if args.cmd == "run":
        if args.tune:
            print("tuning drive and brake torques...")
            p = auto_tune(p, verbose=True)
        res = simulate(p)
        print(res.summary())
        print()
        print(res.cases_table())
        if args.plot:
            plot_result(res, args.plot)
            print(f"wrote {args.plot}")
        if args.xlsx:
            from xlsx_report import write_report
            write_report(res, args.xlsx)
        if args.csv:
            rows = [{"t": res.t[i], "x_t": res.x_t[i], "v_t": res.v_t[i],
                     "a_t": res.a_t[i], "x_u": res.x_u[i], "v_u": res.v_u[i],
                     "a_u": res.a_u[i], "T1": res.T1[i], "T2": res.T2[i],
                     "F_buf": res.F_buf[i], "torque": res.torque[i],
                     "phase": res.phase[i]} for i in range(len(res.t))]
            _write_csv(args.csv, rows)

    elif args.cmd == "sweep":
        values = [float(v) for v in args.values.split(",")]
        rows = sweep(p, args.param, values, tune=args.tune)
        if args.csv:
            _write_csv(args.csv, rows)
        if args.xlsx:
            from xlsx_report import write_report
            pv = replace(p, **{args.param: values[0]})
            if args.tune:
                pv = auto_tune(pv)
            write_report(simulate(pv), args.xlsx,
                         sweep_param=args.param, sweep_rows=rows)


if __name__ == "__main__":
    main()
