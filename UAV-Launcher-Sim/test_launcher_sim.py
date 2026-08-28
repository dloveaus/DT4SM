#!/usr/bin/env python3
"""Sanity tests for launcher_sim.  Run with:  python3 test_launcher_sim.py"""
from dataclasses import replace

from launcher_sim import Params, auto_tune, belt_tensions, simulate

G = 9.80665


def test_pretension_equilibrium():
    """At rest with no drum motion, both sides carry exactly the pre-tension."""
    p = Params()
    T1, T2 = belt_tensions(p, 0.0, 0.0)
    assert abs(T1 - p.pretension) < 1e-9, T1
    assert abs(T2 - p.pretension) < 1e-9, T2


def test_tension_only():
    """Belt segments can never push: tensions are clamped at zero."""
    p = Params()
    T1, T2 = belt_tensions(p, 1.0, 0.0)   # trolley ahead of belt: side 1 slack
    assert T1 == 0.0
    assert T2 > 0.0
    T1, T2 = belt_tensions(p, 0.0, 1.0)   # drum wound in: side 2 slack
    assert T1 > 0.0
    assert T2 == 0.0


def test_slack_side_drops_out_during_launch():
    """During acceleration the slackening side must go to zero tension."""
    r = simulate(Params(dt=1e-4))
    accel = [i for i in range(len(r.t)) if r.phase[i] == "accel"]
    assert min(r.T2[i] for i in accel) == 0.0
    # ... and no belt segment or buffer ever pushes
    assert min(r.T1) >= 0.0 and min(r.T2) >= 0.0 and min(r.F_buf) >= 0.0


_tuned_cache = {}


def _tuned():
    """Tune once, reuse across tests (the grid tuner is expensive)."""
    if "r" not in _tuned_cache:
        p = auto_tune(Params(dt=1e-4))
        _tuned_cache["p"] = p
        _tuned_cache["r"] = simulate(p, dt=2e-5)
    return _tuned_cache["p"], _tuned_cache["r"]


def test_tuned_mission():
    """Auto-tuned launch releases the UAV at target speed, stops on track."""
    p, r = _tuned()
    assert r.sep_t is not None and abs(r.sep_v - p.v_target_uav) < 0.7, r.sep_v
    assert r.x_stop is not None and r.x_stop <= p.track_length, r.x_stop
    # Energy bookkeeping: drum work must at least cover UAV kinetic energy
    # plus uphill potential energy, and not exceed it absurdly.
    import math
    ke = 0.5 * p.m_uav * max(r.v_u) ** 2
    pe = (p.m_uav + p.m_trolley) * G * r.x_stop * \
        math.sin(math.radians(p.track_angle_deg))
    assert r.energy_in > ke, (r.energy_in, ke)
    assert r.energy_in < 2.5 * (ke + pe), (r.energy_in, ke, pe)


def test_uav_separates_on_braking():
    """Push-only buffer: braking must shed the UAV, which keeps its speed."""
    p, r = _tuned()
    i_sep = next(i for i in range(len(r.t)) if r.t[i] >= r.sep_t)
    assert all(f == 0.0 for f in r.F_buf[i_sep:])
    assert r.v_u[-1] > 30.0   # UAV flies on, only drag/gravity slow it


def test_softer_cradle_deflects_more():
    """A softer buffer spring must see a larger peak deflection."""
    soft = simulate(replace(Params(dt=1e-4), k_cradle=1.0e5))
    stiff = simulate(replace(Params(dt=1e-4), k_cradle=1.0e6))

    def peak_deflection(r):
        return max(xt - xu for xt, xu in zip(r.x_t, r.x_u))

    assert peak_deflection(soft) > peak_deflection(stiff)


if __name__ == "__main__":
    import sys
    failed = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print(f"PASS {name}")
            except AssertionError as e:
                print(f"FAIL {name}: {e}")
                failed += 1
    sys.exit(1 if failed else 0)
