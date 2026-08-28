#!/usr/bin/env python3
"""Enable Aerospace branded Excel loads report for the UAV launcher sim.

Builds a workbook from a SimResult (and optionally a sweep table):
  Cover        - EA-branded document cover
  Inputs       - every simulation parameter with unit and description
  Results      - mission outcome, structural limit check, ringing metrics
  Load Cases   - inertia-relief load cases for FEA (g-columns by formula)
  Peaks        - all tracked peak values with time of occurrence
  Time History - decimated time series with acceleration/force charts
  Sweep        - one row per swept value (only when a sweep is exported)

Used via the launcher_sim CLI:
  python3 launcher_sim.py run --tune --xlsx loads_report.xlsx
  python3 launcher_sim.py sweep --param t_rise --values 0.2,0.3 --tune --xlsx sweep.xlsx

Requires openpyxl (pip install openpyxl); lxml is optional (EA theme patch).
"""
from __future__ import annotations

import math
import os
import sys
from dataclasses import fields
from datetime import datetime

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(_HERE, "ea", "scripts"))

from ea_workbook import (  # noqa: E402
    EA_CHARCOAL, add_data_sheet, apply_traffic_lights, create_ea_workbook,
    finalise_workbook,
)

G = 9.80665

# unit / description for every Params field, keyed by field name
PARAM_META = {
    "m_uav": ("kg", "UAV mass"),
    "m_trolley": ("kg", "Trolley structure (~10 kg) + cradle (~5 kg); pulleys lumped"),
    "k_cradle": ("N/m", "Cradle arms spring rate (hardware: 38.8 N/mm)"),
    "zeta_cradle": ("-", "Cradle contact damping ratio (vs UAV mass)"),
    "sep_clearance": ("m", "UAV forward travel at which it leaves the cradle"),
    "belt_EA": ("N", "Belt lineal stiffness EA (tension per unit strain)"),
    "pretension": ("N", "Belt pre-tension"),
    "L1_0": ("m", "Tension-side belt length drum-B-trolley at x=0"),
    "L2_0": ("m", "Slackening-side belt length trolley-C-A-drum at x=0"),
    "m_belt": ("kg", "Belt mass; appears as apparent-mass correction on trolley"),
    "zeta_belt": ("-", "Belt material damping ratio per segment"),
    "r_drum": ("m", "Drive drum radius"),
    "I_drum": ("kg m^2", "Drum + motor rotor inertia"),
    "drum_visc": ("N m s", "Viscous loss at drum"),
    "T_max": ("N m", "Peak drive torque (auto-tuned)"),
    "t_rise": ("s", "S-curve torque onset time (jerk knob; sets ringing)"),
    "T_brake": ("N m", "Braking torque magnitude (auto-tuned)"),
    "t_brake_rise": ("s", "S-curve reversal time into braking"),
    "drum_lock_visc": ("N m s", "Drum holding brake after the trolley stops"),
    "v_target_uav": ("m/s", "Required UAV speed at separation"),
    "v_target": ("m/s", "Trolley speed that triggers braking (auto-tuned)"),
    "x_release": ("m", "Position at which braking is triggered"),
    "track_length": ("m", "Total available travel"),
    "stop_margin": ("m", "Brake tuner stops the trolley this far short"),
    "a_limit_g": ("g", "Trolley launch-acceleration limit, base value"),
    "mu_roll": ("-", "Trolley rolling-resistance coefficient"),
    "CdA_uav": ("m^2", "UAV drag area"),
    "rho_air": ("kg/m^3", "Air density"),
    "track_angle_deg": ("deg", "Track elevation (+ve uphill); 20 deg worst case"),
    "holdback_force": ("N", "Trolley held until belt force exceeds this"),
    "dt": ("s", "Fixed RK4 integration step"),
    "t_max": ("s", "Hard simulation time limit"),
    "record_dt": ("s", "History sample interval"),
}

TUNING_LEVERS = {"pretension", "t_rise", "k_cradle", "m_trolley", "m_belt",
                 "track_angle_deg", "x_release", "zeta_cradle", "belt_EA"}


def _rnd(v, n=4):
    if isinstance(v, float):
        return round(v, n)
    return v


def _inputs_sheet(wb, p):
    rows = []
    for f in fields(type(p)):
        unit, desc = PARAM_META.get(f.name, ("", ""))
        note = "TUNING LEVER" if f.name in TUNING_LEVERS else ""
        rows.append([f.name, _rnd(getattr(p, f.name), 6), unit, desc, note])
    ws = add_data_sheet(wb, "Inputs",
                        ["Parameter", "Value", "Unit", "Description", "Note"],
                        rows, title_for_footer="UAV Launcher Loads Report")
    from openpyxl.styles import Font, PatternFill
    lever_fill = PatternFill("solid", fgColor="FFFFCC")
    lever_font = Font(name="Arial", size=10, color="0000FF")
    for r in range(2, ws.max_row + 1):
        if ws.cell(row=r, column=5).value == "TUNING LEVER":
            for c in (2, 5):
                ws.cell(row=r, column=c).fill = lever_fill
                ws.cell(row=r, column=c).font = lever_font
    return ws


def _results_sheet(wb, res):
    p = res.params
    rows = []          # [Quantity, Value, Unit, Notes]

    def add(q, v, u="", n=""):
        rows.append([q, v, u, n])
        return len(rows) + 1   # worksheet row number (header is row 1)

    add("MISSION OUTCOME", "", "", "")
    add("Brake trigger time", _rnd(res.trigger_t, 3), "s",
        f"triggered by {res.trigger_by}")
    add("Brake trigger position", _rnd(res.trigger_x, 3), "m",
        f"of x_release = {p.x_release} m")
    add("Trolley speed at trigger", _rnd(res.trigger_v, 2), "m/s", "")
    add("UAV separation time", _rnd(res.sep_t, 3), "s", "")
    r_sep = add("UAV speed at separation", _rnd(res.sep_v, 2), "m/s", "")
    r_req = add("Required UAV speed", p.v_target_uav, "m/s", "")
    add("Separation speed error", f"=B{r_sep}-B{r_req}", "m/s",
        "cradle spring pays stored energy into the UAV during braking")
    add("Trolley stop position", _rnd(res.x_stop, 3), "m",
        f"of {p.track_length} m available")
    add("", "", "", "")

    add("STRUCTURAL LIMIT CHECK", "", "", "")
    r_pk = add("Peak trolley launch accel", _rnd(res.a_launch_peak_g, 3), "g",
               "accel phase, UAV aboard")
    r_base = add("Limit, base", p.a_limit_g, "g", "structural allowable")
    r_ang = add("Track elevation", p.track_angle_deg, "deg", "worst case 20 deg up")
    r_lim = add("Limit, total", f"=B{r_base}+SIN(RADIANS(B{r_ang}))", "g",
                "a_limit_g + 1g*sin(track angle)")
    r_mgn = add("Margin", f"=B{r_lim}-B{r_pk}", "g", "positive = pass")
    add("Status", f'=IF(B{r_mgn}>=0,"Pass","Fail")', "", "")
    add("", "", "", "")

    add("RINGING (coupled cradle/belt modes)", "", "", "")
    add("Low mode at x=0", _rnd(res.f_mode_lo, 2), "Hz",
        "UAV on cradle spring, coupled")
    add("High mode at x=0", _rnd(res.f_mode_hi, 2), "Hz",
        "trolley on belt, coupled")
    add("t_rise / low-mode period", _rnd(p.t_rise * res.f_mode_lo, 2), "-",
        ">= ~2 periods keeps residual ringing small")
    if res.ringing_uav is not None:
        add("UAV plateau overshoot", _rnd(res.ringing_uav * 100, 1), "%",
            "(peak-mean)/mean of UAV accel on the constant-torque plateau")
        add("Trolley plateau overshoot", _rnd(res.ringing_trolley * 100, 1), "%", "")
    add("Cradle arms contact-loss events", res.accel_contact_losses, "-",
        "chatter of the push-only cradle arms during accel")
    add("", "", "", "")

    add("ENERGY", "", "", "")
    add("Drum work in", _rnd(res.energy_in / 1e3, 2), "kJ", "")
    add("UAV kinetic energy at separation",
        _rnd(0.5 * p.m_uav * (res.sep_v or 0) ** 2 / 1e3, 2), "kJ", "")
    add("Dissipated (friction/drag/damping)", _rnd(res.energy_diss / 1e3, 2),
        "kJ", "")

    ws = add_data_sheet(wb, "Results", ["Quantity", "Value", "Unit", "Notes"],
                        rows, title_for_footer="UAV Launcher Loads Report")
    from openpyxl.styles import Font
    hdr_font = Font(name="Arial", size=10, bold=True, color=EA_CHARCOAL)
    for r in range(2, ws.max_row + 1):
        q = ws.cell(row=r, column=1).value
        if q and str(q).isupper() and ws.cell(row=r, column=2).value == "":
            ws.cell(row=r, column=1).font = hdr_font
    # colour the Pass/Fail row by the *computed* outcome
    for r in range(2, ws.max_row + 1):
        if ws.cell(row=r, column=1).value == "Status":
            ws.cell(row=r, column=2).value = "Pass" if res.limit_pass else "Fail"
            apply_traffic_lights(ws, "B", r, r)
    # two-decimal display for formula cells (avoids float-noise rendering)
    for r in range(2, ws.max_row + 1):
        v = ws.cell(row=r, column=2).value
        if isinstance(v, str) and v.startswith("="):
            ws.cell(row=r, column=2).number_format = "0.00"
    return ws


def _load_cases_sheet(wb, res):
    rows = []
    for c in res.cases:
        rows.append([c["label"], _rnd(c["t"], 4),
                     _rnd(c["a_t"], 2), None,       # g column filled by formula
                     _rnd(c["a_u"], 2), None,
                     _rnd(c["F_buf"], 1), _rnd(c["T1"], 1), _rnd(c["T2"], 1)])
    ws = add_data_sheet(
        wb, "Load Cases",
        ["Case", "t [s]", "a_trolley [m/s2]", "a_trolley [g]",
         "a_uav [m/s2]", "a_uav [g]", "F cradle arms [N]", "T1 tension side [N]",
         "T2 slack side [N]"],
        rows, title_for_footer="Inertia-relief load cases for FEA")
    for r in range(2, ws.max_row + 1):
        ws.cell(row=r, column=4).value = f"=C{r}/{G}"
        ws.cell(row=r, column=6).value = f"=E{r}/{G}"
        for col in (4, 6):
            ws.cell(row=r, column=col).number_format = "0.00"
    note = ws.cell(row=ws.max_row + 2, column=1)
    note.value = ("Each row is one self-consistent instant: apply the interface "
                  "forces (belt tensions at the trolley clamps, cradle arms force at "
                  "the cradle spring seat) and balance with the body acceleration "
                  "as an inertia-relief field.")
    from openpyxl.styles import Alignment, Font
    note.font = Font(name="Arial", italic=True, size=9, color=EA_CHARCOAL)
    note.alignment = Alignment(wrap_text=True)
    ws.merge_cells(start_row=note.row, start_column=1,
                   end_row=note.row + 1, end_column=9)
    return ws


def _peaks_sheet(wb, res):
    rows = [[name, _rnd(val, 2), _rnd(t, 4)]
            for name, (val, t) in res.peaks.items()]
    return add_data_sheet(wb, "Peaks", ["Peak quantity", "Value", "At time [s]"],
                          rows, title_for_footer="UAV Launcher Loads Report")


def _history_sheet(wb, res, max_rows=2000):
    n = len(res.t)
    step = max(1, n // max_rows)
    idx = range(0, n, step)
    rows = [[_rnd(res.t[i], 5), _rnd(res.x_t[i], 4), _rnd(res.v_t[i], 3),
             _rnd(res.a_t[i], 2), _rnd(res.x_u[i], 4), _rnd(res.v_u[i], 3),
             _rnd(res.a_u[i], 2), _rnd(res.T1[i], 1), _rnd(res.T2[i], 1),
             _rnd(res.F_buf[i], 1), _rnd(res.torque[i], 1), res.phase[i]]
            for i in idx]
    headers = ["t [s]", "x_trolley [m]", "v_trolley [m/s]", "a_trolley [m/s2]",
               "x_uav [m]", "v_uav [m/s]", "a_uav [m/s2]", "T1 [N]", "T2 [N]",
               "F_cradle_arms [N]", "drum torque [N m]", "phase"]
    ws = add_data_sheet(wb, "Time History", headers, rows,
                        title_for_footer="UAV Launcher Loads Report")

    from openpyxl.chart import LineChart, Reference
    nrows = len(rows) + 1

    def chart(title, y_title, cols, anchor):
        ch = LineChart()
        ch.title = title
        ch.style = 2
        ch.y_axis.title = y_title
        ch.x_axis.title = "t [s]"
        ch.height, ch.width = 9, 18
        for col in cols:
            ref = Reference(ws, min_col=col, min_row=1, max_row=nrows)
            ch.add_data(ref, titles_from_data=True)
        ch.set_categories(Reference(ws, min_col=1, min_row=2, max_row=nrows))
        for s in ch.series:
            s.graphicalProperties.line.width = 12000
            s.smooth = False
        ws.add_chart(ch, anchor)

    chart("Accelerations", "m/s2", (4, 7), "N2")
    chart("Belt tensions and cradle arms force", "N", (8, 9, 10), "N22")
    return ws


def _sweep_sheet(wb, param, rows):
    if not rows:
        return None
    headers = list(rows[0].keys())
    data = [[_rnd(r.get(h), 3) for h in headers] for r in rows]
    ws = add_data_sheet(wb, "Sweep", headers, data,
                        title_for_footer=f"Sweep of {param}")
    if "limit" in headers:
        col = chr(ord("A") + headers.index("limit"))
        apply_traffic_lights(ws, col, 2, ws.max_row)
    return ws


def write_report(res, path, sweep_param=None, sweep_rows=None,
                 prepared_by="D. Love", revision="Rev A", doc_number=""):
    """Write the EA-branded loads report workbook for a SimResult."""
    p = res.params
    abstract = (
        "Predicted loads for the belt-driven UAV launcher from the "
        "longitudinal dynamics simulation (launcher_sim.py). "
        f"Mission: accelerate a {p.m_uav:.0f} kg UAV to "
        f"{p.v_target_uav:.0f} m/s at separation and stop the trolley within "
        f"{p.track_length:.1f} m of travel at {p.track_angle_deg:.0f} deg track "
        f"elevation. Cradle spring rate {p.k_cradle/1000:.1f} N/mm, belt "
        f"pre-tension {p.pretension:.0f} N, torque onset {p.t_rise*1000:.0f} ms. "
        f"Peak trolley launch acceleration {res.a_launch_peak_g:.2f} g against "
        f"an allowable of {p.a_limit_total_g:.2f} g "
        f"({'PASS' if res.limit_pass else 'FAIL'}, margin "
        f"{res.limit_margin_g:+.2f} g). The Load Cases sheet gives the "
        "inertia-relief cases for FEA of the trolley / cradle / UAV system."
    )
    wb = create_ea_workbook(
        title="UAV Launcher Loads Report",
        doc_number=doc_number,
        revision=revision,
        date=datetime.now().strftime("%d %b %Y"),
        prepared_by=prepared_by,
        status="Draft",
        abstract=abstract,
    )
    _inputs_sheet(wb, p)
    _results_sheet(wb, res)
    _load_cases_sheet(wb, res)
    _peaks_sheet(wb, res)
    _history_sheet(wb, res)
    if sweep_rows:
        _sweep_sheet(wb, sweep_param, sweep_rows)
    finalise_workbook(wb, path)
    return path
