# UAV Belt-Launcher Dynamics Simulation

Longitudinal dynamics simulation of a belt-driven UAV launcher, used to find
peak trolley and UAV accelerations and the interface forces that define
**inertia-relief load cases** for FEA of the trolley / cradle / UAV system —
and to tune the system (belt pre-tension, torque onset, cradle stiffness,
masses) against the trolley acceleration limit.

![Concept sketch](docs/launcher-sketch.jpg)

## Ways to use it

| Tool | What it is |
|---|---|
| `launcher_sim.py` | The model + CLI: single runs, auto-tuning, parameter sweeps, plots, CSV |
| `docs/tuner.html` | **Interactive tuning bench** — the same physics ported to JavaScript with sliders, live charts, pass/fail against the limit, and the FEA load-case table (open in any browser) |
| `xlsx_report.py` | **Excel loads report** (Enable Aerospace branded) via `--xlsx` — inputs, results, limit check, load cases, peaks, time history with charts |

## System

A closed belt runs around passive pulleys A, B, C and a drive drum D. A
trolley is clamped into the belt loop and rides a track from its start
position (near pulley C) toward pulley B. The drum winds in belt on the
**tension side** (drum → B → trolley) and pays out belt on the
**slackening side** (trolley → C → A → drum). A UAV rides on the trolley,
driven through spring-loaded cradle arms (38.8 N/mm hardware) that can only
push. Drum torque has a softening S-curve onset, holds, then reverses to
brake the trolley; the UAV separates when the cradle arms force falls to zero.

Mission: the **UAV** must be at 35 m/s when it separates, within 6.5 m of
total trolley travel, at up to 20° track elevation (worst case, the
default). Because the compressed cradle spring pays its stored energy back
into the UAV as the trolley brakes, the trolley only needs ~32 m/s at the
brake trigger — the auto-tuner exploits this "sling" effect.

Structural target: **peak trolley acceleration during launch ≤ 14 g +
1 g·sin(track angle)** (14.34 g at 20°). The simulation reports the margin
and a pass/fail on every run.

## Model

Three longitudinal degrees of freedom, integrated with a fixed-step RK4
(default 20 µs):

| DOF | Equation of motion |
|-----|--------------------|
| Trolley `x_t` | `(m_t + m_belt) ẍ_t = T1 − T2 − F_buf − F_roll − m_t g sin(α)` |
| UAV `x_u` | `m_u ẍ_u = F_buf − F_drag − m_u g sin(α)` |
| Drum `θ` | `I_drum θ̈ = T(t) − r_d (T1 − T2) − c θ̇` |

Masses: trolley = structure (~10 kg) + cradle (~5 kg); the belt's 8 kg
moves with the trolley so it appears as an **apparent-mass correction**
only (belt weight cancels around the loop); pulley inertia is negligible.

**Belt segments** are tension-only spring/dampers whose stiffness varies with
the trolley position (`s_d = r_d θ` is belt wound in at the drum):

```
T1 = max(0,  T_pre + EA/L1(x) · (s_d − x) + c1 · (ṡ_d − ẋ))    L1(x) = L1₀ − x
T2 = max(0,  T_pre + EA/L2(x) · (x − s_d) + c2 · (ẋ − ṡ_d))    L2(x) = L2₀ + x
```

so the slackening side drops to zero tension during launch (only the tension
side drives), and re-tensions during braking to become the retarding side —
the peak `T2` transient at the stop is typically the trolley's worst load.

**Cradle arms** are a push-only contact: `F_buf = max(0, k_c δ + c_c δ̇)`
for compression `δ = x_t − x_u > 0`, else zero.

**Ringing.** The system has two coupled longitudinal modes — the UAV on the
cradle spring (~3.4 Hz at the 38.8 N/mm rate) and the trolley on the belt
(~11 Hz, stiffening as the tension side shortens). The torque **onset time
is the ringing knob**: an S-curve rise that spans ≳ 1–2 periods of the low
mode barely excites either mode, while a fast onset rings both. The
simulation reports the mode frequencies, how many low-mode periods the
onset spans, and a plateau-overshoot ringing metric for both bodies. At the
baseline, t_rise = 320 ms (1.1 periods) gives ~2 % ringing and passes the
limit; t_rise = 120 ms gives ~60 % ringing and fails it at 17.8 g.

**Drive torque** ramps `0 → T_max` along a quintic smoothstep over `t_rise`,
holds, then ramps to `−T_brake` over `t_brake_rise` when the trolley reaches
`v_target` or `x_release`. After the trolley stops, a viscous drum lock
holds the system.

Also modelled: rolling resistance, UAV aero drag, belt material damping,
optional holdback force, track elevation.

### Assumptions / limitations

- Longitudinal dynamics only — no pitch, no track compliance, no belt
  transverse vibration.
- Segment pre-tension is a uniform-strain baseline; elongation released by
  a slack side is not migrated to the other side (second order).
- No belt slip at the drum; no buffer bottom-out stop (watch the reported
  peak cradle arms compression against the spring's physical stroke).
- Separation is purely longitudinal.

## Usage

Requires Python 3.10+. Plotting needs `matplotlib`; the Excel report needs
`openpyxl` (and optionally `lxml` for the EA theme). The core simulation is
pure standard library.

```bash
# Tuned baseline: finds T_max/T_brake AND the brake-trigger speed so the
# UAV separates at exactly v_target_uav, then reports peaks and load cases
python3 launcher_sim.py run --tune --plot figures/baseline.png

# Excel loads report (EA-branded workbook)
python3 launcher_sim.py run --tune --xlsx loads_report.xlsx

# Vary anything (see `params` for all names)
python3 launcher_sim.py run --set pretension=4000 --set t_rise=0.25 \
    --set k_cradle=38800 --set m_trolley=15 --set track_angle_deg=20

# Parameter sweeps (re-tunes for each value with --tune)
python3 launcher_sim.py sweep --param t_rise --values 0.20,0.28,0.36,0.44 --tune
python3 launcher_sim.py sweep --param pretension --values 500,2000,4000,8000 --tune --xlsx sweep.xlsx

# Sanity tests
python3 test_launcher_sim.py
```

Or open `docs/tuner.html` in a browser and drag the sliders — it runs the
identical model (verified to match the Python results to the displayed
digit) and shows the limit check, ringing, and load cases live.

## Baseline results (20° up, 38.8 N/mm cradle, tuned)

`T_max ≈ 913 N·m`, `t_rise = 320 ms`, `T_brake ≈ 899 N·m`, brake trigger at
31.95 m/s / 4.5 m; **UAV separates at 34.9 m/s**; trolley stops at 6.33 m
of 6.5 m.

**Trolley launch peak 12.64 g vs 14.34 g allowable → PASS, margin +1.70 g.**

| Load case | a_trolley | a_UAV | F_cradle_arms | T1 | T2 |
|---|---|---|---|---|---|
| Peak trolley accel (launch) | 12.6 g | 12.1 g | 5.51 kN | 8.42 kN | 0 |
| Peak UAV accel / cradle arms force | 11.7 g | 12.5 g | 5.68 kN | 8.39 kN | 0 |
| Peak trolley decel (brake) | −78.5 g | 6.2 g | 2.92 kN | 0 | 14.7 kN |

Peak cradle arms compression is ~146 mm — check this against the physical spring
stroke. The braking transient still dominates the trolley structure; the
launch phase dominates the UAV and cradle-spring loads.

## Using the output for FEA

The Load Cases table (CLI, Excel report, and tuner) lists the critical
instants with the complete, self-consistent interface force set (belt
tensions at the trolley clamps, cradle arms force at the cradle spring seat,
both body accelerations). For an inertia-relief solution, apply the
interface forces at their attachment points and the corresponding body
acceleration as the balancing inertial field — each row is one equilibrium
load case.
