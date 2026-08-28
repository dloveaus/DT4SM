# UAV Belt-Launcher Dynamics Simulation

Longitudinal dynamics simulation of a belt-driven UAV launcher, used to find
peak trolley and UAV accelerations and the interface forces that define
**inertia-relief load cases** for FEA of the trolley / cradle / UAV system.

![Concept sketch](docs/launcher-sketch.jpg)

## System

A closed belt runs around passive pulleys A, B, C and a drive drum D. A
trolley is clamped into the belt loop and rides a track from its start
position (near pulley C) toward pulley B. The drum winds in belt on the
**tension side** (drum → B → trolley) and pays out belt on the
**slackening side** (trolley → C → A → drum). A UAV rides on the trolley,
driven through a cradle spring/buffer that can only push. Drum torque has a
softening S-curve onset, holds, then reverses to brake the trolley; the UAV
separates when the buffer force falls to zero and flies free.

The track is long enough to accelerate a 45 kg UAV to 35 m/s and decelerate
the trolley to zero in 6.5 m of total travel. Track elevation is a variable
up to 20° nose-up, which is the worst case and the baseline default.

## Model

Three longitudinal degrees of freedom, integrated with a fixed-step RK4
(default 20 µs):

| DOF | Equation of motion |
|-----|--------------------|
| Trolley `x_t` | `m_t ẍ_t = T1 − T2 − F_buf − F_roll − m_t g sin(α)` |
| UAV `x_u` | `m_u ẍ_u = F_buf − F_drag − m_u g sin(α)` |
| Drum `θ` | `I_eff θ̈ = T(t) − r_d (T1 − T2) − c θ̇` |

**Belt segments** are tension-only spring/dampers whose stiffness varies with
the trolley position (`s_d = r_d θ` is belt wound in at the drum):

```
T1 = max(0,  T_pre + EA/L1(x) · (s_d − x) + c1 · (ṡ_d − ẋ))    L1(x) = L1₀ − x
T2 = max(0,  T_pre + EA/L2(x) · (x − s_d) + c2 · (ẋ − ṡ_d))    L2(x) = L2₀ + x
```

so the slackening side drops to zero tension during launch (only the tension
side drives), and re-tensions during braking to become the retarding side —
the peak `T2` transient at the stop is typically the trolley's worst load.

**Cradle buffer** is a push-only contact: `F_buf = max(0, k_c δ + c_c δ̇)`
for compression `δ = x_t − x_u > 0`, else zero. The UAV is logged as
separated once it travels `sep_clearance` forward relative to the trolley.

**Drive torque** ramps `0 → T_max` along a quintic smoothstep over `t_rise`
(the jerk/onset knob), holds, then ramps to `−T_brake` over `t_brake_rise`
when the trolley reaches `v_target` or `x_release`. After the trolley stops,
a viscous drum lock holds the system.

Also modelled: rolling resistance (UAV weight on the trolley until
separation), UAV aero drag, belt mass (as reflected drum inertia), belt
material damping, optional holdback force, track elevation.

### Assumptions / limitations

- Longitudinal dynamics only — no pitch of the trolley/UAV, no track
  vertical compliance, no belt transverse vibration.
- Segment pre-tension is treated as a uniform-strain baseline; elongation
  released when a side goes slack is not migrated to the other side
  (second-order for these stiffnesses).
- No belt slip at the drum (wrap friction assumed sufficient) and no
  belt-to-pulley losses beyond the lumped damping terms.
- The UAV is not aerodynamically lifted off the cradle; separation is purely
  longitudinal.

## Usage

Requires Python 3.10+; plotting needs `matplotlib` (simulation itself is
pure standard library).

```bash
# Tuned baseline: finds T_max to hit 35 m/s at x_release and T_brake to
# stop within the track, then reports peaks and FEA load cases
python3 launcher_sim.py run --tune --plot figures/baseline.png

# Vary anything without retuning (see `params` for all names)
python3 launcher_sim.py run --set pretension=4000 --set t_rise=0.05 \
    --set k_cradle=5e5 --set m_trolley=25 --set track_angle_deg=20

# Parameter sweeps (re-tunes the torques for each value with --tune)
python3 launcher_sim.py sweep --param pretension --values 500,2000,4000,8000 --tune
python3 launcher_sim.py sweep --param t_rise --values 0.04,0.08,0.12,0.20 --tune

# Export a time history for post-processing
python3 launcher_sim.py run --tune --csv history.csv

# List all parameters and defaults
python3 launcher_sim.py params

# Sanity tests
python3 test_launcher_sim.py
```

From Python:

```python
from launcher_sim import Params, auto_tune, simulate

p = auto_tune(Params(pretension=3000, t_rise=0.08, k_cradle=4e5))
r = simulate(p)
print(r.summary())
print(r.cases_table())      # inertia-relief load cases for FEA
```

## Baseline results (20° elevation, defaults, tuned)

`T_max ≈ 1074 N·m`, `T_brake ≈ 1309 N·m`, trolley reaches 35 m/s at 4.5 m,
UAV separates at ≈ 37.6 m/s, trolley stops at 6.36 m of the 6.5 m track.

| Load case | a_trolley | a_UAV | F_buffer | T1 | T2 |
|---|---|---|---|---|---|
| Peak trolley accel (launch) | 16.5 g | 18.7 g | 8.39 kN | 11.4 kN | 0 |
| Peak UAV accel / buffer force | 15.8 g | 18.9 g | 8.50 kN | 11.4 kN | 0 |
| Peak trolley decel (brake) | −95.6 g | −0.4 g | 0 | 0 | 16.8 kN |

The braking transient dominates the trolley structure (belt slack-side
re-tension bounce), while the launch phase dominates the UAV and
cradle-spring loads. Sweep trends from the tuned examples above: halving
`t_rise` to 40 ms raises the UAV peak from ~19 g to ~26 g and the buffer
force to ~11.6 kN; raising pre-tension to 8 kN keeps the slackening side
engaged longer and cuts the UAV peak to ~14.5 g.

Note the UAV overshoots `v_target` by ~7 % at separation because the
compressed cradle spring pays out its stored energy as the trolley brakes —
set `v_target` slightly low if the release speed must be exactly 35 m/s.

## Using the output for FEA

`SimResult.cases_table()` lists the critical instants with the complete,
self-consistent interface force set (belt tensions at the trolley clamps,
buffer force, both body accelerations). For an inertia-relief solution,
apply the interface forces at their attachment points and the corresponding
body acceleration as the balancing inertial field — each row is one
equilibrium load case.
