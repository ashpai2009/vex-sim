# Drive response calibration (Step 3)

Step 3 of the [quality plan](QUALITY_13_STEPS.md): motor response, acceleration,
braking and steering. This page audits the drive model, lists every parameter
that shapes it, and gives the exact commands a team runs after recording real
traces with the [driver evaluation](DRIVER_EVALUATION.md) logger. **No real run
has been fitted yet.** Everything below was checked on synthetic runs with known
parameters, which tests the software, not the simulator's agreement with a robot.

## 1. The drive chain, from command to motion

| Stage | Where | What happens | Fixed / configurable |
| --- | --- | --- | --- |
| Controller sticks | `src/driver.cpp` | Deadband, power curve (`movement_curve`, `rotation_curve`: `deadband`, `exponent`, `minimum_output`), `input_scale`, optional heading hold → `forward`/`turn` | Profile `controls`; not part of the drivetrain fit (stick feel is fitted later on the team's own `opcontrol()` runs) |
| Direct voltage | `drive-trace left=/right=`, PROS `move_voltage` (mV / 12000), `move` (/127) | Bypasses the stick curve; one effort per wheel in [−1, 1] | — |
| PROS velocity and hold | `tools/pros-runtime.cpp` | `move_velocity` and `MOTOR_BRAKE_HOLD` run provisional loops (`velocity_gain` 2, hold full scale 30°), not a measured V5 controller | Fixed constants; not exercised by the standard maneuvers |
| Mixing | `mix_drive` | Each axis is scaled by the best wheel lever so a full single-axis command reaches full output; saturation divides by the largest | Geometry from `wheels` |
| Control latch | `Simulation::step` | Efforts are latched every `control_period_s` (10 ms) and multiplied by `supply_voltage_v` (12 V) and the wiring sign | Standard: fixed |
| **Command delay** | `Simulation::step` | New: motors act on the command from `command_delay_s` ago, in whole 2 ms physics steps | `drive_response.command_delay_s` |
| Motor law | `motor_torque` | τ = clamp(stall · (V / V_nom − ω_m / ω_free), ±max); wheel torque = (τ·η − loss) · n · G − b · ω_w | See the table below |
| Brake | same | Zero volts with the windings shorted: the back-EMF term alone, scaled by `brake_scale` | `drive_response.brake_scale` |
| Coast | same | Windings open: only losses (`friction_torque_nm`, `viscous_drag_nm_per_rad_s`, bearing drag) | `drive_response` |
| Drivetrain inertia | `src/model.cpp` | Wheel joint armature = reflected rotor inertia (standard: 5×10⁻⁴ kg m² at 600 rpm × (600/cartridge × ratio)² × motors) + wheel axial inertia (0.6 m r²); coupled wheels share one train | Standard: derived; detailed: profile |
| Tyre and tile | `Simulation` contact loop | Drive slip (`drive_friction` 0.9, `slip_speed_m_s` 0.12), omni roller friction (0.035 at 0.06 m/s), friction ellipse, rolling resistance 0.012 × load (at the hub since Step 4) | **Step 4** ([contact calibration](CONTACT_CALIBRATION.md)); not fitted here |
| Chassis | `src/model.cpp` | Mass, box inertia or `chassis_inertia_kg_m2`, COM offset; yaw inertia × `yaw_inertia_scale` at runtime | Profile and `drive_response` |
| Steering | physics | A tank turns from differential side force; omni rollers scrub at every wheel ahead of or behind the turning centre | Scrub is Step 4 |
| Telemetry | `apps/simulator/headless.cpp` | Encoder = wheel angle × ratio (cartridge-output degrees, as PROS reports); IMU model; current is **modeled** (2.5 A × load fraction), not fitted | — |

## 2. Parameters, and what would identify each

"Fixed" means a shared constant under `physics: standard`; "detailed" profiles
may set it. The `drive_response` block is new and optional under both modes.

| Parameter | Unit | Today (standard) | Bounds | Identified by (real data) |
| --- | --- | --- | --- | --- |
| `torque_scale` | — | 1 (stall 2.1 N m × 100 / rpm) | 0.3–1.5 | Straight-run acceleration from rest; needs **measured mass and rolling radius** (it fits torque per effective mass) |
| `free_speed_scale` | — | 1 (cartridge rpm) | 0.7–1.15 | Steady encoder speed at 25/50/75/100 %, at the measured motor voltage |
| `friction_torque_nm` | N m per motor, cartridge output | 0 | 0–0.15 | Speed offset at low voltage (threshold), coast deceleration at low speed |
| `viscous_drag_nm_per_rad_s` | N m s/rad per motor | 0 | 0–0.01 | Speed-dependent loss: coast shape, steady speed across voltages |
| `brake_scale` | — | 1 | 0–3 | Brake-stop deceleration and stop time |
| `command_delay_s` | s, whole 2 ms steps | 0 | 0–0.1 | Lag from the command step to encoder motion; 100 Hz traces resolve it to about ±5 ms |
| `side_balance` | — (left × (1 + b), right × (1 − b)) | 0 | −0.2–0.2, tank only | Left/right speed difference and heading drift on straight runs |
| `yaw_inertia_scale` | — | 1 (box or `chassis_inertia_kg_m2`) | 0.5–3 | Point-turn yaw acceleration from the IMU; **confounded with turn scrub (Step 4)** unless yaw inertia is measured directly |
| `efficiency` | — | 0.85 fixed | — | Not separately identifiable from `torque_scale` |
| `bearing_drag_nm_per_rad_s` | N m s/rad per wheel | 0.001 fixed | — | Absorbed by `viscous_drag_nm_per_rad_s` |
| `supply_voltage_v`, `nominal_voltage_v` | V | 12 fixed | — | Replaced, per run, by the measured motor voltage in the fit |
| `max_torque_nm` | N m | = stall | — | Scales with `torque_scale`; a separate current limit is not modeled |
| `mass_kg`, wheel radius, track, reflected inertia | — | profile | — | **Step 2 measurements**, never fitted from drive traces |
| Grip, roller friction, rolling resistance | — | fixed | — | **Step 4**, with tracked pose |

Every default leaves the drive law bit-identical to the law before this block
existed (`tests/physics_tests.cpp` compares against an independent copy, and the
tank's traces were compared byte for byte). All values act at runtime, so a
calibration never changes the generated MJCF or the compiled-model cache, and the
physics step stays 500 Hz. The block needs `source`, a sentence saying where the
values came from, so nobody can tune it quietly; the fitter writes one.

## 3. Model limitations found by the audit

- **Linear motor law.** Real V5 motors limit current (2.5 A), derate with
  temperature and are not exactly linear near stall. One `torque_scale` absorbs
  this on average; record motor temperature so a hot-motor run can be excluded.
- **Brake is short-circuit braking clamped at the motor's torque limit.** Doubling
  `brake_scale` only shortened a 1.4 m/s stop on the example robot from 0.31 to
  0.24 m because the clamp, not the back-EMF, sets the early deceleration.
- **Coast has almost no loss** until `friction_torque_nm` or
  `viscous_drag_nm_per_rad_s` is fitted (the baseline coasts 1.67 m in 1.5 s).
- **No true static friction.** Coulomb friction is smoothed below 2 rad/s at the
  motor, so the model cannot hold the robot on a slope, and a low-voltage
  threshold appears as a speed offset rather than a hard dead zone.
- **Battery sag inside a run is not simulated.** The fit replays each step at
  the median voltage the motors reported in its second half; sag during the
  start transient is absorbed into `torque_scale`.
- **All motors on a side share one law.** Mixed 11 W / 5.5 W drives (the tank's
  CAD, see the [hardware audit](TANK_HARDWARE_AUDIT.md)) cannot be represented yet.
- **Yaw inertia and turn scrub are confounded.** Fit `yaw_inertia_scale` only
  after Step 4 fixes roller friction, or measure yaw inertia directly (below).
- **Current is not fitted.** The simulator's current column is a modeled
  load fraction; there is no current law to fit until one is added.
- **Simulator trace quirks.** `drive-trace` writes `cmd_*` as the voltage the
  motors received, so it lags by `command_delay_s`; `metrics()` now takes a run's
  direction from the whole drive step (it used the first row, which made a
  delayed reverse run look forward). A profile with no IMU writes IMU columns as
  0, so the fitter takes simulated yaw from true heading.

## 4. The workflow

After collecting real runs with `drive_logger.cpp` and filling in a
`vexsim-driver-runs/1` manifest (see [driver evaluation](DRIVER_EVALUATION.md)):

```sh
# 0. Fix the split before anyone looks at a comparison (repetition 3 and every arc held out).
python3 tools/driver-eval.py split real/runs.json

# 1. Fit drive_response on the fit runs only. Writes a patch and a report; never the profile.
python3 tools/driver-eval.py fit real/runs.json robots/local/1516X-tank/robot.json build/step3-fit

# 2. Read build/step3-fit/fit-report.md: values, 1-sigma, bounds, correlations, which
#    parameters the data could not identify, and the per-run fit errors.

# 3. Judge the patch on the held-out runs only, against the agreed tolerances.
python3 tools/driver-eval.py validate real/runs.json robots/local/1516X-tank/robot.json \
    build/step3-fit/drive-response-patch.json build/step3-validate --tolerances agreed-tolerances.json

# 4. Only if validation passes on tracked pose: copy the patch's drive_response block
#    into the profile (for the tank, into robots/local/1516X-tank/build_tank.py, then rebuild).
```

Options: `fit --params torque_scale,free_speed_scale` fits a subset;
`--jobs N` sets parallel simulators (default 8); `--iterations` caps the
Levenberg–Marquardt passes. A fit of all eight parameters on 10 fit runs takes
about a minute on an 8-core Mac.

**What `fit` does.** Each fit run is replayed through the real simulator
(`vex-sim-headless drive-trace`) with every step at the voltage its motors
reported (`left_voltage_v`/`right_voltage_v`), or, if absent, the command capped
at the measured `battery_v`, or, failing both, the command (and the report says
which). Residuals are the left/right encoder speeds and the IMU yaw rate, as
fractions of free speed, sampled every 20 ms from 0.1 s before the drive onset to
the end of the stop. Tracked pose is never read. Levenberg–Marquardt runs in
parameters normalized to their bounds; the delay is rounded to whole physics
steps and polished over its neighbours. Then:

- a parameter that a full-range change moves by less than 0.2 % of free speed is
  **not identifiable** and is kept at its current value;
- if two parameters correlate above 0.95, the less certain one is **ambiguous**
  and kept at its current value, and the rest are refitted;
- a parameter whose 1σ exceeds 15 % of its range is **poorly determined** and
  kept at its current value;
- a fitted value at a bound (other than a natural zero) is proposed but flagged:
  the model may lack physics, or the data disagree.

σ assumes residuals correlated over 0.2 s and is approximate; the delay's σ is
floored at 5 ms, half the trace interval. If the profile marks its mass or wheel
radius provisional, the report says `torque_scale` and `yaw_inertia_scale` must
be refitted once Step 2 measures them.

**Outputs** (in the output directory only): `drive-response-patch.json`
(`vexsim-drive-response-patch/1`: the proposed `drive_response`, the profile's
SHA-256, fit run ids, the SHA-256 of every fitted trace, the excluded held-out
ids), `fit-report.md` and `fit-report.json`. Candidate profiles are written as
`.driver-fit-*.json` beside the original, so relative mesh paths resolve, and
deleted after each batch.

**Holdout protection.** `fit` refuses a run set with an unassigned run, a run
marked fit that the fixed rule holds out (repetition 3, or any arc), or a fit run
whose trace or pose file is, by path or by content, a held-out file. Held-out
files are hashed for that check but never parsed (the tests assert which files
were parsed). `validate` refuses a patch whose fit runs include a held-out run,
whose fitted traces include a held-out trace's content, or whose profile changed
since the fit (`--allow-profile-change` overrides only the last).

**What `validate` does.** It applies the patch to the profile in a temporary copy,
replays each held-out run at its measured voltage, and judges it with the same
metrics, tolerances and verdict rule as `compare` (`verdict_of`). It does the same
for the current profile, so the improvement is visible. A held-out run without
tracked pose is dead-reckoned from encoders and IMU, and the best verdict is
`INDICATIVE ONLY`; only tracked held-out runs can `PASS`. Synthetic run sets are
prefixed `SYNTHETIC (software check, not evidence about a robot)`.

**Dry run.** `python3 tools/driver-eval.py synth TRUTH_PROFILE OUT_DIR` makes a
synthetic run set from a profile whose `drive_response` holds known values
(encoder noise 0.2°, IMU noise 0.05°, batteries 12.6/11.7/12.2 V by repetition;
`--no-pose` blanks pose like an untracked run). The truth goes to `truth.json`,
which `fit` never reads.

## 5. Software checks (CTest `driver-fit`, `physics`)

- From defaults, the fit recovers all eight deliberately changed values
  (torque 0.8, free speed 0.92, friction 0.03 N m, viscous 0, brake 1.6, delay
  12 ms, side balance 0.04, yaw inertia 1.4) on noisy synthetic runs, within
  3 %, 1 %, 0.004 N m, 0.0005, 0.1, 4 ms, 0.005 and 0.1.
- The patch passes the held-out synthetic runs; the uncalibrated profile fails
  them; untracked held-out runs can only be indicative.
- Straight runs alone report yaw inertia as not identifiable and keep it out of
  the patch; collinear and dead Jacobian columns are flagged.
- Every leakage case above is refused; the active profile is byte-for-byte
  unchanged and no temporary profile is left behind.
- Bounds in the fitter equal those in `src/config.cpp`; the simulator refuses an
  unknown key, a value given as text, a missing source, out-of-range values, a
  delay in milliseconds or off the 2 ms grid, and `side_balance` on an X-drive.
- Coast and brake: brake stops sooner than coast; a larger `brake_scale` stops
  sooner and leaves coast unchanged; friction shortens the coast; delay holds
  the motors at zero for exactly its steps and refills on reset.

## 6. What remains unidentifiable from drive traces alone

- `torque_scale` versus mass and reflected inertia: acceleration fixes their
  ratio. Mass must be weighed (Step 2).
- `yaw_inertia_scale` versus turn scrub (roller friction, Step 4): measure yaw
  inertia directly or fit scrub first.
- Drivetrain friction versus tile rolling resistance: both decelerate a coasting
  robot. Free-spin runs on a stand separate them (see the
  [measurement checklist](TEAM_PHYSICAL_MEASUREMENTS.md)); the fitter does not
  ingest stand runs yet.
- Command delay below about 5 ms at 100 Hz logging.
- The current law, and hold-mode behaviour, which no standard maneuver exercises.
