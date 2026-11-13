# Driver evaluation: real versus simulated tank traces

Step 1 of [the quality plan](QUALITY_13_STEPS.md). The goal is a repeatable way
to drive the real six-wheel tank and the simulator through the same maneuvers,
record both in one format, and report where they differ. Nothing here is
calibrated: until the team records real runs, every number this workflow
produces describes the simulator only.

## Trace format: `vexsim-driver-trace/1`

One CSV per run. The first line is a comment naming the format and source;
the second is the header. Rows are sampled at the control rate (100 Hz in
the simulator; the real logger aims for 100 Hz and records its own time).

```
# vexsim-driver-trace/1 source=sim|real ...free-form key=value conditions...
time_s,segment,stick_left_y,stick_right_x,cmd_left,cmd_right,stop,...
```

Sign convention: every `left_*`/`right_*` value is positive when that side
drives the robot forward, whatever the motor's mounting or port reversal.
`heading_deg` is the direction the robot's front points, in degrees
counter-clockwise from the floor frame's +x axis, unwrapped (a full point turn
reads 360). The floor frame itself can be anything fixed: the comparator moves
each run to its own frame (origin at the drive onset, front along +x).

| Column | Unit | Meaning | Real source | Simulator source |
| --- | --- | --- | --- | --- |
| `time_s` | s | sample time from the run's own clock | `pros::micros()` | simulated time |
| `segment` | — | maneuver phase label (`drive`, `coast`, ...) | logger schedule | script `label=` |
| `stick_left_y`, `stick_right_x` | counts −127..127 | controller sticks (0 for direct voltage) | `get_analog` | script |
| `cmd_left`, `cmd_right` | −1..1 | commanded side voltage as a fraction of 12 V | logger | applied wheel voltage / supply (lags by any `command_delay_s`) |
| `stop` | `coast`/`brake` | zero-voltage behaviour in force | logger | profile toggle or `stop=` |
| `left_voltage_v`, `right_voltage_v` | V | voltage the motor reports | `get_voltage` | applied |
| `left_current_a`, `right_current_a` | A | motor current | `get_current_draw` (measured) | **modeled** linear-law load × 2.5 A |
| `left_rpm`, `right_rpm` | rpm | cartridge-output speed | `get_actual_velocity` | wheel speed × gearing |
| `left_encoder_deg`, `right_encoder_deg` | deg | cartridge-output position | `get_position` (degrees) | simulated encoder |
| `imu_rotation_deg`, `imu_yaw_rate_deg_s` | deg, deg/s | IMU | `get_rotation`, `get_gyro_rate().z` | simulated IMU |
| `x_m`, `y_m`, `heading_deg` | m, deg | robot pose | external tracking (video/marks); blank if none | ground truth |
| `lift_m` | m | lift position | lift encoder × spool, or blank | lift joint |
| `battery_v` | V | battery voltage | `pros::battery::get_voltage` | supply (12 V, constant) |
| `m<port>_voltage_v`, `_current_a`, `_rpm`, `_encoder_deg` | as above | each drive motor | per port | per profile motor (side values; own encoder) |

A real trace may leave pose columns blank and supply pose in a separate file
(see the run manifest below). The comparator then derives pose from encoders
and IMU, and says so, because wheel odometry cannot see slip.

The simulated current is a model output from the same law as the PROS facade's
`get_current_draw`. It is useful for comparing shapes; it is not a measurement.

## Recording a simulator trace

```sh
./build/vex-sim-headless PROFILE drive-trace SCRIPT OUT.csv
```

`SCRIPT` is the controller-script format (`tests/fixtures/pros_opcontrol.script`)
with three additions, only for `drive-trace`:

- `left=PCT right=PCT` — direct side voltage, −100..100 percent of 12 V. This
  bypasses the profile's stick curve, as a test program's `move_voltage` does.
- `stop=coast|brake` — zero-voltage behaviour for a direct segment.
- `label=NAME` — written to the `segment` column.
- A line `start X_M Y_M HEADING_DEG` places the robot first (field metres,
  heading counter-clockwise from +X as in `start_heading_deg`).

Stick and button fields still work, so a segment can hold R1 to raise the
lift while driving. The mode needs a tank profile.

## Standard maneuvers

`python3 tools/driver-eval.py matrix` prints the set; the definition lives in
`maneuvers()` in that tool, and both the simulator scripts and the PROS logger
schedule are generated from it, so the two sides cannot drift apart.

| Key | Steps after a 0.3 s settle | Measures |
| --- | --- | --- |
| `straight_{25,50,75,100}_down` | drive 1.6 s at P% both sides, brake 1.5 s | start response, steady speed, brake stop |
| `reverse_{50,100}_down` | drive 1.6 s at −P%, brake 1.5 s | reverse symmetry |
| `coast_{50,100}_down` | drive 1.0 s, coast 1.5 s | coast-down (distance in a fixed window) |
| `point_turn_{50,100}_down` | left +P%, right −P% for 2.0 s, brake 1.5 s | yaw response, turn scrub, stop angle |
| `arc_{50,100}_down` | left P%, right P/2% for 1.2 s, brake 1.5 s | combined drive and turn, omni side slide |
| `straight_{50,100}_up`, `point_turn_100_up` | lift raised fully first, then as above | effect of a raised COM |

The simulator holds the profile's lift-up button for 2.5 s for `_up` runs; on
the real robot the operator raises the lift before starting the run. Start
poses keep a full-speed run inside a 12 ft field. `sim` warns and marks the run
`near_perimeter` when the robot centre comes within 0.33 m of a wall; such a run
measured the wall, not the drivetrain.

## Recording on the real robot

`tools/driver-eval/drive_logger.cpp` is a standalone PROS 4 program. Copy it
into a project's `src/` and `tools/driver-eval/drive_schedule.hpp` into its
`include/`, then edit the configuration block: drive ports and reversal
(defaults from the team's code, unchecked on the robot: left `{-3, -4, -5}`,
right `{6, 7, 8}`; ports 1 and 10 are the lift there, so never list them as
drive), IMU port (code says 2; `0` disables it), lift ports and lift metres per
motor degree. Ports 5 and 6 are 200 rpm step-up motors in that code, so the
left/right rpm and encoder columns average only the other drive ports
(`SIDE_SPEED_EXCLUDE`); every port still has its own raw columns. Upload it to its
own slot. In driver control, LEFT/RIGHT choose a maneuver, R1/R2 move the lift
between runs, A starts and B aborts. With an SD card each run is written to
`/usd/dt_<key>_r<N>.csv` with the next free repetition number; without one the
run is printed on the PROS terminal and `driver-eval.py extract LOG DIR` splits
it into files. Aborted runs are dropped.

It commands `move_voltage` from the same schedule as the simulator and stops
with `brake()` after setting coast or brake mode. It records what the motors and
IMU report, battery voltage and the per-port values; pose columns are left
blank for external tracking. It has been built and run through the simulator's
PROS facade (`-DVEXSIM_DRIVE_LOGGER_SIM="KEY"` runs one maneuver in
`autonomous()`), where its trace matches `drive-trace` to under 1 cm RMS; it
has **not** yet run on a V5 Brain, so check the first file before recording a
full set. `pros::battery`, `get_gyro_rate` and `pros::usd` are used only in the
real build.

To regenerate the schedule after changing `maneuvers()`:
`python3 tools/driver-eval.py pros-schedule tools/driver-eval/drive_schedule.hpp`
(the test suite fails if they differ).

## Run sets: `vexsim-driver-runs/1`

A JSON manifest beside its traces. Every real run carries its conditions.

```json
{
 "format": "vexsim-driver-runs/1",
 "source": "real",
 "robot": "1516X six-wheel tank",
 "encoder_m_per_deg": 0.000457,
 "conditions": {"date": "2026-11-20", "field": "foam tiles, home field", "operator": "...",
                "tracking": "overhead video 120 fps, tape grid, 1 cm accuracy"},
 "runs": [
  {"id": "straight_50_down_r1", "maneuver": "straight", "input_pct": 50, "lift": "down",
   "repetition": 1, "split": "fit", "trace": "traces/straight_50_down_r1.csv",
   "pose_trace": "pose/straight_50_down_r1.csv", "pose_time_offset_s": -3.218,
   "conditions": {"battery_v_start": 12.6, "battery_v_end": 12.4, "motor_temp_c": 31,
                  "tile_condition": "clean", "payload": "none", "notes": ""}}
 ]
}
```

- `maneuver`, `input_pct`, `lift` match a standard key; the comparator pairs each
  real run with the simulated run of the same key.
- `encoder_m_per_deg` (wheel travel per cartridge-output degree: π × rolling
  diameter / 360 / gear ratio) and `track_width_m` are needed only for
  dead-reckoned pose, and should be measured, not taken from the profile.
- `pose_trace` (optional) is `time_s,x_m,y_m,heading_deg` from external
  tracking on its own clock; `pose_time_offset_s` is added to its times to put
  them on the trace clock (sync with a visible event such as an LED flash at the
  drive onset). Without tracked pose, pose is dead-reckoned from encoders and
  IMU using `encoder_m_per_deg`, and no verdict better than "indicative only" is
  possible because odometry cannot see slip.
- `split` is `fit` or `holdout`, assigned **before** any comparison by
  `driver-eval.py split RUNS.json`: repetition 3 (every third) of each condition
  and every arc run are held out. Calibration (Step 3/4) may look only at fit
  runs; `compare` judges only held-out runs and labels fit runs "not evidence of
  accuracy".

## Workflow

```sh
# 1. Simulated baseline for the current profile (deterministic; one run per key).
python3 tools/driver-eval.py sim robots/local/1516X-tank/robot.json build/driver-eval/sim
python3 tools/driver-eval.py report build/driver-eval/sim/runs.json

# 2. Real runs: at least three repetitions of every key with the PROS logger,
#    tracked pose, and conditions in a manifest. Then fix the split.
python3 tools/driver-eval.py split real/runs.json

# 3. Compare. Tolerances default to the proposals in TOLERANCES; pass agreed
#    ones with --tolerances FILE.json ({"steady_speed_m_s": {"abs": 0.05, "rel": 0.05}, ...}).
python3 tools/driver-eval.py compare real/runs.json build/driver-eval/sim/runs.json --json report.json

# 4. Step 3: fit drive_response on the fit runs, then judge it on the held-out runs.
python3 tools/driver-eval.py fit real/runs.json PROFILE build/step3-fit
python3 tools/driver-eval.py validate real/runs.json PROFILE build/step3-fit/drive-response-patch.json build/step3-validate
```

`fit` and `validate` are described in [drive response calibration](DRIVE_RESPONSE_CALIBRATION.md).
They replay each run at its measured motor voltage, so the logger's
`left_voltage_v`/`right_voltage_v` and `battery_v` columns matter. In a
simulator trace, `cmd_*` is the voltage the motors received, which lags the
command by `drive_response.command_delay_s` when that is set.

`report` and `compare` give, per run: steady speed and yaw rate, time to 50%/90%
of steady response, mean 10–90% acceleration, peak acceleration, drive distance
(signed path length), lateral offset, heading change, stop distance, stop time
(`—` when the robot had not stopped inside the window), planar stop
displacement (which includes sideways sliding), stop angle, steady motor
RPM and current, and, against the simulator, position/heading/speed error over
time (RMS, maximum, final and at 0.25/0.5/1/2 s). Each held-out metric shows the
real run-to-run spread for its condition, since an error smaller than that is
not a model error.

The verdict is one of: `NOT VALIDATED` (no held-out runs, or held-out runs
without tracked pose that fail), `INDICATIVE ONLY` (pass on encoder pose),
`PASS`/`FAIL` (tracked held-out runs against the stated tolerances).

## Simulator baseline: 1516X six-wheel tank (2026-11-06)

`python3 tools/driver-eval.py sim robots/local/1516X-tank/robot.json DIR`, then
`report`, at simulator commit `ab8585b`. Profile as shipped: `physics:
standard`, mass 5.5 kg (placeholder), six 11 W blue motors on two gear trains
(team statement; CAD disagrees), 36:48 (1.333) to 2.75 in omni wheels at the
catalogue 34.925 mm radius, track 0.2766 m. **This is the model's behaviour
with provisional hardware values, not a prediction of the real robot.** The
run is deterministic; no run reached the perimeter margin.

| Run | Steady speed m/s | Steady yaw °/s | t90 s | Accel 10–90 m/s² | Drive dist m | Drive heading ° | Stop dist m | Stop time s | Steady current A |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| straight_25_down | 0.353 | 0.0 | 0.85 | 0.35 | 0.434 | 0.0 | 0.146 | 1.19 | 0.09 |
| straight_50_down | 0.708 | 0.0 | 0.85 | 0.71 | 0.869 | 0.0 | 0.294 | 1.25 | 0.17 |
| straight_75_down | 1.063 | 0.0 | 0.85 | 1.06 | 1.305 | 0.0 | 0.442 | 1.25 | 0.26 |
| straight_100_down | 1.418 | 0.0 | 0.85 | 1.42 | 1.741 | 0.0 | 0.590 | 1.25 | 0.34 |
| reverse_50_down | −0.708 | 0.0 | 0.85 | 0.71 | −0.869 | 0.0 | −0.294 | 1.25 | 0.17 |
| reverse_100_down | −1.418 | 0.0 | 0.85 | 1.42 | −1.741 | 0.0 | −0.590 | 1.25 | 0.34 |
| coast_50_down | 0.644* | 0.0 | 0.65* | 0.86 | 0.451 | 0.0 | 0.832 | not stopped in 1.5 s | 0.27 |
| coast_100_down | 1.289* | 0.0 | 0.65* | 1.72 | 0.902 | 0.0 | 1.666 | not stopped in 1.5 s | 0.53 |
| point_turn_50_down | 0.02 | −282.8 | 0.95 | — | 0.024 | −447.6 | (−111.8°) | 1.10 | 0.18 |
| point_turn_100_down | 0.00 | −581.1 | 0.96 | — | 0.011 | −918.8 | (−242.4°) | 1.18 | 0.36 |
| arc_50_down | 0.494 | −61.1 | 0.71 | 0.60 | 0.435 | −51.9 | 0.198 (−26.4°) | 1.21 | 0.26 |
| arc_100_down | 0.867 | −133.7 | 0.54 | 1.36 | 0.819 | −112.4 | 0.192 (−60.1°) | 0.64 | 0.65 |
| straight_50_up | 0.708 | 0.0 | 0.84 | 0.72 | 0.869 | 0.0 | 0.294 | 1.25 | 0.17 |
| straight_100_up | 1.418 | 0.0 | 0.84 | 1.44 | 1.741 | 0.0 | 0.590 | 1.25 | 0.34 |
| point_turn_100_up | −0.03 | −577.5 | 0.94 | — | −0.036 | −915.4 | (−240.7°) | 1.18 | 0.41 |

\* The coast runs drive only 1.0 s, so their "steady" window is still accelerating.
Stop distance in parentheses is the stop angle for turning runs. `_up` runs hold
lift stage 1 at 0.296 m. Current is the modeled value (left side, per motor).

Step 4 moved rolling resistance to the wheel hub, which lowers these speeds by
1–4 % and shortens stops by 3–12 %; rerun `sim` and `report` for the current model
([contact calibration](CONTACT_CALIBRATION.md), section 5).

What the baseline says about the model, each to be checked against real runs:

- Straight response is a single first-order lag: t90 is 0.85 s at every
  input and speed scales exactly with voltage, because the motor law is linear
  and there is no static friction threshold. Real drivetrains usually show a
  dead zone at low voltage and a faster start.
- Top speed is 1.42 m/s, 86% of the 1.65 m/s free speed of 600 rpm through
  1.333 on 2.75 in wheels; modeled current at full speed is only 0.34 A per
  motor, meaning the model has very little rolling resistance.
- Brake (shorted windings) decays with the same time constant as the start, so
  a stop from 1.4 m/s takes 0.59 m and 1.25 s. Coast barely decelerates
  (1.67 m in 1.5 s from 1.29 m/s). Both are likely much longer than the real
  robot's, which has gear and tile losses the model does not.
- Point turns reach 581°/s at full input with t90 0.96 s.
- On a 100% arc the all-omni chassis slides outward. After the brake it moves
  only 0.19 m forward but 1.78 m in the plane (`stop_displacement_m`), turning
  another 60°: it skids sideways on its rollers. At 50% the same figures are
  0.20 m and 0.23 m. A real all-omni tank also drifts, but a 1.8 m skid is the
  most suspicious number in this baseline and the first thing to check in
  Step 4 (omni lateral grip).
- Raising the lift (stage 1 to 0.296 m) changes speed, acceleration, distance
  and yaw rate by under 1.5% on flat ground; only the modeled point-turn
  current rises, by 16%. The model shows almost no load-transfer effect at
  these accelerations.

## What the team must record before calibration can finish

Hardware (Step 2; each with date, instrument and uncertainty):

1. Total mass with battery and every mechanism fitted, weighed three times.
2. Centre of mass, fore-aft and height, with the lift down and fully raised
   (balance on an edge, or tilt-to-tip angle).
3. For each drive port: motor type (11 W or 5.5 W), cartridge colour, port
   number and whether it is reversed in code, confirmed by running each motor
   alone. This settles CAD 4×11 W + 2×5.5 W versus the team's 6×11 W blue.
4. Gear train tooth counts from motor to wheel (profile assumes 36T→48T).
5. Rolling distance of 10 wheel revolutions on field tiles, each side, which
   gives the loaded rolling radius and `encoder_m_per_deg`.
6. Track width between left and right wheel contact lines.
7. Which end is the front, and the IMU port and whether it is mounted face down.
8. Lift ports, gearing and spool diameter (lift metres per motor degree), and
   the height reached for the `_up` runs.

Runs (Step 1 data):

9. Every one of the 15 standard maneuvers, at least three repetitions each, on
   foam field tiles, recorded with `drive_logger.cpp`.
10. Tracked pose for every run: overhead video at 60 fps or more with a scale
    grid (or equivalent tracking), plus a visible sync event, giving
    `time_s,x_m,y_m,heading_deg` and the time offset to the logger clock.
11. Conditions per run: battery voltage at start and end (same battery and
    charge routine), motor temperature, tile condition, wheel condition,
    operator, date, and any abort or wall contact.
12. Later, for stick feel: the team's own `opcontrol()` drive code (its stick
    curve) and an input-to-motion latency video, so stick runs can be compared
    on top of the voltage runs.

Calibration (Steps 3–4) may use only the fit runs; `split` must be run before
anyone looks at a comparison.
