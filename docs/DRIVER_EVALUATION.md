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
| `cmd_left`, `cmd_right` | −1..1 | commanded side voltage as a fraction of 12 V | logger | applied wheel voltage / supply |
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
`include/`, then edit the configuration block: drive ports and reversal (team
statement: left `{1, -2, -3}`, right `{8, 9, -10}`, blue), IMU port (unknown;
`0` disables it), lift ports and lift metres per motor degree. Upload it to its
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
```

`report` and `compare` give, per run: steady speed and yaw rate, time to 50%/90%
of steady response, mean 10–90% acceleration, peak acceleration, drive distance
(signed path length), lateral offset, heading change, stop distance, stop time
(`—` when the robot had not stopped inside the window), stop angle, steady motor
RPM and current, and, against the simulator, position/heading/speed error over
time (RMS, maximum, final and at 0.25/0.5/1/2 s). Each held-out metric shows the
real run-to-run spread for its condition, since an error smaller than that is
not a model error.

The verdict is one of: `NOT VALIDATED` (no held-out runs, or held-out runs
without tracked pose that fail), `INDICATIVE ONLY` (pass on encoder pose),
`PASS`/`FAIL` (tracked held-out runs against the stated tolerances).
