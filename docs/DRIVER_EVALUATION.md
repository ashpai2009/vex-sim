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
Heading is degrees counter-clockwise, unwrapped (a full point turn reads 360).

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
