# Run PROS autonomous source on a virtual robot

`./sim pros-run --headless robots/YOUR_ROBOT/robot.json path/to/your/PROS-project`
compiles the original PROS project source for macOS and calls its
`initialize()` and `autonomous()` functions. Omit `--headless` for the simulator
window. A project folder must contain `project.pros`; the builder gathers C++ sources
under `src/` and `lib/` plus headers under `include/` and nested library
include folders. Bundled ARM PROS SDK headers are replaced only in a temporary
copy, leaving the team repository intact. You can instead pass
individual `.cpp` files and `-I/path/to/include` flags. For a public GitHub repository, first run `./sim code-audit GITHUB_URL DIR`
and pass `DIR/source` as the project folder. The audit pins a commit and saves
the source; build and run is a separate, explicit action. Private teams can
pass a local checkout. The simulator profile must map each used smart motor port to its
wheel or mechanism and give the IMU's port under `sensors.imu`.

## Saved Autons in the simulator window

```sh
./sim save-auton "Match auto" https://github.com/TEAM/REPO   # or a local project folder, or routines/NAME.json
./sim                                                       # Auton Sim -> pick a start -> Saved Autons (or L)
```

`save-auton` records the entry in `robots/<robot>/autons.json` (`--robot` picks
another robot), snapshots a GitHub repository into the Git-ignored
`robots/<robot>/program/` folder, and builds code autons immediately. In the
window, Auton Sim shows a **Saved Autons** button (or press **L** at any time);
clicking an entry runs it. An entry whose source, profile or device layer
changed since its last build is rebuilt first, with the status on screen and
compiler errors shown if it fails. **Every run, including Y to run again,
resets the field and puts the robot back on the start pose chosen in setup.**
Team code advances once per 10 ms control tick inside the physics loop, as in
the headless runner, so a run is independent of frame rate and repeats
exactly; `./build/vex-sim robots/1516X/robot.json --smoke-saved` checks this.

This is a **partial PROS 4 autonomous path**, not full PROS compatibility.
The goal is that a team's unchanged project compiles and runs; every call the
simulator cannot back with simulated state compiles but stops the run with an
error naming the device, rather than returning an invented reading.

| Area | Simulated | Compiles, then stops the run if called |
| --- | --- | --- |
| Motors | `move`, `move_voltage`, `move_velocity`, `brake`, positions and velocity on wheels **and** mapped mechanisms, tare/zero, encoder units, brake modes, `get_voltage`, `get_current_draw` (from the motor law), `get_temperature` (fixed 25 °C: no thermal model) | — |
| IMU | `reset`/`calibrate` (profile `calibrate_s`; reads `PROS_ERR_F` while calibrating, as a real one does), rotation, heading, `set_rotation`/`set_heading`/tare | — |
| RTOS | `pros::Task` (lambda or C function, priorities, `delay_until`, `remove`, `join`, `suspend`/`resume`, notifications, `get_state`), `pros::Mutex`, `millis`, `micros`, `delay` | — |
| Brain screen, controller | `pros::lcd` (the last screen is printed when the run ends), master controller `get_analog`/`get_digital`/`get_digital_new_press`/`is_connected` (live in driver control, neutral in autonomous), `rumble`; `pros::competition` status | partner controller (reports not connected, reads neutral); controller screen `print`/`set_text` are accepted and not shown |
| Sensors | — | `Distance`, `Rotation`, `AIVision`, ADI digital in/out (pneumatics) |

Not declared yet, so a project using them fails to compile with the name in the
error: `pros::MotorGroup` (LemLib and EZ-Template use it), GPS, Optical,
Vision, serial and the C device API beyond `controller_rumble`.

**Tasks are deterministic.** One task runs at a time and the scheduler switches
only where a task blocks: `delay`, `delay_until`, a held `Mutex`, `join` or a
notification wait. Ready tasks run highest priority first, then oldest first,
and all tasks in one 10 ms control frame see the same `millis()`. A removed
task never runs again and is not unwound, like FreeRTOS. Taking a mutex the task
already holds is reported (it would deadlock a V5 Brain). Tasks created by
global constructors start with the first frame, and device reads made before
then return the start state: time 0, encoders tared, IMU at zero. A task that
does not block within two seconds stops the run.

**Competition entry.** The simulator acts as a competition switch that selects
one period per run: `initialize()`, then `autonomous()` or, in driver control,
`opcontrol()` (VEXcode: `usercontrol()`), in the `competition` task, whether
the project declares them `extern "C"` (PROS `main.h`) or as plain C++.
`competition_initialize()` is not called: it runs only while a field
controller holds the robot disabled. `pros::competition::is_autonomous()`
follows the period, `is_connected()` is 1 and `is_disabled()` 0. A run never
switches period; start the program again.

**Driver control.** `./sim pros-drive PROFILE PROJECT` (or **D** on a Saved
Autons entry) runs the original `opcontrol()` through the same virtual motors,
sensors, 100 Hz control loop and 500 Hz physics as autonomous; press **Y** to
start or stop it. Each control tick the program reads the window's controller:

- a V5 Controller (Brain bridge or USB) is passed through unchanged, and its
  dropouts read as disconnected;
- a gamepad maps sticks directly, bumpers to L1/R1, triggers to L2/R2, and
  A/B/X/Y and the D-pad by name;
- the keyboard drives the left stick (forward/strafe) and right X (turn), and
  each mechanism key presses the V5 button the profile binds it to;
- an unfocused window reads neutral. A disconnected controller reads neutral
  on every axis and button, `is_connected()` returns 0, and `opcontrol()` keeps
  running, as on a V5 Brain. The motors do what the code then commands.

`./sim pros-drive --headless SCRIPT PROFILE PROJECT` replays a controller script
(`tests/fixtures/pros_opcontrol.script` shows the format) for repeatable tests;
`tests/pros_driver_tests.py` covers the lifecycle, button edges, dropout and the
refusal of programs without `opcontrol()`. `./build/vex-sim PROFILE
--driver-plugin=build/pros/bridge.dylib --smoke-driver` checks the window path
(needs a display). The 1516X HoloLib `opcontrol()` runs unchanged from a
scripted controller (sticks, R1 lift, B intake, L2 claw homing); that shows the
code runs, not that it drives like the real robot.

**Mechanism encoders.** The simulator reports every profile motor's own encoder
from whatever it drives: wheel × external ratio, lift slide × spool leverage,
claw hinge × reduction, imported joint × its leverage, or roller × direction.
Motors that share a mechanism get the mean of their commands. A motor whose
profile assignment drives nothing measurable reports an unmapped encoder, and
reading it stops the run.

**Reversal.** For a drive wheel, the profile's drive angle is already the
wheel's forward rolling direction ([why](IMPORT_YOUR_ROBOT.md#why-drive-motor-reversal-is-not-copied)),
so a negative drive port in team code is taken as compensation for mirrored
mounting and is not applied a second time. Consequence: the simulator cannot
catch a team whose drive reversal is wrong. For a mechanism, the profile's
`reversed` records real wiring and the code's sign applies, so a lift pair
declared `6` and `-7` against a profile with port 7 reversed pushes together.

A program runs in a child process, so a crash or hang does not freeze the
simulator. Only build and run code you trust: this executes native C++ on your
Mac.

The run path does not parse or translate autonomous algorithms. Source builds
against a host compatibility header; motor output goes through the same wheel
and mechanism physics as manual driving, and simulated sensor frames return to
the team's code. Regressions: `tests/fixtures/pros_basic.cpp` (motors, IMU,
vendored SDK copy), `pros_stop_modes.cpp`, `pros_tasks.cpp` (exact task trace)
and `pros_mechanism.cpp` (two-motor arm encoders, reversal, mechanism hold).
LemLib and EZ-Template have not been tried yet. JAR and RW use the separate
[VEXcode facade](VEXCODE_COMPATIBILITY.md). The long-term contract and acceptance criteria are in
[TEAM_CODE_RUNTIME.md](TEAM_CODE_RUNTIME.md).

## Motor stop modes

PROS and VEXcode share this device behavior. A motor starts in coast. Once a
program commands a port to zero (`move(0)`, `move_voltage(0)`, `brake()`, or
VEXcode `stop()`/`spin` at zero), the port acts in its brake mode until it is
driven again:

- **coast** leaves the motor windings open; the wheel keeps rolling.
- **brake** shorts the windings in the physics motor law, so back-EMF torque
  opposes wheel speed. The driver's B/X brake toggle no longer applies to wheels
  that team code commands.
- **hold** records the motor's encoder position when it stops and drives the
  wheel back to it every 10 ms control tick from the simulated encoder position
  and velocity, on top of the shorted-winding braking.

The hold loop's gain (full voltage at 30 motor degrees of error, damping 0.5 of
free speed) is a **provisional value, not a measurement** of V5 motor firmware.
Applying the brake mode on any zero command is likewise an assumption to check
against a real robot. `tests/fixtures/pros_stop_modes.cpp` is the regression:
after the same 0.4 s drive on the test X-drive, coast rolls about 570 motor
degrees and is still turning at 1 s; brake stops after about 120°; hold returns
to within 0.2°. On a mechanism, hold runs the same loop on the mechanism's
encoder; coast and brake both behave as the simulator's mechanism motor law,
which already brakes through back-EMF at zero volts. The simulator's built-in
lift, claw and imported joints also hold station on their own at an exact
zero command (a driver-practice convenience); team code that runs its own
lift PID may therefore see slightly more holding than a real robot.
`move_velocity` closes a provisional velocity loop on the same encoder.

## 1516X HoloLib run

The 1516X holonomic robot's code, [hololib-omkar](https://github.com/Omk-Anand/hololib-omkar)
at `d553e7a606591b7014afae6d09c96f6e7bad61ef` (HoloLib, liftlib and Eigen),
compiles unchanged and its original `autonomous()` runs to completion on
`robots/1516X/robot.json` in 6.11 s, identically on repeated runs. The owner
confirmed rear-right drive port 17 (the code's `-17`) on 2026-10-01; the
profile used 19 from another branch before that.

The heading errors earlier runs showed (`turnToHeading(60)` ending at 78°,
`moveToPose(..., 75)` ending 40-95° off) were not overshoot. A per-step trace
showed the turn going the wrong way round: 0° to -180°, wrapping, and timing
out at 78°. HoloLib's `main.cpp` sets `thetaOutputScale = -1` ("flip PID turn
output"), which turns toward the target only when the IMU heading increases
counterclockwise, as a face-down V5 IMU reads. The profile now sets
`sensors.imu.mounted_upside_down` (inferred from the code, **not yet confirmed
by the owner**) and the mass to the owner-reported 14.2 lb (6.44 kg). With
both, `autonomous()` finishes in 5.49 s, deterministically:

| Move | End pose (HoloLib odometry, in, deg) |
| --- | --- |
| `moveToPoint(0, 5)` | 0.0, 3.5, 0.1 (inside the 1.5 in early exit) |
| `turnToHeading(60)` | 58.4° after 0.48 s (2.5° early exit) |
| `moveToPoint(11, 9)` | 9.6, 8.7, 71.6 |
| `moveToPose(20, 13, 75)` | 18.8, 12.0, 83.5 (timeout 1.8 s) |
| `moveToPose(5, 5, 75)` | 6.7, 4.7, 73.2 |

This is the code's own closed loop converging; it has **not** been compared
with the real robot's poses yet. Two
profile/code disagreements also need the team's answer: the auton asks the claw
for 120° while the profile's claw travel is 100° (-90 to +10), so the
simulated claw stalls at its stop; and the code's measured lift spool radius is
0.26 in while the profile uses 0.28 in.
