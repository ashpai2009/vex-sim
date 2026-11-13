# Template compatibility: LemLib, EZ-Template, JAR and RW

Step 11 of the [quality plan](QUALITY_13_STEPS.md). The question is whether a team's
configured project for a popular library runs its original autonomous here **without
source edits**, against a robot profile that matches what the project declares. The
answer below is for the public example projects at pinned commits; it is evidence about
the simulator and its facades, never about how a real robot would drive the same code.

Reproduce: `tools/template-compat.py` (clones into `build/compat-src`, builds with
`tools/build-pros-program.py`, runs headless twice, writes
`build/template-compat/report.md`). CTest `template-compat` runs it with `--check`
(LemLib and EZ-Template must compile, run and repeat exactly) and is skipped without
network.

## Matrix (2026-11-09)

| Template (pinned) | Profile matches its declared robot? | Compiles unchanged | Original autonomous | Result in the simulator |
| --- | --- | --- | --- | --- |
| LemLib **v0.5.6** (`3388145`) | Yes: `tests/profiles/compat/lemlib_example.json` (ports, cartridges, 360 rpm, 4 in omnis, 10 in track, IMU, two 2.75 in Rotation tracking wheels as declared; mass, wheel spacing guessed) | Yes | `main.cpp` example: `moveToPose`, `turnToPoint`, `turnToHeading` (forced clockwise), `follow(example.txt)` backwards, with `waitUntil`/`cancelMotion` | Returns at 9.26 s; identical rerun. LemLib's own pose (30.65, 35.65) in, θ 566.8° (206.8° clockwise) vs ground truth (30.88, 35.76) in, 154.6° counter-clockwise = 205.4° clockwise: 0.25 in and 1.4° apart. The example path ends at (18.6, 56.9) in; the backwards `follow` ended at (30.9, 35.8) in |
| EZ-Template **v3.2.2** (`de32291`) | Yes: `tests/profiles/compat/ez_example.json` (ports, 4.125 in wheels, 420 rpm, IMU as declared; blue cartridges, 11 in track, mass guessed) | Yes | `autonomous()` → auton selector page 1, `drive_example` (+24, −12, −12 in) | Returns at 5.5 s; identical rerun. Ends 2.7 in behind its start (expected 0), heading 0.0° |
| JAR-Template `0e8c9ce` | **No.** Its drive `motor_group`s are empty and its ports placeholders; a matching profile cannot exist until a team configures the source | Yes | Default selection | Stops at start: "motor cartridge on port 1 (wheel0) is 200 rpm in code but 600 rpm in the robot profile" against the closest drive-only profile. Not a pass |
| RW-Template `1110923` | **No.** `autonomous()` is hard-wired to `redGoalRush()` for a High Stakes robot: arm (16, 17), intake (18), pistons, optical and distance sensors, threads. The drive-only `rw_template.json` matches its drive (ports 1–6, 450 rpm, 3.17 in, 12.3 in track, IMU 7) only | Yes | `redGoalRush()` | Stops in a global constructor: "motor port 16 is not assigned in this robot profile". With those mechanisms modelled it would next need ADI pistons and distance/optical sensors, which the VEXcode facade rejects. Not a pass |

"Compiles unchanged" means the team's files were not edited. The builder still
emulates parts of the PROS build that differ on a Mac (below); those are simulator
files, documented in [PROS compatibility](PROS_COMPATIBILITY.md).

## What it took

LemLib v0.5.6 initially failed with 55 compiler errors and EZ-Template v3.2.2 with 45.
The causes, all fixed in the simulator rather than in team code:

- **Facade gaps:** `pros::adi::Encoder` (declared; reading stops the run), PROS 4
  `MotorGroup::get_brake_mode_all`/`get_gearing_all`/`get_encoder_units_all` returning
  PROS 4 enum classes, `Imu::get_status`/`ImuStatus`, `Imu::get_accel` and
  `set_data_rate`, `Motor::set_reversed`, `is_over_current`, `set_current_limit`
  (≥ 2.5 A accepted; lower is not modelled and stops the run), `pros::screen`,
  `pros::usd`, `pros::c` colours, PROS 4 `lcd::register_btn*_cb`.
- **Toolchain differences:** GCC's `<bits/stdc++.h>` and newlib's `isnanf`/`infinity`
  (host equivalents); PROS's `common.mk` quote path `include/<dir>/` for
  `src/<dir>/*.cpp` (LemLib's `"pid.hpp"`); PROS 4's kernel `include/liblvgl/` treated
  as SDK; `static/` files linked for `ASSET()`. macOS's linker relocates GNU ld's
  absolute `_binary_..._size` symbol like an address (a 16-byte file read as
  4 414 853 120 bytes in a test), so a forced header defines the PROS-style `ASSET()`
  with end − start instead.
- **Sensors:** `pros::Rotation` is now simulated for ports the profile lists in
  `sensors.rotation`, as ideal tracking wheels integrated from successive ground-truth
  poses (no slip, backlash or quantisation). LemLib's odometry reads them; the signs are
  part of the profile: LemLib 0.5.6 adds `localX · −cos θ` to x, so its horizontal wheel
  must read positive moving **left** (`angle_deg` 180), and the example reverses its
  vertical sensor in code (`Rotation(-11)`), so that wheel reads positive backward
  (`angle_deg` 270). With the horizontal wheel first set to read positive moving right,
  LemLib's pose ended at (19.6, −13.9) in against a ground truth of (37.8, 64.9) in: the
  profile was wrong, not the library.

Regression without network: `tests/pros_compat_tests.py` builds
`tests/fixtures/pros_rotation.cpp` against `lemlib_example.json` and checks a
`static/` asset through a GNU-ld-style `ASSET()` header, an `include/<dir>/` quoted
header, `<bits/stdc++.h>`, `MotorGroup::get_gearing_all`, `Imu::get_status`, forward
acceleration, and each tracking wheel's arc against the IMU's turned angle (within
10–15 %).

## Earlier configured runs (not unchanged source)

Before this step, configured local copies of JAR and RW were run (see
[VEXcode compatibility](VEXCODE_COMPATIBILITY.md)): JAR's `drive_test()` ended about
6 cm off target; RW's `exampleAuton` settled every move with the field removed and
reversal cleared, but its ground truth ended 0.23 m from the start, and RW odometry
stayed at 0 because `pre_auton` was not yet called. Configuring a template is a source
edit, so those are not entries in the matrix above. The `pre_auton` rerun with a
reviewed RW six-wheel profile is still open (next-work item 1 in `CLAUDE.md`).

## What this does not show

- No real robot ran these routines; a template's demo robot is not a real robot. The
  profiles' masses, wheel spacing and (for EZ) cartridge and track width are guesses.
- The final poses depend on the shared standard-physics friction and motor constants
  ([Robot config](ROBOT_CONFIG.md)); a calibrated team profile would differ.
- LemLib's and EZ's driver-control paths were not exercised here; EZ's SD-card auton
  selection is always "no card", so page 1 runs.
- JAR and RW can only be judged once a team supplies its configured project and a
  matching profile.
