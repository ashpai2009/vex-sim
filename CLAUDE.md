# Claude handoff — VEX Sim

Native C++20/MuJoCo VEX V5 simulator for macOS. The aim is a reusable robot simulator: a team imports CAD and a reviewed robot profile, then drives or tests its own code. Physics and imported mechanisms remain provisional until checked against real robot measurements. Read `docs/IMPORT_YOUR_ROBOT.md`, `docs/TEAM_CODE_RUNTIME.md`, and `docs/VALIDATION_LEDGER.md` for the current contracts; `plan.md` contains historical notes and may be stale.

## Build and work safely

```sh
./sim build
./sim test
./sim example                 # works without the private 1516X CAD
./sim studio                  # robot import UI
```

`./sim` normally opens the 1516X robot when its private assets are installed. Its launcher bootstraps pinned dependencies. Keep CAD and generated assets out of Git. Before changing files, inspect `git status` and the current source: other agents may be editing this shared tree. Do not stage, revert, or commit their work. The owner currently wants work left uncommitted: do not commit or push unless asked. Run the relevant tests after each subtask.

Core boundaries: `src/config.cpp` validates profiles; `src/model.cpp` emits MJCF; `src/simulation.cpp` owns physical state; `apps/simulator/` handles the GUI and headless clients. Render meshes are separate from collision proxies. The physics clock is fixed at 500 Hz; rendering or latency work must not vary that timestep. Keep profile port, gearing, reversal, inertia, joint, and sensor mappings explicit and validated. Never present guessed parameters or a source file that merely compiled as measured robot accuracy.

## Team-code status

```sh
./sim code-audit GITHUB_URL DIR           # saves a pinned source snapshot; does not execute it
./sim pros-run --headless PROFILE PROJECT # original PROS autonomous source
./sim vex-run --headless PROFILE PROJECT  # original VEXcode autonomous source
./sim code-run --headless PROFILE ADAPTER.cpp # native adapter for unsupported libraries
./sim save-auton NAME SOURCE                  # add to the window's Saved Autons list (robots/<robot>/autons.json)
```

The PROS and VEXcode paths compile team source in a cached host mirror (`PROGRAM.cache/`, never the team checkout) and run `autonomous()` against virtual motors/encoders/IMU in a timed child process. They support only a subset of each SDK; see `docs/PROS_COMPATIBILITY.md` and `docs/VEXCODE_COMPATIBILITY.md`. Source execution is explicit and runs native C++ on the Mac, so use trusted code. A successful compile, repo audit, or built-in routine is **not** proof that a team's original autonomous works.

Current evidence: small PROS and VEXcode fixtures run deterministically through physics. Wheel coast/brake/hold act through the motor law and a provisional encoder hold loop. The PROS layer now has deterministic cooperative tasks/mutexes, per-motor mechanism encoders from the simulator (ABI 4 `motors`), IMU calibration, lcd and motor diagnostics; regressions are `tests/fixtures/pros_{basic,stop_modes,tasks,mechanism}.cpp`. The 1516X holonomic code (github.com/Omk-Anand/hololib-omkar `d553e7a`, HoloLib + liftlib) compiles unchanged and its `autonomous()` completes deterministically; its "overshoot" was the turn going the wrong way round, because the code's `thetaOutputScale = -1` assumes a face-down IMU; with `sensors.imu.mounted_upside_down` (inferred, unconfirmed) and the owner's 14.2 lb mass, every move converges near its target (final 6.7, 4.7 in, 73° vs 5, 5, 75°). Not yet compared with the real robot. Profiles may now set `"physics": "standard"` (docs/ROBOT_CONFIG.md): shared friction/drag/efficiency constants and inertias derived from cartridge, gearing and size; on 1516X it matches detailed within 0.1 in, and large friction changes moved the HoloLib final pose under 0.5 in/3°. Detailed is still the default; no shipped profile uses standard yet. Under standard, the example robot fails `physics` (expects its guessed 1.5 N m motor) and `tank` (odometry error 16% vs 5% limit) tests; resolve before switching the default. Drive-port reversal in team code is treated as mounting compensation (profile drive angles are already forward), mechanism reversal follows the profile; see `docs/PROS_COMPATIBILITY.md`. Public JAR and RW template source compiles; a configured JAR `drive_test()` ran but returned about 6 cm off target. RW's configured `exampleAuton` (local copy in `/private/tmp/vexsim-rw-configured-20261001`) failed because its ad hoc profile starts on the centre goal, copies RW's drive reversal flags, and its middle-wheel supports rubbed the cascade stage rails (now excluded in `src/model.cpp`, tank regression). With reversal cleared and no field, every move settles before its limit (60 in drive 59.7 in; turns within 0.5 deg), but ground truth ends 0.23 m from start and RW odometry stayed 0 in that earlier run because `pre_auton` was not called (now fixed, not yet rerun); details in docs/VEXCODE_COMPATIBILITY.md. Not calibrated. Saved Autons builds are cached per file (`PROGRAM.cache/`, docs/TEAM_CODE_RUNTIME.md): HoloLib cold ~26-35 s (was 70-92 s), unchanged rerun starts in under 0.2 s, mass-only profile edits recompile nothing. The owner confirmed 1516X rear-right drive port 17 (2026-10-01); the profile now uses it. Open owner questions: the auton's claw `moveTo(120)` exceeds the profile's 100° claw travel, and the code's measured lift spool is 0.26 in versus the profile's 0.28 in. 1516X is now being re-CADed as a 6-omni tank; this HoloLib code is for the old holonomic robot. Neither full JAR/RW default autonomous has passed an original-source physics route.

## 1516X six-wheel tank import (local, not calibrated)

`robots/local/1516X-tank/robot.json` (Git-ignored, private CAD) is built from the new tank STEP by that folder's `build_tank.py`. No Onshape API call is needed. All 642 parts are mapped to 18 bodies (`bodies.json` passes its coverage and multi-pose checks), and the meshes are packed per body. It drives, and R1/R2 lift, B claw pivot piston, L1/L2 jaws with a ratchet on the flex wheels, and Y toggle all work through the profile's bindings. Mechanism ports are `null` until the team assigns them. New profile features for it: `"port": null`, `power_w`/`motor_power_w` 5.5 W motors, `continuous` hinges, `ratchet_from` one-way clutches (regressions in `tests/claw_ratchet_tests.cpp` and `tests/profiles/ratchet_claw.json`), and `vex-sim-headless PROFILE controller SCRIPT`. Facts, CAD defects and the open measurements are in `robots/local/1516X-tank/TANK_REVIEW.md`. Spool diameter, the third slider's drive and the robot's front end are unconfirmed. The team's own programs (`~/Documents/code/Projects/override-1516x`, `RW-Template` = rw_1516X) agree with the CAD drive: left `-3,-4,-5`, right `6,7,8`, ports 5/6 at 200 rpm on the 3:1 step-up; the profile uses those ports, still six 11 W because 5.5 W vs 11 W green on 5/6 is unconfirmed (docs/TANK_HARDWARE_AUDIT.md). No built-robot photo or measurement exists yet.

## Next work, in order

1. Build a reviewed RW 6-wheel tank profile (start pose off the centre goal, no copied drive reversal, measured mass/track) and rerun with the VEXcode runner's new `pre_auton` lifecycle; then explain the 0.23 m out-and-back ground-truth error and judge its PID routes.
2. Compare the 1516X HoloLib auton with the real robot (turn overshoot, final poses) and calibrate mass/inertia/friction from measurements; resolve the claw-travel and spool-radius questions. Then add `pros::MotorGroup`, `opcontrol()` with virtual controller input, and simulated Distance/Rotation sensors, and try LemLib and EZ-Template examples.
3. Complete VEXcode device APIs and competition lifecycle needed by configured JAR/RW; test their original routines end-to-end against matching profiles. Calibrate route errors using measured robot data.
4. Add a clear Studio Build/Run flow with compiler errors and execution trace. Preserve explicit review of CAD joints, motor assignments, and physical parameters before claiming an imported robot is ready to drive.

Relevant implementation: `tools/build-pros-program.py`, `tools/pros-runtime.cpp`, `src/pros_bridge.cpp`, `include/vexsim/pros_compat/`, `include/vexsim/vexcode_compat/`; regression scripts in `tests/pros_compat_tests.py` and `tests/vexcode_compat_tests.py`.
