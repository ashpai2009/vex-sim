# Quality plan: 13 steps

Prioritized checklist for moving the simulator from "runs and looks plausible"
to "matches a real robot". Each step lists its status, the evidence behind that
status, the acceptance test that would close it, and the real measurements
still missing. Status words:

- **not started** — no dedicated work or evidence yet.
- **partial** — model behavior exists and has internal regressions, but no
  real-robot comparison.
- **instrumented, awaiting real runs** — recording and comparison tooling
  exists and has a simulator baseline; it cannot pass until the team records
  real data.
- **validated** — held-out real runs pass agreed tolerances. Nothing is here yet.

A simulator test passing is evidence about the model, never about the real
robot. Tolerances below are proposals until the team agrees them.

For the as-built six-wheel tank, the team's field-ready hardware, driving,
mechanism, game-piece and field measurements are in
[Physical measurements](TEAM_PHYSICAL_MEASUREMENTS.md). Use that checklist for
Steps 1–9; the older X-drive measurement values are not tank measurements.

Work is in order; Step 1 is instrumented and waits on real data.

## 1. Measure and validate real-world driver feel

- **Status:** instrumented, awaiting real runs.
- **Evidence:** [DRIVER_EVALUATION.md](DRIVER_EVALUATION.md). `vex-sim-headless
  PROFILE drive-trace` records the documented `vexsim-driver-trace/1` format;
  `tools/driver-eval.py` defines 15 standard maneuvers (straight 25–100%,
  reverse, coast, brake, point turns, arcs, lift down/raised), records them in
  the simulator, splits real runs into fit/held-out by a fixed rule, and reports
  start response, steady speed, distance, heading, stopping and error over time.
  Only tracked, held-out runs can produce a PASS. `tools/driver-eval/drive_logger.cpp`
  runs the same schedule on a V5 robot; it has been built and run only through
  the simulator's PROS facade, where it matches `drive-trace` to under 1 cm RMS.
  `tests/driver_eval_tests.py` (CTest `driver-eval`) checks the recorder, the
  metrics against synthetic first-order traces with known answers, the held-out
  gate and the logger. A simulator baseline for the tank (commit `ab8585b`) is
  recorded; it describes the model only.
- **Acceptance test:** held-out, tracked real runs of all 15 maneuvers
  `PASS` `driver-eval.py compare` with tolerances the team has agreed (the
  defaults in `TOLERANCES` are proposals).
- **Remaining measurements:** the hardware list and runs in "What the team
  must record" in DRIVER_EVALUATION.md: mass, COM, motor identity and ports,
  gearing, rolling radius, track width, front/IMU, lift scale; then ≥3
  repetitions of each maneuver with tracked pose and conditions.
- **Next action:** the team checks the logger's configuration block, records
  one `straight_50_down` run to confirm the file, then the full set. No model
  parameter is to be changed before those runs exist.

## 2. Verify the tank's hardware profile

- **Status:** partial — CAD and team code audited; no built-robot photo or
  measurement yet.
- **Evidence:** [TANK_HARDWARE_AUDIT.md](TANK_HARDWARE_AUDIT.md) (2026-11-06,
  updated 2026-11-07) separates CAD, team statements, team code and profile
  choices for every drive motor and mechanism. `tools/audit-drive-train.py`
  (test `drive-train-audit`) traces the drive from the CAD: 2 × 11 W blue +
  1 × 5.5 W per side, all geared to 450 wheel rpm and all needing one software
  sign. On 2026-11-07 the team's own programs were found (override-1516x
  `db47981`, LemLib; rw_1516X `0fed3f4`). They agree with the CAD on every point
  they state: left `-3,-4,-5`, right `6,7,8` (one sign per side), ports 5 and 6
  at 200 rpm (green; "5.5W" in the RW comments), a 450 rpm drivetrain, which
  the audit tool now checks (`--code-ports PORT:RPM`, `--code-wheel-rpm`). The
  verbal statement (six blue 11 W, `{1,-2,-3}`/`{8,9,-10}`) is superseded: 1 and
  10 are lift ports in that code. Still open: 5.5 W versus 11 W green on ports
  5/6 (same speed, about 17% less drive torque if 5.5 W), fore/aft order of
  3/4 and 7/8, absolute wheel direction and the front. The private profile now
  uses the code's ports (identical simulated motion) and stays six 11 W; the
  on-robot logger no longer defaults to the lift ports. The code also shows the
  claw changed on 2026-10-30 from a motor plus pivot piston (the CAD) to a
  pneumatic claw, and a 5.5 W lift motor on port 13 (2026-11-07); the profile's
  mechanisms are unchanged until the team confirms. Also contradicted or unexplained: carriage travel
  (team: bottom to top; CAD collars stop it at 79 mm), the 42 in claw height
  (the profile reaches 37.6 in; the CAD allows it only at the claw top with
  ≥190 mm of carriage travel), and flex wheels spinning after the jaws stop (the
  CAD has no ratchet). Unknown: mass, COM, loaded rolling radius, front, IMU,
  lift spool and string route, all mechanism ports. The private profile only
  gained notes and five more `provisional` entries; no value was changed and no
  label was removed.
- **Acceptance test:** every `provisional` entry in the tank profile either
  replaced by a recorded built-robot measurement (with date, instrument,
  uncertainty) or explicitly accepted by the team, and
  `tools/audit-drive-train.py --strict` passing against the profile, or its
  remaining CAD contradiction explained by photos of the built robot.
- **Remaining measurements:** Q1–Q18 in the audit. First, the six-item
  checklist at the end of the audit: front marked, Brain device list, a photo
  of each drive motor, both gear trains, a wheels-off-floor sign check per port,
  and which program is on the Brain. Then three mass readings and the named
  42 in claw point.
- **Next action:** the team collects that checklist. If ports 5/6 are 5.5 W,
  the drive model needs mixed 11 W/5.5 W support (per-motor torque and gearing),
  which the validator currently refuses; that also lets the LemLib program,
  which declares 5/6 green, run against the profile.

## 3. Calibrate motor response, acceleration, braking and steering

- **Status:** not started. Motors use the linear V5 law with `standard`
  physics constants; nothing fitted.
- **Acceptance test:** fitted on Step 1 fit runs only; held-out Step 1 runs
  pass tolerances.
- **Remaining measurements:** Step 1 data (voltage/current/RPM traces), battery
  voltage per run.

## 4. Calibrate wheel–tile grip, omni slip, turning scrub and wall pressure

- **Status:** not started. Friction and omni roller constants are shared
  estimates; standard physics showed the HoloLib pose moved under 0.5 in/3° for
  large friction changes, which says the routine is insensitive, not that the
  values are right.
- **Acceptance test:** pull-force and turn-scrub measurements reproduced; held-out
  point turns and arcs within tolerance; wall push force within tolerance.
- **Remaining measurements:** spring-scale pull with wheels locked and free, point
  turn current at steady yaw rate, wall-push current/force.

## 5. Validate impacts, wheel lift and freedom from artificial launching

- **Status:** partial. Toggle wall regression bounds chassis rise to 40 mm and
  planar speed to 1.5 m/s; peak tilt/height are printed by `controller` mode.
- **Acceptance test:** video of real wall hits, Goal bumps and piece pile
  crossings at known speeds; simulator tilt, rise and rebound within tolerance;
  no step-to-step energy gain in any contact scenario.
- **Remaining measurements:** high-frame-rate video of impacts with known speed.

## 6. Make the imported tank claw reliably handle Pins, Cups and nested pairs

- **Status:** partial. Tank claw, jaws, ratchet and pivot move through profile
  bindings (`tests/claw_ratchet_tests.cpp`); pick-up, carry, release and score
  success rates on the tank are not measured.
- **Acceptance test:** scripted trials of pick-up/carry/release/score for Pin,
  Cup and nested pair, each from several approaches, with a success-rate gate;
  then comparison with real trial success rates.
- **Remaining measurements:** real success rates, flex wheel compression and
  pull-out force, jaw travel.

## 7. Validate lift cascade, 42-inch claw height, carriage clearance and pneumatics

- **Status:** partial. Lift travel and hold exist; 42 in claw height, spool
  diameter, third-slider drive and piston force are unconfirmed.
- **Acceptance test:** measured lift endpoints, loaded speed and piston stroke
  time reproduced; carriage clears chassis through full travel.
- **Remaining measurements:** lift height at each stage endpoint, spool diameter,
  loaded raise time, piston stroke time and pressure.

## 8. Calibrate Pin/Cup tipping, rolling, bouncing, nesting, stacking and release

- **Status:** partial. Modeled tip angle, nesting depths and stack heights have
  regressions; masses and friction are estimates (`MEASUREMENT_PROTOCOL.md`).
- **Acceptance test:** tilt-board, drop, roll and nesting measurements reproduced.
- **Remaining measurements:** see "Pins, Cups, stacks and loaders" in
  `MEASUREMENT_PROTOCOL.md`.

## 9. Audit collision shapes so visible contact matches physical contact

- **Status:** partial. Render meshes and collision proxies are separate; finer
  fitting exists for contact-critical parts; no complete audit of the tank.
- **Acceptance test:** per-body report of proxy-versus-mesh gap at every contact
  surface used in Steps 5–8, all within an agreed margin.
- **Remaining measurements:** none real; this is a model audit.

## 10. Make text-based autonomous code practical inside the UI

- **Status:** partial. Saved Autons build per file with cached rebuilds and show
  first compiler errors; there is no in-UI editor or run trace view.
- **Acceptance test:** edit, build, see errors at file:line, run and inspect an
  execution trace without leaving the window.
- **Remaining measurements:** none real.

## 11. Prove compatibility with configured LemLib, EZ-Template, JAR and RW projects

- **Status:** partial. HoloLib runs unchanged; JAR `drive_test()` ran 6 cm off;
  RW configured `exampleAuton` not yet rerun after the `pre_auton` fix; LemLib
  and EZ-Template untried.
- **Acceptance test:** each configured project's original autonomous runs
  end-to-end against a matching profile with no source edits.
- **Remaining measurements:** for accuracy (not compatibility), real-robot runs
  of the same routines.

## 12. Improve UI clarity, camera framing, visual quality and measured latency/FPS

- **Status:** partial. Offscreen frame-time samples exist; visible-window FPS and
  controller-to-photon latency are unmeasured.
- **Acceptance test:** measured visible-window FPS and input-to-display latency
  on the target Mac within agreed budgets; physics clock unchanged at 500 Hz.
- **Remaining measurements:** high-speed video latency test.

## 13. Complete official rules and prove another team can import without engine edits

- **Status:** partial. Override field and scoring exist; another team has not
  imported CAD, mates, controls and code end-to-end.
- **Acceptance test:** an outside team imports and drives its robot and runs its
  code with no edits to `src/`, `apps/` or `include/`.
- **Remaining measurements:** a second team's trial.
