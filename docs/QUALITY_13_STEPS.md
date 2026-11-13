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

- **Status:** software instrumented, awaiting real runs. Nothing has been
  fitted to a real robot.
- **Evidence:** [DRIVE_RESPONSE_CALIBRATION.md](DRIVE_RESPONSE_CALIBRATION.md)
  audits the drive chain (command → latch → motor law → brake/coast → inertia →
  wheels → steering) and lists every parameter with the measurement that
  identifies it. Profiles gained an optional `drive_response` block (torque and
  free-speed scales, Coulomb and viscous drivetrain loss, brake scale, command
  delay, side balance, yaw inertia scale), bounded, unit-checked and needing a
  stated source; its defaults are bit-identical to the old law. `driver-eval.py
  fit` fits it with the real simulator on **fit runs only**, replaying each run at
  its measured motor voltage, and writes a patch plus a report with values, 1σ,
  bounds, correlations, fit errors and unidentifiable parameters; it never edits
  the profile and refuses any run set or file that could leak held-out data.
  `driver-eval.py validate` judges a patch on held-out runs with the `compare`
  metrics; untracked runs can only be indicative. CTest `driver-fit` recovers
  eight deliberately changed values from noisy synthetic runs and checks every
  leakage refusal; `physics` checks the new law terms, bounds and coast/brake
  behaviour. A bug was fixed on the way: `metrics()` read a run's direction from
  its first drive row, which a command delay makes zero.
- **Acceptance test:** a `fit` on the team's real Step 1 fit runs whose patch
  `validate`s as `PASS` on tracked held-out runs, against tolerances agreed before
  the held-out results are seen; fitted parameters not at a bound; mass and
  rolling radius measured (Step 2) before `torque_scale` is accepted.
- **Remaining measurements:** Step 1 runs with motor voltage, battery voltage,
  encoder, IMU and temperature per run; Step 2 mass and rolling radius; the Step 3
  additions in [Physical measurements](TEAM_PHYSICAL_MEASUREMENTS.md) (stand
  free-spin runs, bifilar yaw inertia, optional high-rate latency).
- **Next action:** after the first real `straight_50_down` files are checked,
  record the full set, run `split`, then `fit` and `validate` as in the
  calibration page. Do not merge a patch whose validation is not `PASS`.

## 4. Calibrate wheel–tile grip, omni slip, turning scrub and wall pressure

- **Status:** software instrumented, awaiting real runs. Every friction value is
  still the same shared guess in every profile.
- **Evidence:** [CONTACT_CALIBRATION.md](CONTACT_CALIBRATION.md) traces the contact
  model (frictionless support spheres plus a custom slip law, one-step load lag,
  emergent load transfer and scrub, soft MuJoCo wall contacts) and lists its shared
  guesses and conflicts. One was a defect and is fixed: rolling resistance was
  applied at the contact patch, where the slip friction cancelled most of it (a
  free pull felt about a fifth; a driven wheel at steady speed none); it now acts at
  the hub (tank top speed −0.9 %, brake stop −3 to −12 %; all tests pass). Profiles
  gained an optional `contact_response` block (drive and roller friction and slip
  speeds, rolling resistance, perimeter wall friction; runtime, bounded, needs a
  source). `vex-sim-headless contact-test` reproduces seven bench tests (locked and
  free pulls forward and sideways, glides, wall push, wall slide, wall bump).
  `tools/contact-eval.py fit` fits fit tests and tracked fit runs only (Step 3 held
  fixed; refuses holdout leakage and a profile mass more than 2 % from the measured
  one), leaves inseparable or poorly determined parameters provisional, and writes a
  patch and report; `validate` judges held-out tests and runs. CTest `contact`
  checks directional grip, omni slip, scrub, coast/brake, sustained wall pressure
  and no energy gain at the wall; `contact-fit` recovers six changed coefficients
  from synthetic tests and checks the guards. The example X-drive's wheels (since
  Step 5 their real treads, not the support spheres) reach the wall first and judder
  under full push; both 1516X profiles push with their bumpers and stay still.
- **Acceptance test:** a `fit` on the team's real bench tests (and tracked Step 1
  runs) whose patch `validate`s on held-out tests within agreed tolerances and on
  tracked held-out point turns and arcs as `PASS`, with Step 3 already validated
  and mass measured.
- **Remaining measurements:** the Step 4 additions in
  [Physical measurements](TEAM_PHYSICAL_MEASUREMENTS.md): locked pulls at two
  speeds, free forward pull and glide, sideways pulls at two speeds and glide, wall
  push with a scale and video, wall slide, a photo of what touches the wall; plus
  Step 1 tracked runs.
- **Next action:** collect the bench tests on the same day as a mass reading; run
  `split`, `fit`, `validate`. Do not merge a patch before Step 3 is validated.

## 5. Validate impacts, wheel lift and freedom from artificial launching

- **Status:** software instrumented, awaiting real footage. No impact has been
  measured; every rebound, rise and tilt is a model output.
- **Evidence:** [IMPACT_VALIDATION.md](IMPACT_VALIDATION.md). `vex-sim-headless
  PROFILE impact wall|goal|toggle|pieces|spawn` reproduces front, rear, side and
  oblique wall hits, low/high/centre Goal bumps (square and glancing), single and
  repeated Toggle pressure, and crossings of lying and standing Pins and Cups, at a
  stated speed, heading, lift height and payload, coasting or driven. It reports
  speed at first contact, rebound, chassis rise, tilt, pitch, roll, wheel lift and
  unloaded time, contact force and impulse, every robot part that touched, any force
  felt before the proxies touched, and an energy ledger (`Simulation::set_energy_ledger`,
  bit-identical trajectories) that separates motor-paid work from what the contact
  handling adds or removes. The audit found and fixed four defects at their cause:
  (1) the contact-filter callback had silently disabled MuJoCo's contype/conaffinity
  test simulator-wide (the 1516X Toggle flexwheels struck the perimeter rigidly);
  (2) wheel support spheres, a full wheel diameter wide, struck walls, Goals and
  pieces with surface no real wheel has (all of a side hit on a bumpered tank, every
  front-wall hit of the example X-drive, a Pin flicked to 2.6× robot speed), now
  floor-only, with a tread cylinder of the wheel's size for everything else; (3) the
  1516X Toggle flexwheel law pushed up to 21 N across 17.8 mm of air (a 4 mm preload
  beyond the swept blade circle), now engaging only inside that circle and never
  returning more than its spring stored; (4) start placement ignored imported
  mechanism proxies (the tank's Toggle arm started 4.4 mm inside the wall and was
  kicked out at 0.09 m/s). Floor contact, driving and the Step 3/4 defaults are
  bit-identical; the changes to wall, Goal, Toggle and piece contacts are tabulated
  in IMPACT_VALIDATION.md section 8. After the fixes no scenario on any profile shows
  unexplained energy gain or launch; plausible rebound (0.02–0.2 m/s) and wheel lift
  (up to 45 mm when the tank's jaws ride the centre Goal's sloped top) are kept, not
  clamped. CTests `impact`, `impact-ledger` and `impact-eval`. `tools/impact-eval.py`
  replays real trials at their measured approach speed and judges both series with one
  metric definition; only tracked, scaled footage at ≥ 120 fps can PASS.
- **Acceptance test:** for the trials in "Added by Step 5" in
  [Physical measurements](TEAM_PHYSICAL_MEASUREMENTS.md), with mass and centre of mass
  measured first (Step 2), `impact-eval.py compare` reports PASS on approach speed,
  rebound, rise, pitch, roll and wheel lift within tolerances agreed before the results
  are seen; and no simulated scenario shows unexplained energy gain or force before
  contact (already true in the model).
- **Remaining measurements:** 240 fps side-view video with a scale of front, rear, side
  and oblique wall hits (coasting and driven, lift down and up, with and without a Pin
  and Cup), Goal bumps, repeated Toggle pressure and piece crossings, ≥ 3 repetitions;
  same-day mass, centre-of-mass and wheel loads with the lift down and up; which part
  meets each target; flex-wheel force versus compression against a Toggle bar.
- **Open model risks:** contact softness (1–5 mm overlap, up to 9 mm on the tank's
  light Toggle arm against a 6 mm blade), restitution set by the shared
  `contact_time_s`, the Toggle law's unmeasured constants and its up-to-15 mm early
  engagement facing a flat side, and the `keep_upright` 1516X X-drive, which cannot
  show tilt or wheel lift.

## 6. Make the imported tank claw reliably handle Pins, Cups and nested pairs

- **Status:** software instrumented, awaiting real trials. The claw works through
  its physical geometry in the simulator; no real pick-up has been measured, and it
  is not known whether the CAD claw is still on the robot.
- **2026-11-11:** Pin scoring (0/30) traced to CAD geometry with claw-free controls: a
  Pin carried 25–44° off vertical (pivot-down axle lean) topples like a free Pin released
  at ≥ 20°; the "blocked by chassis" cases are real chassis material (new
  `blocked_by_detail`); release drag 2–4 mm. No collision or release defect found. Fixed:
  trials called a contact-free fall "dragged_on_release" (`touched_after_release`). Cup
  scoring 0/2/1 unchanged; one near-upright Cup toppling only with the flex wheels spinning
  at release is open and on the measurement checklist ([Claw trials](CLAW_TRIALS.md)).
- **Evidence:** [Claw trials](CLAW_TRIALS.md). `vex-sim-headless PROFILE claw-trial`
  runs pick-up, carry (drive, turn, hard stops, release on the floor), scoring on low,
  high and centre Goals, retrieval from a Goal and two-piece capacity trials for a
  Pin, a Cup and a nested pair, over offset, depth, speed, curved approach, claw pivot,
  grip height, jaw state and whether L2 stays pressed. Each trial reports the failure
  reason, the first part touched and the visible-CAD gap there, and the Step 5
  phantom-contact and launch checks. `tools/claw-trials.py` turns a matrix into
  success-rate tables. Five causes were found and fixed where they arise:
  part-bound claw and jaw proxies that filled the mouth (now fitted to the CAD surface
  in rotated frames, within about 2 mm where they touch a Pin, was 11–18 mm); spinning
  box flex wheels (now CAD-measured `collision_cylinders`); a ratchet that freewheeled
  both ways (`ratchet_backdrive: locked`); a jaw that kept about 1 N of its 15 N
  squeeze once L2 was released (`series_stiffness`, flex-wheel compression lumped in
  the jaw drive, provisional 8.4 N m/rad); and a nested-pair weld that broke while
  gripped. Tank carry trials at the same operating points went from 0/30 to 20/30.
  The tank's simulated rates are Pin 7/10, Cup 5/10 and pair 8/10 for carry, and Cup
  6/10 on high and centre Goals, with no phantom contact, launch or capacity breach
  in 569 trials. The CAD itself limits the rest: the pivot-down axles lean 45°, the
  claw frame blocks a Pin's top below its flange, and a Cup's rim meets the jaw V on
  the wheel line. The public fixture `tests/profiles/claw_trial_tank.json` backs
  CTests `claw-trials` and `claw-trials-matrix`.
- **Acceptance test:** the real trials in "Added by Step 6" in
  [Physical measurements](TEAM_PHYSICAL_MEASUREMENTS.md) (at least 10 per piece and
  task, with failure causes) on the confirmed claw, compared with `claw-trials.py` run
  at the driver's real operating point and agreed tolerances on success rate, held
  tilt and release position; flex-wheel compression and retained-grip measurements
  replacing `series_stiffness` and the ratchet guesses.
- **Remaining measurements:** which claw is on the robot; pivot direction and stop
  angles; jaw open/closed angle and gap; flex-wheel force against compression; grip
  pull-out force with L2 held and released; ratchet direction and back-drive; flex
  speed; the driver's technique; real success rates.

## 7. Validate lift cascade, 42-inch claw height, carriage clearance and pneumatics

- **Status:** software instrumented, awaiting real measurements. Every lift height,
  time and sag is a model output; the 42-inch question is answered for the CAD only.
- **Evidence:** [Lift and pivot trials](LIFT_TRIALS.md). `vex-sim-headless PROFILE
  lift-trial` and `tools/lift-trials.py` report each stage's displacement, retained
  overlap and motor turns, the height of named claw points, clearance, CAD attachment,
  rise/lower times, stop after release, hold sag, payloads and the piston (polarity,
  stops, switching time, rod-to-pin offset). `tools/cad-sweep.py` measures how far CAD
  bodies slide before parts collide. New profile features: an explicit `spool`
  (radius, gear, string growth, backlash; drives the motor law, hold and encoders) and
  `link_polynomial`. On the tank CAD the lift and everything on it follow correctly,
  stops on release (7 mm overrun from full speed) and holds within 2 mm; stage 1 keeps
  only 42 mm of overlap at full travel. The rod used to stray 17.9 mm from the claw; it
  now stays within 1.7 mm of an assumed pin (the CAD attaches it to nothing; that pin
  would use 3.7 mm of a 25 mm stroke, so the CAD does not show how the piston drives
  the claw). The CAD cannot reach 42 in at any claw point: top 37.8 in, flex centres
  33.5 in, pivot axis 31.3 in. Shaft collars stop the carriage at 79 mm; only the claw
  top could reach 42 in, at about 190 mm of carriage travel with the collars moved (next
  hit 221 mm, mate limit 254 mm). Step 6 Pin scoring remains 0/10. CTest `lift-trials`
  on the public `tests/profiles/lift_cascade.json` (plus tank checks when installed).
- **Acceptance test:** with the built robot's lift photographed and measured (stage
  endpoints, named claw point height, spool radius and string route, loaded raise and
  lower times, sag after release, piston stroke time, stop angles and pressure),
  `tools/lift-trials.py` on the corrected profile reproduces them within tolerances
  agreed beforehand; the carriage clears the chassis and stages through full travel.
- **Remaining measurements:** the "Added by Step 7" list in
  [Physical measurements](TEAM_PHYSICAL_MEASUREMENTS.md).

## 8. Calibrate Pin/Cup tipping, rolling, bouncing, nesting, stacking and release

- **Status:** software instrumented, awaiting real measurements. Every tip angle,
  threshold, roll, rebound and seat is a model output for guessed masses and friction.
- **Evidence:** [Pin and Cup trials](PIECE_TRIALS.md). `vex-sim-headless PROFILE
  piece-trial` (standing release, tilt board, knocks with a second strike, roll and
  spin decay, drops, nesting seats, the Cup with four Pins, stacks on every Goal,
  releases above a Goal) with common checks on every run (force without contact,
  energy gain, field-assist work, penetration, sinking through a Goal, implausible
  leans); `tools/piece-trials.py` (matrix and report); `tools/piece-eval.py`
  (train/holdout fit with bounds, 1σ and identifiability; validate; synthetic data).
  Audit of every custom piece rule. Fixed at their cause: a piece could sleep leaning
  near its balance angle (now a force-free sleep guard), a 0.03 m Cup rolling friction
  held Cups leaning anywhere from 5° to 43° (now capped at 0.005 m by validation; shipped
  fields use 0.005 m), the resting-posture torque that hid both and knocked over Cups
  leaning 18–26° was removed, and the nested-pair weld lifted a Cup with its Pin (now
  breaks under tension unless gripped). Contact alone now gives the drawn balance
  angles (Pin 11.8–12.2°, Cup 26.0°); undisturbed stacks of up to four pairs stand on
  every Goal and a 2 m/s hit collapses them; the Cup and four Pins move only through
  contact. Across all runs no piece feels force without contact, gains energy or sinks
  through a Goal. Synthetic fit recovers a changed Cup COM fraction and rim rolling
  friction and passes holdout; mass is reported unidentifiable. Unresolved: MuJoCo
  friction creep on slopes (0.1–0.8 mm/s), faceted shapes setting rolling, soft drops
  (11.6 mm penetration). Step 6 tank Pin scoring after the changes: see
  [Claw trials](CLAW_TRIALS.md). CTests `piece-trials`, `piece-trials-matrix`.
- **Acceptance test:** with the "Added by Step 8" measurements recorded as a
  `tools/piece-eval.py` sheet, a fit on the train rows passes every holdout row within
  tolerances agreed beforehand, with masses and COM weighed rather than fitted.
- **Remaining measurements:** the "Added by Step 8" list in
  [Physical measurements](TEAM_PHYSICAL_MEASUREMENTS.md), plus section D.

## 9. Audit collision shapes so visible contact matches physical contact

- **Status:** audit instrumented and run; findings recorded, no proxy changed. It is a
  model audit and needs no real measurement; it closes when the team agrees the margin
  and each flagged region is either fixed or accepted with a test that shows it harmless.
- **Evidence:** [Collision-shape audit](COLLISION_AUDIT.md). `vex-sim-headless PROFILE
  collision-audit` casts the same rays against render and proxy geoms from 14 views and
  interior probes, per body, at rest and at both ends of every mechanism command (15 tank
  poses), with offsets corrected to surface normals; `tools/collision-audit.py` writes
  the per-body/per-pose report and proxy cost. Tank: wheels, flex wheels and every
  contact surface used in Steps 5–8 are within 1.4–7 mm face-on; significant differences
  are the chassis front-corner proxies spanning an open region (455 cm², up to 290 mm
  along the ray), lift stage 2's proxy rising above the rendered stage (up to 285 cm²
  raised), the Toggle's swept-circle approximation (84 cm², 10–17 mm) and the pneumatic
  rod with no proxy (13.5 cm²). Proxy cost 166 primitives, 0.216 ms per physics step
  alone. None of these is shown to cause a Step 5–8 failure, so none was changed; each has
  a named test to run before changing geometry. Fixed: MuJoCo warnings on stdout broke the
  JSON (now stderr and its log). CTest `collision-audit` (public fixture with three
  deliberate errors, normal-corrected sizes, report tool, refusals; coarse tank audit).
- **Acceptance test:** per-body report of proxy-versus-mesh gap at every contact surface
  used in Steps 5–8, all within an agreed margin, with every flagged region fixed or
  accepted by a test.
- **Remaining measurements:** none real; this is a model audit.

## 10. Make text-based autonomous code practical inside the UI

- **Status:** done in software (no real measurement applies).
- **Evidence:** [Code panel](CODE_WORKSPACE.md). F8 (or E in Saved Autons) opens a panel
  in the window for a PROS/VEXcode project or a routine: edit with the keyboard, Cmd+S
  saves to an overlay copy (the team checkout changes only on a confirmed Cmd+Shift+S),
  Cmd+B builds through the cached builder and lists errors at `file:line` (Cmd+E or a
  click opens the line), Cmd+R resets the field, builds if needed and runs, Cmd+. stops,
  and the Trace tab shows timestamped build/start/sample (every 0.1 s of simulated time,
  taken at exact physics ticks)/step/finish/stop/error entries, exportable as CSV. Cmd+N
  creates a routine. CTests `code-workspace` (headless) and `code-panel` (the real window,
  hidden: compile error at `src/main.cpp:LINE`, jump, fix, build, two runs with identical
  trace signatures, stop, crash reported as a problem, save to source only on the second
  press, routine error at line 1, routine run) with frames reviewed visually.
- **Acceptance test:** edit, build, see errors at file:line, run and inspect an execution
  trace without leaving the window. Met.
- **Remaining measurements:** none real.

## 11. Prove compatibility with configured LemLib, EZ-Template, JAR and RW projects

- **Status:** partial. LemLib and EZ-Template example projects pass in the simulator;
  JAR and RW cannot be judged from their public source.
- **Evidence:** [Template compatibility](TEMPLATE_COMPATIBILITY.md), `tools/template-compat.py`
  (pinned clones, build, two runs, matrix). LemLib v0.5.6 and EZ-Template v3.2.2 compile
  unchanged and their original autonomous returns, repeatably, against profiles built
  from what each declares (`tests/profiles/compat/`); LemLib's own odometry, fed by
  simulated Rotation tracking wheels, ends 0.25 in and 1.4° from ground truth; EZ's
  `drive_example` ends 2.7 in behind its start. JAR's public project has empty drive
  groups and RW's pinned `autonomous()` is a High Stakes routine needing mechanisms and
  sensors the facade lacks, so no profile matches either without editing team source;
  both compile and stop at the first mismatch. New facade pieces: `sensors.rotation`
  ideal tracking wheels, `MotorGroup` PROS 4 getters, IMU status/accel, current limits,
  `pros::screen`/`usd`, `static/` assets for `ASSET()`, the `include/<dir>` quote path,
  `bits/stdc++.h`. CTests `pros-compat` (offline fixture of each) and `template-compat`
  (network).
- **Acceptance test:** each configured project's original autonomous runs end-to-end
  against a matching profile with no source edits. Met for the LemLib and EZ-Template
  example projects; open for JAR and RW until a team supplies a configured project.
- **Remaining measurements:** for accuracy (not compatibility), real-robot runs of the
  same routines; the template profiles' masses and spacing are guesses.

## 12. Improve UI clarity, camera framing, visual quality and measured latency/FPS

- **Status:** partial: instrumented; hidden-window cost measured with spread (2026-11-10);
  UI wording, orbit framing, title, start map and editor fixed from saved hidden-window
  frames (2026-11-10); orbit framing for any window size and on resize, and the clipped
  "+N more" line, fixed 2026-11-11. Visible FPS, fullscreen and controller-to-photon
  checks are deferred.
- **Evidence:** smoke runs now report the GL renderer and a software **input to
  present** time (input read to the return of the buffer swap; excludes controller USB
  polling, compositor and display, so it is not controller-to-photon latency), also in
  `tools/benchmark.py`. Baseline on the target Mac (2017 MacBook Pro, i7-7820HQ, Retina
  2880x1800), private 1516X tank, `--smoke --show-smoke`, 2026-11-09, **on battery at
  10 % and rendering on the integrated Intel HD 630** (macOS automatic switching left the
  Radeon Pro 560 idle; GLFW's graphics-switching hint did not change it): median frame
  146 ms (about 7 FPS visible), render 73 ms, swap 52 ms, physics 18 ms per frame,
  input to present 146 ms median (p95 175 ms). The same run on AC power, where macOS
  switched to the **Radeon Pro 560**: median frame 33.0 ms (about 30 FPS visible; p95
  34.8 ms), render 8.3 ms, swap 17.9 ms, physics 6.5 ms per frame, input to present
  32.8 ms median (p95 34.7 ms, max 68 ms), 143 warm frames. Use the AC figures as the
  baseline; one run each, so the spread is not yet known. Physics stayed on its 500 Hz
  clock.
  Measured improvement in this pass: the Step 10 code panel's text cost 29–34 ms per
  frame (MuJoCo draws each glyph); it is now cached as a texture and redrawn only on
  change (average 10 ms during the panel smoke, which changes it almost every frame).
  `tools/benchmark.py` refused the visible-window run (too few warm frames at 7 FPS in the
  smoke's 6 simulated seconds).
  Hidden-window pass, 2026-11-10, AC power, Radeon Pro 560, `tools/benchmark.py --runs 5`
  (no visible window, no fullscreen, Terminal not focused):

  | profile | frame median (range), p95 | render+swap | physics | input to present |
  | --- | --- | --- | --- | --- |
  | 1516X (836 geoms) | 15.6 (15.5–15.7), 16.0 ms | 12.2 ms | 3.3 ms | 15.5 ms |
  | tank (234 geoms) | 17.1 (17.0–17.1), 33.9 ms | 14.8 ms | 2.1 ms | 17.0 ms |

  **These are not FPS figures.** A hidden window is paced by macOS at about one 60 Hz
  refresh: `--uncapped` and `--no-vsync` gave the same medians (17.1 / 15.5 ms), so the
  swap time is mostly waiting. They bound the per-frame cost (one smoke run: render
  submission 8.1 ms, swap 6.6 ms, physics 2.6 ms for the tank, 1200×800 scene into a
  2400×1600 Retina framebuffer) and show the tank occasionally missing a refresh (p95 34 ms).
  Physics stayed on its 500 Hz clock.
  Saved frames (hidden `--smoke`, `--smoke-menu`, `--audit-poses`) inspected for clarity
  and framing. Fixed: the start screen labelled the simulator's placement policy
  "Start requirements: Pins, Cups and Toggles may touch", which reads as a rule and
  contradicts SG1; now "Practice placement, not SG1". The session menu offered "A/D strafe"
  for a tank; tank hints now omit strafe. Then fixed, each checked on saved hidden-window
  frames (`--smoke-field`, `--smoke-menu`, tank): **orbit framing** -- the first orbit (C)
  stands outside the field side nearest the robot, and for a robot with the imported-
  mechanism panel it pulls back and turns about its eye so the whole field sits beside the
  panel (before: the tank driven into the far-left corner was under the panel);
  `camera` CTest projects every perimeter corner through MuJoCo's camera and requires it
  inside the window and outside the panel and footer (fails on the old framing). **Title**:
  a long profile name wraps at its parenthetical, so "(CAD import, provisional, not
  calibrated)" is shown in full; the mechanism panel moves down with it. **Start map**:
  edges labelled North +y / South −y / East +x / West −x through the same mapping that
  draws the robot (North/South hidden on the quadrant page, where buttons sit). **Editor**:
  STEP/ACTION/TARGET/TIME/POWER drawn at fixed columns, selected row highlighted.
  Not done: framing for other window aspect ratios (assumes 3:2), a robot-fit (not
  field-fit) view; the "+N more" line sits on the mechanism panel's lower edge.
- **Deferred (need a visible window or a person):** visible-window FPS with spread, the
  actual macOS fullscreen transition, and controller-to-photon latency. Listed in
  [Physical measurements](TEAM_PHYSICAL_MEASUREMENTS.md). `--smoke-fullscreen` exists
  but was not run, because it can trigger native fullscreen.
- **2026-11-11 (hidden windows only):** `--window=WxH` sets a hidden window's size for
  layout checks. The first orbit now frames the field from the window's real aspect and
  the panel's real share of it (the 410-point mechanism panel is 26% of a 1600-point
  window and 54% of a 760-point one), searching the nearest distance and smallest turn
  about the eye that put every perimeter corner right of the panel and above the footer;
  an untouched orbit reframes on resize. Frames checked at 1200×800, 1600×900, 1024×768,
  760×560 and after a 1024×768 → 1600×1000 resize; start map and editor at 16:9 and 4:3.
  The mechanism panel's "+N more" line hung on (at 760×560 below) its lower edge: it was
  card text at a different line pitch from the table; it is now drawn at the table's
  pitch in a box sized from it. `camera` CTest projects the perimeter through MuJoCo at all
  four sizes. No render-cost change was made, so none was measured.
- **Open:** the visible before/after with `tools/benchmark.py --variant=--show-smoke`
  (needs a person).
- **Acceptance test:** measured visible-window FPS and input-to-display latency
  on the target Mac within agreed budgets; physics clock unchanged at 500 Hz.
- **Remaining measurements:** visible FPS on AC with spread, fullscreen transition, and the
  high-speed video latency test (controller press to photon), on AC power.

## 13. Complete official rules and prove another team can import without engine edits

- **Status:** partial. Rules reviewed against manual 2.1 and scoring implemented, including
  Robot Skills, and the Head-to-Head match clock with SC1 final scoring and the SC7
  bonus arithmetic (2026-11-11; violations and SC8 not evaluated); blind import
  **rehearsed three times on one labelled synthetic fixture and generalised to a second**
  (88X), not done by an outside team.
- **Match clock (2026-11-11):** rechecked manual 2.1 (still current) and the Q&A for
  timing: `MatchClock` runs Autonomous 0:15 → Driver Control 1:45, flags the Endgame from
  1:50, takes the SC7 bonus at 0:15 from the SC7.1 score (Midfield Robots and Midfield
  Ownership excluded; Q&A 3188 agrees) and the SC1 final score at end + 5 s or earlier at
  rest; `vex-sim-headless PROFILE match [SCRIPT]` runs one Match and labels it not
  official. Boundary tests in `override-scoring`; CTest `match-clock`. SC7.3/7.4
  (violations) and SC8 Autonomous Win Point stay open: no violation is detected, and the
  Autonomous Line and perimeter contact are not modelled; a partial AWP would look
  official and be wrong. The window does not offer a Match mode yet.
- **Rules evidence:** [Rules check](RULES_CHECK.md) separates implemented rules,
  interpretations and open rules. Implemented: field contents and starting state, the
  Quadrant colour definition, SC2–SC6 head-to-head scoring (2026-11-09), and **RSC3
  Robot Skills scoring** (2026-11-10: red/blue halves only in their own colour's Quadrant
  or the Midfield Goal, yellow only when the Quadrant's Toggle matches its colour; Skills
  had been scored with head-to-head rules), RSC2 start/Loader limits and RSC4 setup.
  Interpretations: nesting thresholds, Toggle seating, the Midfield and Quadrant
  boundaries, live scoring outside a Match, SC1's "at rest" speed. Open: SC7.3/7.4
  violations, SC8 Autonomous Win Point, SG12 enforcement in the Endgame, SG1–SG4
  size/start checks, SG6–SG13 enforcement, RSC1/RSC5, most of the official Q&A, a
  Match mode in the window. The manual was read through a summarising
  fetch tool; recheck at manual 2.2 (December 3, 2026). Tests: `override-scoring`
  (21 checks), `score-route`.
- **Import evidence:** [Blind-import rehearsals](BLIND_IMPORT_REHEARSAL.md), 99R fixture
  (STEP + one PROS file). Rehearsal 1, no engine or tool edits: imported, drove, mechanisms
  and the original `opcontrol()` worked, but only after six manual workarounds (F1–F6).
  Those are fixed (CTest `import-rehearsal-fixes`), with SG1 envelope and missing-CAD-motor
  warnings. **Rehearsal 2** (2026-11-10, fresh package `robots/local/99r-rehearsal-2`,
  untouched inputs): import, `forward`/`mechanisms`, `verify`, profile controller, hidden
  pose audit and the original `opcontrol()` from the package folder all passed with only
  the two documented hand-written files and an `import-review.py --answers` file; no
  intermediate file edited. It found and fixed: `./sim pros-drive` not building its bridge;
  the F3 axle fix misreading per-body packed meshes on the 1516X X-drive (and an
  unregistered test it broke). The **at-rest yaw** was the driver heading hold taking its
  target at stick release; it now waits for rest (`driver` CTest, physics regression).
  **2026-11-11:** `setup-robot.py --template --bodies` keys the form by body name;
  `import-review.py` has named questions (`--answers-template`, JSON `--answers`, refuses by
  name and writes nothing when incomplete); `tools/controller-check.py` writes and checks a
  controller script from the profile's bindings, listing unbound mechanisms as NOT TESTED;
  it found the built-in turn stick default turning left on a right stick (fixed). A
  second synthetic fixture, **88X** (X-drive with out-of-order ports, VEXcode motor_group
  lift, pneumatic clamp), exposed and fixed eight general defects (G1–G8 in the rehearsal
  doc), including X-drive ports given to the wrong corners and team code unable to fire
  any piston; the original VEXcode `usercontrol()` now drives, strafes, lifts and fires
  the clamp. Rehearsal 3 on 99R: the operator wrote `assignments.json` and typed 5 values
  into the generated form; answers and controller script generated and used unedited.
  Warnings now say what is established, what is not and the next action. Still open:
  the long unmeasured coast after PROS `move(0)` and after a zero VEXcode velocity.
- **Acceptance test:** an outside team imports and drives its robot and runs its code
  with no edits to `src/`, `apps/` or `include/`.
- **Remaining measurements:** a second team's trial (inputs listed in
  [Physical measurements](TEAM_PHYSICAL_MEASUREMENTS.md)); Midfield tape size; referee or
  Q&A rulings on nesting edge cases.
