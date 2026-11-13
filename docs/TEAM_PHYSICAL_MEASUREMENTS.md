# Physical measurements for a trustworthy 1516X tank simulator

This is the field checklist for the **new six-wheel tank**, not the older X-drive
1516X. It complements [Driver evaluation](DRIVER_EVALUATION.md), which already
contains the 15-maneuver schedule, PROS logger, CSV format, run manifest, and
real-versus-sim comparator. [Quality plan](QUALITY_13_STEPS.md) tracks what each
measurement will unlock. No real tank data has been compared with the simulator
yet. A model number or CAD dimension is a useful starting point, not a physical
measurement.

The fastest path to a convincing driver experience is **hardware truth → real
motion traces → fit on some runs → validate on different runs**. Do not tune
mass, friction, or motor response to make one simulated clip look right. Keep
the raw failed trials as well as the successful ones.

## Before the first test day

1. Freeze and record the as-built robot revision, team-code commit, firmware,
   simulator profile/commit, battery, wheel type, and field-tile set. Photograph
   all six drive motors, drive gear trains, lift string route, claw, Toggle
   transmission, and Brain device list. Record any difference from the CAD.
2. Mark the **physical front** of the robot and a fixed point on the claw used
   for every height measurement. The owner-reported 42 inches is an *absolute
   height above the floor*; the point measured is still unknown. Define a
   right-handed floor coordinate frame and mark it on video.
3. Use a measured foam-tile area. Note tile age/cleanliness, wheel wear, and
   whether the robot has the competition battery and attachments installed.
   Let the motors cool between repetitions; log motor temperature rather than
   assuming repeated runs have identical output.
4. Use SI units in files: metres, kilograms, seconds, degrees for reported
   angles, volts, amps, RPM. Photograph any ruler/caliper/scale reading with
   the part or reference point in view. Record instrument resolution and an
   uncertainty estimate. Repeat static measurements at least three times.
5. Verify the logger on **one** `straight_50_down` run before recording the
   full matrix. The real PROS logger has only been exercised through the
   simulator facade, not yet on a V5 Brain. Configure its motor signs and ports
   against the *built* robot first. See [recording instructions](DRIVER_EVALUATION.md#recording-on-the-real-robot).

VEX documents that an 11 W Smart Motor has internal control and reports
position, speed, voltage, current, and temperature. PROS exposes these readings;
log them per motor rather than inferring them from a commanded voltage.
Sources: [VEX motor performance](https://kb.vex.com/hc/en-us/articles/360044325872-Understanding-V5-Smart-Motor-11W-Performance),
[PROS motor telemetry](https://pros.cs.purdue.edu/v5/pros-4/group__cpp-motors.html).

## A. As-built hardware audit — required before tuning

| Measurement | Practical method and record | Why the simulator needs it |
| --- | --- | --- |
| Whole robot mass | Weigh the complete competition robot with battery three times; state whether a Pin/Cup is carried. Also weigh the battery and any removable attachment separately. | Replaces the tank's provisional **5.5 kg** total mass. |
| Drive motor map | For **each** of six drive ports, record port, physical wheel position, 11 W/5.5 W motor, cartridge color/RPM, software reversal, and whether positive commanded voltage moves that wheel forward. Run one motor at low voltage with wheels clear of the floor; photograph the label and position. | CAD shows four 11 W plus two 5.5 W motors; the team's code (left `-3,-4,-5`, right `6,7,8`, ports 5/6 at 200 rpm) agrees, superseding an earlier verbal "six blue 11 W". Whether 5/6 are 5.5 W or 11 W green, and which way each wheel turns, needs the built robot. Do not resolve this by guessing. |
| Gear and chain path | Count teeth and record direction from each motor shaft to the wheel; note any linked wheels, idlers, chain slack, and whether all three wheels on one side truly turn together. Mark shafts and measure output turns per motor turn. | Validates the provisional 36T→48T, 1.333:1 reduction and coupling. |
| Wheel geometry under load | Record wheel model, actual tread/roller material and wear, wheel centres, track width, and fore–aft spacing. Roll **10 measured motor-output turns** on the real tiles under robot weight, at slow speed, left and right separately; measure displacement and repeat three times. Note any visible slip. | Gives loaded rolling radius and travel per encoder degree; a catalogue diameter is not enough. Physical wheel spacing and effective turning track may differ. |
| Fixed and moving masses | If practical, weigh the chassis, wheel assemblies, lift stages, claw, and Toggle assembly separately during service. Otherwise record an as-built parts inventory and mark CAD-derived mass allocation as uncertain. | Prevents counting mass twice and improves lift-load and turning inertia. |
| Centre of mass and wheel loads | With lift bottom, halfway, and full, record static load at each wheel or each side/front–rear support using matched scales or a carefully balanced support. Repeat with no payload, Pin, Cup, and nested pair. Record all support locations. Use a controlled tilt/balance measurement for COM height only if the robot can be secured safely. | Tests load transfer, turn response, wheel lift, and launch behaviour. Do not substitute a uniform CAD bounding box for a measurement. |
| Sensors and electrical map | Record IMU port, orientation (including face-up/down), any tracking-wheel/rotation-sensor ports, pneumatic solenoid 3-wire port, and all lift, jaw, and Toggle motor ports/types/cartridges. Record the real team's port signs and code commit. | Lets team code address the same virtual device and prevents an unknown mechanism port from being presented as verified. |

The [hardware audit](TANK_HARDWARE_AUDIT.md) traces every drive motor and
mechanism from the CAD and turns these rows into 18 numbered questions with an
answer column; fill those in alongside this checklist.

**Current tank-specific conflicts to resolve:** whether drive ports 5/6 are
5.5 W (CAD, RW comments) or 11 W green; the claw, which the team code turned
pneumatic on 2026-10-30 while the CAD has a jaw motor; a 5.5 W lift motor on
port 13 that the CAD lacks; and the lift/claw/Toggle/pneumatic ports, which the
code states but nobody has checked on the robot. See the
[hardware audit](TANK_HARDWARE_AUDIT.md). The new tank has **no floor intake**;
do not measure or calibrate the older X-drive intake as though it were this robot.

## B. Driving, steering, and input — highest-priority dynamic data

Use the real foam tiles and the same installed wheels for every comparison.
Record at least **three repetitions of each of the 15 standard maneuvers** in
[Driver evaluation](DRIVER_EVALUATION.md#standard-maneuvers): straight
25/50/75/100%, reverse, coast, brake, point turns, arcs, and lift-up variants.
That is at least 45 real runs. Randomize or rotate run order enough that
temperature, battery state, and tile wear do not always favor one input level.
Mark a run invalid for drivetrain fitting if it touches a wall, field object,
or another robot; preserve it with the reason rather than deleting it.

For each run, collect:

- **100 Hz target logger trace:** commanded left/right voltage and stop mode;
  per-port measured voltage, current, RPM, and encoder position; IMU rotation
  and yaw rate; battery voltage; lift height if its scale is known. The logger
  records its actual sample times—do not silently resample irregular data.
- **Independent pose:** overhead video at 60 fps or higher with visible floor
  scale marks, the robot's front and centre marked, and a visible synchronization
  event at drive onset. Extract `time_s,x_m,y_m,heading_deg`. Encoders plus IMU
  alone cannot reveal sideways wheel slip, so they cannot validate arc drift.
- **Run conditions:** start/end battery voltage, motor temperatures, payload,
  lift pose, tile condition, wheel condition, operator, any slip/wall contact,
  logger file, and video file. Put these in the existing
  `vexsim-driver-runs/1` manifest, not in undocumented filenames.

After the direct-voltage matrix, repeat representative straight, turn, arc,
and stop runs using the team's **actual `opcontrol()` and V5 Controller**. Record
raw stick counts and the resulting per-motor command. This separates joystick
curve, deadband, slew, and driver-code latency from the mechanical drivetrain.
Film one controller press, a visible robot movement cue, and the simulator
screen with a high-frame-rate camera to estimate controller→motor and
controller→display delay; report the capture method and uncertainty.

Additional high-value drive tests, each repeated at least three times:

| Test | Record | Determines |
| --- | --- | --- |
| Low-command threshold | Slowly increase commanded voltage from zero in both directions on clean tiles; log first persistent motion, RPM, and current. | Static friction/deadband versus the current nearly linear response. |
| Push and drift | With motors neutral in coast, brake, then hold, use a spring scale for gentle forward and lateral pulls at a known attachment height; record force at onset and speed of slow motion. | Wheel-tile grip and omni lateral resistance. |
| Short heading steps | Command ±30°, ±90°, and ±180° point turns and record external heading, centre drift, motor current, overshoot, and coast angle. | Effective track, scrub, yaw inertia, braking. |
| Raised-lift turns | Repeat selected turns/arcs at bottom, halfway, and full lift with the same payload. | COM shift, wheel unloading, tipping tendency. |
| Controlled contacts | Record approach speed and side/front video for gentle wall, Goal, and Toggle contacts. Measure rebound, chassis height, tilt, wheel lift, and whether any impulse appears before visible contact. | Distinguishes a physical impact from collision-proxy or solver-generated launch. |
| Sensor checks | Stationary IMU for several minutes; known 360° turns; encoder tare/restart; compare sensor and tracked heading. | IMU sign, bias, drift, calibration time, encoder scale. |

For fitting, use only the predetermined `fit` runs. Keep every third repetition
and all arcs as held-out validation, as the existing comparator specifies. The
real-versus-sim report should show acceleration, speed, yaw, stop distance,
sideways slide, position/heading error over time, and the real run-to-run spread.
The proposed tolerances in the tool are **not** evidence of accuracy until the
team agrees to them before seeing the held-out results.

### Added by Step 3 (drive response fitting)

The fitting workflow ([drive response calibration](DRIVE_RESPONSE_CALIBRATION.md))
uses only fit runs and the motor side of each trace. It found these gaps, which
no amount of floor driving can close:

| Measurement | Practical method and record | What it separates |
| --- | --- | --- |
| Motor-reported voltage and battery voltage in every trace | Keep the logger's `get_voltage` per port and `battery_v` at 100 Hz; do not strip them when editing files. Charge batteries the same way and note which battery. | The fit replays each run at the voltage the motors received; without it, battery sag is mistaken for weak motors. |
| Free-spin runs on a stand | Robot on a stand, wheels clear. For each side: 25/50/75/100 % for 3 s, then coast 3 s, and one 100 % then brake. Log with the same logger (or `drive_logger.cpp` with the wheels lifted) and mark the run `stand` in the manifest notes. | Drivetrain friction and free speed without the robot's mass or tile rolling resistance; on the floor these are confounded. (The fitter does not ingest stand runs yet; record them now.) |
| Yaw moment of inertia | Bifilar pendulum: hang the complete robot level from two parallel strings of length L, a distance d apart, symmetric about the centre of mass; time 20 small twisting oscillations three times. I = m g d² T² / (16 π² L). Record L, d, m, T and the lift position. | Yaw response in point turns versus turn scrub (Step 4); otherwise `yaw_inertia_scale` cannot be trusted. |
| Command-to-motion latency (optional) | One straight 100 % start logged at 200 Hz or faster, or an LED driven with the motor command filmed at 240 fps beside a wheel mark. | `command_delay_s` below the ±5 ms that 100 Hz traces resolve. |
| Motor temperature at the start and end of each run | `get_temperature` per port, as the logger's conditions | Excludes hot-motor runs, whose torque is derated, from fitting. |

### Added by Step 4 (wheel–tile grip, omni slip, scrub, wall pressure)

These go in a `vexsim-contact-tests/1` manifest ([contact calibration](CONTACT_CALIBRATION.md));
do at least three repetitions of each so every third can be held out. Use the
competition tiles and wheels, note tile cleanliness and wheel wear, weigh the robot
the same day (the manifest's `mass_kg` must match the profile within 2 %), and fit
Step 3 first: wall tests and driven runs depend on motor torque.

| Measurement | Practical method and record | What it identifies |
| --- | --- | --- |
| Locked-wheel forward pull, two speeds | Lock every drive wheel (zip-tie a wheel to the frame or run a hold program with power off afterwards). Pull forward with a digital spring/luggage scale through a string at a measured height, horizontal, at a steady walking-slow pace: once at about 5 cm/s and once at about 20 cm/s (time 1 m with a stopwatch). Record the average sliding force, the speed and the height. | `drive_friction` and `slip_speed_m_s`, separated by the two speeds; the breakaway peak too (not yet modelled) |
| Free forward pull and forward glide | Motors unplugged so the wheels roll freely (this still turns the gearboxes: note it). Pull forward slowly and read the force; then push the robot to about 0.5 m/s, let go, and measure how far it rolls, with video to read the release speed. | `rolling_resistance` (the glide resolves it much better than a 1 N pull) |
| Free sideways pull, two speeds, and sideways glide | Same, pulling at right angles to the wheels (5 and 20 cm/s); sideways push to about 0.5 m/s and measure the glide. | `roller_friction`, `roller_slip_speed_m_s` |
| Wall push | Robot square to the field wall, a bathroom or luggage scale between bumper and wall, full forward for 3 s. Record the steady force, whether the wheels spin (video), whether the robot climbs or judders, and battery voltage. Photograph which part touches the wall. | `drive_friction` when the wheels slip; motor torque (Step 3) when they do not; whether a wheel or the bumper meets the wall |
| Wall slide | Drive into the wall at full power and pull the robot along the wall with the scale at about 5 cm/s. | `wall_friction` |
| Contact geometry at the wall | Photograph the robot against the wall from above and the side: which part touches first (bumper, wheel tread, mechanism)? | Whether wheel-on-wall judder applies; Step 9 proxies |
| Tracked straight runs, point turns and arcs | Already in section B; the Step 4 fit uses their tracked pose (straight drift, turning scrub), and arcs validate it. | Scrub and drift once the bench values are known |

### Added by Step 5 (impacts, wheel lift, freedom from artificial launching)

The simulator side is in [Impact validation](IMPACT_VALIDATION.md): `vex-sim-headless
PROFILE impact wall|goal|toggle|pieces` reproduces each trial below, and
`tools/impact-eval.py compare` replays every real trial at its **measured** approach
speed and compares the same metrics from both. No impact has been measured yet; every
simulated rebound, rise and tilt is a model output.

**Filming setup, for every trial.** A **side** camera level with the chassis,
perpendicular to the direction of travel, 1–2 m away, at **240 fps** (120 fps is the
minimum the comparison accepts as more than indicative), fixed on a tripod, with a
scale in the plane of travel (tape marks every 0.10 m on the tile edge, or a ruler
taped to the target) and a second camera from above if possible. Put a high-contrast
marker on the side of the chassis at the **mid-wheelbase, axle height** (the simulator
reports that point's rise) and a second marker 0.20 m along the frame, so pitch can be
read from the pair; one marker on each side for roll in side hits. Mark the robot's
front. Record mass the same day (the comparison refuses a profile more than 2 % from it),
battery voltage, lift height, payload, tile condition and which part met the target.
Keep every trial, including ones that misfire, in a `vexsim-impact-trials/1` manifest
(`tools/impact-eval.py template DIR` writes an example and the tracking CSV columns).

| Trial (repeat each ≥ 3 times) | How | What it checks in the model |
| --- | --- | --- |
| Front wall hit, coasting, at about 0.3, 0.8 and 1.4 m/s | Drive straight at the perimeter, release the sticks (coast) about 0.3 m before contact so the robot rolls in at a steady speed; read the speed from the video over the last 0.15 s | Rebound speed (simulator: 0.1–0.15 of impact speed), chassis rise and pitch, wheel lift, whether anything bounces twice |
| Front wall hit, driven | Same at about 0.8 m/s, holding the stick through the hit for 1 s | Climb or judder under motor push; drive torque against the wall (Step 3) |
| Rear wall hit and side hit | Rear: drive backwards into the wall. Side: push the robot sideways on its omni rollers at about 0.8 m/s by hand or with a second robot, let go 0.3 m out | Contact point height (the tank's rear Toggle arm meets the wall first in the CAD), rebound off omni rollers, roll angle |
| Oblique wall hit, 30° | Approach the wall at 30° from square | Slide along the wall, yaw kick, wall friction (Step 4 `wall_friction`) |
| Front wall hit with the lift raised, empty and with a Pin + Cup | Lift at full height; same speeds as above | Wheel lift and pitch, which grow sharply with lift height in the model (the provisional COM decides how much) |
| Low, high and centre Goal bump, square and glancing | Coast into each Goal type at about 0.8 m/s, square and 0.12 m off centre; note whether the jaws or flex wheels touch the Goal's sloped top (the model says they do on the centre Goal and pitch the robot about 10° at 0.8 m/s) | Rebound off a fixed structure, climbing of sloped faces, which robot part touches first |
| Toggle contact, gentle and repeated | Back the robot into a wall Toggle at about 0.3 m/s, then press it 5 times at full power for 1 s with 0.4 s back-offs, with and without the Toggle mechanism running; film the Toggle and the chassis | Whether repeated pressure walks the robot up the bar (the model says no), contact height, chassis pitch while pressing, Toggle turn per press |
| Crossing loose pieces | Drive through a row of 3 lying Pins, 3 lying Cups and 3 standing Pins at about 0.8 and 1.4 m/s; film from the side and above | Whether pieces go under, are pushed, roll or are flicked, and their speed after contact; robot rise and tilt |

**Measurements that turn these into numbers:** the centre-of-mass height and wheel
loads with the lift down and up (section A; the impact response depends on them more
than on any contact constant), the chassis marker position relative to the axle line,
the height of every part that touched the target (photo with a ruler), and for the
Toggle: whether the frame or only the flex wheels touch the bar under full pressure,
and the flex-wheel force against compression (a luggage scale pushing a flex wheel into
a fixed bar at 5 and 10 mm). The last two decide the Toggle law, whose 450 N/m, 12 N
limit and swept-envelope engagement are unmeasured (Impact validation, section 3).

### Added by Step 6 (claw pick-up, carry, release and scoring)

The simulator side is in [Claw trials](CLAW_TRIALS.md): `vex-sim-headless PROFILE
claw-trial pin|cup|pair` and `tools/claw-trials.py` run the same trials on the model.
Its success rates are simulator outcomes; these measurements are what can confirm or
correct them. **First answer which claw is on the robot**: the CAD motor jaws with
flex wheels and ratchet, or the pneumatic claw the team code has used since
2026-10-30 (`docs/TANK_HARDWARE_AUDIT.md` Q15, Q16). Everything below assumes the
CAD claw; for a pneumatic claw, measure the same quantities for its fingers.

| Measurement | How | What it decides in the model |
| --- | --- | --- |
| Jaw angle and flex-wheel gap, open and fully closed | Phone inclinometer on one jaw arm at both stops; calipers between the flex-wheel treads at both stops | The profile's 0–35° jaw travel and the 97 mm open gap. The model has a Pin's 80 mm flange and a Cup's 80 mm rim passing with 8 mm a side |
| Jaw stall angle on each piece | Close (L2) on a standing Pin, Cup and pair at the height the driver uses; photograph from above with a ruler; note the jaw angle when it stops | Where the jaws stall (the model stalls at about 7° on a Cup) |
| **Flex-wheel force against compression** | Push one flex wheel radially into a flat block with a luggage scale or kitchen scale at 2, 4, 6 and 8 mm; three times; also with the wheel turned 90° | `series_stiffness` on the jaw (now a guess of 1.5 N/mm × 75 mm lever² = 8.4 N m/rad). It decides how much grip remains after L2 is let go |
| Grip after release | Close on each piece with L2, release, then pull the piece straight out of the mouth with a spring or luggage scale; record peak force; repeat with L2 held | Retained squeeze (model: about 3 N on a Cup after release) |
| Ratchet direction and back-drive | With the claw closed and L2 released, try to turn one flex wheel outward by hand, then inward; report whether either way is locked and whether the jaws move | `ratchet_backdrive` (model: locked outward) and its direction; the CAD shows no ratchet |
| Flex-wheel speed | Video the flex wheels during L2 (mark one tread), jaws open, closed on a piece, and at the stop | The model's 1200°/s free speed through the ratchet |
| Pivot stops and tilt of the flex-wheel axles | Inclinometer on the claw frame and on a flex shaft at both piston ends; which end is extend | In the CAD pose the flex axles are vertical; at the other end of the modelled 45° swing they lean 45° and the model carries pieces leaning about 25° |
| Lowest grip height at each pivot end | With the lift at the bottom, measure the height of the flex-wheel centres above the tile at both pivot ends | The model can only reach the top 3–4 cm of a standing Pin in the CAD pose, and with the pivot down the claw frame hits a Pin's top before the flex wheels reach its flange |
| Pick-up, carry, release and scoring success | At least 10 attempts each for a floor Pin, floor Cup and nested pair, at the driver's usual approach and at ±2 cm offset; then carry 0.6 m, turn 90°, stop hard and release on the floor; then score on low and high Goals. Record success **and** each failure's cause (pushed away, knocked over, slipped on lift, dropped while driving, stuck on release, off the Goal), which part touched first and the jaw state | The real counterpart of `tools/claw-trials.py`'s tables; only these can validate the claw. Film at ≥ 120 fps from the side with a ruler |
| How the driver picks pieces | Standing or lying, from the floor, a Loader or a Goal; claw height and pivot end used; whether L2 is held while lifting and carrying | Which of the simulated operating points correspond to real use |

### Added by Step 7 (lift cascade, claw height, carriage, pneumatics)

The simulator side is in [Lift and pivot trials](LIFT_TRIALS.md): `vex-sim-headless
PROFILE lift-trial` and `tools/lift-trials.py` produce the same table from the model,
and `tools/cad-sweep.py` the CAD's obstructions. The CAD puts the 42 in out of reach of
every claw point (top 37.8 in, flex centres 33.5 in, pivot axis 31.3 in) and stops the
carriage at 79 mm on two shaft collars. These measurements settle which is right.

| Measurement | How | What it decides in the model |
| --- | --- | --- |
| **The named 42 in point** | Lift fully up; tape measure from the tile to the point the owner measured; photograph with the tape in view and name the part | Which row of the 42 in table applies, and how much longer the real lift is than the CAD |
| Height of three claw points at bottom, halfway and full | Tile to the claw pivot axis, the flex-wheel centres and the top of the claw, pivot retracted, at each pose | The lift-trial pose table, point by point |
| Each stage's travel and retained overlap | At full lift, measure how far each stage has risen and how much of it still overlaps the stage below (ruler along the rails) | Cascade ratios (profile 1:1), the carriage's link (profile 0.265) and the 42 mm overlap the CAD leaves stage 1 |
| Carriage travel and the collars | At full lift, carriage position on the outer stage; are there shaft collars about 9 in up the outer stage (CAD parts 236 and 11), and does the carriage stop on them? | Whether the carriage really stops at 79 mm, or the collars moved and it reaches 186–254 mm |
| Spool, string and route | Caliper the spool bare and fully wound (diameter at bottom and at full); count turns from bottom to full; photograph the string route, pulleys and anchors on each stage | `spool.radius_m` (owner: 0.4 in), `growth_m_per_turn`, gear ratio, and the stage-to-stage coupling; the CAD has no spool or string |
| Lift motors | Which ports and motor types drive the lift (code: 1 and −10 blue, plus 13 as a 5.5 W in rw_1516X 2026-11-07); how the third motor is geared to the spool | Lift motor count and torque; a 200 rpm motor on a 600 rpm shaft needs its own gearing |
| Rise, lower, stop and sag | Video at ≥ 60 fps with a ruler: full-power raise and lower times empty and carrying a Pin, Cup and pair; a short tap's overrun after release; sag 2 s after release at half and full; battery voltage | The timing and hold rows (model: 0.93 s up, 0.45 s down, 7 mm overrun, about 2 mm sag) |
| Piston stops, direction and switching | Inclinometer on the claw at both stops; which way extend moves it; time each stroke on video; regulator pressure | Stop angles (−18.5° / +26.5°), polarity (extend = lower), switching (0.07–0.09 s) and the provisional 3 N m |
| **Where the rod end attaches** | Photograph the cylinder, rod end and its pin or bracket on the claw; measure rod extension at both stops | The CAD leaves the rod end 66 mm from any part; the assumed pin uses only 3.7 mm of the 25 mm stroke |
| Which claw is built | CAD motor jaws with flex wheels, or the pneumatic claw on 'H' in the newer code | Whether Steps 6 and 7's claw is the robot's |

### Added by Step 8 (Pin and Cup tipping, rolling, bouncing, nesting, stacking, release)

The simulator side is in [Pin and Cup trials](PIECE_TRIALS.md): `vex-sim-headless
PROFILE piece-trial` runs each trial below on the model, and `tools/piece-eval.py`
fits and validates piece parameters from a sheet of these results (one row per
measured value with its uncertainty; keep at least a third as holdout). Use the
foam tiles, label every piece, repeat each condition 10 times and record failures.
Section D below lists the general piece measurements; these are the specific ones the
fitter needs.

| Measurement | How | What it decides in the model |
| --- | --- | --- |
| **Piece masses** | Weigh 5–10 Pins and 5–10 Cups on a 0.1 g scale | `mass_kg` (60 g / 45 g guessed). Nothing else identifies mass: every trial below is driven by gravity or stated as a speed |
| Centre of mass | Balance each piece on a knife edge across its axis, both ends; note colours | `com_fraction` (0.5 guessed); the balance angles depend on it |
| **Tilt board, standing** | A rigid board covered with a tile offcut, raised slowly (≤ 1°/s) with an inclinometer, Pin each end down, Cup, a nested pair; the angle at which it tips; 10 repeats, at two rotations of the piece | Balance angles (model: Pin 12.0–12.2°, Cup 26.0–27.3°, pair 17.0°), COM fraction, rim/tip rolling friction |
| Release at a lean | Hold a Pin, then a Cup, at a measured lean on its rim edge (a printed angle template) and let go; does it stand up or fall? 2° steps around the balance angle | Whether a piece can rest leaning (model: no, beyond ±3° of balance) |
| Tilt board, lying | The same board with a Pin and a Cup lying across the slope; the angle at which it starts to roll or slide | Rolling start (model: lying Cup 20°, set by its eight-sided collision rim) |
| Sliding friction | Pull a lying and a standing piece across the tile with a spring scale (or a thread over a pulley to a cup of coins); steady-sliding force over weight | `friction` (0.65 guessed). Do not use the tilt-board slide angle: the model creeps |
| **Knock threshold** | A pendulum striker (a 200–500 g mass on a 0.5 m string, released from marked angles) hitting a standing Pin and Cup at the top, ¾, middle and ¼ height; the lowest release angle that topples it. Record striker mass and length so its speed and the impulse can be computed | `knock_threshold_m_s` rows (model: Pin 0.10 m/s at the top, Cup 0.31 m/s, as speed given to the piece) |
| Second strike | Knock the fallen piece again across its axis at its middle with the same striker; distance it moves | That a fallen piece rolls or slides when struck again |
| Roll decay | Launch a lying Pin and Cup rolling down a short ramp of known height onto the tile; distance and time to stop, from above at ≥ 60 fps | Rim/flange rolling friction (model: Cup 0.31 m from 1 m/s), confounded with the model's faceted shapes |
| Spin decay | Spin a standing Pin and Cup by hand (or with a string pull); video the time to stop from a measured start rate | `torsional_friction` (0.01 m guessed; the model stops 6 rad/s in under 0.1 s) |
| **Drops** | Drop each piece from 0.10, 0.25 and 0.50 m in four orientations (upright, inverted, lying, 30° lean) on the tile; ≥ 120 fps side video with a ruler; first rebound height of the centre, bounces, final pose | Contact stiffness and rebound (model: rebound ratio 0.16–0.25, 2–11 mm, up to 11.6 mm tile penetration) |
| Nest and stack seats | Calipers: Pin centre above Cup centre when nested; Cup on Pin; Pin on Pin; Cup on Cup; the height of a Pin's flange above a Goal's socket rim | Model seats 83.3, 83.2, 164.6, 164.7 mm and a Pin 7.7 mm proud of the socket; a mismatch is a shape error |
| **Pin pull-out from a Cup** | Seat a Pin in a Cup, lift the Pin straight up by its top; does the Cup come with it? If yes, the force (spring scale on the Cup) to separate them | Whether a nested pair holds in tension. The model separates an ungripped pair and keeps a gripped one together |
| Pair and stack knock | Knock a standing nested pair, and stacks of one, two and four pairs on each Goal type, at the Pin top and at the second member, with the pendulum; which members fall, whether pairs stay nested | Stack collapse thresholds (model: 0.5 m/s leaves four pairs standing, 2 m/s collapses 6 of 8) |
| Cup with four Pins | Set up the official cluster; knock one Pin toward the Cup at three pendulum heights; which pieces move and how far; then knock the Cup alone | That the five move only through contact and are independent after knockdown |
| Release over a Goal | Hold a Pin, Cup and pair 5 cm above each Goal's rim at 0, 1, 2 and 3 cm off axis and let go (a jig, not a hand); seated, perched, toppled or off | Release outcomes near the rim (model: seats within 1 cm; sensitive at 2–3 cm) |

### Added by Steps 9–12 (collision proxies, team code, tracking wheels, latency)

Step 9 and Step 10 need no physical measurement. These do:

| Measurement | How | What it decides |
| --- | --- | --- |
| Front opening and corner geometry | Photos from the front and top with a ruler; calipers across the opening between the front channels and from each front corner to the nearest structure a Pin or Cup could touch | Whether the chassis front-corner proxies that span the opening ([Collision audit](COLLISION_AUDIT.md)) block a piece the real robot accepts |
| Pneumatic rod and cylinder envelope | Calipers: rod diameter, extended and retracted length, and where the rod end attaches; photo of the claw from the mouth | Whether the rod (no proxy now) can touch a piece in the claw; its pin is assumed (Step 7) |
| Tracking wheels, if the team uses them | For each: port, diameter (calipers on the tread), position from the chassis centre (left/right, front/back) and which way it reads positive when pushed forward/right by hand (the brain's device screen) | A team profile's `sensors.rotation` entries (`x_m`, `y_m`, `angle_deg`, `diameter_m`); the model wheels never slip, so also film a hard turn to see real scrub |
| The team's own routines on the real robot | For any routine run in the simulator (HoloLib, RW, LemLib or EZ code): 5 runs from a marked start, overhead video, final pose with a tape measure and heading with a protractor | Accuracy of the template and team-code runs ([Template compatibility](TEMPLATE_COMPATIBILITY.md)); compatibility runs alone are not accuracy |
| Controller-to-photon latency | A ≥ 240 fps phone video showing both a V5 Controller button press (or stick flick) and the simulator window; count frames from the press to the first changed pixel; 20 presses; record power source (AC), GPU in use (smoke "GL renderer" line) and window size | Step 12's latency budget; the simulator's own "input to present" time excludes USB polling, compositor and display |
| Visible FPS on AC power | `./sim smoke --show-smoke` and `python3 tools/benchmark.py --variant=--show-smoke` with the laptop plugged in; note the "GL renderer" line | On 2026-11-09 the tank ran at ~30 FPS visible on AC (Radeon Pro 560) and ~7 FPS on battery (Intel HD 630); macOS picks the GPU, so always record which |

### Added by Steps 12–13 (deferred display checks, rules, a second team)

Hidden-window runs (2026-11-10) cannot answer these: macOS paces a hidden window at about
60 Hz whatever the swap interval, and it never reaches the display. Each needs a person at
the Mac or on a field.

| Measurement | How | What it decides |
| --- | --- | --- |
| **Deferred:** visible FPS, 5 runs | On AC, plugged in, nothing else open: `python3 tools/benchmark.py --profile robots/local/1516X-tank/robot.json --runs 5 --variant=--show-smoke`; note the GL renderer line | Step 12's FPS budget; the only visible figure is one run each on 2026-11-09 (~30 FPS AC, ~7 FPS battery) |
| **Deferred:** native fullscreen transition | Open `./sim`, enter macOS full screen (green button or Ctrl+Cmd+F), drive for 30 s, leave full screen; note whether the HUD scales, the camera keeps the robot framed, and the FPS in the HUD before/during/after | Step 12 fullscreen acceptance; never tested |
| **Deferred:** controller-to-photon latency | The row above (≥ 240 fps video, 20 presses, AC) | Step 12 latency budget |
| Heading after a turn, at rest | On the real robot: turn ~90° at half power, release, then read the IMU heading every second for 10 s (or film from above) | The simulator's yaw-back at rest was its own driver heading hold and is fixed (2026-11-10); this now measures how far a real robot coasts on after release, for the drive-response fit |
| Coast after a zero command | On the real robot, from full speed: (a) PROS `move(0)` (coast), (b) VEXcode `spin(fwd, 0, pct)` or PROS `move_velocity(0)`, (c) `stop(brake)`; film from above or log encoders, 5 runs each | Whether a zero **velocity** target holds zero speed (actively stops) or coasts; the simulator treats it as the motor's stopping mode (coast by default), and the 99R fixture coasts ~290° after a turn in team code, unmeasured |
| Pin and Cup carry angle | On the robot, grip a standing Pin and a Cup the way the driver does, raise, and photograph from the side: the piece's lean from vertical; 5 grips each | The simulator carries both 24–44° off vertical with the pivot down (CAD flex-axle lean 45°), which alone explains 0/30 Pin scoring; a real lean would confirm or refute that |
| Cup released from spinning flex wheels | Score a Cup on a raised Goal with the jaw button held until release, and again with it let go first; 10 each, note any Cup that topples with nothing touching it | In the simulator one near-upright Cup toppled with no contact only when the wheels were spinning at release |
| Solenoid polarity | For each pneumatic mechanism: in team code, `set_value(true)` / `set(true)`, and note whether the cylinder extends or retracts | The profile takes true as extending towards the joint's maximum (`bodies.NAME.adi_polarity` is provisional until checked) |
| Robot starting envelope (SG1) | Tape measure the robot in its starting configuration: length, width, height; each must be ≤ 18 in (457 mm) | The import does not check it; also the chassis footprint used for Midfield (SC6) |
| Midfield tape square | On an assembled field: inner edge to inner edge of the white Midfield tape on both axes, and the tape width | SC6 boundary, now an interpretation of one tile across (0.594 m, [Rules check](RULES_CHECK.md)) |
| Nesting edge cases | Referee or Q&A ruling, with photos: a Pin resting in a Goal's funnel not seated; a Pin tip just inside a Cup rim | The simulator's nesting thresholds (6 mm radial, 12 mm above rim, 5 mm into a Cup) are interpretations |
| Toggle seating | Push each Toggle partly over and release; does it fall to a seated face? Measure the tilt at which it no longer returns | SC4's "fully seated" is geometric here (5°), with no detents |
| A second team's import | A team other than 1516X provides: STEP export, its PROS/VEXcode project (whole project, not one file), robot mass with battery, each joint's travel and gear teeth, and which way the robot faces in CAD; someone who has not read the engine follows [Import your robot](IMPORT_YOUR_ROBOT.md) and records every step | Step 13 acceptance; the 99R rehearsal used a synthetic fixture and needed 6 manual workarounds |

## C. Lift, claw, pneumatics, and Toggle

Measure these with the battery and game-piece payload recorded. Use the same
claw point and floor datum in every height image. Video from a fixed side view
with a ruler in plane is more useful than an unscaled moving-phone clip.

| Measurement | Procedure and output | Model question it answers |
| --- | --- | --- |
| Lift stages and absolute claw height | At bottom, halfway, full, and 5–10 intermediate encoder positions, record fixed/middle/outer/carriage displacement, retained rail overlap, motor angle, and **absolute height above tile of the named claw point**. Repeat rising and falling, empty and carrying Pin/Cup/pair. | Confirms cascade ratio, backlash, gravity sag, third-carriage motion, the reported 42-inch height, and the CAD's apparent 79 mm carriage obstruction. |
| String and spool | Measure bare spool radius and effective wound radius at bottom/mid/full; photograph string route, wraps, pulleys, anchors, and tension. Turn motor a known number of revolutions and measure each stage's movement. | A claimed 0.4-inch radius alone cannot encode string routing or changing wound radius. |
| Lift response | Record time, motor voltage/current/RPM, stage height, overshoot, drift over 10 s after release, and descent speed for empty/Pin/Cup/pair at several commands. | Fit load, friction, hold gains, and motor gearing. |
| Pivot piston | Record solenoid port, pressure, extend/retract polarity, cylinder stroke, claw angle at both hard stops, switching delay, travel time, and angle under payload. | The CAD rod end is unmated; the current approximately 45° virtual pivot is not calibrated. |
| Jaw and flexwheels | Record jaw gap/angle open and closed, jaw motor port/type, flexwheel diameter/compression with Pin and Cup, gear/ratchet direction, shaft turns per motor turn, loaded RPM/current, grip pull-out force, and opening/closing times. Verify flexwheels rotate inward during close and remain still during open if that is what the built robot does. | Determines whether the imported claw can physically capture and retain each object. |
| Toggle drive | Record motor port/type, full tooth/chain path and signed ratio, free speed, current while touching a field Toggle, contact force/position, resulting field Toggle angle, and any slip or stall. | Replaces the profile's provisional 1:1 Toggle ratio and checks wall contact without artificial launch. |

Run at least 10 pickup trials each for a floor Pin, floor Cup, and nested pair
from repeatable offsets and approach angles. Record success **and failure**, object
orientation, jaw pose, feed time, retention through lift/pivot motion, release
time/direction, and final pose on the floor or Goal. Repeat on empty and occupied
Goals at accessible heights. A single successful staged release does not prove
reliable floor-to-Goal scoring.

## D. Pins, Cups, Goals, Loaders, Toggles, and the field

Measure pieces on the actual foam tiles. Sample several physical pieces; a
catalogue dimension or one unusually worn object should not set every mass and
friction parameter. Identify each trial's piece and tile patch.

| Measurement | Practical procedure and output | Sim use |
| --- | --- | --- |
| Piece mass and shape | Weigh at least 5–10 Pins and Cups separately; caliper external diameters, length/height, flange, cup rim, wall/web where accessible; balance to locate COM. Record variation and whether Pin/Cup are nested. | Mass, inertia, collision silhouette, nest geometry. |
| Static balance/tipping | On tiles, slowly tilt the surface with a measured angle, then use repeatable low-speed bumper impacts; video the angle, contact point, robot speed, and whether it returns upright or falls. Repeat 10 times per condition. | Stable goal stacks versus easy ground knock-over; avoids arbitrary upright snaps. |
| Sliding and rolling | Use a spring scale for slow sliding in several orientations; film a controlled roll/spin from a marked start and measure position/angle over time. | Sliding, rolling, and torsional friction and sleep thresholds. |
| Drop and bounce | Film drops from measured 0.10, 0.25, and 0.50 m, tip/side/rim orientations, at high frame rate; record first rebound, time to rest, and final orientation. | Restitution and contact damping. |
| Nested and stacked stability | Measure seating depth and clearance for Pin↔Cup, Pin/Cup on every Goal type, and 1–4 nested pairs. Add a controlled horizontal push or robot tap; record break/separation threshold and which members move. | Stack support, friction, and transition from nested pair to independent pieces. |
| Grip and release | Measure flexwheel deflection and force with pieces; track pickup and eject velocity, pull-out force, insertion direction and seat position. | Contact-based capture and reliable scoring rather than a generous hidden radius. |
| Goal/Loader/Toggle geometry | Measure field-relative positions, socket lip/heights/openings, Loader lower/raised heights and chute clearances, Toggle axis/blade reach and resistance; photograph with a ruler. Cross-check against the chosen official drawing revision. | Prevents correct-looking visuals with incorrect physical contact. |
| Loader and Toggle behavior | Release Pin, Cup, and pair from raised/lowered Loaders; film travel and jams. Spin each Toggle with the robot at several approach speeds; record angle, return/detent, contact force and chassis reaction. | Match-loading and Toggle physics. |

For field geometry, record tile width, inner wall span, wall thickness/height,
Goal centres and heights, diagonal/line locations, Loader locations, and any
setup deviations. Keep **official specified dimensions** separate from
**measurements of your assembled field**; the latter include build tolerances.

## E. Data handoff and validation rules

Put one session in a directory such as:

```text
measurements/2026-11-06-tank/
  README.md                 # robot/CAD/code revisions, instruments, coordinate frame
  hardware.csv              # ports, motor types, gearing, dimensions, masses
  real/runs.json            # vexsim-driver-runs/1 manifest
  real/traces/*.csv         # raw PROS logger files
  real/pose/*.csv           # independent video-tracked pose
  video/                    # raw overhead and side views; preserve original FPS
  mechanisms.csv            # lift, pivot, jaw, Toggle observations
  pieces.csv                # one row per piece/trial, including failures
  field.csv                 # official and as-built dimensions distinguished
```

Use a consistent `trial_id` across CSV, video, and notes. Include date/time,
operator, instrument resolution, battery/temperature, tile/wheel condition,
payload, start pose, whether a wall/object was contacted, and any abnormal
event. Keep original files unchanged; make corrected/derived pose traces in a
separate folder with the processing script or method recorded. Do not commit
private robot CAD, raw video, or personally identifying media to the public
repository by accident.

**Minimum useful first handoff:** photos of ports/gears/string routing;
three mass readings; named 42-inch claw point and bottom/mid/full heights;
three `straight_50_down` traces plus synchronized overhead pose videos; and
one completed run manifest. This lets the team verify the logger, units,
signs, timing, and hardware map before collecting all 45 runs. It is not enough
to declare the simulator calibrated.

**Accuracy gate:** agree on task-relevant error tolerances before examining
held-out results. Fit parameters only to `fit` runs, report every held-out
failure and uncertainty, and check the final parameters against different
payloads, lift poses, contacts, and piece trials. A passing simulator unit test
or realistic-looking video is not a real-world accuracy result.
