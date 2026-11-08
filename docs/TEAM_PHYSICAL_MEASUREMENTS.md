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
