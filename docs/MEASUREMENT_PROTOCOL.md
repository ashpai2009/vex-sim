# Real-robot measurement protocol

The current profile combines source CAD geometry, official field drawings, team code and owner-confirmed controls with estimated dynamics. It is not yet calibrated. Record date, battery/load, units, instrument, repetitions and uncertainty; preserve raw measurements and the profile/revision used.

## Robot and mechanisms

| Measurement | Method | Model value to replace/check |
| --- | --- | --- |
| Complete robot mass | Weigh competition configuration with battery, three repeats | `mass_kg`, currently 8 kg estimated |
| Chassis/moving masses | Weigh fixed body, each moving pair, claw and wheel/roller assemblies separately | Total-mass accounting, 2 kg carriage, 0.25 kg intermediate pair, 0.8 kg claw |
| COM and inertia | Balance/pendulum measurements at down/mid/full lift; use actual material masses with CAD | Chassis COM; stage/claw COM and bounding-box inertia estimates |
| Lift travel and engagement | Mark fixed/middle/final rails; measure all endpoints and retained overlap | 640 mm final /320 mm middle and 27/37 mm minimum engagement estimates |
| Cascade deployment | Record middle/final travel at several positions and under payload | Provisional half-speed middle constraint /stage multiplier |
| Lift loaded speed and hold | Video plus motor voltage/encoder/current with no payload, Pin, Cup and pair | Spool leverage, motor curve, friction and holding response |
| Wrist zero and hard stops | Level/reference photographs of −90°, 0°, +10°; log relative motor angle | Absolute CAD alignment, soft stop/overshoot, station keeping |
| Claw seating and ejection | Side/front video with Pin, Cup and nested pair in each pose; measure contact point and eject direction/speed | CAD front reference versus shaft-side seats, guided floor path and pressure budget |
| Floor-to-Toggle chain ratio | Mark shafts; count turns and note direction while floor intake runs | Coupling confirmed; signed +1:1 ratio/polarity still provisional |
| Claw shaft gearing | Count upper/lower turns; confirm same-shaft wheel direction and motor type | Upper/lower −1 ratio; motor torque/power and actual gear losses |
| Goal approach clearance | Drive slowly toward each Goal with lift down/raised; measure frame clearance from both sides | Broad lower chassis proxies, wrist center and collision-safe scoring reach |

CAD confirms the 63.5 mm plate opening and 1.6002 mm thickness. Measure the built plate and rubber contact too: source geometry does not capture manufacturing tolerance or flexwheel deformation. Do not increase travel to 38 inches from a guessed stack height.

## Drivetrain and sensors

Use the real foam field. Log timestamp, per-motor voltage/current, encoder angle/RPM and IMU at 100 Hz. Independently measure position with marked video or external tracking, since wheel odometry cannot observe slip. Repeat each condition at least three times with recorded battery voltage.

1. Straight and strafe runs at 25/50/75/100%; standing-start and steady-speed segments.
2. Turns and combined drive/strafe/turn, with down/mid/full lift and each payload.
3. Coast and electrical-brake stops from repeatable initial speeds.
4. Gentle push/traction tests and contact with a crowded piece pile; avoid damaging stall procedures.
5. IMU calibration delay, stationary drift/noise, heading convention and sensor update/latency; encoder tare and slip response.
6. V5 radio/Brain USB connect, stale/disconnect/reconnect and neutral behavior. Measure input-to-motion latency with synchronized video/timestamps.

Fit rolling radius/reduction before torque efficiency, then driven/passive slip and stopping resistance. Fit inertia from independent data rather than compensating for wrong mass with friction. The simulator's IMU currently uses zero noise/drift/calibration delay, and odometry integrates wheel deltas rather than reproducing the team's exact EKF.

## Pins, Cups, stacks and loaders

| Measurement | Procedure | Why |
| --- | --- | --- |
| Mass /variation /COM | Weigh several halves and complete objects; balance each | Current 60 g Pin /45 g Cup and symmetric COM are estimates |
| Wall/web/tip dimensions | Caliper or section a spare where appropriate | Cup uses 1.5 mm wall /2 mm web estimate; Pin density/inertia may differ |
| Tip balance | Slowly tilt a board, then repeat dynamic knocks on foam | Contact-only balance angles: Pin 11.8–12.2°, Cup 26.0° (docs/PIECE_TRIALS.md) |
| Sliding /rolling /spin | Pull with a spring scale; video controlled roll/spin decay | Sliding coefficient plus separate broad and narrow-tip drag |
| Drops and bounce | Video 10/25/50 cm drops in several orientations | Solver/contact damping, compliance and settling time |
| Nesting depth | Measure Pin→Goal, Pin→Cup, Cup→Pin, one/two/four-pair stacks | Contact seats Pin in Cup 83.3 mm, Pin 7.7 mm proud of a socket; four-pair centre-Goal top 0.895 m is modeled |
| Flexwheel grip | Measure loaded slip, pull-out force, compression and eject speed | Current capped compliant retention/guiding is not rubber simulation |
| Loader insertion | Pin, Cup and pair at several chute heights/orientations; obstruction tests | Mouth margins, sliding friction, delivery and reserve behavior |
| Toggle mechanics | Measure shaft friction, angular stops/free travel, seating and detents | Unlimited rotary angle exists; seated-state physics is uncalibrated |

## Independent validation

Fit on one dataset and reserve different repetitions, paths, payload cycles and crowded stacks for validation. Compare time, distance, heading, lift/wrist pose, final piece positions and placement success with agreed tolerances and uncertainty. Record failures too. Native numerical tests and drawing agreement cannot replace this gate.
