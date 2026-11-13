# Claw trials (Step 6)

Step 6 of the [quality plan](QUALITY_13_STEPS.md): make an imported claw pick up,
carry, release and score Pins, Cups and nested Pin–Cup pairs through its physical
geometry. **Every number here is a simulator outcome.** None is a real-robot success
rate, and none can be one until the team runs the trials listed in
[Physical measurements](TEAM_PHYSICAL_MEASUREMENTS.md) ("Added by Step 6").

## Tools

```sh
# One trial: one JSON line with success, the failure reason and the contact record.
./build/vex-sim-headless PROFILE claw-trial pin|cup|pair task=carry,grip_z=.155,pivot=max,squeeze=hold
# A matrix: operating-point search, then variations; writes results.jsonl and report.md.
python3 tools/claw-trials.py PROFILE --out DIR [--field FIELD] [--grip .125,.14,...]
```

`claw-trial` reads the claw from the profile: the grip bodies are the `ratchet_from`
bodies and what is linked to them (or `grip=a+b`), the close/open action is the
ratchet source's command (or `close=`/`open=`), the pivot is the pneumatic body, and
the lift is the slide driven by `lift`. A profile without a field takes `field=PATH`
(`tests/profiles/impact_field.json` holds the official Pin, Cup and Goal geometry).

| Option | Meaning |
| --- | --- |
| `task` | `pickup`, `carry` (pick up, drive 0.6 m, stop, turn 90°, stop, reverse, lower, release on the floor, back off 0.3 m), `score` (raise above the `goal=low|high|centre` Goal, steer the held piece over it, lower, release, back off), `retrieve` (the piece starts seated on a Goal), `capacity` (two pieces side by side, `second=pin|cup`) |
| `grip_z` | grip-centre height above the piece's base, m, converted to a lift target through the measured linkage |
| `pivot` | `min`, `max` or `start` end of the claw pivot |
| `squeeze` | `release` (L2 let go after closing, as the team's CAD-era code does: `move_voltage(0)` with HOLD) or `hold` (kept pressed) |
| `offset`, `depth`, `speed`, `turn`, `heading`, `standing`, `jaws=closed`, `close_s`, `runup` | approach: lateral offset from the mouth centre, stop depth past the grip line, drive effort, curved approach, piece yaw, lying piece, closed jaws, close time, run-up |
| `visual=1` | also load the render meshes and report the visible-CAD gap at every first touch |
| `trace=1,trace_file=F` | 100 Hz CSV of piece pose (world and claw frame), contacts, force, jaw angle, hold target, voltage, flex speed |

The scripted driver only presses the profile's buttons and sticks. It stops on its
mark using position and speed feedback, steers a held piece over a Goal, and
otherwise leaves everything to contact physics. A failure is named after the first
thing that went wrong: `pushed_away_before_mouth (first touched X)`,
`knocked_over_on_approach`, `not_between_grip_wheels`, `no_grip_contact`,
`slipped_on_raise`, `dropped_during_<phase>`, `shifted_in_claw`, `trapped_in_claw`,
`dragged_on_release`, `pair_split_on_pickup` and `pair_separated_on_release`,
`did_not_reach_goal (blocked by X | piece hit the Goal)`, `missed_goal`,
`tipped_on_goal`, `off_centre_on_goal` (> 2 cm), `capacity_exceeded`. Two Step 5
checks run on every trial: `phantom_contact` (a piece moved more than 5 mm before
any robot part or piece touched it) and `launched` (a piece moved faster than the
robot plus the flex-wheel surface speed plus 0.3 m/s). Trials keep every body awake:
MuJoCo skips a sleeping body's collisions, so a piece set down at rest could
otherwise float.

## What was wrong with the imported tank claw, and the fixes

Each cause was found in trials on `robots/local/1516X-tank/robot.json` (private CAD)
and fixed where it arises.

1. **Proxies filled the mouth.** The claw and jaw boxes were fitted to part bounding
   boxes. The angled jaw arms and the claw's front aligner plate (`ml aligner`, real
   material only at the two sides below 0.18 m) produced boxes across the whole opening
   between the flex wheels. A Pin was knocked over by invisible boxes 9 cm before
   reaching the flex wheels. The boxes are now fitted to the CAD surface
   (`setup-robot.py surface_fitted_proxies`: 2.5 mm samples, 4 mm voxels, a
   least-empty-volume merge, up to 24 boxes per body) in frames aligned with the claw's
   18.5° tilt and each jaw's arm direction (new box `rotation_deg`). Where they touch a
   Pin they are now within about 2 mm of the visible CAD, measured against the mesh's
   convex hull with `visual=1`. Before, they were 11–18 mm proud. The earlier note
   that the jaws had "about 4%" false volume measured against part bounds, not the
   mesh.
2. **The flex wheels were spinning boxes.** Each flex shaft was one 41 × 58 × 85 mm
   box. Turning at 1200°/s, its corners reached about 15 mm past the tread. Each shaft
   now has `collision_cylinders` measured from its CAD parts: two 1.625 in flex wheels
   (r 20.9 mm, 12.7 mm wide) and the 36T gear (r 20.2 mm).
3. **The ratchet freewheeled both ways when L2 was released.** A ratchet's pawl locks
   back-driving against the holding motor. `ratchet_backdrive: locked` (now the default)
   catches after 2° of backlash and resists up to the motor's stall torque. The backlash
   also keeps the source jaw's own end-stop rebound from kicking the shaft round.
4. **The grip vanished when L2 was released.** The jaw stalls on a Cup at about 7°,
   and the hold law then held the jaw's angle. Rigid wheel contact is about 60 N/mm
   stiff, so a 0.2° back-off dropped the squeeze from about 15 N to about 1 N, and the
   Cup slid out the first time the robot accelerated. On the real claw the 30A flex
   wheels stay compressed while the V5 motor holds its own shaft. The new
   `series_stiffness` makes the motor drive and hold a simulated rotor, joined to the
   jaw by a spring. The rotor-side hold damping is capped at half the rotor inertia over
   the step, beyond which it diverged. On the tank this is `8.4 N m/rad` (a **guessed**
   1.5 N/mm of squash at the 75 mm lever). About 3 N now remains on a held Cup.
5. **A gripped nested pair came apart.** The Pin–Cup weld breaks once either piece
   leans past 15° unless it is held, and "held" only knew the built-in claw's slots.
   A pair that touches the robot now keeps its weld (`src/simulation.cpp`).

The contact physics is otherwise unchanged. The fixes add no capture radius, no
attraction, no upright snap and no preload: a piece enters only through the opening
between the wheels.

### Effect on the tank (simulator)

Carry trials (pick up, drive, turn, hard stops, release) at the operating points
below, lateral offset −4…+4 cm × speed 0.25 and 0.5, 10 trials per piece:

| Profile | Pin | Cup | Pair |
| --- | --- | --- | --- |
| Before Step 6 (part-bound boxes, box flex wheels, free ratchet, rigid jaw) | 0/10 (knocked over ×10) | 0/10 | 0/10 |
| After, but rigid jaw | 4/10 | 0/10 (dropped while driving ×4) | 8/10 |
| After, but free ratchet | 5/10 | 2/10 | 8/10 |
| After (all fixes) | 7/10 | 5/10 | 8/10 |

## Simulator trial results

### 1516X tank CAD profile (`robots/local/1516X-tank/robot.json`, private)

`python3 tools/claw-trials.py robots/local/1516X-tank/robot.json --field tests/profiles/impact_field.json --grip .125,.14,.155,.17,.185,.21,.23,.25`,
2026-11-08: 569 trials, 180 out of lift reach. Zero phantom contacts (largest motion
before contact 0.8 mm), zero launches, zero capacity breaches, zero errors.
Operating points, chosen by the simulator's own carry search:

| Piece | Pivot end | Grip centre above base | L2 after closing |
| --- | --- | --- | --- |
| Pin | max (claw lowered, flex axles 45° from vertical) | 0.155 m | kept pressed |
| Cup | max | 0.17 m | released |
| Nested pair | min (CAD pose, axles vertical) | 0.23 m | kept pressed |

| Task (10 trials: 5 offsets × 2 speeds) | Pin | Cup | Pair |
| --- | --- | --- | --- |
| Carry and release on the floor | 7/10 | 5/10 | 8/10 |
| Score, low Goal | 0/10 (tipped on Goal ×6) | 0/10 (off centre ×6) | 6/10 |
| Score, high Goal | 0/10 | 6/10 | 2/10 (blocked short of Goal ×5) |
| Score, centre Goal | 0/10 | 6/10 | 3/10 |
| Retrieve from a low Goal | 4/10 | 7/10 | 7/10 |

By offset (carry, score and retrieve together): the Cup succeeds 70–80% within ±2 cm
and 0–20% at ±4 cm; the Pin 10–40% at every offset; the pair 30–70%. Every
approach with the jaws already closed, a curved approach, a 7 cm offset or a lying
piece failed, as it should. Capacity trials (Pin+Pin, Pin+Cup, Cup+Cup side by side)
never held more than one Pin and one Cup.

What the CAD geometry itself decides (these are not solver artefacts):

- With the pivot down the flex axles lean 45°, so pieces are carried leaning (about
  20–25°). A Pin or Cup lowered and released from there can fall over, and a leaning
  Pin's lower end strikes a raised Goal's side before it is over it.
- In the CAD pose the axles are vertical, but at the bottom of the lift the flex wheels
  start about 0.2 m up: they reach only the top 3–4 cm of a standing Pin or Cup, and a
  pair's Pin.
- With the pivot down, the claw frame and jaw hub sit just inside the mouth at about
  0.16 m. A standing Pin's top (0.165 m) hits them whenever the flex wheels are low
  enough to grip at or below its flange. The only reachable band is the shaft above
  the flange, which narrows upward, so a squeezed Pin is pushed downward out of the
  wheels. That is why the Pin needs L2 kept pressed.
- A Cup's 80 mm rim meets the jaw V before its axis passes the wheel line, so it is
  held right on the line, where a round piece squeezed by two wheels creeps outward.
- A Pin seated deep in a low Goal socket shows only its narrowing top, so retrieving
  it is unreliable.

### Pin scoring, cause isolated (2026-11-11)

Re-run on the private tank at the documented Pin operating point (pivot max, grip
0.155 m, L2 held), 5 offsets × 2 speeds per Goal: **0/30**, as before. Each failure was
then checked against a cause that does not involve the claw.

| Outcome (of 30) | What isolates the cause | Verdict |
| --- | --- | --- |
| no grip contact, 12 (every ±4 cm trial) | the mouth's opening; the Cup and pair fail the same offsets | approach accuracy and CAD mouth width |
| tipped on the Goal, 9 | the Pin is held 24.7–44° off vertical (pivot-down flex axles lean 45° in the CAD). **With no claw**, `piece-trial release` of a Pin 1 cm off-centre topples on every Goal at 20° and 25° and seats or perches at ≤ 15° | the lean, i.e. CAD geometry; release is clean (dragged 2–4 mm) |
| Pin hit the Goal side, 5 | a leaning Pin's lower end reaches a raised Goal before its axis does (Step 7) | CAD geometry |
| blocked by chassis, 4 | the new `blocked_by_detail` names the proxies: `chassis_box1` at robot (0.098, 0.173) and `chassis_box41` at (−0.102, 0.148), touching the Goal's sloped base 17–41 mm up. Thousands of CAD surface samples lie within 15 mm of both contacts (nearest 3.7–4.2 mm), so they are real material, not the proxies Step 9 flagged as spanning an opening | CAD geometry: the front structure and left rail are 0.2 m apart near the floor and the Goal base (about 14 cm there) meets them at a 2 cm offset before the Pin, held 6 cm inside the mouth, is over the socket |

An upright Pin seats freely only within about 12 mm of the axis: its 35.6 mm end must
clear the Goal's straight 60.1 mm bore (drawings), so 15 mm off it lands on the rim and
falls. The 35 mm window noted in `simulation.hpp` belongs to the built-in claw's release
guide, which imported claws do not have; the comment now says so.

**No simulator collision or release defect was found in the Pin failures.** Scoring a Pin
with this CAD needs it carried upright, which the pivot-down axle lean prevents.

Cup, same matrix (pivot max, 0.17 m, L2 held): carry 6/10, score 0/2/1 (low/high/centre),
matching Step 8. Two findings:

- **Defect fixed:** the trial called any piece that moved more than 5 cm after release
  "dragged_on_release", even with no robot contact. Traced, a centred Cup held at 4.7°
  sat on the centre Goal at 8° with nothing touching it and toppled over 1.5 s. Trials
  now record `touched_after_release` and call a contact-free move
  `fell_after_release (no robot contact)` (CTest `claw-trials` checks the invariant).
- **Open, not a demonstrated defect:** that Cup falls only with L2 held (the flex wheels
  spin at about 1000°/s against it until the jaws open); with L2 let go the same near-upright
  Cup scores 4/4 on the centre and high Goals, and a free Cup released at up to 12° seats
  every time. Whether a real Cup released from spinning flex wheels topples is unmeasured
  (added to the checklist). The leaning (23–25°) Cups are genuinely dragged while the
  robot backs off.

### Public synthetic fixture (`tests/profiles/claw_trial_tank.json`)

An invented six-wheel tank: a lift, a pneumatic pivot, two gear-linked jaws on one
5.5 W motor with `series_stiffness`, two-wheel flex shafts as cylinders behind a
locked ratchet, and jaw arms above the treads. Nothing spans the mouth (89 mm open).
569 trials: zero phantom contacts, launches, capacity breaches or errors. With only
about 4.5 mm a side for an 80 mm flange or rim, offset dominates: the Cup carries,
scores and retrieves in 80–100% of trials within ±2 cm and in none at ±4 cm. CTests
`claw-trials` (16 checks plus a no-phantom/no-launch check on every trial, including
the rigid-jaw cause test) and `claw-trials-matrix` (quick grid; fails on any error,
phantom contact or launch) run on it.

Step 7 rerun (2026-11-08, after the spool and piston-link changes; same grid): Pin
carry 4/10, Cup 4/10, pair 7/10; Pin scoring 0/10 on every Goal; Cup 0/5/5 and pair
5/3/3 of 10 on low/high/centre; no phantom contact or capacity breach; one launch flag
(two wedged Pins). The Pin carry rate is chaotic at its operating point (±2/10 from
1e-6 perturbations). Details in [Lift and pivot trials](LIFT_TRIALS.md).

Step 8 rerun (2026-11-08, after the piece changes in [Pin and Cup trials](PIECE_TRIALS.md):
the resting-posture torque removed, Cup rolling friction 0.03 → 0.005 m, the nested
weld breaking under tension; same grid): Pin carry 6/10, Cup 6/10, pair 10/10; **Pin
scoring 0/10 on every Goal**; Cup 0/2/1 and pair 8/1/1 of 10 on low/high/centre;
retrieve 4/8/10. Zero phantom contacts, launches, capacity breaches or errors. The Step 7
wedged-Pin launch was caused by the removed posture torque (a temporary build with it
restored reproduced the 1.543 m/s launch exactly); it does not recur in 25 two-Pin
trials. The Step 7 Cup scoring (5/10 high and centre) depended on the 0.03 m rolling
friction holding Cups leaning on the Goal; with it restored in a temporary build the
5/10 returns.

## Limits of the model

- `series_stiffness` 8.4 N m/rad, the ratchet's direction, 2° backlash and lock, the
  35° jaw travel, the 1200°/s flex speed and the 45° pivot are unmeasured. The CAD shows
  no ratchet at all.
- Contact friction between the flex wheels and pieces is the shared piece friction
  (0.65), not a measured 30A-on-plastic value. Wheel compression is lumped in the jaw
  drive, not at the tread, so a piece touching only a jaw arm also feels it.
- Pin–Cup nesting is still the existing weld (Step 8). Lift heights and the piston are
  Step 7.
- The operating points are what the simulator found best, not how the team drives.

## Questions that block physical validation

1. Is the CAD claw (motor jaws, flex wheels, ratchet, pivot) still on the robot? The
   team code removed the claw motor on 2026-10-30 and drives a pneumatic claw on `'H'`
   (audit Q15–Q16).
2. Which way does the pivot piston move the claw, and at what angles are its stops?
3. Does the claw keep squeezing after L2 is released? The CAD-era code idled to HOLD.
4. What is the flex wheels' force against compression, and is there a ratchet, and
   which way does it lock?
5. How do drivers pick pieces: standing or lying, at what claw height and pivot end,
   with L2 held through the carry?
6. Real pick-up, carry, release and scoring success rates, with failure causes, from
   the trials in [Physical measurements](TEAM_PHYSICAL_MEASUREMENTS.md).
