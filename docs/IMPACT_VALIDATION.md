# Impact validation (Step 5)

Step 5 of the [quality plan](QUALITY_13_STEPS.md): impacts, wheel lift and freedom from
artificial launching. This page audits how the robot and the field exchange impulses,
records the defects found and how they were fixed, describes the impact harness and its
energy account, and gives the workflow for comparing against real footage. **No real
impact has been measured.** Every rebound, rise and tilt below is the model's answer;
the regressions check the model's internal consistency, not the robot. Game-piece
tipping and stacking are Step 8; proxy-versus-mesh fidelity is Step 9.

## 1. How impulses are exchanged

| Element | Model (`src/model.cpp`, `src/field.cpp`, `src/override_geometry.cpp`, `src/simulation.cpp`) | Can it add energy or push early? |
| --- | --- | --- |
| Chassis | Free joint (the 1516X X-drive profile instead uses `keep_upright`: X, Y, yaw and 8 mm of vertical travel, so it cannot pitch, roll or show wheel lift). Collision boxes `contype 4 / conaffinity 5` | No; ordinary soft contacts |
| Wheel on tile | Support sphere, explicit `condim 1` pair with the floor (normal force only), custom slip law for friction (Step 4) | The slip law opposes slip at the velocity it sees; the ledger confirms it only removes energy (positive work ≤ 1e-5 of its dissipation, from mid-step velocity reversal) |
| Wheel on anything else | **Since Step 5:** a tread cylinder of the wheel's radius and width (`conaffinity 212`: perimeter, field, pieces, Toggle bars and blocks). Before: the support sphere itself | Fixed defect, section 2 |
| Lift, claw, imported mechanisms | Box proxies on their bodies (`4/17`, claw `8/5`), motor and hold laws | Motors pay for their work (booked as such); proxies are ordinary contacts |
| Perimeter | Four world boxes `4/6`, soft (`contact_time_s` 10 ms, damping ratio 1), `collision_friction` 0.4 or `contact_response.wall_friction` | No |
| Goals | Fixed bodies: casing box plus eight frustum sectors whose top cone slopes inward (`16/31`) | No, but the sloped cone lifts whatever rides up it (section 3) |
| Toggles | Hinged triangular bar of three thin blade meshes (`64/31`), bearing blocks (`128/31`). Robot proxies meet it rigidly; the 1516X X-drive's flexwheels meet it through a custom pressure-and-traction law instead | The law pushed before contact (fixed, section 2); it now never returns more than its spring stored |
| Pins and Cups | Free bodies, `condim 6`, friction 0.65, sleeping allowed; Override meshes and wall boxes | Hidden helpers act on them, not the robot: grip and release guide (built-in claw only, while commanded). The stack posture torque that was listed here was removed in Step 8 (docs/PIECE_TRIALS.md). Step 6 and 8 |
| Solver | `implicitfast`, elliptic cones, no contact margin anywhere (MuJoCo makes contacts only on overlap), 40 iterations to 1e-6 with an Override field, 100 to 1e-10 without; 500 Hz | No margin means no MuJoCo force before overlap; soft contacts allow millimetres of overlap (section 3) |
| Start | `place_robot`: footprint check; robot ignores Pins, Cups and Toggles it was placed against until clear | Imported proxies were outside the footprint (fixed, section 2) |
| Contact filter | `mjcb_contactfilter` scopes held pieces and start-pose grace | It discarded MuJoCo's bitmask test (fixed, section 2) |

## 2. Defects found and fixed

Each was found with the harness below, fixed where it arises, and is covered by a
regression. None is hidden by a clamp, a forced pose or disabled collision.

1. **The contact filter switched off MuJoCo's contype/conaffinity test, simulator-wide.**
   Installing `mjcb_contactfilter` (for held pieces and start grace) *replaces* MuJoCo's
   geom bitmask check; only its body-level broadphase prune survives. Any two geoms on
   bodies that passed the prune could collide whatever their bits said. A minimal
   MuJoCo model confirms it (a sphere `0/212` over a floor `1/6`: no contact by default,
   one contact once any filter callback is installed). On the shipped profiles the
   affected pairs were the 1516X X-drive's Toggle flexwheel cylinders (`32/17`), which
   struck the perimeter (`4/6`) rigidly although their masks exclude it, and any new
   geom whose masks should have kept it off the floor. Fix: the callback applies the
   bitmask test first, exactly as MuJoCo's default does (`src/simulation.cpp`
   `grasp_contact_filter`). CTest `impact-ledger` checks that no contact exists between
   geoms whose masks forbid it.
2. **Wheel support spheres struck walls, Goals and pieces with wheel that does not
   exist.** The sphere is a full wheel diameter across (101.6 mm on a 4 in wheel with a
   25 mm tread) and it spins with the wheel. Measured with the harness, impulse through
   sphere contact points beyond the tread's half-width: every front-wall impulse of the
   example X-drive (8.9 N s at 1 m/s); the whole of a 1 m/s side hit on the synthetic
   impact tank (35 N s, 38 mm outside the tread); 2.6 N s of a tank side hit; and a
   spinning sphere flicked a lying Pin to 2.6 times the robot's speed. Fix: the sphere
   now touches only the tile (its job: one smooth floor contact for the slip law), and
   each wheel meets everything else through a tread cylinder of its own radius and
   width (`src/model.cpp`). Floor support is unchanged: one sphere contact per wheel
   carrying the whole weight (checked).
3. **The Toggle flexwheel law pushed the robot through air.** Its gap was measured to
   the circle the bar's blade tips sweep (30.2 mm) and pressure began 4 mm outside even
   that, while the flat faces are 15.1 mm from the axis. The harness measured up to
   21 N acting with the proxies 17.8 mm apart, 0.4 to 2.2 N s per Toggle approach.
   Fix: pressure starts when the wheel overlaps the swept circle (the 4 mm preload is
   gone). The swept circle itself is kept on purpose: a law using the true triangle
   with a single rigid contact point was tried and detents the bar on a face (it stops
   after about 40° whichever way the wheels spin, even with the frame clear), which a
   conforming flexwheel does not do; and a true-triangle gap with a radial force would
   let a turning bar push the wheel without doing work. Facing a flat side the law still
   engages up to 15.1 mm early; the regression bounds the widest gap at that, and
   tracks the law's stored spring energy so it can never return more than it stored.
4. **Start placement ignored imported mechanism proxies.** The footprint covered the
   chassis boxes, wheels and rollers only. A legal start of the 1516X tank backed against
   the wall left its rear Toggle arm 4.4 mm inside the perimeter, and the first step
   pushed the robot off at 0.09 m/s. Fix: the footprint includes every imported body's
   proxies at their start pose (`src/start_placement.cpp`), and `place_robot` refuses a
   pose that leaves any robot proxy more than 1 mm inside the perimeter, by the real
   collision geometry. The same tank start now leaves 0.0 mm and settles normally.

Two harness-only problems were also found and fixed: MuJoCo's `mj_geomDistance` for
box–box pairs can return 0 (or its cap) while its own witness segment says the boxes
are 0.24 m apart, so the harness takes the witness length for separated pairs and the
solver's own contacts as authoritative; and an early piece-crossing layout started with
Pins overlapping each other, so the harness now sizes the spacing from the piece and
refuses any scene that starts interpenetrating.

## 3. Examined and kept

These are model behaviours the harness shows clearly but no measurement contradicts.
Each needs the footage in section 7 before it is called right or wrong.

- **Rebound.** Soft contacts with damping ratio 1 give restitution of about 0.1–0.15 for
  bumper hits on walls and Goals at 0.3–2 m/s on every profile. Real foam-tile robot
  hits may be bouncier or deader; `contact_time_s` is a shared guess.
- **Overlap under load.** 1–5 mm at 0.3–2 m/s for chassis proxies; up to 9 mm (16.7 mm
  peak in one full-power run) between the tank's light 0.12 kg Toggle arm and the bar,
  because MuJoCo's contact softness scales with the effective mass. It dissipates
  energy (ledger), but a thin 6 mm Toggle blade could be passed through in a harder case.
- **Wheel lift grows with lift height.** A raised lift tips the robot over a front
  contact: at 0.8 m/s the tank lifts a wheel 0.9 mm with the lift down and 6.5 mm with
  it at full height (section 5). The provisional centre of mass (on the axle plane
  for the tank) decides how much; measure it first.
- **Climbing sloped faces.** The tank's jaws and flex wheels meet the centre Goal's
  inward-sloping cone at about 0.2 m and ride up it: 10° of pitch and 45 mm of wheel
  lift at 0.8 m/s, with energy falling throughout. A rigid rear bar pressed into a
  Toggle at full power on the synthetic fixture pitches it about 10°, paid for by the
  motors.
- **A lying piece pinched under a bumper edge** leaves at up to about 2.8 times the
  robot's speed on the synthetic fixture (a wedge, energy-consistent).
- **The 1516X X-drive cannot tilt** (`keep_upright`), so its impacts show rise only.
- **Hidden piece helpers** (stack posture, grip, release guide) act on pieces only and
  were inactive in every impact scenario (field-assist work 0). Step 8 removed the
  stack posture torque.

## 4. The impact harness

```sh
vex-sim-headless PROFILE impact SCENARIO [key=value,...]
```

| Scenario | Target | Notes |
| --- | --- | --- |
| `wall` | the +Y perimeter wall | any profile |
| `goal` | one Goal (`goal=low\|high\|centre`), moved to (0, 0.5) m | profile needs a field |
| `toggle` | the Toggle on the +Y wall | `presses=N`, `press_s`, `press_effort`, `spin` (Toggle mechanism command) |
| `pieces` | a row of `count` Pins or Cups (`piece=pin\|cup`), lying across (`lying_deg=90`) or along (0) the path, or `standing=1` | spacing defaults to 3 cm between neighbours |
| `spawn` | the closest start the placement check allows against the wall | reports any initial overlap and the first second of motion |

Common options: `speed` (m/s at contact), `approach_deg` (direction of travel in robot
axes: 0 front, 90 right side, 180 rear), `angle_deg` (travel relative to the target's
normal), `offset` (m, sideways, for glancing hits), `lift` (fraction of travel),
`payload_kg` (lumped at the claw), `power=coast|hold` (released before contact, or the
drive effort held through it; a tank cannot drive sideways, so side hits coast),
`after` (s simulated after first contact), `trace_file` (CSV for comparison), and
`visual=1` (also loads render meshes and reports the visible gap at first contact).

The robot is placed by bisection on the exact proxy distance so that it touches the
target at a known point on the line, accelerated by a velocity-controlled pull at its
centre of mass (coast) or by its motors (hold), and released 3 cm before contact. Every
other field object is removed, so the target is the only thing it can hit.

Output (one JSON line, `vexsim-impact/1`): speed at first contact, rebound speed and
restitution, peak chassis rise, tilt, pitch and roll, peak wheel lift and which wheel,
how many wheels and for how long were unloaded, peak contact force and impulse with the
target (and with anything else), the deepest overlap, every robot proxy that touched and
how hard, the impulse and largest force felt **before the proxies touched** (and the
widest gap it acted across), wheel-sphere impulse outside the tread, settling, a hash
of the final state, and the energy account below.

**Energy account.** With `Simulation::set_energy_ledger(true)` every step books the work
of each force source, force times the step's mean generalised velocity times dt, which
sums exactly to MuJoCo's kinetic-energy change up to the implicit-damping terms: drive
motors, mechanism motors and the test pull (paid for); the tile slip law, the Toggle
law, field assists, passive damping and the solver's constraint forces (each should only
remove energy over a contact). MuJoCo's own kinetic and potential energy of the whole
model is read at the start of each step. Reported: the largest rise of total energy
above its value at first contact beyond what the motors and pull paid for
(`unexplained_peak_j`), each source's net and positive-only work, the Toggle law's
return beyond its stored spring energy, and the residual of the whole account (≤ 6e-3 J
in every run). Enabling the ledger changes no trajectory bit (checked).

## 5. Simulator matrix

**1516X six-wheel tank (private profile, provisional mass 5.5 kg, centre of mass on the axle plane)** (`impact-eval.py matrix`; payload 0.105 kg = Pin + Cup lumped at the claw):

| Scenario | Options | Speed at contact (m/s) | Rebound (m/s) | Rise (mm) | Tilt (°) | Wheel lift (mm) | Impulse (N s) | Before contact (N s) | Unexplained (J) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| wall_front_gentle | `speed=0.3` | 0.29 | 0.027 | 0.0 | 0.0 | 0.0 | 5.4 | 0.00 | 0.000 |
| wall_front_medium | `speed=0.8` | 0.78 | 0.099 | 0.5 | 0.2 | 0.9 | 14.3 | 0.00 | 0.000 |
| wall_front_hard | `speed=1.4` | 1.38 | 0.169 | 1.8 | 0.9 | 3.5 | 24.6 | 0.00 | 0.000 |
| wall_front_driven | `speed=0.8,power=hold` | 0.77 | 0.134 | 0.5 | 0.2 | 0.9 | 71.5 | 0.00 | 0.000 |
| wall_rear | `speed=0.8,approach_deg=180` | 0.78 | 0.106 | 16.3 | 6.4 | 29.2 | 15.9 | 0.00 | 0.000 |
| wall_side | `speed=0.8,approach_deg=90,after=4` | 0.79 | 0.052 | 0.2 | 0.1 | 0.5 | 4.7 | 0.00 | 0.000 |
| wall_oblique_30 | `speed=0.8,angle_deg=30,after=4` | 0.78 | 0.023 | 0.4 | 0.1 | 0.7 | 13.2 | 0.00 | 0.000 |
| wall_front_lift_full | `speed=0.8,lift=1` | 0.78 | 0.111 | 3.6 | 1.5 | 6.5 | 14.6 | 0.00 | 0.000 |
| wall_front_lift_full_payload | `speed=0.8,lift=1,payload_kg=0.105` | 0.78 | 0.118 | 4.0 | 1.7 | 7.4 | 14.8 | 0.00 | 0.000 |
| goal_low_front | `goal=low,speed=0.8` | 0.78 | 0.088 | 3.6 | 1.5 | 6.5 | 24.7 | 0.00 | 0.000 |
| goal_high_front | `goal=high,speed=0.8` | 0.78 | 0.024 | 4.2 | 2.1 | 9.2 | 51.0 | 0.00 | 0.000 |
| goal_centre_front | `goal=centre,speed=0.8` | 0.78 | 0.155 | 20.0 | 10.1 | 44.6 | 29.6 | 0.00 | 0.000 |
| goal_low_glancing | `goal=low,speed=0.8,offset=0.12` | 0.78 | 0.000 | 1.2 | 0.3 | 2.2 | 10.8 | 0.00 | 0.000 |
| goal_centre_lift_full | `goal=centre,speed=0.8,lift=1` | 0.75 | 0.115 | 1.2 | 0.6 | 2.4 | 14.1 | 0.00 | 0.000 |
| toggle_rear_gentle | `speed=0.3,approach_deg=180` | 0.29 | 0.035 | 0.8 | 0.4 | 1.6 | 10.9 | 0.00 | 0.000 |
| toggle_rear_repeated | `speed=0.3,approach_deg=180,presses=5,press_effort=1` | 0.29 | 0.062 | 1.0 | 0.5 | 1.9 | 143.0 | 0.00 | 0.000 |
| pieces_pins_lying | `piece=pin,speed=0.8` | 0.77 | 0.000 | 0.0 | 0.0 | 0.0 | 1.1 | 0.00 | 0.000 |
| pieces_cups_lying | `piece=cup,speed=0.8` | 0.77 | 0.000 | 0.0 | 0.0 | 0.0 | 0.9 | 0.00 | 0.000 |
| pieces_pins_standing | `piece=pin,speed=0.8,standing=1` | 0.77 | 0.000 | 0.0 | 0.0 | 0.0 | 3.2 | 0.00 | 0.000 |

**Synthetic impact tank (`tests/profiles/impact_tank.json`, in CTest)** (`impact-eval.py matrix`; payload 0.105 kg = Pin + Cup lumped at the claw):

| Scenario | Options | Speed at contact (m/s) | Rebound (m/s) | Rise (mm) | Tilt (°) | Wheel lift (mm) | Impulse (N s) | Before contact (N s) | Unexplained (J) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| wall_front_gentle | `speed=0.3` | 0.29 | 0.034 | 0.0 | 0.0 | 0.0 | 3.2 | 0.00 | 0.000 |
| wall_front_medium | `speed=0.8` | 0.79 | 0.073 | 0.1 | 0.0 | 0.2 | 8.7 | 0.00 | 0.000 |
| wall_front_hard | `speed=1.4` | 1.39 | 0.142 | 0.3 | 0.1 | 0.4 | 15.1 | 0.00 | 0.000 |
| wall_front_driven | `speed=0.8,power=hold` | 0.78 | 0.104 | 0.1 | 0.0 | 0.1 | 41.5 | 0.00 | 0.000 |
| wall_rear | `speed=0.8,approach_deg=180` | 0.79 | 0.077 | 0.1 | 0.0 | 0.1 | 8.7 | 0.00 | 0.000 |
| wall_side | `speed=0.8,approach_deg=90,after=4` | 0.80 | 0.106 | 0.2 | 0.1 | 0.5 | 10.8 | 0.00 | 0.000 |
| wall_oblique_30 | `speed=0.8,angle_deg=30,after=4` | 0.79 | 0.036 | 0.1 | 0.0 | 0.1 | 8.6 | 0.00 | 0.000 |
| wall_front_lift_full | `speed=0.8,lift=1` | 0.79 | 0.124 | 1.6 | 0.8 | 3.5 | 8.6 | 0.00 | 0.000 |
| wall_front_lift_full_payload | `speed=0.8,lift=1,payload_kg=0.105` | 0.79 | 0.124 | 1.6 | 0.7 | 3.4 | 8.8 | 0.00 | 0.000 |
| goal_low_front | `goal=low,speed=0.8` | 0.79 | 0.103 | 1.8 | 0.5 | 2.9 | 9.2 | 0.00 | 0.000 |
| goal_high_front | `goal=high,speed=0.8` | 0.79 | 0.091 | 0.6 | 0.2 | 1.0 | 8.6 | 0.00 | 0.000 |
| goal_centre_front | `goal=centre,speed=0.8` | 0.79 | 0.073 | 0.1 | 0.0 | 0.2 | 8.7 | 0.00 | 0.000 |
| goal_low_glancing | `goal=low,speed=0.8,offset=0.12` | 0.79 | 0.000 | 1.3 | 0.4 | 2.6 | 7.3 | 0.00 | 0.000 |
| goal_centre_lift_full | `goal=centre,speed=0.8,lift=1` | 0.79 | 0.124 | 1.6 | 0.8 | 3.5 | 8.6 | 0.00 | 0.000 |
| toggle_rear_gentle | `speed=0.3,approach_deg=180` | 0.29 | 0.027 | 7.4 | 3.1 | 14.9 | 25.4 | 0.00 | 0.000 |
| toggle_rear_repeated | `speed=0.3,approach_deg=180,presses=5,press_effort=1` | 0.29 | 0.039 | 23.1 | 9.5 | 46.3 | 49.9 | 0.00 | 0.000 |
| pieces_pins_lying | `piece=pin,speed=0.8` | 0.78 | 0.000 | 0.0 | 0.0 | 0.0 | 1.2 | 0.00 | 0.000 |
| pieces_cups_lying | `piece=cup,speed=0.8` | 0.78 | 0.000 | 0.0 | 0.0 | 0.0 | 1.2 | 0.00 | 0.000 |
| pieces_pins_standing | `piece=pin,speed=0.8,standing=1` | 0.78 | 0.000 | 2.5 | 1.1 | 5.1 | 53.7 | 0.00 | 0.000 |

The tank's largest responses all come from geometry above the bumper: backing into the
wall (its rear Toggle arm meets the wall first: 6.4° and 29 mm of wheel lift at 0.8 m/s)
and the centre Goal (jaws on the sloped cone: 10° and 45 mm). Neither gains energy. The
synthetic tank's rigid rear bar pressed five times into a Toggle at full power pitches
9.5°, every press lower than the first. The 1516X X-drive (`keep_upright`) rebounds at
0.02–0.21 m/s with no tilt by construction; its Toggle runs still show 0.3–1.5 N s
before contact, all inside the flexwheel law's swept envelope (section 2, item 3).
`spawn` at headings 0, 90, 180 and 270 leaves no proxy inside the perimeter on any profile.

## 6. Regressions

- CTest `impact` (`tests/impact_tests.py`), on the synthetic impact tank and the 1516X
  X-drive: bit-identical repeated runs; for gentle, hard, side, oblique, rear, driven and
  raised-lift wall hits, four Goal bumps, repeated full-power and gentle Toggle pressure,
  the 1516X Toggle law spinning both ways, and five piece crossings: no force before
  contact, no unexplained energy, tile law and Toggle law never inject, the ledger
  closes, the robot leaves no faster than it came and settles, no launch (rise, tilt,
  airborne time bounded), no piece thrown off the floor. Plausible behaviour kept: a
  hard hit rebounds and is a harder impact, harder hits and a raised lift lift the wheels
  more, repeated Toggle pressure does not pump the robot higher, the 1516X flexwheels
  still turn the Toggle more than 90°.
- CTest `impact-ledger` (`tests/impact_ledger_tests.cpp`): the ledger observes only;
  payload validation; the footprint covers imported proxies and `place_robot` refuses a
  buried one; no contact between geoms whose masks forbid it; one support-sphere
  contact per wheel carrying the whole weight; tread proxy at the wheel's size.
- CTest `impact-eval` (`tests/impact_eval_tests.py`): the comparison tooling, below.

## 7. Comparing with real footage

What to film and measure is in [Physical measurements](TEAM_PHYSICAL_MEASUREMENTS.md),
"Added by Step 5". Then:

```sh
python3 tools/impact-eval.py template measurements/impacts            # example manifest + CSV columns
python3 tools/impact-eval.py matrix PROFILE build/impact-matrix.json   # the simulator's answers now
python3 tools/impact-eval.py compare measurements/impacts/impact-trials.json PROFILE build/impact-compare
python3 tools/impact-eval.py metrics TRACK.csv --contact-time 1.234    # metrics of one tracked clip
```

A `vexsim-impact-trials/1` manifest lists each trial's scenario, options (heading, lift,
payload, Goal, pieces; never `speed`), the **measured** approach speed, the weighed mass,
the video frame rate and scale, and either a tracking CSV (`time_s, along_m, rise_m,
pitch_deg, roll_deg, max_wheel_lift_m`, plus the time of first visible contact) or
stated measured values. `compare` replays every trial in the simulator at its measured
approach speed, writes the simulator's own trace, and computes the same metrics from
both series with one function: approach speed (slope over the 0.15 s before contact),
rebound speed (steepest 50 ms retreat within 0.5 s), peak rise, pitch and roll (largest
departure within 1 s from the median of the 0.3 s before), peak wheel lift. Proposed
tolerances, absolute or relative, whichever is larger: approach 0.03 m/s or 5 %, rebound
0.05 m/s or 30 %, rise 3 mm or 30 %, pitch and roll 1.5° or 30 %, wheel lift 5 mm or 30 %
(override with `--tolerances`). Only a tracked trial filmed at 120 fps or more with a
stated scale can PASS or FAIL; anything else is INDICATIVE. It refuses a profile mass
more than 2 % from the weighed one, unknown scenarios or options, a missing approach
speed and duplicate ids (exit 2; a FAIL exits 1). Nothing is fitted: if the footage
disagrees, the cause (mass and centre of mass first, then contact softness and
friction) is found and measured, not tuned to the clip.

## 8. Changes to existing behaviour

Before = this tree with only the four fixes in section 2 reverted (harness and ledger
kept); after = the working tree. Same commands, same profiles.

| What | Before | After |
| --- | --- | --- |
| Floor contact: every Step 4 pull and glide on the contact fixture, example X-drive, 1516X X-drive and 1516X tank | — | **bit-identical** (one sphere contact per wheel either way) |
| Driving, Step 3 and Step 4 calibration defaults, 500 Hz step | — | unchanged |
| Synthetic tank, 0.8 m/s side wall hit | rebound 0.206 m/s, impulse 25.4 N s (24.3 through spheres outside the tread) | 0.106 m/s, 10.8 N s, chassis box only |
| 1516X tank, 0.8 m/s side wall hit | rebound 0.100 m/s, 2.1 N s through spheres | 0.052 m/s, none |
| 1516X X-drive, 30° oblique wall hit | 0.7 mm rise, 4.2 N s through spheres | 0.0 mm, none |
| Example X-drive, wall hits (front, side, rear) | all impulse through sphere surface outside the tread | through the real treads: rise 1.8 vs 1.4 mm at 0.8 m/s, 6.7 vs 5.8 mm at 1.4 m/s; full-power wall-push judder unchanged (0.12 m/s) |
| Example X-drive, Step 4 `wall_bump` | rebound 0.070 m/s | 0.080 m/s |
| Lying Pins and Cups, synthetic tank and 1516X X-drive | spheres touched them (0.01–0.16 N s) | treads only; piece speeds within 0.04 m/s |
| 1516X X-drive through standing Pins at 0.8 m/s | Pins deflected by wheel spheres (1.8 N s), 12.5 N s total | Pins pushed ahead on the front chassis boxes: 71 N s total, peak 75 vs 52 N; no Pin lifted > 4 mm |
| 1516X X-drive Toggle approach, force before contact | 0.71 N s gentle, 2.69 N s with 5 presses, up to 21 N across 17.8 mm | 0.32 and 1.52 N s, all within the 15.1 mm swept envelope (widest 11.8 mm) |
| 1516X X-drive full-pressure Toggle regression (`field`) | passes | passes; 116°/122° one way, 51° the other, at every wall |
| 1516X tank Toggle pressing | rise 1.0–1.2 mm | 0.8–1.0 mm |
| 1516X tank start backed against the wall | Toggle arm 4.4 mm inside the perimeter, 0.09 m/s kick | 0.0 mm, settles |
| 1516X X-drive Toggle flexwheels against the perimeter | rigid contact despite masks | none (masks honoured) |

All 54 earlier CTests and the three new ones pass.

## 9. What stays uncertain

- Every impact number, until the footage in section 7 exists.
- Restitution and overlap depth: they follow the shared `contact_time_s` and damping
  ratio, which nothing has measured.
- Wheel lift and pitch: dominated by the unmeasured centre of mass and lift mass.
- The Toggle law's stiffness (450 N/m), 12 N limit, 2 N traction limit and swept-envelope
  engagement; whether the real frame reaches the bar under full drive.
- Proxy fidelity (Step 9): the tread cylinder ignores omni rollers' scalloped outline;
  box proxies approximate C-channel.
- Penetration of thin blades by light mechanisms under hard pressing.
- Piece behaviour after being struck (Step 8).
