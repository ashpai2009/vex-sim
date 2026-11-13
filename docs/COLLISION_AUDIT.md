# Collision-shape audit: does visible contact match physical contact?

Step 9 of the [quality plan](QUALITY_13_STEPS.md). Render meshes and collision proxies
are separate (CAD triangles are drawn; boxes, cylinders and convex meshes collide). This
audit measures where they disagree, per body and per mechanism pose, so a piece, wall or
Goal never visibly sinks into a part or bounces off empty air without that being known.
It is a model audit: no real measurement is involved or needed, and it does not say the
proxies are physically right, only that they coincide with what is drawn.

## Method

`vex-sim-headless PROFILE collision-audit [key=value,...]` (JSON on stdout) and
`tools/collision-audit.py run PROFILE [--options ...] [--out DIR]` (Markdown report plus
the JSON). For each audited object it casts the same ray against the visible geoms and
against the geoms that can touch the other side (robot proxies that meet field objects;
field proxies that meet the robot) and compares the first hits:

| category | meaning |
| --- | --- |
| match | both within the 5 mm margin |
| gap | the visible surface comes first and the proxy lies more than 5 mm behind it: an object visibly sinks in before contact |
| missing | a visible surface with no proxy within 25 mm behind it (or none at all): a part nothing can touch |
| protrusion | the proxy is reached first: invisible reach, or a proxy spanning an opening the render shows as open |

Rays come from 12 horizontal views every 30°, a top and a bottom view (1 cm grid), and
spherical probes from inside openings outside views cannot see (the claw mouth between
the grip bodies; a Goal's socket; a Cup's bore). The robot is audited alone on an empty
floor at rest and at both ends of every mechanism command, then with the lift raised and
each other command at both ends. Field objects are audited once per distinct shape.

Offsets are **surface separations**: each ray's along-ray offset is multiplied by the
cosine of its incidence on the surface, estimated from the neighbouring rays' hit points
(two 0.5°-offset rays for probes). Before that correction, the fixture's 12 mm front
shell gap read 24 mm from a view 60° off its normal, and oblique views classified small
offsets as gaps.

A region counts as **significant** only when it is at least three grid cells across
(five for "nothing on the other side" rays): wide enough for a Pin tip. Smaller ones are
hole patterns, bolt heads and open channel sides. The report flags a body for review when
one category's significant area exceeds 10 cm²; the 5 mm margin and 10 cm² limit are
proposals until the team agrees them.

Proxy cost is reported as proxy counts by type, convex-hull vertices, the physics step
time alone at rest and with the field, and the contact count.

Fixed while finishing this step: a MuJoCo warning (a model-cache file the process could
not write) was printed on stdout ahead of the JSON and broke `collision-audit.py`. The
simulator now sends MuJoCo warnings to stderr and MuJoCo's log
(`src/simulation.cpp`), an unusable cache directory disables the cache instead of writing
into the working directory, and the tool reports non-JSON output clearly.

## Public regression

`tests/profiles/collision_audit_tank.json` carries three deliberate differences, and CTest
`collision-audit` (`tests/collision_audit_tests.py`) requires the audit to find exactly
those: the chassis shell 12 mm past its proxy at the front (gap, median 12.0 mm, face-on
12.0 mm, max under 16 mm), the shell 10 mm short of the proxy at the back (protrusion,
median 10.0 mm), and a claw finger plate with no proxy (missing, at x > 45 mm, seen with
the lift raised; lowered, the chassis hides it). The six wheels must show no significant
difference. It also checks proxy-cost counts, per-kind field audits (Goals and the Toggle
on the fixture field; Pin and Cup from `robots/1516X/field.json`, each under 10 cm²), the
report tool with a forced MuJoCo warning (clean JSON, warning on stderr) and option
refusals; with the private tank installed it runs a coarse tank audit.

## Results (2026-11-09)

### 1516X six-wheel tank (private CAD, `robots/local/1516X-tank/robot.json`)

166 proxies (154 boxes, 12 cylinders; no convex meshes) for 80 render geoms. Physics step
alone at rest 0.216 ms with 6 contacts: about a tenth of the 2 ms step budget at 500 Hz.
15 poses: rest, lift ±, claw pivot ±, claw ±, Toggle ±, and the lift raised with each.

Significant area (cm²) at rest, and the largest over all 15 poses:

| body | proxies | gap | missing | protrusion (median offset) | worst over poses | role |
| --- | --- | --- | --- | --- | --- | --- |
| chassis | 63 box | 17.0 (max 14.3 mm, from below) | 0.9 | **455.5** (23 mm) | protrusion 470 | walls, Goals, pieces (Step 5) |
| wheel0–5 | 1 cylinder each | 0 | 0 | ≤ 0.2 | ≤ 0.2 | floor (tread proxies) |
| lift_stage1 | 6 box | 0 | 0 | 58.0 (14 mm) | 179.5 (lift raised) | lift clearance (Step 7) |
| lift_stage2 | 6 box | 0 | 0 | **161.3** (14 mm) | **284.7** (lift raised) | lift clearance (Step 7) |
| claw_carriage | 3 box | 0 | 0 | 68.1 (17 mm) | 68.1 | carriage clearance (Step 7) |
| claw | 24 box | 0 | 0 | 15.6 (27 mm) | 15.7 | claw frame (Steps 6–7) |
| jaw_left / jaw_right | 24 box each | 0 | 0 | 22.5 / 20.2 (13–14 mm) | 26.0 / 21.4 | jaw grip (Step 6) |
| flex_left / flex_right | 3 cylinder each | 0.3 / 0.2 | 0.8 | 1.7 / 1.3 | ≤ 8.8 | flex wheel grip (Step 6) |
| claw_cylinder | none | 2.2 (max 24.6 mm) | 2.4 | 0 | 2.4 | pneumatic body |
| claw_rod | none | 0 | 13.5 | 0 | **13.5** | pneumatic rod |
| toggle | 4 box | 0 | 0 | **84.0** (17 mm) | 97.0 | Toggle bar (Step 5) |

What the numbers are:

- **Contact surfaces of Steps 5–8 agree within the margin face-on.** The chassis's
  per-view median offset is 1.4–7 mm in every horizontal view; the flex wheels and wheels
  are within a few cm² of noise. The jaws' significant protrusions (13–14 mm) are the
  surface-fitted boxes of Step 6 standing proud of a ribbed CAD face.
- **Chassis protrusion is proxies spanning openings.** The worst points (up to 290 mm
  along the ray) are at the front corners (local x ±0.12 m, y +0.226 m): a box proxy
  covers a region the render shows as open frame, so a piece pushed into that opening
  meets an invisible wall. It is the largest single difference on the robot.
- **Lift stage 2's proxy rises above the rendered stage.** From above, rays meet the
  stage's proxy up to 457 mm before its visible top (local z 0.36 m); raised, the region
  grows to 285 cm². Nothing in Steps 5–8 touches the top of the stage.
- **The Toggle bar is wider than drawn** (median 10–17 mm on every side): Step 5's law
  treats the bar as its swept tip circle; this is that approximation.
- **The pneumatic cylinder and rod have no proxies.** The rod is visible from the claw
  mouth 128–181 mm back; a piece would pass through it. The rod is attached to nothing in
  CAD (Step 7), so its pose is itself assumed.

Contact gaps (visible before proxy) are small: 17 cm² of the chassis seen from below
(14 mm max: the underside of the frame above the floor), and under 4 cm² elsewhere.

**Exceptions and fixes.** No proxy was changed in this step. None of these differences
has been shown to cause a failing interaction: the Step 5 impact matrix, Step 6 claw
trials, Step 7 lift trials and Step 8 piece trials ran through these proxies, and their
documented failures have other causes (CAD geometry such as the claw frame blocking a
Pin's flange and the 45° pivot axles). Each item above is a candidate cause to test
before changing geometry: the front-corner proxies against a Pin or Cup pushed into the
front opening; the Toggle against a measured Toggle strike (Step 5 footage); lift stage 2
only if pieces or the claw ever reach its top; the rod only if pieces can reach it.
The accepted approximations (Toggle swept circle, jaw boxes proud of ribs) stay until
real impacts or grips disagree.

### Public profiles

| profile | proxies | step alone | finding |
| --- | --- | --- | --- |
| `robots/example/robot.json` (example X-drive) | 1 box + 4 cylinders | 0.040 ms | one solid chassis box behind an open rail render: significant protrusion 2787 cm², median 43 mm. A piece can rest in the visible frame only on an invisible plate. Fine for a driving example; not for piece interaction |
| `robots/1516X/robot.json` (old holonomic, superseded) | 46 box, 14 cylinder, 16 mesh (128 hull vertices) | 0.241 ms; 0.874 ms with the field (4 contacts) | chassis protrusion 40 cm² (9 mm); wrist mount 60 cm² and claw 92 cm² visible with no proxy |
| `robots/1516X/field.json` objects | Goals 8–9 (meshes + base box), Loader 11 boxes, Toggle 5, Pin 6 meshes, Cup 17 | — | no significant difference; the Toggle's largest local gap is 25 mm over 0.5 cm² |

Field objects draw their collision geometry, so this audit cannot find a difference in
them by construction; whether those shapes match the real field elements is a question for
official dimensions (Step 13), not for this audit.

## Re-running

```sh
python3 tools/collision-audit.py run robots/local/1516X-tank/robot.json --out build/collision-audit/tank
python3 tools/collision-audit.py run PROFILE --options "poses=rest;lift+,grid_m=0.005" --out DIR
./build/vex-sim-headless PROFILE collision-audit "target=field,field=robots/1516X/field.json,objects=override_pin;override_cup"
```

Options: `target=all|robot|field`, `grid_m` (0.002–0.1), `margin_m`, `missing_m`,
`poses=NAME;...`, `settle_s`, `probe=NAME=BODY@x:y:z;...`, `probe_rays`, `worst`,
`timing_steps`, `objects=KIND_OR_NAME;...`, `field=PATH`, `dump=VIEW` (every ray of one
view to stderr). The full tank audit takes about 2.5 minutes.
