# Blind-import rehearsals: 99R (labelled fixture), 2026-11-10

Step 13 of the [quality plan](QUALITY_13_STEPS.md) asks whether a team other than 1516X
can import, drive and run its code with no edits to the engine. This is a **rehearsal**,
not that acceptance test:

- **The robot is a labelled synthetic fixture**, not an outside team's robot: a 25-part
  STEP (`99r.step`, sha256 `fcb7c7d6…2160`, written with Open CASCADE on 2026-11-09 by an
  earlier session whose generator was not kept) and a 41-line PROS `opcontrol.cpp`
  ("Rehearsal team 99R … labelled fixture"). No real robot exists, so every "measured"
  value below is a rehearsal assumption and nothing here is validation.
- **It was not blind.** The operator (Claude) knows the engine. It followed
  [IMPORT_YOUR_ROBOT.md](IMPORT_YOUR_ROBOT.md) step by step and used only what the docs,
  tool help and error messages said; where it had to read a tool's source to get past a
  failure, that is listed as a failure an outside team would hit.
- **No engine or tool edits during the rehearsal.** `src/`, `apps/`, `include/` and
  `tools/` were hashed before it started. The only differences afterwards are the eight
  files of the RSC3 Skills-scoring change ([Rules check](RULES_CHECK.md)), all edited and
  built before the first 99R profile was written; `tools/` is unchanged.
- The package is `robots/local/blind-99r/` (Git-ignored). An earlier, unfinished attempt
  in `robots/local/99r-rehearsal/` was left untouched; only its two input files were copied.

## Second fixture: 88X, does it generalize? (2026-11-11)

A second **labelled synthetic fixture**, built to differ from 99R and 1516X in what the
importer reads: an **X-drive** (four omnis on the diagonals) whose drive ports are out of
numeric order (FL 11, FR 2, BL 13, BR 4), a **two-motor slide lift** written as a VEXcode
`motor_group`, a **pneumatic clamp** on the lift, and **VEXcode** driver code with a
hand-written edge detector for the clamp toggle. Generator, program and the hand-written
inputs are public: `tests/fixtures/synthetic_88x/` (`make_step.py` writes the STEP with the
CAD environment's OpenCASCADE). Not an outside team, not a real robot; travel, ratios and
mass are fixture assumptions. CTest `synthetic-88x` runs the whole pipeline.

Every failure it exposed was general and is fixed at its cause:

| # | where | what happened | fix |
| --- | --- | --- | --- |
| G1 | `parse-opcontrol.py` | `motor_group Lift = motor_group(LiftLeft, LiftRight)`: R1/R2 "move Lift, which is not a declared motor"; the lift motors had no bindings | a VEXcode named group's buttons bind every member |
| G2 | `parse-opcontrol.py` | `bool aPressed = Controller1.ButtonA.pressing(); if (aPressed && !aWasPressed)`: no button found; `Clamp.set(clamped)` after `clamped = !clamped` read as "retract" | a variable read from a button counts as that button (one copy deep); set from a just-flipped variable is a toggle |
| G3 | `import-review.py` | asked the piston for a motor, a gear ratio and up/down buttons (interactive and named) | pistons get `BODY.piston` (which solenoid) and none of those |
| G4 | `setup-robot.py` | X-drive ports given to wheels in numeric order: the team's FrontRight drove the front-left wheel; the only fix offered was editing `controls.json`. In team code "turn right" did not rotate and "strafe right" went left | `drivetrain.wheels` in the setup form; the numeric fallback's note now says it is a guess |
| G5 | team-code runtime | a piston could not be fired from team code at all (`pros::adi::DigitalOut::set_value` threw, VEXcode `digital_out` was a stub) | a pneumatic body states `adi_port`; DigitalOut / `digital_out` / `pneumatics` on that port drive it; other ports refuse by name; polarity provisional |
| G6 | VEXcode compat | `spin(dir, velocity, percent)` sent as open-loop voltage | a velocity target through the closed velocity loop, as VEXcode documents; zero still stops in the stopping mode (unmeasured, on the checklist) |
| G7 | `setup-robot.py` | a piston flagged `reflected_inertia` provisional | pistons have no rotor; flag removed for them |
| G8 | `map-bodies.py` | an unmeasured travel crashed the pose replay with a traceback instead of printing the refusal (found by the warning audit) | unmeasured links are skipped in the replay; the refusal prints |

Result with the fixes: 21 of 21 parts on 7 bodies; X-drive read from the wheel meshes; no
SG1 warning (398 mm); the operator typed 6 values into the generated form; the review
questions (3, all defaulted) and the controller script were generated and used unedited;
`controller-check.py --run` 8 of 8 (forward, back, turn, strafe, lift both ways, clamp
toggled and back); the team's original VEXcode `usercontrol()` turned clockwise on a right
stick (−84°), strafed right (+0.67 m), ran the lift group up and down, and fired the clamp
through `digital_out` on port A and back.

The warnings an unfamiliar team sees were rewritten to say what is established, what is
not, and the next action: SG1 envelope, missing or undeclared CAD motor, unresolved wheel
axle, unmeasured travel, unknown gearing, and the provisional list (CTest
`import-unattended` checks each has a `Next:`).

## Rehearsal 3, unattended tooling (2026-11-11)

Same untouched inputs (hash-checked), fresh temporary package outside the repository,
same operator and caveats (labelled synthetic fixture, not blind, nothing measured). New
since rehearsal 2: `setup-robot.py --template --bodies --controls` keys the form by body
name; `import-review.py --answers-template` / `--answers FILE.json` (named questions,
refuses by name and writes nothing when incomplete); `tools/controller-check.py` writes
and checks a controller script from the profile's bindings.

**What the operator still wrote or edited by hand:**

| file | how it came to be |
| --- | --- |
| `assignments.json` | written by hand (which parts move together, pivots, travel, ratios: the CAD states none of these) |
| `setup.json` | generated with `arm` and `roller` already keyed; 5 values typed: name, `mass_kg`, `height_m`, `arm.motor`, `roller.motor` |
| review answers | generated by `--answers-template` (4 questions, all with defaults) and **used unedited** |
| controller script | generated by `controller-check.py` and **used unedited**, both for the profile check and for the team's `opcontrol()` |

Results: map-bodies 25 of 25 parts on 7 bodies; review built and drove the profile
(`forward 2` 1.40 m; `mechanisms`: 2 reached both ends and held); `verify` clean; the SG1
envelope and missing-CAD-motor warnings printed with what cannot be established;
`controller-check.py --run` 7 of 7 steps moved the way their bindings ask (forward
+0.39 m, back, turn −39°, arm to 90 and −5°, roller ±3,000°); `./sim pros-drive --headless
check.script robot.json PACKAGE` ran the original `opcontrol()` from the same generated
script: drive, R1/R2 arm 90.0 / −5.0°, L1/L2 roller 3,020° and back.

Found by the new check and fixed: the **built-in turn stick default was not inverted**,
so a profile without `controls.turn` (the shipped example robot, three test fixtures)
turned left on a right stick. Every imported profile states `invert: true`, so 99R and
1516X were unaffected. The default is now inverted; `driver` CTest checks a right stick
turns the default robot clockwise in physics.

## Rehearsal 2, after the fixes (2026-11-10)

Repeated in a fresh package, `robots/local/99r-rehearsal-2/` (Git-ignored), from the same
two **untouched** inputs, copied from `robots/local/99r-rehearsal/` and hash-checked
(`99r.step` sha256 `fcb7c7d6…2160`, `opcontrol.cpp` `e14d2892…`). `blind-99r/` and
`99r-rehearsal/` were left as they were. Same operator, same caveats: a labelled synthetic
fixture, not blind, nothing measured. The only files written by hand were the two the guide
asks for, `assignments.json` and `setup.json`, plus an answer file and controller scripts.
No intermediate file (`proposal.json`, `controls.json`, `bodies.json`, `robot.json`) was
edited.

**Result: import, drive, both mechanisms and the original `opcontrol()` all worked with
none of the six rehearsal-1 workarounds.**

| | rehearsal 2 |
| --- | --- |
| F3 wheel axles | all four `+X`, "from the thinnest local axis of its mesh (28.0 mm of 82.5 mm)" |
| F1 `"continuous": true` in `assignments.json` | accepted; no traceback; 25 of 25 parts on 7 bodies |
| F2 `"motor": ["arm_left", "arm_right"]` | as documented in the form; both arm motors on the arm |
| SG1 / missing motor warnings | "CAD envelope 318 x 640 x 305 mm ... exceeds the 18 in (457 mm) starting size"; "program declares 7 motor port(s) but the CAD draws 6"; which motor is undrawn reported as `cannot establish` |
| `import-review.py --answers` (39 empty lines: every default) | built the profile; `forward 2` 1.40 m, 1.19 m/s; `mechanisms`: 2 reached both ends and held |
| `robot-package.py verify --refresh` | every input hashes the same; review `unreviewed` (18 provisional values) |
| `controller` script (profile bindings) | arm 90.0 / −5.0°, continuous roller to 2,661° and back, peak tilt 1.2° |
| `--audit-poses` (hidden window) | 5 poses PASS, arm 90.0° rest→max, roller spins whole turns; frames inspected |
| F4–F6 `./sim pros-drive --headless SCRIPT robot.json robots/local/99r-rehearsal-2` | the package folder built (its lone `.cpp`, `main.h` named as the PROS template stand-in, 4.0 s); R1/R2 arm 90.0 / −5.0°, L1/L2 spun the roller whose body command is `intake` (2,661°) |

Commands, in order (P = the package, S = scratch):

```sh
python3 tools/robot-package.py new $P --name "99R import rehearsal 2 (labelled fixture)" --cad S/99r.step --program S/opcontrol.cpp
.deps/cad-venv/bin/python tools/convert-step.py $P/cad/99r.step $P/cad
python3 tools/propose-mechanisms.py $P/cad/assembly.json --out $P/proposal.json
python3 tools/parse-opcontrol.py $P/program/opcontrol.cpp --out $P/controls.json
python3 tools/map-bodies.py --template $P/assignments.json;  $EDITOR   # roller: command "intake", continuous
python3 tools/map-bodies.py $P/cad/assembly.json --assignments ... --proposal ... --out $P/bodies.json
python3 tools/setup-robot.py --template $P/setup.json;        $EDITOR   # mechanisms keyed arm, roller
python3 tools/import-review.py --package $P --simulator build/vex-sim-headless --answers S/answers.txt
python3 tools/robot-package.py verify $P --refresh --simulator build/vex-sim-headless
./build/vex-sim-headless $P/robot.json controller S/99r.script
./build/vex-sim $P/robot.json --audit-poses S/poses            # hidden window
./sim pros-drive --headless S/99r.script $P/robot.json $P
```

Hand-entered values are rehearsal 1's assumptions (mass 5.5 kg, drive-base height 0.07 m,
arm −5..90° at 0.2, roller ±360° 1:1, front +Y, wheels FL 3 / FR 8 / RL 1 / RR 6).

### Defects this rehearsal found, fixed at their cause

- **`./sim pros-drive` did not build the PROS bridge.** It loaded `build/pros/bridge.dylib`
  left by an earlier `pros-run`; a fresh checkout would fail. The launcher now builds it,
  as `pros-run` does (checked by deleting the old library first).
- **The F3 fix broke `tests/mechanism_proposal_tests.py`**, which was not registered in
  CTest. Its fixtures gave each wheel a 40 mm cube and relied on the old tie-break; they now
  state a 28 × 82.5 mm disc. Worse, on the real 1516X X-drive (meshes packed per body) the
  proposer read other parts' triangles as the wheels (100–113 mm "widths") and refused all
  four. Packed per-body STLs are now aligned against the converter's component order, each
  span accepted only inside its component's bounds, and any component whose vertices leave
  its bounds is dropped (falls back to its box, refused if ambiguous). The 1516X wheels now
  measure 26.5–28.0 mm and read as an X-drive. `mechanism-proposal` and `import-pipeline`
  are now CTests, as is `import-rehearsal-fixes`.
- **Heading unwinds at rest** (rehearsal 1's open limitation): explained and fixed below.

### Heading drift after a turn: cause and fix

Not contact, omni rollers or the brake. The **driver model's heading hold**
(`controls.heading_hold`, on by default) took its target at the instant the turn stick
returned to zero, waited a fixed 0.15 s, then steered back to that target. A robot still
coasting through its turn (the 99R carried on another 150° after release) was driven back
through the whole overshoot: drive-trace showed ±0.6–1.5 V of turn command with the sticks
at neutral. With the hold disabled, both robots stopped and stayed to 0.0001°. The hold now
takes its target where the robot comes to **rest** (turning slower than `tolerance_deg` per
`settle_s`, held for `settle_s`) and still corrects later bumps. No damping or gain was
changed.

| after a full-stick spin, every command zero | before | after |
| --- | --- | --- |
| example robot, 8 s | 167.4° → 158.1° (still moving) | 167.744° held |
| 99R controller path | turned back ~120° over 7 s | 4.908° held from t = 5 s |

Regressions: `driver` CTest — "heading hold takes its target where the robot comes to
rest" (unit) and "after a turn the example robot stays where it stops, in physics"
(6.5° of drift before, 0° after). Team code (`pros-drive`) never went through this hold;
its apparent unwind in rehearsal 1 was a heading wrapped at ±180°: unwrapped, the 99R keeps
turning the same way for 293° after `move(0)` and then holds (−414.4°).

### Remaining manual steps and friction (rehearsal 2; items 2–4 resolved in rehearsal 3)

1. Writing `assignments.json` and `setup.json` by hand (documented; the CAD cannot say which
   parts move together or what was measured).
2. `setup-robot.py --template` offers `lift` / `intake` / `claw` entries even when given
   `--bodies`; its own note says to key mechanisms by body name, which had to be done by hand.
3. `import-review.py` needs a full answer file for unattended use and the number of
   questions is not known in advance: two lines ended it early ("nothing was written",
   exit 1); 39 empty lines took every default. With stdin at EOF it stops the same way.
4. Controller scripts for `controller` / `pros-drive` are written by hand (documented format).
5. Coast after PROS `move(0)` is long on this fixture (293°, ~3.5 s, 0.53 m sideways drift
   while spinning). Plausible for a 600 rpm direct omni drive; unmeasured.

### Still not proven

This is the same synthetic fixture, run by an operator who knows the engine. Step 13's
acceptance test (an outside team, its own CAD, program and measurements, no engine edits)
is still open, and nothing here is real-robot validation.

## Rehearsal 1 (before the fixes)

## Result (rehearsal 1)

The robot imported, drove, moved both mechanisms with the team's buttons, rendered every
pose, passed `robot-package.py verify`, and ran the team's **original `opcontrol()`**
through `./sim pros-drive --headless`. It needed **six manual workarounds**, three of which
need the tool source or a hand edit of an intermediate file to discover. An outside team
would probably not get through unaided, so the acceptance test stays open.

| | |
| --- | --- |
| input files | STEP + one `.cpp` |
| hand-written files | `assignments.json`, `setup.json` (as documented) |
| undocumented manual steps | 6 (table below) |
| `forward 2` | 1.40 m, 1.19 m/s at 2 s (600 rpm direct, 3.25 in omni, 5.5 kg assumed) |
| `mechanisms 2` | arm −5..90° and roller ±360° reached both ends and held |
| `--audit-poses` (hidden window) | 5 poses × 4 views PASS; arm 90.0° between rest and max; frames inspected |
| `controller` script, profile bindings | R1/R2 arm to 90 / −5°, L1/L2 roller ±360°, peak tilt 1.2° |
| team `opcontrol()` via `pros-drive --headless` | compiled (2.4 s), drove, arm and roller followed R1/R2/L1/L2 |
| `robot-package.py verify --refresh` | all inputs hash the same; review state `unreviewed` (not sealed: nothing was measured) |

## Every step, as run

```sh
P=robots/local/blind-99r
python3 tools/robot-package.py new $P --name "99R blind rehearsal (labelled fixture)" \
    --cad INPUTS/99r.step --program INPUTS/opcontrol.cpp                  # ok
.deps/cad-venv/bin/python tools/convert-step.py $P/cad/99r.step $P/cad   # 25 parts, 2,236 triangles
python3 tools/propose-mechanisms.py $P/cad/assembly.json --out $P/proposal.json
#   tank, 4 wheels; gear module not established ("state the gear ratios yourself");
#   pivots: 12T pair [14,19] and 60T pair [15,20]; WRONG wheel axle (see F3)
python3 tools/parse-opcontrol.py $P/program/opcontrol.cpp --out $P/controls.json
#   7 motors, ports 1-7, cartridges, 6 button bindings: all correct
python3 tools/map-bodies.py --template $P/assignments.json; $EDITOR ...  # hand-written
python3 tools/map-bodies.py $P/cad/assembly.json --assignments ... --proposal ... --out $P/bodies.json
#   F1 traceback; after fix: 25 of 25 assigned across 7 bodies
python3 tools/setup-robot.py --template $P/setup.json; $EDITOR ...       # hand-written
python3 tools/import-review.py --package $P --simulator build/vex-sim-headless [--overwrite]
#   interactive; answered "n" to every optional question (stdin)
#   F2 refused; F3 profile refused at load; after fixes: forward + mechanisms pass
python3 tools/robot-package.py verify $P --refresh --simulator build/vex-sim-headless
./build/vex-sim-headless $P/robot.json controller 99r.script
./build/vex-sim $P/robot.json --audit-poses DIR                          # hidden window
./sim pros-drive --headless 99r.script $P/robot.json PROJECT             # F4-F6
```

Hand-entered values, all rehearsal assumptions: mass 5.5 kg; drive-base height 0.07 m
(top of the CAD rails); arm travel −5..90°, start 0; arm ratio 0.2 (12T on 60T from the
catalogue tooth counts, since the proposer could not establish a gear module); roller
±360°, 1:1, `hold: false`; front = CAD +Y (the arm reaches that way); wheel roles
FL 3, FR 8, RL 1, RR 6.

## Failures and manual steps

| # | where | what happened | manual workaround | proper fix (not made) |
| --- | --- | --- | --- | --- |
| F1 | `map-bodies.py` | Python traceback (`'NoneType' object has no attribute 'get'`) instead of the problem. Cause: `build()` returns `None` on a spec problem and `main()` reads the manifest before printing problems. The hidden message was `roller: unknown key "continuous"`, although the import guide tells you to write `"continuous": true` for a spinning shaft | read the tool source, call `build()` from Python to see the message, delete `continuous` | print `report.problems` before using the manifest; accept `continuous` in assignments or say in the guide it is a `robot.json` key |
| F2 | `setup-robot.py` | refused: "drivetrain motors state different cartridges ['blue', 'green']". Cause: a two-motor arm's `motor` named one variable, so `arm_right` (green) fell into the drive pool. The form says "the variable name"; a list is accepted but undocumented | `"motor": ["arm_left", "arm_right"]` | document lists; name the left-over motor in the message |
| F3 | `propose-mechanisms.py` → profile | the proposal said every wheel axle is +Y; the profile then failed to load ("a tank wheel must drive fore-aft"). Each 276-8026 wheel is 28 mm thick along CAD X, so its axle is X. Cause: the axle is chosen as the "most horizontal" local axis; two local axes are horizontal and `max` takes the first (a tie). The 1516X imports never hit this | edit `proposal.json` `drivetrain.axles` to `[1,0,0]` and rebuild with `--overwrite` | break the tie with the part's thin bounding-box dimension, and refuse rather than guess when it is still ambiguous |
| F4 | `./sim pros-drive` | "has no project.pros": the package keeps only the source file the guide asks for | pass the `.cpp` instead | — |
| F5 | `./sim pros-drive` | `'main.h' file not found`: a single PROS file cannot compile without its project | wrap it in a minimal project (`project.pros`, `include/main.h` = `#include "api.h"`, `src/`) outside the package | let a package carry the whole PROS project, or synthesise `main.h` for a lone file |
| F6 | team code run | `autonomous plug-in named unknown mechanism 'roller'`. Cause: `setup-robot.py` assigns a mechanism motor by **body name** (`roller`) but the runtime matches actions by the body's **command** (`intake`); they agree only when name = command (the arm worked) | set the roller body's `command` to `roller` in `assignments.json` and rebuild | make the port map and the runtime use the same key (engine change; deferred) |

Also manual, and documented: answering `import-review.py`'s interactive questions (it has
no non-interactive mode; stdin was used); `--overwrite` on every rebuild after the first.

## Limitations found (not fixed)

- **Heading unwinds at rest** (explained and fixed in rehearsal 2: the driver heading hold). After a turn, with every command zero, the 99R yaws back
  10–37° over 8 s (decaying); the shipped example robot drifts 2.7° over the same window.
  It happens with brake and coast and after a pure spin at field centre, so it is neither
  the speed-proportional brake (no holding torque at zero speed) nor a wall. Cause not
  identified; it would bias any turn-then-wait autonomous. Needs its own investigation
  (contact or omni-roller compliance is the first suspect).
- **No size check** (now warned, rehearsal 2). The CAD envelope is 318 × 640 × 305 mm; SG1 limits a starting Robot to
  457 mm. Nothing in the import warned. The 640 mm length also put the robot into the wall
  at y ≈ 1.51 m in the first drive script, which at first looked like a turning fault.
- **The roller has no motor in the CAD** (now warned, rehearsal 2) (six motors drawn, seven declared). The import
  accepted the program's `roller` motor without flagging the missing CAD motor.
- **Not derived, as documented:** gear module, every travel limit, masses (arm 0.97 kg and
  roller 0.53 kg are volume shares of the assumed total), reflected inertia, friction.
  The profile lists 18 provisional values and the simulator prints them on every run.
- **Coast after release in team code** is long (a pure team-code turn kept spinning ~140°
  after `move(0)`): PROS `move(0)` coasts and the 600 rpm direct drive has little loss in
  the model. Plausible but unmeasured.

## What would close Step 13

F1–F6 are fixed and `import-review.py --answers` runs unattended (rehearsal 2). What is
left: repeat with a real outside team's CAD, program and measurements, by someone who has
not read the engine.
