# Import your own robot

Your robot is three things the simulator cannot invent: a CAD assembly, a program, and a
handful of measurements. Each tool below reads exactly one of them and reports only what
that input actually states. Where something is not knowable, the tool says so and refuses,
rather than filling in a number that then looks like a measurement.

Read [the import contract](IMPORT_CONTRACT.md) for the file formats, frames and units. This
page is how you actually do it.

## What is imported, and what is not

**Your controls are imported. The import does not execute your code.** `tools/parse-opcontrol.py`
reads declarations and `if` / `else if` chains out of a source file and extracts configuration:
which port, which cartridge, which button. That is all. During import nothing compiles, links
or runs a line of your program; the robot is driven by the simulator's own driver model through
the bindings that were extracted. A PID loop or odometry filter in your code takes no part in
driving an imported robot.

Running an original PROS or VEXcode `autonomous()` against the virtual devices is a separate,
explicit step (`./sim pros-run`, `./sim vex-run`, Saved Autons) that supports a subset of each
SDK; see [the team-code runtime](TEAM_CODE_RUNTIME.md). It needs a reviewed profile first,
because it trusts the profile's ports, gearing and reversal.

So: "R1 raises the lift" is imported. "My lift holds height with a PID" is not.

## Before you start

| you need | why |
| --- | --- |
| a STEP export of the assembly | geometry, wheel placement, gear pairs |
| the source file that declares your motors | ports, cartridges, reversal, buttons |
| a scale and a tape measure | mass, travel, ratios — CAD states none of them |
| Python 3 | the tools; the simulator itself has no Python dependency |

The STEP conversion needs the optional environment in [CAD import](CAD_IMPORT.md). Everything
after it runs on a plain `python3`.

## What is supported

- **Drivetrain: four-wheel X-drive, or a tank of two to eight wheels.** Tank wheels on one chain
  or gear train are coupled and turn together; the program's left and right motors drive their
  own side.
- **Onshape assemblies are imported from their mates** with one command -- see
  [ONSHAPE_IMPORT.md](ONSHAPE_IMPORT.md). This page is the manual path for a STEP file.
- **Pistons.** A body can be `pneumatic`: driven end to end by a solenoid, with a toggle button.
- **Mechanisms: any tree of hinge and slide joints.** A joint may hang off the chassis or off
  another joint, to any depth. A joint may be driven by one to four motors, left passive, or
  rigidly coupled to another joint at a fixed ratio — which is how a cascade stage, a chained
  roller or a linked four-bar side behaves.
- **A hinge turns at most a full circle** (`±360°`), unless it is `"continuous": true` with
  `"hold": false` (a roller, flex wheel or toggle wheel): then it has no end stop. Write
  `continuous` in `assignments.json`; the mapper refuses it on a slide, or on a hinge that would
  hold a pose.
- **Not supported:** a body that has both a rest rotation and children of its own; the builder
  refuses rather than emitting a tree that is subtly wrong for every child.

## The whole thing, once through

This is a complete import of a robot with a lift, an arm on the lift and an intake roller.
Substitute your own names.

```sh
# 0. a package: one directory that is the whole robot
python3 tools/robot-package.py new robots/myteam --name "My team" \
    --cad ~/Desktop/myrobot.step --program ~/pros/src/opcontrol.cpp

# 1. convert the CAD once
.deps/cad-venv/bin/python tools/convert-step.py \
    robots/myteam/cad/myrobot.step robots/myteam/cad

# 2. what the CAD states
python3 tools/propose-mechanisms.py robots/myteam/cad/assembly.json \
    --out robots/myteam/proposal.json

# 3. what your program states
python3 tools/parse-opcontrol.py robots/myteam/program/opcontrol.cpp \
    --out robots/myteam/controls.json

# 4. say which parts move together
python3 tools/map-bodies.py --template robots/myteam/assignments.json
$EDITOR robots/myteam/assignments.json          # the one file you write by hand
python3 tools/map-bodies.py robots/myteam/cad/assembly.json \
    --assignments robots/myteam/assignments.json \
    --proposal robots/myteam/proposal.json \
    --out robots/myteam/bodies.json

# 5. say what you measured, and which motor drives which body
python3 tools/setup-robot.py --template robots/myteam/setup.json \
    --bodies robots/myteam/bodies.json --controls robots/myteam/controls.json
$EDITOR robots/myteam/setup.json        # mechanisms are already keyed by your body names

# 6. answer whatever is still open, and build everything downstream
python3 tools/import-review.py --package robots/myteam \
    --simulator build/vex-sim-headless                 # interactive
#   or unattended, with named answers:
python3 tools/import-review.py --package robots/myteam --answers-template review.json
$EDITOR review.json
python3 tools/import-review.py --package robots/myteam --answers review.json \
    --simulator build/vex-sim-headless

# 7. prove it, then seal it
python3 tools/robot-package.py verify robots/myteam --refresh \
    --simulator build/vex-sim-headless
python3 tools/controller-check.py robots/myteam/robot.json --out check.script \
    --run build/vex-sim-headless
python3 tools/robot-package.py seal robots/myteam --reviewed-by "your name"
./sim robots/myteam/robot.json
```

With `--bodies`, the setup form has one entry per moving body, named as in your
manifest and saying what the manifest already states about it (joint, travel, command,
how many motors `assignments.json` says drive it). Every `motor` and weight is left
null, because which motor drives which body is your decision and a weight is a
measurement; the program's declared motors are listed under `_program_motors` so the
names can be copied exactly. A driven body left without a motor is refused by name
before anything else. Without `--bodies` the form is the older lift/intake/claw one.

Step 6 re-runs the mapper, packs the render meshes against the manifest it just rebuilt, and
writes the profile. Running it a second time refuses unless you pass `--overwrite`, because a
package that already has a profile is somebody's working robot.

### The assignment file

The one file you write by hand. A body claims components three ways, in this order —
**`components`** (exact ids, your own decisions), **`name_patterns`** (regular expressions over
the CAD names), **`region`** (an axis-aligned box in assembly metres). Anything nothing claims
stays on the chassis.

```jsonc
{
  "exclude": [
    {"name_patterns": ["^Field tile"],
     "reason": "a piece of field came along in the export"}
  ],
  "bodies": [
    {"name": "chassis", "joint": "fixed"},

    // Each drive wheel's geometry rides on the wheel body the engine already spins,
    // so the wheels turn on screen instead of being frozen into the chassis mesh.
    {"name": "wheel0", "joint": "builtin", "components": [12]},
    {"name": "wheel1", "joint": "builtin", "components": [34]},
    {"name": "wheel2", "joint": "builtin", "components": [56]},
    {"name": "wheel3", "joint": "builtin", "components": [78]},

    {"name": "lift", "parent": "chassis", "joint": "slide",
     "axis": [0, 0, 1], "pivot_m": [0, 0.04, 0.26],
     "min": 0, "max": 0.45, "start": 0,          // metres, measured
     "command": "lift", "cartridge_rpm": 600, "output_per_motor_rev": 0.0447,
     "name_patterns": ["^Lift carriage plate$"]},

    {"name": "arm", "parent": "lift", "joint": "hinge",
     "pivot_from_proposal": [44, 45],            // a coaxial gear pair from step 2
     "min": -15, "max": 100, "start": 0,         // degrees, measured
     "command": "arm", "cartridge_rpm": 200, "output_per_motor_rev": 0.2,
     "components": [44, 45], "name_patterns": ["^Arm plate$"]},

    {"name": "roller", "parent": "arm", "joint": "hinge",
     "axis": [1, 0, 0], "pivot_m": [0, 0.285, 0.302],
     "min": -360, "max": 360, "start": 0,
     "command": "intake", "cartridge_rpm": 600, "output_per_motor_rev": 1.0,
     "hold": false, "continuous": true,          // it spins; no pose, no end stop
     "name_patterns": ["^Intake roller$"]}
  ]
}
```

Every component ends up assigned to exactly one body **or** excluded with a reason in words.
There is no third state, and the manifest proves it: `assigned + excluded == components`.

### The measurements

None of these are in the CAD or the program. The tools refuse rather than default the ones
marked required.

| value | how to get it | required |
| --- | --- | --- |
| `mass_kg` | the whole robot on a scale, battery installed | recorded provisional if skipped |
| `height_m` | **the drive base**, not the whole robot | recorded provisional if skipped |
| `frame.forward_axis_in_cad` | look at the assembly and say which way it faces | yes |
| `drivetrain.external_ratio` | motor revolutions per wheel revolution; 36T→72T is `2.0` | provisional if skipped |
| each joint's `min` / `max` / `start` | measured on the robot, degrees or metres | **yes** |
| each joint's `output_per_motor_rev` | count the teeth, or turn the motor one revolution and measure | **yes** |
| each mechanism's `motor` | the variable name from your program, or a list of names when several motors drive it (`["arm_left", "arm_right"]`) | **yes** |
| each piston's `piston` | the solenoid's variable name from your program (`digital_out`, `pros::adi::DigitalOut`); team code then fires it through that 3-wire port | **yes** for a piston |
| `drivetrain.wheels` | X-drive only: which motor variable drives each corner, `{"front_left": .., "front_right": .., "rear_left": .., "rear_right": ..}` | provisional if skipped: ports go to wheels in numeric order, which drives the wrong corners when the front-left motor is not the lowest port |
| each body's `mass_kg` | weigh it; skipped splits the robot total by bounding-box volume | provisional if skipped |

A motor that no mechanism names is taken as a drive motor. Name only one of a two-motor arm and
the other falls into the drivetrain; `setup-robot.py` then refuses, names the left-over motor and
its cartridge, and shows the list form. A list whose length disagrees with the assignment file's
`motors`, a motor listed twice, or one motor under two mechanisms is refused too.

`height_m` is the one people get wrong. The CAD envelope's height includes the tower and the
arm at whatever pose you exported; using it as the chassis collision box makes the robot drag
its belly on the tiles and move half a millimetre under full power.

### Warnings that do not stop the build

`setup-robot.py` (and so `import-review.py`) prints these and still writes the profile:

- **`the CAD envelope ... exceeds the 18 in (457 mm) starting size`** (SG1). It also says it
  cannot establish whether the CAD is in the starting configuration: a folded robot is legal,
  so the check is a prompt to measure, not a rule check. A long envelope also matters for start
  placement: the robot may begin against a wall.
- **`your program declares N motor port(s) but the CAD draws M`**, by cartridge. Which declared
  motor is the undrawn one is reported as `cannot establish`, never guessed. Check that the
  mechanism it drives exists and that its mass is in your weighed total.

### When the proposer cannot find a wheel axle

`propose-mechanisms.py` takes each wheel's axle from the thinnest local dimension of its mesh.
When two dimensions are too close to choose, or the mesh is missing, it says `axle not
established`, leaves `drivetrain.axles_unresolved` and exits non-zero rather than guess; fix
the CAD export (a wheel should be one part with its own mesh) instead of editing the proposal.

### Answering the review unattended

Every question `import-review.py` asks has a name: `component.ID`, `BODY.parent`,
`BODY.pivot`, `BODY.travel`, `BODY.output_per_motor_rev`, `BODY.motor`, `BODY.buttons`,
`mass_kg`, `height_m`, `drivetrain.external_ratio`, `BODY.mass_kg`. `--answers-template
FILE` writes the questions this package will ask, each with the default an interactive
review would take on Enter, or `null` where only a measurement or a decision will do.
Nothing in the package changes. Fill it in and pass it as `--answers FILE`. Each value is
the final answer, not a keystroke:

```json
{"answers": {
  "arm.travel": {"min": -5, "max": 90, "start": 0},
  "arm.output_per_motor_rev": 0.2,
  "arm.motor": ["arm_left", "arm_right"],
  "arm.buttons": "program",
  "mass_kg": 5.5,
  "arm.mass_kg": "skip"
}}
```

An answer the file does not give (`missing:`), one that does not check out
(`invalid:`, with the reason) or a name the package does not ask (`not asked:`) is listed
by name, and nothing is written: no partial profile, assignments or form. `"skip"` leaves a
value unmeasured; it is recorded as provisional and named by the simulator at every run.
A non-JSON `--answers` file is replayed as typed lines, as before.

## Proving it

```sh
./build/vex-sim-headless robots/myteam/robot.json forward 2
./build/vex-sim-headless robots/myteam/robot.json mechanisms 2
./build/vex-sim robots/myteam/robot.json --audit-poses /tmp/poses
```

`mechanisms` drives every joint to both ends of its measured travel, lets go for a second and
checks it held. The time budget comes from each mechanism's own gearing, so a 100 rpm turret
through a 5:1 is not judged against a 600 rpm spool. `--audit-poses` renders rest, halfway,
both limits and a combined pose, and requires every driven body to actually be somewhere
different at its maximum.

A profile can validate, load and render and still describe a joint that cannot move — a ratio
out by a decade, an axis through the wrong hole, a proxy wedged in the chassis. These are the
checks that tell those apart, because they ask the physics rather than the JSON.

Then drive it with the team's own buttons, without any team code:

```sh
./build/vex-sim-headless robots/myteam/robot.json controller my-check.script
```

You do not have to write that script. `tools/controller-check.py PROFILE --out
check.script` writes one from the profile's own stick axes and `controls.actions`:
forward, back, a right turn (and a right strafe on an X-drive), then each bound
mechanism towards its maximum and its minimum, and each piston toggled and back, held
for a time worked out from the mechanism's travel and gearing. With `--run
build/vex-sim-headless` it runs the script and checks each step moved the way its
binding asks (the robot went forward, turned clockwise, the joint moved towards the end
its button asks for). A mechanism with no button bound is listed `NOT TESTED` with the
reason; no binding is invented for it, and it is not reported as working. A pass means
the profile's bindings are consistent in the simulator; it says nothing about the real
robot or about your own program.

Each script line holds a V5 Controller state until a time (`2.0 buttons=r1`,
`3.5 left_y=127 right_x=40`; format in `tests/fixtures/ratchet_claw.script`). The run goes
through the profile's stick axes and `controls.actions`, prints the pose, chassis tilt and
every joint at the end of each line, and ends with the peak tilt and chassis height. A
mechanism that tips or launches the chassis shows up there. `--audit-poses` also writes
`-back`, `-side` and `-close` views of every pose; a part left on the wrong body can hide
from any single viewpoint.

Then run the team's own `opcontrol()` against it (it compiles and runs native code: use a
program you trust):

```sh
./sim pros-drive --headless my-check.script robots/myteam/robot.json robots/myteam
```

A package folder stands for the program `package.json` names. A lone PROS `.cpp` (what the
package keeps) builds without its project: when it includes `"main.h"` and none is beside it,
the build writes the PROS 4 template `main.h` and says it is a stand-in, so a program whose own
`main.h` declares more will still need its whole project folder. Team code reaches a mechanism
by the port its motor is on, so a body whose `command` differs from its name (`roller` driven as
`intake`) still moves.

## When the CAD cannot finish the mechanism

CAD mates are often incomplete, and some mechanisms are not in any mate at all. Say so in the
profile instead of approximating silently:

- **A port nobody has decided.** Write `"port": null` on a mechanism motor. The mechanism still
  works in the simulator, but no team program can address it, and it never looks like a guess.
  A drive motor may not be null.
- **A 5.5 W motor** (276-4842) is `"power_w": 5.5` on the motor and `"motor_power_w": 5.5` on its
  body, with `cartridge_rpm` 200. It gets half the 11 W torque (nominal). Without that, it would
  be simulated as an 11 W motor, which has twice the torque. A 5.5 W drive motor is refused,
  because the drive model has one 11 W curve.
- **A ratchet or one-way clutch** (one motor that closes a claw and spins its flex wheels inward,
  but opens without spinning them): give the spinning shaft `"ratchet_from": "<jaw body>"`,
  `"ratchet_direction"` (the sign of the jaw command that engages it), `"continuous": true` and
  `"hold": false`. See [the profile reference](ROBOT_CONFIG.md).
- **A spinning shaft** (roller, flex wheel, toggle wheel) is `"continuous": true`: it has no end
  stop and does not jam after one turn.
- **Unmated or half-mated parts.** A wheel fastened to nothing, or only one side of a lift stage
  mated, ends up on the chassis and stays still while the rest of the mechanism moves. Before
  mapping, compare each moving mate group with its mirror image across the robot's centre plane.
  Then confirm in `--audit-poses` that nothing is left behind at full travel.
- **A string, chain or linkage that is not in the CAD** (spool diameter, missing sprocket, a
  cylinder rod attached to nothing): keep the joint, enter a placeholder ratio, and list it in
  `provisional`. The simulator then names it on every run.

## Known review gaps: what still looks verified but is not

An import that ends with `imported. Drive it` and passing `mechanisms` checks proves that the
profile is consistent and that the physics can move every joint. It does not prove that the
profile matches your robot. Guesses are marked: names in the profile's `provisional` list
are shown as **NOT MEASURED** in the simulator, weak decisions are under **Check these** in
`IMPORT_REPORT.md`, and `package.json` lists both under `review.unreviewed`.
`tests/import_review_gaps_tests.py` checks each of these on the synthetic fixtures. A value
taken from CAD or code without any flag is a gap; it is listed in the table below with a
check-by-hand until it is fixed, and the test fails if the table and the importer disagree.

Open gaps:

| gap | what you see | check by hand |
| --- | --- | --- |
| none known | | |

What the Onshape path takes from CAD or code, and where it says so:

| value | flagged as | check on the robot |
| --- | --- | --- |
| mechanism motor pairing when names do not tell motors apart (`m8`, `motorA`), or rest on cartridge or motor count alone | "Check these" (tie-break), `bodies.NAME.motor` provisional, "(unconfirmed)" in the report's body table | press each mechanism button in the simulator and watch which body moves; set `mechanisms.NAME.motor` in `setup.json` |
| a CAD motor cartridge that disagrees with the program | "Check these"; the program's cartridge is used and `bodies.NAME.cartridge_rpm` is provisional | look at the cartridge actually installed |
| joint travel from Onshape mate limits | "Check these", `bodies.NAME.travel` provisional; the `mechanisms` check says "profile limits" | measure each joint's real stops; edit `assignments.json` and `--rebuild` |
| a motor on the joint's own axis taken as 1:1 | "Check these", `bodies.NAME.output_per_motor_rev` provisional | count teeth, or turn the motor one revolution and measure the output |
| ports and cartridges read from the program | `motors.port` and `motors.cartridge_rpm` provisional while `controls.json` says `reviewed: false` | confirm every port against the robot or the V5 Brain's device screen, then set `reviewed: true` |
| Onshape's total mass | "Check these", `mass_kg` provisional | weigh the robot with its battery and pass `--mass-kg` |
| game-piece handling of an intake, roller or claw | "Check these": roles are names only; gripping, feeding and the 1516X Pin/Cup behaviour are not inferred from mates | compare intake and grip with the real robot |

To record a check, remove the name from `setup.json` `provisional` (or fix the value it
names) and run `./sim import robots/myteam --rebuild`. The import writes `package.json` in
the [package](../tools/robot-package.py) format, so `tools/robot-package.py verify` works on
it. `tools/robot-package.py seal robots/myteam --reviewed-by NAME` refuses while
`review.unreviewed` is not empty; `--accept-review` records that a person looked at each
remaining item and accepted it unmeasured (they stay provisional in `robot.json`). Every
re-import rebuilds the profile and resets the review to `unreviewed`.

When the profile lists more than 32 provisional values (the simulator's limit), per-body
entries fold into `bodies.*.FIELD`; `setup.json` and the report still name each body.

The STEP quick-drive path marks wheel positions, mass, ratio,
ports, controls and joints provisional, because it states none of them.

Passing `mechanisms` with travel at both ends and `forward` with a plausible speed is the
importer's evidence that the model is buildable. Treat the robot as measured only after the
values above are checked and [the calibration protocol](MEASUREMENT_PROTOCOL.md) has compared
it with the real robot.

## Troubleshooting

| what you see | what it usually is |
| --- | --- |
| `travel is not measured` | CAD says where a joint is, never how far it goes. Measure it. |
| `stall torque cannot hold its own mass` | `output_per_motor_rev` is inverted, or out by a factor of ten. A 12T driving a 60T is `0.2`, not `5`. |
| `no motor in the profile is wired to it` | the mechanism's `motor` name does not match any declaration in your program. |
| `component N is neither assigned nor excluded` | a pattern matched nothing, or a region misses it. The mapper lists them. |
| `this looks like millimetres` | the conversion wrote the wrong units; reconvert. |
| `no button reaches it` | set `mechanisms.<body>.buttons` in the form, or bind the motor to a button in your program. |
| the robot pulls to one side | a drive wheel is wired backwards. The program's reversal flags are deliberately **not** copied (see below); set `reversed` on that wheel by hand. |
| a mechanism renders in the wrong place at full travel | wrong pivot. Run `--audit-poses` and look at `at-maximum.ppm`. |
| a mechanism is invisible | no mesh rides on that body. Re-pack with `--bodies` and check `robot-package.py verify`. |
| `148 files required ... fit 96` when packing by body | each body gets one file per source colour. Reduce the palette of the optimized meshes before packing (fewer, broader colours); the triangles do not change. |
| a flex wheel or roller stops after one turn | it needs `"continuous": true`. |

### Why drive-motor reversal is not copied

A program reverses the right-hand wheels because they are bolted on mirrored. The simulator
already knows that — each wheel's rolling direction comes from the axle direction measured in
the CAD. Copying the program's flag on top would reverse those wheels twice. It is reported,
left alone, and recorded as provisional. Mechanism motors do keep their reversal, where it is a
record of the wiring rather than a command to flip anything.

## What still is not derived

- **Roller and flexwheel game-piece interaction.** An imported roller spins and collides; the
  1516X's measured intake/grip behaviour is its own code path and is not generic yet.
- **Gear ratios.** The proposer tries to solve the gear module from the assembly rather than
  assuming VEX's pitch, and reports failure when too few pairs agree. Type them in.
- **Mass distribution.** One measured total, split between bodies by bounding-box volume, which
  is a share and not a weighing. Marked provisional wherever it is used, and wrong for a body
  that is mostly air or mostly motor. Weigh the ones that matter.
- **Reflected rotor inertia.** Derived from the gearing using one figure for a V5 motor. It is
  the right order of magnitude and it is not your measurement, so it is marked provisional.
- **Collision geometry.** One box per body, from that body's bounding box. Press `V` in the
  simulator to compare the proxies against the visual detail. Render meshes are never used as
  collision geometry.

## Tests

```sh
python3 tests/mechanism_proposal_tests.py     # the CAD proposer
python3 tests/body_mapping_tests.py           # assignment, doubt, refusals, motion proofs
python3 tests/import_pipeline_tests.py        # the legacy lift/claw path
python3 tests/import_failure_tests.py         # every way it can go wrong
python3 tests/import_end_to_end_tests.py      # two whole robots
python3 tests/onshape_import_tests.py         # the mated Onshape path, offline
python3 tests/import_review_gaps_tests.py     # what the Onshape import still does not flag
python3 tests/acceptance_check_tests.py build/vex-sim-headless  # synthetic CAD + original code acceptance
python3 -B tests/import_rehearsal_fixes_tests.py build/vex-sim-headless  # the 99R rehearsal failures
python3 -B tests/import_unattended_tests.py build/vex-sim-headless   # body-keyed form, named answers, sanity script
```

All run on synthetic fixtures built from real VEX catalogue names, with no private CAD. The
last one imports **two different robots** from clean packages — a five-body scoop with a
cascade stage, an arm, a wrist and a roller, and a turret carrying a tilting hopper, neither
shaped like the built-in lift-and-claw — drives each, works every mechanism, renders five
poses, seals the packages, moves them to a different directory, reloads them, and checks that
an input edited afterwards is caught by its hash. It ends by running the real 1516X, because an
import pipeline is not allowed to cost the one robot that is actually calibrated.
