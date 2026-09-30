# Import your own robot

Your robot is three things the simulator cannot invent: a CAD assembly, a program, and a
handful of measurements. Each tool below reads exactly one of them and reports only what
that input actually states. Where something is not knowable, the tool says so and refuses,
rather than filling in a number that then looks like a measurement.

Read [the import contract](IMPORT_CONTRACT.md) for the file formats, frames and units. This
page is how you actually do it.

## What is imported, and what is not

**Your controls are imported. Your code is not executed.** `tools/parse-opcontrol.py` reads
declarations and `if` / `else if` chains out of a source file and extracts configuration:
which port, which cartridge, which button. That is all. The simulator does not compile, link
or run a line of your program, and it has no PROS or HoloLib runtime. A PID loop, an odometry
filter or an autonomous routine in your code does not exist in the simulator — the robot is
driven by the simulator's own driver model through the bindings that were extracted.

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
- **A hinge turns at most a full circle** (`±360°`). A roller that spins continuously is modelled
  as a hinge across that range with `hold: false`.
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

# 5. say what you measured
python3 tools/setup-robot.py --template robots/myteam/setup.json
$EDITOR robots/myteam/setup.json

# 6. answer whatever is still open, and build everything downstream
python3 tools/import-review.py --package robots/myteam \
    --simulator build/vex-sim-headless

# 7. prove it, then seal it
python3 tools/robot-package.py verify robots/myteam --refresh \
    --simulator build/vex-sim-headless
python3 tools/robot-package.py seal robots/myteam --reviewed-by "your name"
./sim robots/myteam/robot.json
```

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
     "hold": false,                              // it spins; it has no pose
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
| each mechanism's `motor` | the variable name from your program | **yes** |
| each body's `mass_kg` | weigh it; skipped splits the robot total by bounding-box volume | provisional if skipped |

`height_m` is the one people get wrong. The CAD envelope's height includes the tower and the
arm at whatever pose you exported; using it as the chassis collision box makes the robot drag
its belly on the tiles and move half a millimetre under full power.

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
```

All run on synthetic fixtures built from real VEX catalogue names, with no private CAD. The
last one imports **two different robots** from clean packages — a five-body scoop with a
cascade stage, an arm, a wrist and a roller, and a turret carrying a tilting hopper, neither
shaped like the built-in lift-and-claw — drives each, works every mechanism, renders five
poses, seals the packages, moves them to a different directory, reloads them, and checks that
an input edited afterwards is caught by its hash. It ends by running the real 1516X, because an
import pipeline is not allowed to cost the one robot that is actually calibrated.
