# Import a robot from Onshape

A mated Onshape assembly says much of what moves: a revolute mate is a hinge, a slider
is a slide, a fastened mate holds parts together, and a gear relation ties two joints
at a ratio. Your program says which motor is on which port and which button moves it.
The importer turns those facts into a driveable proposal, then reports geometry,
transmission and control decisions that need human review.

```sh
export ONSHAPE_ACCESS_KEY=...  ONSHAPE_SECRET_KEY=...     # from dev-portal.onshape.com
./sim import robots/myteam \
    --url "https://cad.onshape.com/documents/<doc>/w/<workspace>/e/<assembly tab>" \
    --program ~/pros/src/main.cpp --program ~/pros/include/robot.hpp \
    --field robots/1516X/field.json
./sim drive robots/myteam
```

If your team keeps its controls in a GitHub repository, clone that repository locally
and pass its folder instead of listing files one by one:

```sh
git clone https://github.com/YOUR-TEAM/YOUR-ROBOT.git ~/robot-code
./sim import robots/myteam --url "ONSHAPE_ASSEMBLY_LINK" --program-root ~/robot-code
```

`--program-root` reads C/C++ under `src/`, `include/`, and `lib/`, including your
library headers, while skipping generated build directories. You can combine it with
`--program` for a file elsewhere. The sources are copied with their directory names,
so two `main.cpp` files cannot overwrite one another. The importer **reads source;
it does not compile or execute third-party libraries**. A custom control abstraction
the parser cannot recognize can instead use a normalized controls file:

```sh
./sim import robots/myteam --url "ONSHAPE_ASSEMBLY_LINK" \
    --program-root ~/robot-code --controls-file ~/robot-code/sim-controls.json
```

The minimum `sim-controls.json` shape is below. Use the motor variable names from
your code; `drive_side` names the left and right tank groups, and each `binding`
states which Controller button moves a mechanism motor in which direction. Include
every motor and actual port. Cartridge colours mean red 100 rpm, green 200 rpm, blue
600 rpm at the motor output.

```json
{
  "schema_version": 1,
  "motors": [
    {"name": "left_drive", "ports": [1, 2], "cartridge": "blue", "drive_side": "left"},
    {"name": "right_drive", "ports": [3, 4], "cartridge": "blue", "drive_side": "right"},
    {"name": "lift", "ports": [5], "cartridge": "green"}
  ],
  "bindings": [
    {"motor": "lift", "button": "r1", "direction": 1},
    {"motor": "lift", "button": "r2", "direction": -1}
  ]
}
```

The importer validates this file and builds the same profile as it would from
recognized source patterns. The import report still shows mechanical assignments
that need human review; a controls file cannot tell the importer which CAD axle a
motor is connected to.

It fetches the document, converts it, reads the program, works out the bodies,
drivetrain, motors and buttons, builds the profile, and then **drives the robot and
works every mechanism in the physics** before calling it done. Everything it decided
on thin evidence is in `robots/myteam/IMPORT_REPORT.md`.

## Getting API keys

1. Go to <https://dev-portal.onshape.com>, sign in with the Onshape account that can
   see the robot, and create an **API key** with read access.
2. In the terminal you run the simulator from:
   `export ONSHAPE_ACCESS_KEY=<access key>` and `export ONSHAPE_SECRET_KEY=<secret key>`.
   They are read from the environment only; nothing writes them to disk.
3. The document must be readable by that account: owned by it, shared with it, or public.
   For an enterprise Onshape domain, set `ONSHAPE_API=https://your-company.example`
   to that exact HTTPS origin before importing its document link. The importer refuses
   links to other hosts and does not send API keys to external mesh-download redirects.

### How many API calls an import costs

Free and student Onshape accounts get **2,500 API calls a year** (Professional 5,000).
An import is built to spend as few as possible:

| step | calls |
|---|---|
| the assembly: parts, placements, mates -- and whether anything changed | 1 |
| mate limits and gear/rack relations | 1, plus 1 per sub-assembly with moving mates |
| where each mate currently sits on a live workspace | 1 |
| assembly variables, only if a limit is written in terms of one | 0-1 |
| the robot's total mass | 1 |
| every part's mesh and colour, as one glTF export of the whole robot | 3-6 |

**The synthetic test assembly takes 9 calls on a first fetch.** A live robot may take
more or fewer, especially while an export is being prepared. Importing again from a
live workspace when the CAD has not changed costs **1** call (to learn that it has
not). A complete cached version or microversion URL costs **0** calls on later
imports, because that CAD state cannot change. Changing only your program, or
`--rebuild`, also costs **none**. The importer checks source identity, required
snapshot files and their recorded SHA-256 hashes before reusing a cache. For a new
assembly, it spends one discovery
call to count parts and moving sub-assemblies, then prints the estimate before the
remaining calls. It refuses to go past `--max-calls` (default 40).

If you already have the robot's STEP file and will map its moving bodies by hand,
fetch the mates without asking Onshape to generate another large geometry export:

```sh
python3 tools/fetch-onshape.py "ONSHAPE_ASSEMBLY_LINK" \
  robots/local/1516X-tank/onshape --mates-only --max-calls 15
```

This uses **3 + the number of moving sub-assembly definitions** calls for a live
workspace, plus one only if a mate limit uses an assembly variable. It skips the
mass request, glTF export, polling and download; this is a mate snapshot for a
manual STEP import, **not** a driveable robot package. An unchanged workspace
refetch costs one call, and a cached immutable version or microversion costs zero.
The first assembly call reports the actual sub-assembly count before further calls.
Only document-read permission is needed for this GET-only path. A full geometry
import still starts an Onshape export and may require document-write permission.

### Combine a local STEP export with a mate snapshot

When a team already has a STEP export, keep geometry local and match the cached
Onshape mate identities to its parts. This path makes **no additional API calls**.
Use an immutable Onshape version or microversion URL when possible so the mate
snapshot and STEP refer to the same CAD state. The CAD Python environment is
created by `./sim` and includes the matcher dependencies.

```sh
./sim build
python3 tools/onshape-assembly.py robots/myteam/onshape robots/myteam/onshape-derived
.deps/cad-venv/bin/python tools/convert-step.py robots/myteam/cad/robot.step robots/myteam/cad/converted
.deps/cad-venv/bin/python tools/match-onshape-step.py \
  robots/myteam/onshape-derived/assembly.json robots/myteam/cad/converted/assembly.json \
  robots/myteam/cad/onshape-step-map.json \
  --mates robots/myteam/onshape-derived/mates.json \
  --out-mates robots/myteam/cad/converted/mates.json
```

The matcher checks frame alignment and every part placement. It refuses a missing
moving mate rather than attaching its joint to the wrong part. The resulting
`onshape-step-map.json` records any unmatched decorative or hidden components.
It is a mapping and review step, **not** a calibrated or driveable profile:
the rigid groups, motor-to-axle assignments, gear/string ratios, control ports,
and collision shapes still need verification. Large STEP files can be simplified
with `tools/optimize-cad.py` and split under the native mesh limits with
`tools/pack-cad-meshes.py` after the moving-body assignment is reviewed.

Masses come from Onshape's total, shared between parts by their volume, because
per-part masses would cost a call per part; the report says so, and a weighed
mechanism can be entered in `setup.json`. If the glTF export cannot be matched to the
assembly (the import checks every moving mate lands on its parts), `--per-part` falls
back to one mesh call per distinct part -- hundreds for a VEX robot, so only on request.

Everything fetched is kept in `robots/myteam/onshape/`.
Keep a backup of that folder if you want to rebuild from the same CAD state years
later without using the API. It is ignored by Git because assemblies may be large or
private. A failed or damaged glTF download leaves the previous complete export in
place; nested glTF archives keep their buffer paths.

## What the CAD needs (the checklist for whoever is building it)

The import is only as good as the mates. A robot where every moving thing is mated the
way it really moves needs less manual mapping, but the generated report and physical
motion still require review. In order of importance:

1. **Fix the frame.** Right-click one drivetrain channel -> *Fix*. That part, and
   everything fastened to it, is the chassis.
2. **Fasten everything that does not move** to what it is bolted to (fastened mates or
   a mate group). A part with no mate at all is placed on whatever body it sits inside,
   which is right for screws and spacers and wrong for anything that should move -- the
   report lists how many parts had no mate.
3. **One mate per real motion**, between the two rigid groups it separates:
   - wheels, rollers, sprocket shafts, arms, claws, wrists: **revolute**
   - lift stages, sliding intakes, piston rods: **slider**
4. **Turn on limits** for every joint that stops: the lift's travel, the arm's range,
   the claw's open/closed angles, the hinge a piston swings. Those limits *are* the
   simulated travel. A slider with no limits is refused, because a slide with no stop
   runs off its rails. Rollers and wheels have no limits: that is how the import knows
   they spin freely.
5. **Tie joints that move together with relations**:
   - wheels on one chain or geared together: *Gear* relation between the wheel mates,
     ratio 1
   - a sprocket or pinion driving a lift slider: *Rack and pinion* relation
   - gear trains inside a mechanism: *Gear* relations, or just place real VEX gears on
     parallel axles at the right spacing -- meshing 24-pitch VEX gears are found from
     geometry and their tooth counts in the part names
6. **Motors**: use the VEX V5 Smart Motor part (its cartridge in the name if you can,
   e.g. "(6:1)"), fastened to what it is mounted on, with the revolute mate of the shaft
   it drives passing through it. That is how each motor is traced to what it moves.
7. **Pistons**: the cylinder barrel and rod as separate parts on a slider mate (with the
   stroke as its limits). Pin the rod to what it pushes with a revolute; the import
   finds that loop and makes the pushed hinge a pneumatic joint.
8. **Four-bars and DR4Bs**: mate all four pivots of each parallelogram as revolutes.
   A parallelogram loop is recognised and kept moving; any other closed loop is cut and
   named in the report.
9. **Name the mates of mechanisms** ("Lift", "Claw pivot", "Intake roller"). Names are
   how bodies are named in the simulator and help match them to your program's motors.
10. **Materials** on the parts that matter (Onshape's VEX library parts carry them).
    Masses come from Onshape's mass properties; if most parts have none, the total and
    the per-mechanism masses are marked provisional.
11. **Stand the robot the right way up**: on its wheels, square to the assembly axes,
    with the assembly solved (no red mates). Which way it faces is read from where the
    intake and claw are; if it guesses wrong, set `frame.forward_axis_in_cad` in
    `setup.json` and run `./sim import robots/myteam --rebuild`.

## What the program needs

Pass every file that declares motors, pistons or opcontrol (repeat `--program`), or
use `--program-root` for a local project checkout. Read, never run:

- **Drive motors and their sides** from a LemLib `lemlib::Drivetrain` or a VEXcode
  `drivetrain` declaration (left side first), otherwise from stick-driven motors and
  their names (`left`, `right`, `LF`, ...). LemLib's stated wheel rpm gives the external
  gear ratio.
- **Mechanism motors, ports, cartridges and buttons** from `pros::Motor`,
  `pros::MotorGroup` and VEXcode `motor` declarations and the `if (button) motor.move()`
  chains in opcontrol. Each CAD mechanism takes the program motor whose name, cartridge
  and motor count fit it.
- **Pistons** from `pros::adi::DigitalOut` / `Pneumatics` and VEXcode `digital_out`,
  including the common "flip a flag on a new press, write it to the piston" toggle.

## Correcting a decision

`IMPORT_REPORT.md` lists every body, its role, travel, mass and what drives it, then
"Must fix" (the import stopped) and "Check these" (decided on thin evidence). Fix it in
the CAD and re-import, or edit `setup.json` (motors, buttons, masses, frame, drivetrain
sides) or `assignments.json` (bodies, joints, travel) and run
`./sim import robots/myteam --rebuild`, which keeps your edits.

## What it cannot know, and says so

- **Chains and belts** are rarely modelled in CAD. Without a relation, wheels on a tank
  side with fewer motors than wheels are assumed chained, and the report says so.
- **Rubber bands, springs, flex-wheel squash and friction** are not in CAD. Collision
  shapes are boxes fitted to each body's parts; press V in the simulator to see them.
- **Onshape relation conventions** were implemented from the public API and the
  open-source onshape-to-robot project. A relation that turns the wrong way shows up
  as a mechanism moving backwards; flip it in `assignments.json` and `--rebuild`.
- **Game-specific handling** (the 1516X's measured claw grip) is its own code; an
  imported intake moves pieces by contact alone.

Decisions taken from CAD or code are flagged rather than presented as measured:
mechanism-motor pairing decided by a tie-break or by cartridge alone, a CAD cartridge that
disagrees with the program, mate limits used as travel, a 1:1 ratio for a motor on the
joint axis, program ports and cartridges, and Onshape's total mass are each under "Check
these" and in the profile's `provisional` list. The import also writes `package.json`
listing them under `review.unreviewed`; `tools/robot-package.py seal` records a review.
What each flag means and how to check it is under
[Known review gaps](IMPORT_YOUR_ROBOT.md#known-review-gaps-what-still-looks-verified-but-is-not).

## Files it writes

| file | from | what |
|---|---|---|
| `onshape/` | fetch-onshape.py | raw API responses and part meshes, the offline record |
| `cad/assembly.json`, `cad/*.stl` | onshape-assembly.py | parts, placements, meshes |
| `cad/mates.json` | onshape-assembly.py | every mate in metres, limits, relations, masses |
| `controls.json` | parse-opcontrol.py | motors, ports, buttons, drive sides, pistons |
| `assignments.json`, `setup.json`, `proposal.json` | mates-to-bodies.py | the decisions |
| `mechanisms.json`, `IMPORT_REPORT.md` | mates-to-bodies.py | the reasoning |
| `bodies.json` | map-bodies.py | the checked body manifest |
| `local-assets/packed/` | pack-cad-meshes.py | meshes split by body |
| `robot.json` | setup-robot.py | the profile the simulator loads |

The tests (`python3 tests/onshape_import_tests.py`) run the whole path on two synthetic
fetched documents -- a six-omni tank with a rack-driven lift, a claw on the lift and an
intake mated inside a sub-assembly; and a four-wheel tank with a parallelogram four-bar
and a piston clamp -- with no Onshape account, and drive both in the physics.

## Sharing a driveable robot

The generated mesh folder is normally ignored by Git, so sharing `robot.json` alone
will leave another teammate with missing geometry. Make a portable zip instead:

```sh
./sim bundle robots/myteam
./sim install robots/myteam.vexrobot.zip robots/teammate-copy
./sim drive robots/teammate-copy
```

The default bundle includes the profile, its field file and exactly the render meshes
it uses, plus a hash manifest. It excludes private CAD, Onshape responses and robot
code. To share those too, run
`./sim bundle robots/myteam --include-source --out robots/myteam-full.zip` and
inspect the archive before publishing it. A bundled
Onshape snapshot lets a recipient rebuild that same CAD state without another API
fetch; a new CAD revision still needs a fresh fetch.
`./sim install` checks file paths and hashes, then places the robot in a new folder
without overwriting one already there.
