# Autonomous routines

A routine is a JSON file listing the steps a driver would have written down. It is
deterministic: nothing in a routine reads a clock or a random number, so the same
routine on the same profile produces the same run every time.

Run one headless:

    ./build/vex-sim-headless robots/1516X/robot.json auton routines/skills-opener.json

Or in the simulator, press **Y** to start the loaded routine and **Y** again to stop
it. `./sim --auton routines/skills-opener.json` chooses which one is loaded.

## Built-in routine editor

Run `./sim`, then press **F7** at the start screen or while driving. The editor
pauses physics while you work. It opens the loaded `--auton` routine if there is
one, otherwise your previous draft at `routines/draft-auton.json`, or a new
one-step draft. Press **Y** in the editor to validate and run the draft through
the same physical robot controls as a saved routine. Press **S** to validate and
save it to `routines/draft-auton.json`; that file can also be run headless with
`./sim auton routines/draft-auton.json` or opened in a text editor for finer
changes such as the name and tolerance.

Use **Up/Down** to select a step, **I** to insert, **Delete** to remove, and
**Page Up/Page Down** to reorder. **[** and **]** cycle the step's action;
**Left/Right** adjust its value in the units shown in the table below.
**T/U** add or subtract 0.5 seconds from its timeout, **G/J** add or subtract
10% power, **L** selects a
Loader for a `load` step, and **C** cycles its Pin, Cup and Cup+Pin payload.
On an imported robot, the bracket keys also list each driven body's `joint`
pose and `motor` effort under its configured command name. **Left/Right** move
hinge targets by 5 degrees, slide targets by 25 mm, and motor effort by 25%;
pneumatic targets switch between the two end stops.
**H** captures the robot's current pose as the routine's start; **K** clears it. **F7** or
**Escape** closes the editor. A save or run with invalid values reports the
validation error on screen, leaving the previous saved routine intact.

## Starting position and orientation

A routine may state where the robot is set down, which is otherwise fixed by the
profile:

```json
"start": { "x_m": 0.9, "y_m": -0.9, "heading_deg": 45 }
```

`x_m` and `y_m` are field metres from the centre of the field, and `heading_deg` is
counter-clockwise from +X, the same convention as the profile's `start_heading_deg`.
The pose is applied before the first step, both headless and on **Y** in the
simulator, and the encoders, odometry and IMU are tared there the way a program that
tares at the start of autonomous does. A pose that would put any part of the robot
through the perimeter wall is refused with the clearance it needs, rather than
quietly clamped. Leave the block out and the routine starts from the profile pose.
`routines/start-pose.json` is a worked example.

## Steps

| action | `value` means | ends when |
|---|---|---|
| `drive` | metres, negative drives the intake end first | that distance is travelled, within `tolerance` (default 20 mm) |
| `strafe` | metres sideways, which only the X-drive can do | that distance is travelled, within `tolerance` (default 20 mm) |
| `turn` | degrees relative to the heading at the step's start | that heading is reached, within `tolerance` (default 2 deg) |
| `lift` | target lift height in metres | the lift is within `tolerance` (default 10 mm) |
| `claw` | target claw angle in degrees | the claw is within `tolerance` (default 3 deg) |
| `intake` | command level, -1 to 1 | the step's `timeout_s` elapses — the duration is the point |
| `load` | — | immediately, after requesting one match load |
| `collect` | drive direction, -1 (default) for the intake end | the claw actually holds something — a physical fact, not a number |
| `score` | — (a value is rejected) | the payload has been released over a Goal socket |
| `wait` | — | the step's `timeout_s` elapses |
| `joint` | target pose of an imported body, degrees for hinges or metres for slides | that body's measured position is within `tolerance` (default 3 degrees or 10 mm) |
| `motor` | signed motor effort from -1 to 1 on an imported body | the step's `timeout_s` elapses |

Every step also takes `timeout_s` (default 3, max 30), `power` for drive and turn
(default 0.5), and a free-text `note` that is carried into the report. Any key may be
prefixed with `_` to leave a comment.

For an imported robot, `joint` and `motor` steps also require `"joint"` set to
the body's **command name** from its robot profile. For example,
`{"action":"joint","joint":"arm","value":45}` moves a geared arm to 45 degrees;
`{"action":"motor","joint":"intake_roller","value":1,"timeout_s":0.8}`
runs an intake for 0.8 seconds. A `joint` pose requires a holding motor or a
pneumatic cylinder; a pneumatic target must be exactly one of its two end stops.
The simulator checks command names, travel limits and actuator type against the
selected profile before running the routine, so a teammate's routine cannot
silently drive a different mechanism with a guessed name.
If several matching bodies share one command (for example, mirrored arms), a
pose step waits for **all** of them. They must use the same joint units; one
degree target cannot also describe a sliding body's travel in metres.
Built-in `lift`, `claw`, `intake`, `collect`, `score` and `load` steps require
those mechanisms or field features in the selected profile. A tank robot also
rejects nonzero `strafe` steps. A routine made for another robot reports this
before it starts driving, instead of waiting through commands that cannot work.

`load` takes `loader` (0..3, or -1 for the nearest) and chooses one of the three things
a Loader can dispense: a bare Pin by default, a bare Cup with `"cups": true`, or a Pin
already seated in a Cup as one object with `"pair": true`. Setting both `cups` and
`pair` is rejected rather than resolved. A nested load consumes one Pin and one Cup of
that alliance's stock, and like any load it is refused while the chute is still
occupied.

## What `score` does, and where it stops

`score` works out its own approach: it brings the claw parallel so the payload hangs
vertically, lowers the carriage before closing in, drives to the nearest Goal whose
socket is **empty**, waits until the robot has stopped moving, and only then reverses
the intake, holding it reversed for 0.6 s so the rollers actually push the payload
off rather than only releasing the grip.

It lowers *before* aligning on purpose. Dropping the carriage swings the payload
forward — measured at 47 mm over the last 58 mm of travel — so lowering after
aligning throws the alignment away.

It aims at an empty socket because a Pin dropped onto a Pin already seated in a Goal
has to balance on that Pin's tip rather than fall into a funnel. Measured by
releasing Pins from rest above a socket: an empty socket seats them from any offset
out to 35–40 mm, an occupied one only out to 15 mm and only from within 30 mm of the
rim, which this robot's carriage cannot reach — it bottoms out about 70 mm above a
tall Goal's rim.

For a single Pin carried by the 1516X claw, the target is tighter than a free
drop: the editor's `score` action drives within 8 mm of the socket axis and
lowers to about 20 mm of bottom clearance. In the physical scoring regression,
a Pin released 15 mm off the low Goal axis perched on its rim even when the
bottom was only 14 mm above it. The on-screen READY cue therefore requires a
10 mm offset and at least 3 mm of clearance for a single Pin; otherwise it shows the
direction to move or how far to raise. A centered floor-fed Pin also seated from
131 mm of clearance, so height alone is not a reliable reason to refuse READY.
These are simulator measurements pending
real-robot scoring trials, not official game dimensions.

`score` refuses to release when the sim reports `goal_release_blocked`: the payload
is resting on the upper face of the claw plate, whose 63.5 mm opening is narrower
than both an Override Pin's 80.3 mm mid flange and a Cup's 80.2 mm rim, so letting go
leaves it on the plate however well the robot is lined up. Which face a Pin ends up
on depends on which end of the robot collected it, so a routine that collects with
`collect` (intake end first, the default) and then scores is the sequence to write.

A step that hits its timeout without meeting its tolerance is reported as **timed
out**, not as success: an autonomous that quietly skipped its intake is worse than
one that says so. The routine's timeouts must add up to 60 s or less, because a VRC
autonomous period is 15 s and a Skills run is 60 s.
