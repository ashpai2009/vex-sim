# The import contract

Six files carry a robot from CAD to a running simulation. Each is written by one tool,
read by the next, and versioned on its own. This is what each one promises, what it may
not contain, and which conventions every one of them shares.

Nothing in this document is advisory. Each rule below names the code that enforces it,
because a convention nothing checks is a convention that is already broken somewhere.

## Conventions shared by every file

**Units.** Lengths are metres, masses kilograms, angles degrees, motor speeds rpm at the
cartridge output, torques newton-metres. The single exception is `transform_mm` in a
converted assembly, whose translation column is millimetres because that is what STEP
carries; `bounds_m` in the same file is metres. Internally the simulator works in radians;
the JSON never does.

**Two coordinate frames, and the one choice between them.**

- The *assembly frame* is whatever the CAD was drawn in. `tools/map-bodies.py` works
  entirely in it and never guesses which way the robot faces, because that is not derivable
  from geometry. It records an origin — the mean drive-wheel centre when the CAD proposal
  supplies four, otherwise the assembly origin, and it says which.
- The *robot frame* is **+X right, +Y forward, +Z up**. The mapping between the two is a
  signed axis permutation given by `frame.forward_axis_in_cad` and `frame.up_axis_in_cad`
  in the setup form. It is a person's reading of the CAD, asked for rather than inferred,
  and `tools/setup-robot.py` refuses a pair that is not perpendicular.

**Body-local versus parent-relative.** Inside `robot.json` these are not the same frame and
the distinction is load-bearing:

| field | frame |
| --- | --- |
| `bodies[].axis`, `bodies[].pivot_m` | the **parent's** frame, at rest |
| `bodies[].rest_rotation_deg` | the body's orientation relative to the parent, Euler XYZ, matching MuJoCo's default `eulerseq` |
| `bodies[].com_offset_m`, `inertia_size_m`, `collision_boxes` | the **body's own** frame, origin at the joint |

The axis is stated in the parent frame because that is the frame CAD reports a pivot in.
`src/model.cpp:axis_in_body()` carries it into the body frame when `rest_rotation_deg` is
non-zero; a body given both a rest rotation and a parent-frame axis would otherwise turn
about a different line than the one measured off the assembly.

**Joint direction.** A hinge's positive rotation is right-handed about `axis`. A slide's
positive displacement is along `+axis`. `min` and `max` are in the joint's own units —
degrees for a hinge, metres for a slide — and must increase. `start` is the rest pose and
must lie inside them.

**Gear-ratio sign.** `output_per_motor_rev` is joint revolutions per motor revolution for a
hinge, and metres of travel per motor revolution for a slide. A 12T driving a 60T is `0.2`;
a 38 mm spool through 1:1 is `0.2393`. **The sign is meaningful**: negative means a positive
motor command drives the joint towards `min`. `link_ratio` is signed the same way, and is
the output-over-input ratio of a rigidly coupled joint.

**Motor reversal means two different things, on purpose.** For a motor assigned to a
`bodies` entry it is a record of the wiring and changes no physics. For a motor assigned to
`wheel0..wheel3` it flips that corner's commanded direction, exactly as miswiring would.
That is why `setup-robot.py` copies the program's reversal flag for mechanism motors and
deliberately does **not** for drive motors: the simulator already takes each wheel's rolling
direction from its axle placement in the CAD, and copying the program's mirror flag on top
would reverse those wheels twice. It is reported and recorded as provisional instead.

**Relative paths, always.** `field_file` and every `visual_meshes[].file` in a profile are
relative to the profile's own directory, may not be absolute, and may not contain `..`.
Enforced in `src/config.cpp` at load, again by `tools/setup-robot.py` when it writes them,
and again by `robot-package.py verify`, which also refuses a path that leaves the package.

## 1. Converted assembly — `cad/assembly.json`

Written by `tools/convert-step.py`. `schema_version: 1`.

Each entry in `components` carries `id` (stable within this conversion), `name` as the CAD
gave it, `path`, `triangles`, `bounds_m` as `[[min],[max]]`, and `transform_mm`, a 4×4 row-major
matrix whose rotation columns are the component's local axes and whose translation is in
millimetres. `visual_meshes` lists the packed STL batches, and `optimization.components`
gives each component's triangle span inside them, which is what makes a per-body mesh split
possible at all.

Component **ids must be unique**; `tools/map-bodies.py` refuses an assembly whose entries
lack `id` or `bounds_m`.

## 2. Body manifest — `bodies.json`

Written by `tools/map-bodies.py`. `schema_version: 1`, `mapper: "vexsim map-bodies.py v1"`.

**The central promise: `coverage.assigned + coverage.excluded == coverage.components`.** Every
component in the assembly is assigned to exactly one body, or excluded with a reason in
words. There is no third state. A part that is neither is a part nobody decided about, and
the manifest refuses rather than letting it disappear into the frame.

- `frame.origin_m` and `frame.origin_source` — the robot's origin in assembly coordinates,
  and where that came from.
- `bodies[]` — `name`, `parent`, `joint`, `axis`, `pivot_m`, `rest_rotation_deg`, `min`,
  `max`, `start`, the actuation keys, plus what the mapper measured: `components`,
  `component_count`, `bounds_m`, `extents_m`, `centroid_m`, `box_volume_m3`, and `sources`,
  which names where the axis, pivot and travel each came from.
- `excluded[]` — `id`, `name`, `reason`.
- `review[]` — assignments the mapper made but could not make confidently.
- `mass_share` — each body's share of total bounding-box volume. **A share, not a weighing.**
  It stands in for a mass split when only the robot total was weighed, and every body that
  uses it is recorded as provisional.

Refused: a body with no name, two bodies with one name, a key nothing reads, a parent that
is not a body in the file, a parent chain that loops, a component id the assembly does not
contain, a component claimed by two bodies, a component both excluded and assigned, an
exclusion with no real reason, a pattern that matches nothing, travel that does not increase,
a driven joint with no ratio, and a pivot that is not one of the CAD proposal's candidates.

## 3. Packed meshes — `local-assets/<dir>/assembly.json` and its STL files

Written by `tools/pack-cad-meshes.py` from the converted assembly plus a body manifest. Every
triangle record is copied unchanged; only the material batches are split. Output files are
named `<body>-<material>-<chunk>.stl`, and each `visual_meshes` entry names the body it rides
on. At most 96 files, 64 MiB each, 128 MiB total, 200 000 faces per file.

Refused: a manifest still listing assignments in doubt, a component mapped to no body, a
component claimed twice, and — for the 1516X's own `map-assembly.py` manifest only — a body
name the built-in model does not have. An imported manifest names its own bodies and is
matched against the profile's `bodies` block instead.

## 4. Profile — `robot.json`

`schema_version: 1`. The full field list is in [ROBOT_CONFIG.md](ROBOT_CONFIG.md); the
import-specific part is `bodies`, `motors` and `controls.actions`, described there in detail.

Refused at load, in `src/config.cpp`: an unknown top-level key, a body name that collides
with a built-in body that is actually enabled, a parent chain that loops, travel that does
not increase, a start pose outside it, a mass with no extents to spread over, gearing that
cannot hold the joint's own mass, a driven body with no motor wired to it, a motor assigned
to nothing on the robot, a body wired to a different number of motors than it states, two
motors on one port, a mechanism no button reaches, two actions on one button combination,
and a latched target outside the joint's travel.

## 5. Ports and controls — inside `robot.json`

`motors[]` is the runtime port map: `name`, `port` (1..21, unique), `cartridge_rpm`
(100/200/600), `assignment` (`wheel0..wheel3` or a body name), `reversed`. Drive motors must
all share the profile's `free_speed_rpm`, and every wheel needs the same motor count.

`controls.actions[]` binds a body's `command` to `buttons` (all held together), an optional
keyboard `key`, a signed `value`, and optionally `latch` with a `target` pose. A binding whose
button set is a strict subset of another matching binding's is shadowed and does not fire,
which is what makes a chord a gesture of its own rather than two jogs that cancel.

`controls.json` from `tools/parse-opcontrol.py` is the **proposal** this is built from, and it
is configuration extraction, not execution: it reads declarations and `if`/`else if` chains
out of a source file. It does not run the team's program, and it never decides which motor is
which mechanism.

## 6. Package and provenance — `package.json`

Written by `tools/robot-package.py`. `package_version: 1`.

- `source` — each input the robot was built from, with its path inside the package, its
  SHA-256 and its size. `verify` re-hashes them, so a CAD file or program edited after the
  import is caught instead of silently disagreeing with the profile.
- `artifacts` — the generated files, likewise hashed.
- `assets` — the packed mesh directory, its file count and a combined hash.
- `review` — `unreviewed` until `seal` is run; `seal` refuses while the body manifest still
  lists assignments in doubt unless `--accept-review` records that a person looked at them.

Every path is relative to the package directory. `verify` refuses an absolute path, a path
containing `..`, a referenced file that is not present, and a profile body the manifest never
assigned components to.
