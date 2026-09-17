# CAD body mapping

Converting an imported visual assembly into a simulated robot needs an explicit
body manifest: which components belong to the chassis, which belong to each
drive wheel, where those wheels are, and which way their axles point. This stage
establishes geometry and body membership only. Mass, centre of mass, inertia,
mechanism joints, collision shapes and motor configuration are separate work and
are never inferred here.

`tools/map-assembly.py` proposes that manifest from a converted `assembly.json`
and refuses to write one when its checks fail. It has no third-party
dependencies and runs on a plain `python3`:

```sh
python3 tests/assembly_mapping_tests.py
python3 tools/map-assembly.py \
  assets/local/robot/robot-only/assembly.json \
  assets/local/robot/robot-only/bodies.json \
  --wheel-part 'Omni-Directional Wheel' --forward +Y --wheel-travel-mm 260
```

`--wheel-part` is a substring of the drive wheel's source part name and must
match exactly four components. `--forward` names the robot's forward direction
in CAD coordinates. `--wheel-travel-mm` supplies the manufacturer's travel per
revolution; without it the rolling radius falls back to the modelled outer
diameter, which is not a rolling radius.

## What is derived, and how

**Axle axis.** A wheel's axle cannot be read from its axis-aligned bounding box:
for a wheel mounted at 45 degrees, two perpendicular in-plane candidates produce
exactly the same box. The mapper instead takes each of the part's three local
axes in turn, builds the drive directions they imply, and keeps the one whose
3xN mixing matrix (x force, y force, yaw lever) stays well conditioned. A
tangential axle choice collapses the yaw row, so the correct axis wins by a wide
margin and a layout with no drivable choice is refused rather than mapped.

**Drive angle.** The drive direction is the axle rotated 90 degrees in the floor
plane, reported modulo 180 degrees. The remaining 180-degree ambiguity is a
motor reversal setting, not geometry: CAD cannot say which way a wheel turns for
a positive command. The convention is fixed by the mixing model and must be
confirmed against the real robot's motor reversal settings during calibration.

**Chassis frame.** The origin is the mean drive-wheel centre at axle height, so
wheel positions are symmetric and the wheel vertical offset is zero. `--forward`
becomes a yaw rotation from CAD axes to the simulator's +X right, +Y forward,
+Z up convention, and each body records a `cad_to_body` rotation and translation
that places its meshes in that body's frame.

**Wheel roles.** Wheels are named `wheel0`..`wheel3` for front-left,
front-right, rear-left and rear-right, matching the native model and
`docs/CAD_IMPORT.md`. One wheel must fall in each quadrant of the chassis frame.

**Evidence, not inference.** Parts lying on a wheel's axle line are listed as
`coaxial_review_candidates` and stay on the chassis; bearings and spacers sit on
that line without rotating with the wheel, so membership is a review decision.
Where a gear on the wheel axle meshes with another gear at the sum of their
pitch radii, the pair and the ratio it implies are recorded as
`external_ratio_evidence`. That is geometric evidence for review. It does not
confirm the built gearing, the motor cartridge or the drive path.

## Checks

Every check is written into the manifest with its value and tolerance, and any
failure refuses the write:

| Check | Requirement |
| --- | --- |
| `wheel_count` | exactly four matching components |
| `axle_axis_margin` | the chosen axle keeps translation and yaw independent, by a clear margin over the alternatives |
| `axles_horizontal` | axle axes lie in the floor plane (no camber) |
| `axles_coplanar` | wheel centres share one height within 1 mm |
| `wheel_diameters_agree` | all four wheels the same size within 1 mm |
| `disc_aspect` | recovered width smaller than recovered diameter |
| `wheel_quadrants` | one wheel per quadrant of the chassis frame |
| `layout_diagonals_match` | equal wheel diagonals within 2 mm |
| `rolling_radius_vs_geometry` | stated travel agrees with the modelled diameter within 1.5 mm |
| `drive_angles_perpendicular` | each drive direction is perpendicular to its own axle |

## Ground contact

The floor plane follows the wheels, not the bounding box: it sits one rolling
radius below the wheel axle plane. Any component reaching below it is listed in
`ground_contact.components_below_wheels` with its depth. Those parts would
intersect the floor at rest, and the preview alignment produced by
`tools/make-cad-preview.py` does not account for them — bounding-box placement
is a visual method only. Review that list before building collision geometry.

## From manifest to a driving profile

The manifest is geometry. Three further stages turn it into a profile, and each
takes the inputs CAD cannot supply as explicit arguments:

```sh
python3 tests/robot_profile_tests.py
# 1. split the packed meshes per body so wheel geometry can rotate
.deps/cad-venv/bin/python tools/pack-cad-meshes.py \
  assets/local/robot/render-v2/assembly.json assets/local/robot/robot-bodies \
  --bodies assets/local/robot/robot-only/bodies.json --exclude-component 59 ...
# 2. build the profile
python3 tools/make-robot-profile.py \
  assets/local/robot/robot-only/bodies.json robots/example/robot.json \
  assets/local/robot/robot-bodies/robot.json \
  --name '1516X (provisional, uncalibrated)' \
  --cartridge-rpm 600 --external-ratio 2.0 --mass-kg 8.0 \
  --proxy-floor-mm 18 --visual-assembly assets/local/robot/robot-bodies/assembly.json
./build/vex-sim assets/local/robot/robot-bodies/robot.json
```

**Drivetrain inputs.** `--cartridge-rpm` selects a V5 cartridge (100, 200 or
600) and with it the stall torque used by the motor law; `--external-ratio` is
the wheel-side reduction; `--mass-kg` is the total robot mass. None of these are
read from CAD, and part names do not confirm them. Optional `--com-offset-m` and
`--chassis-inertia-kg-m2` replace the uniform-box estimate. Every parameter not
named with `--measured` is written into the profile's `provisional` list, which
the GUI overlay and headless runner print.

**Collision proxies.** Proxies are boxes, never render triangles. The derived
proxy is the mapped chassis envelope with its floor at the wheel contact plane,
so the robot is carried by its wheels. `--proxy-floor-mm` raises that floor, and
the components left below it are counted in the tool's output. A single envelope
box whose floor sits on the contact plane has no clearance and will scrape once
the wheels deflect under load, which the tool warns about; raising the floor to
clear localised low hardware is a review decision, and the manifest's
`chassis_underside_histogram` is the evidence for choosing it. `--collision-box`
replaces the derived proxy with explicit boxes.

**Visual binding.** `pack-cad-meshes.py --bodies` splits each material batch by
body, copying triangle records unchanged, and `--visual-assembly` attaches those
batches using each body's `cad_to_body` transform. Wheel batches then rotate
with their hinges. The meshes remain render-only: imported geometry has no
collision mask and no mass, and a profile with and without them produces
identical trajectories.

## 1516X result

The mapping of the robot-only export passes all ten checks. Recorded for review:
four 3.25 inch omni wheels at 45 degree radial axles, drive angles 45/135/135/45,
track 229.0 mm, wheelbase 256.4 mm, rolling radius 41.38 mm from the stated
260 mm travel (0.11 mm from the modelled outer diameter), 772 components held
rigid on the chassis, and one sprocket reaching 2.66 mm below the wheel contact
plane. Each corner shows a 72T gear on the wheel axle meshing with a 36T gear at
57.5 mm against a 57.15 mm nominal, implying a 2:1 external reduction on the
wheel side. Drive motor count, cartridge, mass, centre of mass and inertia
remain unconfirmed; see `docs/1516X_IMPORT_VALIDATION.md` and
`docs/CALIBRATION.md`.

The generated profile uses a 600 rpm cartridge through the observed 2:1
reduction, giving 300 rpm wheels and 1.30 m/s of unloaded straight-line speed,
with a 8.0 kg provisional mass and a chassis proxy floor 18 mm above the contact
plane. Under the wheel contact plane the assembly's underside is dense: 21
components sit below that proxy floor, and one sprocket sits 2.66 mm below the
wheels themselves. The cartridge, the reduction and the mass are unconfirmed
inputs, not measurements, and the profile lists eleven provisional parameters.
No acceleration, speed, turning or stopping result from this profile has been
compared against the real robot.
