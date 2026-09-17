# Override field and 1516X implementation

Updated 2026-09-17. The 1516X practice profile replaces the earlier cylinder-only placeholder field with geometry reconstructed from VEX's published Override drawings. It is not an import of the official complete field CAD; that download was inaccessible during this pass.

## Primary sources

- [Override manual](https://www.vexrobotics.com/override-manual) and [V5 competition page](https://www.vexrobotics.com/v5/competition).
- [Pin drawing](https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/PinSpecs.png), [Cup drawing](https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/CupSpecs.png), [Goal drawing](https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/GoalSpecs.png).
- [Loader drawing](https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/LoaderSpecs.png), [Toggle drawing](https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/ToggleSpecs.png).
- [Field element locations](https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/FieldElementLocations.png), [starting object locations](https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/ScoringObjectLocations.png), [side view](https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/SideView.png).
- [Team main.cpp at the inspected revision](https://github.com/Omk-Anand/hololib-omkar/blob/f02236e0a0f5424741f2f65c32065ef17ebd871a/src/main.cpp).

The online manual is a reference companion; use the official current PDF and Q&A when implementing or deciding rules. Drawing dimensions establish shape and placement, not calibrated mass/friction or complete scoring behavior.

## Geometry and layout

| Element | Implemented representation |
| --- | --- |
| Pin | 165 mm double-ended tapered body, 80.3 mm central flange and 35.6 mm tips; separately colored halves and ribs |
| Cup | 164.5 mm double-ended hourglass, 80.2 mm rims / 59 mm waist; gray and clear halves, open ends and central web |
| Goal | Octagonal base, 60.1 mm socket opening; 82.5 / 146.5 / 222.7 mm heights with raised supports |
| Toggle | 660.2 mm triangular three-color bar, longitudinal rotation, axle and mounts at the perimeter |
| Loader | Acrylic chute with 86 mm throat, open bottom; 365 mm lower height and 218.5 mm lift travel |

Layout contains nine Goals, four Toggles and four Loaders. Starting objects contain 37 Pins and 36 Cups, with drawing-based positions, paired halves, orientations, corner clusters and Pins nested in Cups/Goals. The field origin is its center and the inside-wall span is 3566.4 mm. Tape includes the central diamond, diagonal autonomous lines and corner loading zones.

Practice reserve adds 22 Pins and 20 Cups off-field: each alliance has ten alliance/yellow Pins, one yellow/yellow Pin and ten Cups. Four robot Preload Pins are not automatically attached; this is a single-robot practice setup, not a complete four-robot match initialization. Skills has no separate official starting-object preset yet.

Each Cup half renders as one explicitly faced hollow mesh with sixteen radial sections; each Pin half batches its taper and six ribs into one mesh. Separate physical colliders remain unchanged. Cup physics uses eight thin tapered wall boxes per half. Goal sockets use eight convex wall sectors. This preserves openings while reducing expensive mesh contact. Small molded details and the exact acrylic brackets, marker codes, detent hardware and elastic flex are simplified. Goal marker plates are visual placeholders, not valid AprilTags.

## Robot detail and physics

The supplied STEP remains intact. The render pack retains all 776 robot components, 23 source colors and 1,847,127 triangles. Six source flexwheel components are removed from the static chassis render batches and bound to six powered roller bodies, producing 43 STL batches. Two-inch floor and wrist wheels and four-inch rear Toggle wheels use their actual source placements. Local CAD-derived files remain ignored.

`assets/local/robot/1516x-roller-bodies.json` records the explicit assignments and mesh frames. `assets/local/robot/robot-rollers-v1/assembly.json` records the pack; the active profile references `robots/1516X/local-assets/rollers-v1/`. Existing preview and original body manifests are preserved. Opaque placeholder mechanism blocks are hidden for CAD robots while their colliders remain active and can be shown with V. Lift/wrist body-assignment tooling accepts explicit mechanism components; full structural mapping still needs review.

Physics runs at 500 Hz with 100 Hz drive control. It includes gravity, directional omniwheel traction/slip, voltage-limited motor torque, separate wheel/roller inertias, wrist station keeping, lift load, finite match stock, physical Loader movement, and frictional Toggle contact. CAD visuals do not disable mechanism colliders. Total modeled robot mass includes wheels, carriage, wrist and rollers without counting them twice.

Pinned MuJoCo 3.4.0 enables sleeping for settled objects with a provisional 5 mm/s rest threshold; the robot never sleeps. Reserve pieces initialize asleep and wake when introduced through a Loader. Contact also wakes objects. A post-step pose refresh avoids a second full collision/force solve. Original MuJoCo 3.3.7 files are retained locally for rollback; bootstrap installs the new framework in a versioned directory.

## Verification and remaining scope

Native suites cover config, physics, native MuJoCo, camera, input and visual loading, plus field tests for hollow openings, Pin/Goal nesting, configured friction, flat Pin orientation, physical Toggle turning, Pin-only capture, finite stock, Loader raise/lower and reset. Offline assembly mapping, profile generation and packing suites pass. Actual-profile native smoke additionally requires at least 5 cm of robot displacement and checks render/pause/step/reset. `--smoke-field` uses an inspection camera; normal startup remains third-person.

A seven-second actual-profile pickup cycle captured a Pin at 1.28 s, carried it during lift/wrist motion until 4.68 s, and released it; telemetry reached about 0.697 m lift travel. This verifies the modeled interaction, not real hardware accuracy.

Performance remains host and scene dependent. Headless settling improved from roughly 0.4× to roughly 1.5× realtime in an isolated four-second settling check on this Intel host after eliminating the duplicate force solve. Short GUI checks ranged about 6–9 FPS with 0–0.19 s backlog; more rendering optimization is still needed. CAD loading and GUI rendering are separate costs; headless timing alone does not establish a GUI frame rate.

Full official scoring remains open: Placed/visible-half evaluation, ownership, yellow-Pin chaining, Cup neutralization, Toggle fully-seated state and end-of-match bonuses. Current zone counts are practice diagnostics. Full match/Skills lifecycle, multiple robots, sensors, autonomous execution, an in-app robot configuration area, and a robot code editor/PROS bridge remain future work. None of the physics parameters have been fit against real robot or game-piece measurements.
