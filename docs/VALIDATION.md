# Validation workflow

The current build is tested on Intel macOS with Apple Clang 15, CMake 3.15.5, MuJoCo 3.4.0 and GLFW 3.4. Apple Silicon execution and Brain/radio input remain unverified; direct V5 Controller USB inputs were verified on this Intel Mac. See [validation ledger](VALIDATION_LEDGER.md) for revision-specific evidence and timings.

## Native regression suites

```sh
./sim test
```

Thirteen suites cover:

| Suite | Checks |
| --- | --- |
| `v5-usb` | Native HID report mapping, timestamps, heartbeat/watchdog, neutralization and direct Controller controls |
| `v5-input` | Fragmented/noisy frames, bounds, sequence ordering, timeout/disconnect/restart, pseudo-terminal serial read |
| `visual-assets` | OBJ/STL containment, body attachment, malformed input refusal and render-only physics invariance |
| `camera` | Low following POV, field-side standing Driver view, heading wrap, orbit/recenter/zoom and frame-rate-independent smoothing |
| `physics` | Gravity, traction/slip/load, mass/COM/inertia, motor gearing/back EMF, coast/brake, collisions, deterministic reset and timestep response |
| `native-mujoco` | Native API and gravity |
| `sensors` | IMU conventions/seeded noise/drift/calibration, encoder continuity/tare and odometry slip |
| `field` | Separate object identity with no field welds, full-field sleep/wake/reset, RSC4 Skills inventory, hollow openings, contact stacks, Pin tipping, bounded intake/retention, paired-rail clearance, full-field Pin transfer, Cup/pair carrying and release, occupied Loader refusal and bidirectional Toggle contact |
| `frame-worker` | Persistent worker results/exceptions and clean shutdown with outstanding work |
| `scoring` | Nine motor-driven Pin/Cup/pair placements across all three Goal heights; floor-Pin intake-to-low-Goal settling; exterior floor-Cup blocked-release warning; support contact and reset |
| `score-route` | Untouched Skills field loose Pin: drive to pickup, lift, wrist, drive to Goal, B release and upright settling on real Goal contact |
| `driver` | Drive curves/transforms/heading hold, latched wrist presets, combined-button priority and shared Y/B commands |
| `config` | Physical bounds, timing, ports, profile/schema and invalid setup refusal |

Run `./sim score-route` to repeat the 36-second simulated untouched Skills Pin pickup-to-Goal route directly; it exits nonzero unless the Pin settles upright with measured Goal contact. This is headless, omits private render-only meshes while retaining the physical model, and uses no runtime placement of a piece.

CMake 3.15 CTest must run inside `build`; an empty discovery from the repository root is not a pass. Actual-profile contact fixtures strip private visual meshes, preserving physical parameters and proxies. Full payload travel verifies that omitting those meshes does not reintroduce contact on placeholder visuals.

## Offline CAD checks

Run the six scripts with the optional CAD venv (not required at native runtime):

```sh
for check in tests/cad_conversion_tests.py tests/cad_optimization_tests.py tests/cad_packing_tests.py tests/assembly_mapping_tests.py tests/mechanism_proposal_tests.py tests/import_pipeline_tests.py tests/transmission_tests.py tests/robot_profile_tests.py tests/articulation_tests.py; do
  .deps/cad-venv/bin/python "$check" || exit
done
```

They verify source placements/units/colors, packing and explicit exclusions, body mapping, profile generation, 776 unique component frames and rail engagement at 101 positions. These verify declared transforms, not every real chain/cable or hardware tolerance.

## Actual robot acceptance and rendering

```sh
./build/vex-sim-headless robots/1516X/robot.json mechanics-cycle 8 /tmp/cycle.csv
python3 tools/check-mechanism-timestep.py --output /tmp/timestep-check
./sim audit /tmp/robot-poses
./sim smoke
./sim smoke --controls
./sim smoke --telemetry
./sim smoke --smoke-field
./build/vex-sim robots/1516X/robot.json --smoke-field --smoke-resize
./build/vex-sim robots/1516X/robot.json --smoke-menu --smoke-resize
```

The staged full-field cycle moves one existing loose Pin to the intake before constructing the simulation; all structures, reserves and other pieces remain. Motor/controller commands then capture, carry, rotate and release it. Acceptance requires upright presentation and >20 cm physical separation after B, not just an empty held flag. Cup/pair native fixtures similarly use direct loading on the accessible roller face and check both members' release. No runtime teleporting is used for these carrying/ejection routes.

The timestep helper removes private render-only meshes, preserves the 100 Hz controller and checks the same full-field cycle at 2/1/0.5 ms. It rejects nonfinite traces and >20 mm /2° chassis or carry differences. The pose audit drives lower/middle/full-parallel/full-match-load/lower states and checks intermediate deployment before capturing native framebuffers.

Smoke verifies rendering, force-driven displacement, pause, step and reset. `--controls` also exercises the minimum 760×560 window; HQ smoke checks Retina layout. The resize checks start at a small window, grow past the balanced renderer's 1.2 MP offscreen threshold, and verify that the field remains visible and the mode/placement menu still advances. Smoke runs are hidden unless `--show-smoke` is supplied. The framebuffer is `/private/tmp/vex-sim-smoke.ppm`, captured from the application itself. Direct V5 USB input discovery and all twelve physical button mappings were verified; human driving feel, physical reconnect recovery and input-to-motion latency still need acceptance checks.

## Performance and accuracy limits

```sh
./sim bench --runs 3 --variant= --variant=--overlap-render
```

Run sequentially on an otherwise idle host. The helper reports repeated warm frame/graphics/physics/copy median ranges and p95; it rejects failed routes or too few frames. Hidden automated timing does not guarantee visible-window FPS, GPU time or input latency. Balanced and HQ share the complete active CAD pack and physical cadence; graphics effects/Retina can be expensive on this host. Smoke reports displayed simulation state age: latest-state mode is expected to be zero at scene preparation, while overlap mode intentionally shows the pre-step state.

Official scoring and match phases, reliable driver-guided scoring, floor-Cup scoring, and four-pair robot placement, finer structural proxies, calibrated motors/materials, flexible plastic/rubber and real sensor/controller timing remain incomplete. The v2.0 RSC4 Skills inventory and Loader access are implemented, while Skills scoring remains diagnostic. `pickup` is a simple heuristic planner and can be blocked by a Cup/Goal cluster; it is not proof that all starting Pins are accessible to its route. Independent real-robot validation is the next accuracy gate, described in [calibration](CALIBRATION.md).

## Direct V5 Controller USB checks

Run `./sim controller 60` without a Brain or private CAD. Check stick values, L1/L2/R1/R2/Y/B and X/A/D-pad, then unplug/reconnect. The `v5-usb` native suite validates the report decoder, command mappings, timestamp ordering, unchanged-report heartbeat, disconnect and 200 ms watchdog. The default `./sim` smoke HUD was visually checked with **V5 USB connected** at 760×560; direct input is discovered automatically, while `--v5-port` explicitly selects the older Brain serial bridge. Actual input-to-render latency is not inferred from report rate.
