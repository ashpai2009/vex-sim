# VEX V5 Override simulator

Native C++20/MuJoCo practice simulator with the 1516X STEP robot, a following third-person camera, articulated lift and claw, and a drawing-based Override field. Physical geometry and motor response are modeled; mass, materials and flexwheel compliance have not been calibrated against the real robot.

**Bring your own robot:** [Add your robot](docs/ADD_YOUR_ROBOT.md) walks through CAD import, `opcontrol()` configuration, driving, sharing and the limits of autonomous code support.

## Run the latest CAD robot

From this repository:

```sh
./sim                 # drive the local 1516X tank when present; a fresh clone opens Robot Studio
./sim studio          # add a STEP file or mated Onshape robot and drive it
./sim skills          # 60 s practice with the Override v2.0 RSC4 field inventory
./sim hq              # full Retina rendering and lighting effects
./sim fast            # faster rendering with shadows off; full CAD and physics remain
./sim example         # explicitly choose the example robot
./sim preview         # static CAD inspection, driving disabled
./sim controller      # check direct V5 Controller USB inputs
./sim test            # build and run the native and import suites
./sim smoke           # automatic native rendering/motion/reset check
./sim audit /tmp/poses # five motor-driven lift/wrist pose captures
./sim auton-plugin robots/example/robot.json build/my-auton.dylib 5
./sim bench --runs 3 --variant= --variant=--overlap-render
```

Double-click `run-1516X.command` for the same default launch. Close an older simulator window first. On the ready screen, choose **Free Practice**, **Skills**, or **Auton Simulator** with the on-screen buttons or keys 1–3. Then select a field quadrant, click a point along either highlighted wall, aim the robot from the top-view map, and start. The robot's projected footprint stays inside its quadrant while touching the selected wall. A selected start may touch a Pin, Cup or Toggle; that specific object stays undisturbed until the robot clears it, while Goals, Loaders and other fixed structures still block the start. Override Skills permits only the red-station quadrant and rebuilds the field with its actual inventory. Auton Simulator carries the selected pose into the built-in routine editor, or runs a compiled desktop code plug-in when `--auton-plugin=LIBRARY` is supplied. The physics clock stays at zero until a drive or routine starts. Esc backs up one setup step; P/Space pauses and Enter/A resumes. Private CAD assets must exist locally. If `robots/local/1516X-tank/robot.json` exists, `./sim`, `./sim skills`, `./sim hq`, and `./sim fast` use the new tank bot. Otherwise the launcher uses `robots/1516X/robot.json` with `local-assets/articulated-v4`. A fresh clone has neither private CAD pack and opens Robot Studio by default; `./sim example` drives the included robot and `./sim test` checks physics without private CAD.

## Add your own robot without editing the simulator

Double-click `Robot-Studio.command` in Finder, or run `./sim studio`. Select a local STEP file or paste a mated Onshape assembly link, enter a robot name, and click **Import and check robot**. Studio saves a private robot package under ignored `robots/local/` and launches it with **Drive selected**. For STEP, choose tank or X-drive, forward direction, wheel radius (or auto from named CAD wheels), mass, motor cartridge and external reduction on the page. That creates an immediately driveable **provisional** robot with the CAD as a rigid visual shell and CAD wheel centres when identifiable; STEP does not encode joints or wiring, so moving mechanisms await a mated assembly. For Onshape, upload your robot-code folder, a controls JSON, or enter motor ports and buttons directly on the page, then enter read-only API keys in Studio; keys stay in memory. That route uses mates and code to build moving mechanisms and reports uncertain decisions. If mechanism mapping fails after CAD fetch, Studio still offers a separately labeled rigid quick-drive fallback. See [Robot Studio](docs/ROBOT_STUDIO.md) for the exact capabilities and limits.

## Import and share a different robot

A mated Onshape assembly can supply the rigid groups, moving joints, limits and gear relations. The importer reads a local PROS/VEXcode project for motor ports and Controller bindings, then builds and checks a driveable profile. This import step only **reads** team code. For custom frameworks, provide the same ports and bindings in a small `--controls-file` JSON. After review, `./sim check-robot ROBOT_DIR --program PROJECT` runs a simulation-only acceptance check of the imported robot and the original `autonomous()` and `opcontrol()` where the supported PROS/VEXcode facade covers that project's calls. See [team-code runtime](docs/TEAM_CODE_RUNTIME.md) for limitations and [native adapters](docs/CUSTOM_AUTONOMOUS_CODE.md) for unsupported libraries.

```sh
./sim import robots/myteam --url "ONSHAPE_ASSEMBLY_LINK" --program-root ~/robot-code
./sim check-robot robots/myteam --program ~/robot-code
./sim drive robots/myteam
./sim bundle robots/myteam
./sim install robots/myteam.vexrobot.zip robots/teammate-copy
```

The bundle is a portable zip with the profile and required render assets; private CAD and code are excluded unless `--include-source` is requested. An unchanged live workspace requires one API call to confirm its revision; a complete cached version or microversion can be reused offline with zero calls. The synthetic end-to-end fixture uses nine calls for a first fetch, but real assemblies and export polling vary. Set a hard call cap with `--max-calls`. See [Onshape import](docs/ONSHAPE_IMPORT.md) for API-key setup, CAD mate requirements, measured versus estimated values, the source-code fallback and bundle details. This import path is tested on synthetic mated assemblies; the team's next live Onshape assembly has not yet been validated.

The balanced setting keeps the complete active CAD pack, contact shadows and two-sample edge smoothing, reduces the scene raster in large windows, and leaves planar reflections off. The HUD remains at native resolution; F5 restores native scene resolution; F3 cycles fast lighting, studio shadows and reflections. F1 opens three compact controls pages; Tab moves between drive, pickup/loading and view/session help. A neutral gray studio background and outer floor are cosmetic and non-colliding, matching the reference recording’s uncluttered field presentation. Physics runs at 500 Hz with 100 Hz control, while normal display pacing targets 60 FPS. The default response mode steps before preparing the displayed scene; F6 or `--overlap-render` trades one pre-step frame of state age for render/physics overlap. Benchmark results are host dependent.

Balanced mode now renders its shadows with a 1024-pixel map; `./sim hq` retains the original 2048-pixel map. On the same offscreen 1516X route, balanced shadowed frames measured 35.45–35.59 ms versus 38.09–38.27 ms with the larger map. This is a modest rendering improvement; the mapped CAD, physical contacts and control rate are unchanged. Close-up shadow sharpness can still favor the high-quality mode.

For a slower Mac, `./sim fast` starts with shadows off, the same mode reached by pressing F3 while driving. In two offscreen 1516X runs per setting on this Mac, the median frame time fell from 38.13 ms with studio shadows to 14.11 ms with fast lighting; the scene still submitted all 832 visual geoms. This is a graphics tradeoff, not a change to robot physics or a measured Controller-to-screen delay. The normal launch retains shadows.

## Controls

| Keyboard | Action |
| --- | --- |
| W/S, D/A, Q/E | Forward/reverse, strafe, turn |
| I/K | Lift up/down; hold height when released |
| J, L, J+L | Wrist parallel, perpendicular, +10° match-loading pose |
| G/H | Intake/eject floor and claw; chained rear Toggle wheels also spin |
| O / T | Cycle Follow → Driver → Overhead → Orbit / jump to field-side Driver view |
| F, C, mouse | Recenter follow, field orbit, drag/scroll to look/zoom |
| F1, Tab | Open controls; switch robot and field/camera pages |
| F2–F6, V | Input, lighting, telemetry, scene resolution, response mode, collision proxies |
| P/Space, N, R, B | Pause/resume, paused step, reset, brake/coast |
| 1–4, 5–8 | Insert finite Match Loads; raise/lower Loaders (Skills uses red 1–2) |
| M, comma | Choose Pin/Cup; flip next load |
| Up / Left / Right | Insert at nearest eligible Loader / raise or lower it / select Pin or Cup |
| Down | Switch claw-front / intake-front driving |

1516X automatically detects a real **V5 Controller connected directly to the Mac by micro USB**. Turn the Controller on and run `./sim`; the HUD shows **V5 USB connected**. No Brain or firmware upload is needed. Use `./sim controller` for an input-only connection check. Held keyboard input takes priority; F2 selects keyboard-only or automatic input.

Controller controls are R1/R2 lift, L1 parallel wrist, L2 perpendicular, L1+L2 +10° match-loading, Y/B both intakes, left stick translation and right X rotation. X toggles brake/coast; A recenters the camera. All twelve physical buttons and the left-forward/right-right stick directions were verified with a connected V5 Controller on this Mac. See [Controller setup](docs/V5_CONTROLLER.md) for troubleshooting and the optional Brain serial bridge. Compatible GLFW gamepads remain supported.

## Robot and field behavior

The fixed rail pair stays on the chassis; the middle pair and final pair extend together, and the complete four-flexwheel claw rides on the final pair. The final travel is provisionally 640 mm, with channel engagement checked throughout. Upper and lower claw shafts counterrotate. The rear floor intake is separate; its motor also drives the large rear Toggle wheels through a provisional +1:1 coupling.

The floor intake may spin in any pose, but transferring an end-first Pin to the claw requires the lift fully down and the wrist perpendicular. The claw accepts one Pin, one Cup, or a nested Pin/Cup. Every field Pin and Cup remains an independent free body; the claw's bounded two-slot retention carries a captured nested pair together and B physically releases both. This approximates rubber deformation rather than reproducing it.

The head-to-head field contains nine separate Goals, four articulated Loaders, four rotary Toggles and 115 Pin/Cup bodies including finite reserves. `./sim skills` applies the version 2.0 RSC4 setup with empty starting Goals and 14 Match Loads, for 82 bodies total. Open Cup ends and Goal sockets use compound colliders. The D-pad (or keyboard arrows) operates the nearest eligible Loader: Up adds a piece, Left changes chute height, Right switches Pin/Cup, and Down retains drive-front switching. A dedicated HUD card shows its number, alliance, stock and height; Skills targets red Loaders only. A Loader refuses new insertion while its chute or bottom opening is occupied and reports success, blockage or depleted stock in the HUD. Field dimensions and locations come from [VEX Override drawings](docs/OVERRIDE_IMPLEMENTATION.md).

The 60-second Skills timer, RSC4 inventory and red-Loader access are implemented. Placement counts remain a practice diagnostic; official scoring, match phases and robot Preloads remain in the [roadmap](ROADMAP.md). While carrying, the robot card shows `CENTER`, `RAISE`, or green `READY`; ready requires the tested 25 mm horizontal tolerance and physical clearance above the Goal lip. A floor Cup retained above the horizontal claw plate instead shows `CUP BLOCKED BY CLAW`, because its rim cannot fall through the plate opening. Run `./sim score-route` for a scripted acceptance route that physically places an untouched Skills Pin on an empty Goal; this is a repeatable test, not a driver assist. The bot configuration UI and direct PROS/VEXcode runtime compatibility are future work; editable JSON, a built-in routine editor, desktop plug-ins and headless CSV are available now.

## Build and verify

Install Xcode Command Line Tools and CMake 3.15+. `./sim` locates common macOS CMake installations. For a manual build:

```sh
./tools/bootstrap-macos.sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
(cd build && ctest --output-on-failure)
./build/vex-sim-headless robots/1516X/robot.json mechanics-cycle 8 /tmp/cycle.csv
```

Bootstrap pins checksum-verified MuJoCo 3.4.0, GLFW 3.4 and JSON 3.11.3 locally. See [dependencies](DEPENDENCIES.md). CMake 3.15 CTest must run inside `build`; running it at the repository root discovers no tests. A headless-only build uses `-DVEXSIM_BUILD_GUI=OFF`.

The import suite checks that every CAD mesh is attached to, and moves with, its declared MuJoCo body without requiring a desktop window. For five actual PNG/PPM pose captures on a Mac with a graphical session, run `VEXSIM_GUI_AUDIT=1 ./sim test -R import-end-to-end`. This optional pixel audit has a 120-second timeout so an unavailable macOS WindowServer cannot stall the whole suite.

Read the [realism blueprint](docs/REALISM_BLUEPRINT.md) for the target experience, gaps and acceptance criteria. For implementation details, read [driver setup](docs/DRIVER_SETUP.md), [profile reference](docs/ROBOT_CONFIG.md), [physics assumptions](docs/PHYSICS.md), [validation](docs/VALIDATION.md), [validation ledger](docs/VALIDATION_LEDGER.md) and [measurement protocol](docs/MEASUREMENT_PROTOCOL.md). Native tests establish model behavior; held-out real-robot measurements are required before claiming predictive accuracy.
