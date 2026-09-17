# VEX V5 simulator

Native C++20/MuJoCo simulator under incremental development. See [ROADMAP.md](ROADMAP.md) for the plan and [docs/PHYSICS.md](docs/PHYSICS.md) for the realistic-drive model, assumptions and accuracy gates.

The example robot is provisional and is not yet a calibrated digital twin.

## macOS build

Install Xcode Command Line Tools (`xcode-select --install`) and CMake 3.15+ (`brew install cmake`). Then:

```sh
./tools/bootstrap-macos.sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
(cd build && ctest --output-on-failure)
```

Bootstrap downloads checksum-verified MuJoCo 3.4.0 universal2, GLFW 3.4 source and nlohmann/json 3.11.3 into `.deps/`. It does not install global packages. See [DEPENDENCIES.md](DEPENDENCIES.md). To omit the window, configure with `-DVEXSIM_BUILD_GUI=OFF`.

## Launch and controls

Double-click `run-1516X.command` in Finder, or run `./run-1516X.command` from the repository directory. It builds the latest version and always selects your CAD bot and Override field. Close an older window first.

To launch an already built executable:

```sh
./build/vex-sim robots/1516X/robot.json  # current CAD bot and Override field
./build/vex-sim robots/example/robot.json # generic example
```

| Keys | Action |
| --- | --- |
| W / S | Forward / reverse |
| D / A | Strafe right / left |
| Q / E | Counterclockwise / clockwise turn |
| P or Space | Pause / resume |
| N | One physics step while paused |
| R | Reset robot, wheels and simulation clock |
| B | Toggle electrical brake / coast |
| O / C | Cycle chase → overhead → orbit → chase / direct orbit |
| F | Third-person chase camera / recenter behind the robot |
| Left drag / right drag | Orbit / pan |
| Scroll or middle drag | Zoom |
| I / K, J / L, G / H | Lift up/down, claw out/down, intake/eject |
| T / Y | Rear Toggle rollers forward / reverse |
| 1–4, M, comma | Practice match loads, piece type, flip |
| 5–8 | Raise / lower Loaders |
| F2 | Switch keyboard-only / gamepad detection |
| V | Show collision proxies |
| Esc | Quit |

The 1516X profile defaults to keyboard input. F2 enables gamepad detection; held keyboard axes take priority. A USB gamepad can also be enabled in the profile, with sticks, buttons and drive curves set by the profile. A V5 controller plugged into a computer is a serial device rather than a gamepad, so it cannot drive the simulator yet; see [driver setup](docs/DRIVER_SETUP.md). Drive bindings and sensitivity come from the robot JSON; other keys are app controls. Focus the simulator window for keyboard input. Telemetry displays ground truth, wheel RPM/voltage/load, physics/control rates, FPS and pending simulation backlog. Positive heading is counterclockwise; +Y is forward at zero heading.

The default view follows behind the robot at a low third-person angle and follows its heading. Left-drag orbits around the robot, scrolling zooms, and F recenters behind it. C and O retain optional free/overhead debugging views. Camera smoothing uses elapsed render time and never changes physics. The optional `camera` object in the profile saves distance, elevation, target height, lookahead and smoothing time.

The desktop smoke run launches, moves, verifies pause/step/reset and exits automatically:

```sh
./build/vex-sim robots/example/robot.json --smoke
```

It writes the app's framebuffer to `/private/tmp/vex-sim-smoke.ppm`. It does not capture your desktop.

## Headless physics / telemetry

```sh
./build/vex-sim-headless robots/example/robot.json forward 2 /tmp/forward.csv
./build/vex-sim-headless robots/example/robot.json strafe 2
./build/vex-sim-headless robots/example/robot.json turn 2
./build/vex-sim-headless robots/example/robot.json brake 2 /tmp/brake.csv
./build/vex-sim-headless robots/example/robot.json coast 2 /tmp/coast.csv
```

Headless runs settle for 0.25 s; coast/brake modes disconnect commands at t=1 s. CSV records ground truth and per-wheel voltage, encoder angle/speed, torque, normal load, force and slip at 100 Hz. Determinism is tested on the same build/platform; cross-platform bit identity is not promised.

See [current Override implementation](docs/OVERRIDE_IMPLEMENTATION.md) for drawing sources, physics and limitations. Private CAD meshes must be present locally to launch the 1516X profile.

## Game field, mechanisms and skills

A profile can load a field definition with game pieces, structures, hinged toggles and scoring zones, and can describe a cascade lift and a rotating claw that intakes, carries and releases pieces. Pieces are free rigid bodies: they tip, roll and stack from contact alone. `--skills` runs driver skills against a clock with a live score. Every field element records whether its dimensions are confirmed against official drawings, and unconfirmed ones are listed at startup. See [field definitions](docs/FIELD.md) and [driver setup](docs/DRIVER_SETUP.md).

## Physics accuracy and next milestone

The current model includes six-degree rigid-body motion, articulated wheel inertia, voltage/torque/speed response, gearing, contact-derived traction limits, slip, roller resistance and coast/brake behavior. All physical material/motor values in the example are provisional. It does not yet reproduce V5 firmware, arbitrary COM/inertia, mechanisms, sensors, gamepads, PROS or official Override structures/game pieces. Local OBJ/binary STL visual meshes are supported. This is a working driving slice, not a measured digital twin.

## Visual detail and CAD

The example now uses a detailed open-frame robot with electronics/cables, rotating roller-style omni wheels, a textured foam field, metal/acrylic perimeter and a lit practice room. Collision proxies remain simple and independent from those visuals. V reveals the physical proxies.

To use actual exported robot/field geometry, add `visual_meshes` to the profile. Keep files beneath its directory, such as `robots/user/local-assets/`; OBJ and binary STL are supported with explicit scale/alignment/colors. Optional offline STEP conversion preserves assembly placements, component names and colors; static CAD preview profiles disable provisional physics until a body mapping is verified. Read [CAD import instructions](docs/CAD_IMPORT.md). This does not infer mechanism joints or physical properties from CAD.

Imported CAD can be mapped onto simulated bodies. `tools/map-assembly.py` proposes a checked chassis/wheel manifest from a converted assembly, `tools/pack-cad-meshes.py --bodies` splits the packed meshes per body so the wheels rotate, and `tools/make-robot-profile.py` builds a driving profile from that manifest plus explicit cartridge, gearing and mass inputs it cannot read from CAD. Unmeasured values are named in the profile and shown in the overlay. Read [body mapping](docs/BODY_MAPPING.md).

The generic model is more detailed, but **ultra-realistic appearance is still an open goal**. It needs actual robot/field geometry, better material data and an appropriate rendering path; accurate motion separately needs real-robot calibration. See [visual realism target](docs/VISUAL_REALISM.md). Commit/push after every completed subtask is now the project working policy.

See [configuration reference](docs/ROBOT_CONFIG.md), [physics assumptions](docs/PHYSICS.md), [validation results](docs/VALIDATION.md) and [calibration plan](docs/CALIBRATION.md). Next: enter real robot dimensions/mass/gearing and compare acceleration, stopping, turning and strafing against measured runs.

On the validation host, CMake was already installed but not on PATH. It can be used without reinstalling:

```sh
export PATH="/usr/local/Cellar/cmake/3.15.5/bin:$PATH"
```

The documented build is tested with Apple Clang 15 on Intel. The universal MuJoCo framework also includes Apple Silicon, but that architecture has not been executed locally. Keep the repository `.deps/` directory in place: V0 uses a local build rpath rather than a packaged/distributable app bundle.

The native renderer defaults to balanced mode while preserving all CAD components. F3 toggles shadows/reflections; `./run-1516X.command --high-quality` enables Retina resolution, 4× multisampling and effects. Stepping overlaps drawing: each frame renders a snapshot while one physics task runs, and joins it before any input, pause, reset or Loader action. `--serial-physics` steps before drawing for comparison. Smoke runs print physics/render/swap/copy timings.
