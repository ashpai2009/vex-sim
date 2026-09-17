# Driving 1516X on Override

Double-click `run-1516X.command` to build and launch the current version. It also locates this Mac's existing CMake installation. Or use the commands below.

Run the current driveable CAD profile, rather than `robots/example/robot.json` or a static preview:

```sh
cd /Users/ashmit/Documents/code/Projects/vex-sim
./tools/bootstrap-macos.sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
./build/vex-sim robots/1516X/robot.json
```

Close an older simulator window before trying the rebuilt version. Click the new window; its title contains `1516X — Override practice`. Keyboard control is the profile default. A held keyboard axis takes priority over a connected gamepad, so an idle controller cannot swallow driving keys. F2 switches keyboard-only / gamepad detection. The overlay reports focus, command values, pause state, and backlog. P resumes a paused simulation. Static CAD previews intentionally cannot drive.

| Keys | Action |
| --- | --- |
| W / S | Forward / reverse |
| D / A | Strafe right / left |
| Q / E | Turn |
| I / K | Lift up / down |
| J / L | Wrist up / down; holds its angle when released |
| G / H | Floor and wrist Pin rollers intake / eject |
| T / Y | Rear Toggle rollers forward / reverse |
| 1 / 2 | Introduce a practice load through either red Loader |
| 3 / 4 | Introduce a practice load through either blue Loader |
| M / comma | Select Pin or Cup / flip the next load |
| 5–8 | Raise / lower the corresponding Loader |
| O | Cycle third-person chase → overhead → orbit → chase |
| F / C | Recenter chase / field orbit |
| P / N / R / B | Pause / step while paused / reset / brake or coast |
| F2 / V / Esc | Toggle input mode / collision proxies / quit |

The chase camera follows robot position and heading; drag to orbit and scroll to zoom. Loads have finite alliance stock, enter above the Loader, and fall under gravity. A blocked Loader mouth refuses another load. Reset restores stock, mechanism positions, Loader height, held-piece state, and the clock.

## Code-backed configuration

The current [robot program](https://github.com/Omk-Anand/hololib-omkar/blob/f02236e0a0f5424741f2f65c32065ef17ebd871a/src/main.cpp) was inspected at commit `f02236e0a0f5424741f2f65c32065ef17ebd871a`. Profile ports supersede the older setup notes:

| Mechanism | Port(s) | Cartridge |
| --- | --- | --- |
| Front-left / front-right drive | 11 / 12 | 600 RPM |
| Back-left / back-right drive | 20 / 17 | 600 RPM |
| Lift | 6 / reversed 7 | 600 RPM |
| Wrist rotation | reversed 9 | 200 RPM |
| Wrist gripper | 10 | 200 RPM |
| Floor intake | 8 | 600 RPM |
| IMU, recorded but not simulated | 18 | — |
| Rear Toggle rollers | Wiring needs team confirmation | Provisional 600 RPM |

The current program drives robot-centrically without heading correction. The profile matches that and the current joystick curves. It uses four blue drive motors with 2:1 external reduction, a 0.28-inch lift spool radius with direct gearing, and 12/60 wrist gearing. Code wrist positions are relative to boot/tare; the simulator's initial −40° world pose remains an alignment assumption. Keyboard and gamepad wrist controls jog continuously rather than implementing the exact L1/L2 preset sequence.

Edit `robots/1516X/robot.json` to change controls or physics and restart. The linked program defines intake port +8, applying negative voltage for intake while gripper +10 receives positive voltage. Motor reversal means electrical polarity on the real robot; simulated roller axes are defined mechanically. The rear Toggle rollers currently have independent T/Y controls because their wiring is not declared in the linked program. No smart-port assignment has been invented for them. AI Vision is commented out in the current program.

A GLFW-compatible USB gamepad can be enabled with F2 or `controls.device`. Sticks and button mappings live in the profile. A V5-controller serial bridge is still future work.

## Physics and scope

The chassis, wheels, lift, wrist and six rollers are physical bodies. Roller rotation comes from a torque–speed motor model and frictional contact; pressing the rear rollers against a Toggle rotates its bar. Cup openings and Goal sockets are hollow compound colliders. Pins and Cups can tip, fall, slide and contact one another. The grip helper captures Pins only, including while the lift moves; Cups may be bumped physically but are never captured.

Pin retention uses a capped spring/damper, not a measured flexwheel deformation model. Robot mass, COM, inertia, grip force, rubber friction, piece masses, absolute wrist calibration, and actual cascade travel still need measurements. Most lift/wrist structural CAD remains bound to the chassis; the six real flexwheel components and four drive wheels animate on their own bodies. Full moving mechanism CAD mapping remains open.

`--skills` provides a practice timer with generic zone counts. It does not implement the official Override Skills layout or official game scoring. See [Override implementation](OVERRIDE_IMPLEMENTATION.md) for field sources, verification, and remaining rules work.

Rendering defaults to balanced mode: full CAD geometry, normal-resolution framebuffer, no multisampling, shadows or reflections. F3 toggles shadows/reflections while running. Launch `./run-1516X.command --high-quality` for Retina resolution, 4× multisampling and effects. Physics timing and geometry are identical in both modes.

Physics and drawing overlap by default. Each frame copies the simulation into a separate render snapshot, starts one stepping task, draws only the snapshot, and joins that task before the next input, pause, reset or Loader action. The physical timestep stays 500 Hz and control stays 100 Hz; what changes is that the frame being drawn is the state from the start of the frame rather than the end. `--serial-physics` waits for stepping before drawing instead, keeping the same snapshot cost and the same one-frame latency, so a comparison between the two isolates the overlap itself.
