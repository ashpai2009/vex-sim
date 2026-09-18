# Development plan

Build a native, measurable VEX V5 simulator in small working slices. The supplied project brief is design input; the user's priority is realistic driving physics and frequent GitHub commits. Implemented model behavior is tested; predictive real-world accuracy requires measured calibration.

## Commit milestones

- [x] M0: inspect repository/toolchain, document architecture and physics plan.
- [x] M1: reproducible C++20/CMake build, native MuJoCo, validated versioned robot profile. Native gravity smoke test and profile tests pass on Intel macOS.
- [x] M2: headless free-body simulation, articulated wheel inertia, voltage-driven motors, contact-limited directional traction, CSV telemetry. Physics tests pass, including contact/friction, braking, airborne COM conservation, wall collisions, reset and timestep convergence.
- [x] M3: GLFW window, field/perimeter, keyboard input, camera, telemetry, pause/step/reset. Native window smoke test and framebuffer inspection passed.
- [x] M4: physics/configuration regression tests, timestep comparison, runtime verification, exact build instructions. See docs/VALIDATION.md for evidence and limits.

Commit and push after each completed subtask, including documentation, camera behavior, tests, asset loading, robot detail, field detail, and verification fixes. Keep each commit buildable and describe what was verified. Never commit build products, dependency binaries, private CAD, or generated local assets.

## Current visual-realism work

- [x] Record per-subtask commit policy and revised visual goals.
- [x] Default low third-person chase camera that follows robot position and heading, with mouse orbit/zoom and recenter.
- [x] Validate chase-camera behavior, including yaw wrap and render-rate independence.
- [x] Isolate model assembly from physics stepping; detailed render geometry will have no collision/mass effects.
- [x] Add a detailed generic metal-frame robot and visibly rotating omni-wheel rollers; render-only geoms retain the original physical bodies/inertias.
- [x] Improve field presentation: deterministic foam-grain surface, 36 tile seams, metal/acrylic perimeter, lighting and practice-room context; no guessed Override game structures.
- [x] Batch procedural chassis boxes into material meshes to reduce per-frame draw calls while retaining geometry and flat surface normals.
- [x] Load local chassis/wheel/field OBJ/STL visual meshes with validated paths, scale/alignment and explicit unchanged physics bodies.
- [x] Verify rendered third-person motion and document the remaining asset/calibration requirements in docs/VISUAL_REALISM.md.
- [x] Obtain user-provided 1516X STEP assembly; add offline named/color-preserving conversion and static visual preview tools with placement/unit regression tests.
- [x] Map the actual robot's chassis and four drive wheels to simulated bodies with a checked, reviewable manifest; derive wheel positions, axle axes and drive angles from the placements.
- [x] Generate a driving 1516X profile from that manifest with explicit cartridge/gearing/mass inputs, named provisional parameters, chassis centre-of-mass and inertia support, and box collision proxies above the wheel contact plane.
- [x] Split packed CAD batches per body so the imported wheels rotate with their hinges while staying render-only.
- [x] Add a cascade lift and a rotating claw with motor, gearing and gravity models, driven by the profile.
- [x] Add a field definition format with game pieces, structures, toggles and scoring zones, and driver skills against a clock.
- [x] Match the team's driver model: drive curves, field-centric control, heading hold and USB gamepad input.
- [x] Replace the placeholder field with published Override drawing geometry and starting positions, including hollow sockets, Loaders, rotary Toggles and finite practice loads.
- [x] Articulate eight CAD rollers: four wrist flexwheels, two separate rear floor sprockets and two large Toggle wheels; transmit loads through shaft/chain constraints.
- [x] Fix idle-gamepad keyboard interference and report focus/commands.
- [x] Map fixed/middle/final paired rails and the complete wrist/claw hardware to connected bodies; verify 776 component transforms, 101 engagement poses and native motor-driven render poses.
- [x] Implement confirmed L1/L2 three-state wrist and R1/R2 lift, shared Y/B intake/eject, floor interlocks and separate free-body Pin/Cup capacity.
- [x] Direct Controller→Mac USB HID input, automatic detection, live connection checker, all twelve hardware button mappings, timestamp watchdog and native tests. Verify physical reconnect and end-to-end latency on hardware.
- [x] Optional V5 Controller→Brain USB serial input, controller-only bridge firmware and watchdog tests; Brain/radio hardware verification remains open.
- [x] Refine paired rail /round aperture contacts, shaft-side Cup seat, narrow-tip tipping and hollow Cup inertia; check actual payload carrying and physical release.
- [x] Simplify HUD with paged controls /optional telemetry, continuous POV cycling and actual-CAD default launcher; measure repeated native timings.
- [ ] Tighten lower frame contact proxies and validate complete low/middle/high Goal placement and four-pair reach against the real robot.
- [ ] Build readable bot configuration/calibration UI and a bounded team-code/autonomous workspace.
- [ ] Implement official Override scoring and a separate Skills layout.
- [x] Add IMU, encoder and odometry telemetry; actual noise/drift/latency and the team's exact EKF remain uncalibrated.
- [ ] Calibrate the drivetrain against measured acceleration, speed, turning, coast and brake runs; confirm cartridge, gearing, motor count and mass with the team.
- [ ] Build and benchmark a richer material/rendering path if required to meet the user's ultra-realistic appearance target.

Ultra-realistic appearance requires real robot CAD, official Override field assets, and appropriate surface/lighting data. The current MuJoCo renderer provides conventional lit/shadowed OpenGL rendering, not a photorealistic PBR pipeline. Improvements in this pass must be called improvements, not a completed ultra-realistic digital twin. Actual physics realism requires measured profiles independently of visual detail.

## V0 acceptance

- Build natively on this Intel Mac; design for Apple Silicon.
- Launch a window, drive forward/strafe/turn using forces, hit a wall, reset, see live pose.
- Physics at 500 Hz; control at 100 Hz; render independent of physics.
- Demonstrate gravity/rest, symmetric commands, braking/coasting, traction saturation, airborne behavior, wall collision, deterministic reruns, and smaller-timestep convergence.
- Document provisional motor/traction values and limitations honestly.

## Later milestones

- [ ] V1: actual robot profile, gamepads/mappings, tank drivetrain, official local Override static geometry, input replay, measured drive calibration.
- [ ] V2: optional STEP conversion is implemented; remaining work is body-specific visual/collision assets, rigid-body/joint manifest and mechanisms.
- [ ] V3: autonomous runner, virtual sensors, perfect/noisy modes, seeded batch runs.
- [ ] V4: limited desktop PROS facade and competition lifecycle.
- [ ] V5: unmodified high-level LemLib proof using the facade.
- [ ] V6: automated parameter fitting and quantified transfer accuracy.
- [ ] V7: Override game objects, interaction physics, scoring/timers.

## Accuracy gates

Before calling a profile realistic, compare real/sim acceleration, steady speed, turn rate, strafe response, and stopping distance at several voltages. Separate fitting runs from validation runs. Report errors and measurement uncertainty; choose acceptable tolerances from actual practice needs. Until then, it is a physically motivated example, not a validated digital twin.
