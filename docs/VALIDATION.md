# V0 validation

Validated locally on Intel x86_64 macOS with Apple Clang 15.0.0, CMake 3.15.5, native MuJoCo 3.3.7 and GLFW 3.4. Apple Silicon is supported by the dependency framework/build design but was not available for local execution.

## Evidence

- Five CTest executables cover native MuJoCo gravity, configuration validation/error reporting, physics regressions, chase-camera geometry/smoothing, and visual asset import/containment.
- Camera checks inspect public MuJoCo scene camera coordinates to verify a low view behind the robot, rotated heading follow, shortest-path yaw wrapping, fixed-target smoothing equivalence at 60/144 Hz, mouse orbit/recenter and zoom bounds.
- Visual-asset checks load OBJ and binary STL fixtures, verify body binding and zero collision masks, compare imported/non-imported physics trajectories, reject path traversal/absolute paths/escaping symlinks/bad scale/color/body/type, and identify malformed source meshes.
- Updated desktop smoke render was inspected after detailed chassis/wheels, foam/perimeter/room, and material-mesh batching. A final sample showed 60 FPS at a 2400×1600 framebuffer on this host. This is a short sample, not a sustained performance guarantee.
- Physics regressions cover motor back EMF/reduction, wheel command signs/saturation, gravity/resting weight support, forward/strafe/turn symmetry, body/world transform, no airborne horizontal COM acceleration, traction saturation/slip, mass response, coast versus brake, perimeter collision, deterministic reset and timestep convergence.
- Desktop `--smoke` opened a native window, rendered actual force-driven motion, checked pause/step/reset and saved its own framebuffer. Framebuffer inspection confirmed the floor/perimeter, four visible wheels, pose and wheel telemetry. Actual human keyboard/gamepad practice has not been validated; gamepad support is not implemented.
- A 60-second simulated idle run remained at rest with horizontal speed below 1e-15 m/s and no MuJoCo warnings.

## Example-profile regression measurements

These are simulated results, **not measured robot accuracy**. Each driving test settles for 0.25 seconds first.

| Test | Outcome |
| --- | --- |
| Forward 0.6 for 1 s | +Y 0.44094 m; negligible X/yaw |
| Strafe 0.6 for 1 s | +X 0.44094 m; negligible Y/yaw |
| Turn 0.4 for 1 s | +1.71394 rad yaw; negligible translation |
| Coast / brake, first 0.5 s after releasing 0.6 forward | 0.21843 / 0.08731 m travel |
| Combined forward/strafe/turn, dt 2 ms vs 1 ms | 0.370 mm position difference, 0.000458 rad heading difference |
| Same comparison, dt 1 ms vs 0.5 ms | 0.185 mm position difference, 0.000229 rad heading difference |
| 2-second headless forward run | Approximately 43× realtime on this host in one sample |
| 60-second headless idle run | Approximately 58× realtime on this host in one sample |

Timing depends on host load; these are samples, not benchmark guarantees. Smaller-dt tests currently use one combined maneuver on the example profile, so they are not universal accuracy proofs. Contact loads lag one tick, wheel support is spherical, motor law omits V5 firmware and chassis COM/inertia are provisional. See [PHYSICS.md](PHYSICS.md) and [CALIBRATION.md](CALIBRATION.md).

## Next accuracy gate

Create an actual robot profile, collect acceleration/steady-speed/stopping/turn/strafe runs, fit parameters and validate held-out runs. Do not claim transferable autonomous accuracy until those comparisons pass agreed tolerances. V0 has an empty development field, not the official Override structures or dynamic game objects.
