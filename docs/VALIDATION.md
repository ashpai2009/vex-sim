# V0 validation

Validated locally on Intel x86_64 macOS with Apple Clang 15.0.0, CMake 3.15.5, native MuJoCo 3.3.7 and GLFW 3.4. Apple Silicon is supported by the dependency framework/build design but was not available for local execution.

## Evidence

- Five CTest executables cover native MuJoCo gravity, configuration validation/error reporting, physics regressions, chase-camera geometry/smoothing, and visual asset import/containment.
- Configuration checks also cover centre-of-mass bounds, explicit chassis inertia (positivity, triangle inequality, mass/extent bound), collision proxies reaching below the wheel contact plane, proxy count/size limits and provisional-parameter naming.
- Physics regressions cover a rearward centre of mass loading the rear wheels, explicit yaw inertia slowing the turn response, one explicit collision proxy reproducing the default box exactly, and a stacked proxy still driving on its wheels with the wheels carrying the weight.
- Visual asset checks additionally verify that geometry bound to a wheel body rotates with its hinge while staying render-only.
- Drive mixing was found to scale a full single-axis command to cos(45) of supply voltage, capping the example X-drive at 1.30 m/s instead of 1.84 m/s. The mixer now normalises each axis by the best contribution any wheel can make, matching the inverse-kinematics matrix in the team's own HoloLib drivetrain code. A regression asserts full command uses over 95% of supply voltage, that chassis speed is sqrt(2) times wheel surface speed, and that steady speed exceeds 70% of the free-speed limit without passing it. The example profile reaches 1.419 m/s of a 1.505 m/s limit.
- Ground-truth telemetry was found to read `qpos[0]`, which stopped being the chassis once game pieces were added as free bodies. The chassis free joint is now resolved by name, and field tests cover a populated field.
- Driver-model checks cover drive curves (deadband, exponent, minimum output, invalid axes), the field-centric transform including magnitude preservation under rotation, and heading hold re-arming, correcting both directions, staying silent inside tolerance and staying silent when disabled.
- Mechanism checks cover a cascade lift holding its bottom stop, climbing at a large fraction of free speed, stopping at its travel limit, holding station without a command and returning on a down command; and a claw starting stowed, sweeping its full ninety degrees, and holding its angle against gravity.
- A claw sweeping below the floor was found to jam against it, silently carrying part of the robot's weight and corrupting mechanism forces. Profiles that let the claw reach below the floor at its lowest angle are now rejected.
- Field checks cover game pieces settling upright as free bodies, a pin being knocked over or pushed by a robot, intake capture inside the claw's reach, a held piece riding up with the lift and not being scored while carried, release on reverse, zone scoring by alliance, and validation refusals for undefined piece types, impossible dimensions, implausible mass, zero-length toggle axes and mismatched field size.
- An end-to-end gameplay cycle was run headless: approach with the intake running, capture at 1.2 s, lift to 0.5 m while carrying, rotate the claw from -90 to 0 degrees, release, and the piece settles into a scoring zone.
- Offline body-mapping and profile-generation suites run on a plain python3 interpreter: axle recovery from oblique placements, quadrant roles and drive angles, forward-axis rotation, refusal of degenerate/cambered/stepped/mismatched layouts, gear-mesh evidence, ground-contact reporting, cartridge and proxy handling, per-body mesh binding and stale-input refusals.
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
