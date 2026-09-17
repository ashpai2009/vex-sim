# Architecture

## Boundaries and dependencies

`vexsim_core` is a C++20 library with configuration, drivetrain math, native MuJoCo physics, device state, and telemetry. It never depends on GLFW or PROS. `vex-sim` owns window/input/rendering and calls the core. `vex-sim-headless` executes deterministic command sequences and exports CSV. Tests exercise the same core as the desktop app.

Prefer official precompiled MuJoCo over building its entire tool ecosystem; use a pinned GLFW source release and a pinned header-only JSON parser. Dependencies live in ignored build/dependency directories. No Python runtime, GUI framework, engine-wide service locator, or hidden global robot state.

## Data flow

Validated versioned JSON profile → generated MJCF → MuJoCo model/data → motor voltage commands → wheel torques/contact forces → fixed physics integration → ground-truth and wheel telemetry → renderer/CSV.

The robot profile owns dimensions, total mass, wheel mass/inertia, motor parameters, external reduction, friction/slip parameters, solver settings, supply, starting pose, and driver bindings. The first profile is an explicitly provisional four-wheel X-drive, not the user's robot.

## Clock

Integer physics ticks at 500 Hz; sample controls every five ticks (100 Hz). Real-time app uses a wall-clock accumulator; render rate never changes physics dt. Cap catch-up work and report lag; never silently change dt to catch up. Paused single-step executes one physics tick. Reset clears MuJoCo, wheel telemetry, latched motor commands, and clock state. Physically held keys are sampled again after reset. Headless runs use integer ticks without wall-clock sleeps.

## Devices and future compatibility

Wheel joints provide encoder position/velocity. Ground-truth orientation is kept separate from future IMU/odometry estimates. Add simulated motor/sensor interfaces to the core as needed; a separate PROS facade maps API units and timing to those interfaces. Physics knows nothing about `pros::Motor` or LemLib. Native app input supplies normalized commands through a small command value object.

## Assumptions

No existing files were present. macOS/Intel is the available validation host. V0 intentionally excludes CAD, mechanisms, official game objects, sensors beyond wheel telemetry, and PROS. Official CAD stays in ignored local directories. All future robot types share explicit wheel positions and drive directions rather than special engine dimensions.
