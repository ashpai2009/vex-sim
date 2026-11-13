# VEXcode desktop compatibility

`./sim vex-run --headless robots/YOUR_ROBOT/robot.json path/to/VEXcode-project`
compiles original VEXcode C++ source from a `.v5code` project for macOS and
calls its `autonomous()` entry point against virtual motors and IMU. Omit
`--headless` for the simulator window. Use `./sim code-audit GITHUB_URL DIR`
first to pin a public repository, then pass `DIR/source` as the project folder.
Source is compiled in a temporary copy; bundled V5 SDK headers are replaced
there without editing the team repository. Compilation is an explicit action.

This is an **early, limited VEXcode path**. Supported: `motor` and
`motor_group` spin in volts (open loop) or as a velocity in percent/rpm/dps (a
velocity target, closed loop on the simulated encoder, since 2026-11-11; it was open
loop before; a zero target stops in the motor's stopping mode), `digital_out` `set`
and `pneumatics` `open`/`close` on a 3-wire port that a profile piston states as
`adi_port` (2026-11-11), `stop`/`setStopping` with coast,
brake or hold on wheel motors ([stop modes](PROS_COMPATIBILITY.md#motor-stop-modes)),
wheel position/velocity, inertial
heading/rotation, `wait`, simulated `Brain.timer`, and the `autonomous()`
competition entry. A small
original-source fixture proves a 0.5 s route and repeatable sensor feedback.
Unsupported calls fail at compilation or with an explicit runtime error.
Distance/optical/rotation sensors, threads, mechanism brake/hold are pending; a
digital output on a port no piston claims refuses. The runner calls `pre_auton()` after initialization
and before either competition period when a project defines it; the small
VEXcode fixture checks that ordering. The public JAR
Template currently declares empty drive motor groups; its source must be
configured before it can drive any robot. RW Template's default autonomous
uses threads and sensors beyond this subset. **Neither complete template has
passed an original-source route yet.** For now, their portable motion logic
can still use the [native adapter path](CUSTOM_AUTONOMOUS_CODE.md).

The VEXcode and PROS facades share one virtual device/physics bridge but have
separate SDK headers. Their profiles still need reviewed port assignments,
wheel geometry, cartridges and CAD joints. See the runtime
[acceptance plan](TEAM_CODE_RUNTIME.md) and [PROS coverage](PROS_COMPATIBILITY.md).

## Public template audit

The original JAR-Template source at
[`0e8c9ce`](https://github.com/JacksonAreaRobotics/JAR-Template/commit/0e8c9ce388fe9fd6bb40ea05c36d9eb71ea2df88)
and RW-Template source at
[`1110923`](https://github.com/richardbwang/RW-Template/commit/11109230b35b1dadb4fac59a8710bbe38b2412ef)
both compile for macOS against this facade without changing those snapshots.
That checks the C++ API surface, not autonomous behavior. JAR's public project
has empty drive motor groups and placeholder ports; it cannot move until a
team configures them and supplies a matching robot profile. RW's default
`redGoalRush()` calls background threads, distance and optical sensors, and
digital outputs that this facade explicitly rejects. Neither template's
default autonomous has passed a physics route.

A locally configured RW copy (`exampleAuton`: drive 60 in, six turns, drive
back) first ran with every move timing out and heading unchanged. There were
three causes, none of them in RW's code: (1) the ad hoc profile starts the
robot at (0, 0), on top of the field's centre goal, which pins it; (2) it copied
RW's drive `reversed` flags into the profile, so wheels on each side fought;
(3) the support spheres of the middle wheels rubbed the cascade lift stage
rails, which `src/model.cpp` now excludes (regression in `tests/tank_tests.cpp`).
With the reversal cleared and no field (open floor, as for PID tuning), every
move settles before its limit, deterministically (2026-10-01; times are
simulated): driveTo(60) 59.7 in in 1.91 s; turns to 89.7, 134.7, 150.9, 160.1,
164.7 and 0.0 deg in 1.69, 1.01, 0.47, 0.31, 0.26 and 1.89 s; driveTo(-60)
-59.5 in in 2.16 s. Ground truth disagrees with the encoders: the
out-and-back ends 0.23 m from its start, and turns scrub about 4 in of encoder
travel. RW's own `x_pos`/`y_pos` stayed 0 in that run because the runner did
not yet call `pre_auton`. That lifecycle step is now implemented, but the
configured RW route has not been rerun with it. The profile is still mostly
1516X data (8 kg guessed mass, lift/claw/rollers, collision boxes, a 0.28 m
track vs RW's `distance_between_wheels` 12.3 in), so this is **not** a
calibrated or passing route.
`./sim vex-run` also stops after 15 s, shorter than this routine's 18 s worst
case, so use `vex-sim-headless ... auton-plugin ... LIMIT_S` for longer runs. The next acceptance test is a
configured JAR or RW project with a matching robot profile, using original
motion code and simulated sensor feedback.
