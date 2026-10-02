# VEXcode desktop compatibility

`./sim vex-run --headless robots/YOUR_ROBOT/robot.json path/to/VEXcode-project`
compiles original VEXcode C++ source from a `.v5code` project for macOS and
calls its `autonomous()` entry point against virtual motors and IMU. Omit
`--headless` for the simulator window. Use `./sim code-audit GITHUB_URL DIR`
first to pin a public repository, then pass `DIR/source` as the project folder.
Source is compiled in a temporary copy; bundled V5 SDK headers are replaced
there without editing the team repository. Compilation is an explicit action.

This is an **early, limited VEXcode path**. Supported: open-loop `motor` and
`motor_group` spin in volts or percent, `stop`/`setStopping` with coast,
brake or hold on wheel motors ([stop modes](PROS_COMPATIBILITY.md#motor-stop-modes)),
wheel position/velocity, inertial
heading/rotation, `wait`, simulated `Brain.timer`, and the `autonomous()`
competition entry. A small
original-source fixture proves a 0.5 s route and repeatable sensor feedback.
Unsupported calls fail at compilation or with an explicit runtime error.
Digital outputs, distance/optical/rotation sensors, threads, mechanism brake/hold,
controller input and `pre_auton()` lifecycle are pending. The public JAR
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

A locally configured RW copy (`exampleAuton`, drive 60 in, six turns, drive
back) now runs through its own `driveTo`/`turnToAngle` PID and `stop(hold)`
calls to completion in 16.1 s. That is **not** a passing route: a per-move
trace shows every move ending at its time limit with heading unchanged. The ad
hoc 6-wheel tank validation profile it used reaches only 0.22 m/s after 0.6 s
at 7.8 V even with all wheels driven forward and no field, and its middle
wheels' encoders read backward while the robot advances. That profile has to
be fixed or replaced with a reviewed one before RW's motion code can be judged.
`./sim vex-run` also stops after 15 s, shorter than this routine's 18 s worst
case, so use `vex-sim-headless ... auton-plugin ... LIMIT_S` for longer runs. The next acceptance test is a
configured JAR or RW project with a matching robot profile, using original
motion code and simulated sensor feedback.
