# VEXcode desktop compatibility

`./sim vex-run --headless robots/YOUR_ROBOT/robot.json path/to/VEXcode-project`
compiles original VEXcode C++ source from a `.v5code` project for macOS and
calls its `autonomous()` entry point against virtual motors and IMU. Omit
`--headless` for the simulator window. Use `./sim code-audit GITHUB_URL DIR`
first to pin a public repository, then pass `DIR/source` as the project folder.
Source is compiled in a temporary copy; bundled V5 SDK headers are replaced
there without editing the team repository. Compilation is an explicit action.

This is an **early, limited VEXcode path**. Supported: open-loop `motor` and
`motor_group` spin in volts or percent, wheel position/velocity, inertial
heading/rotation, `wait`, simulated `Brain.timer`, and the `autonomous()`
competition entry. A small
original-source fixture proves a 0.5 s route and repeatable sensor feedback.
Unsupported calls fail at compilation or with an explicit runtime error.
Digital outputs, distance/optical/rotation sensors, threads, dynamic brake/hold,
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
