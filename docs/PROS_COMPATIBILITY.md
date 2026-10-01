# Run PROS autonomous source on a virtual robot

`./sim pros-run --headless robots/YOUR_ROBOT/robot.json path/to/your/PROS-project`
compiles the original PROS project source for macOS and calls its
`initialize()` and `autonomous()` functions. Omit `--headless` for the simulator
window. A project folder must contain `project.pros`; the builder gathers C++ sources
under `src/` and `lib/` plus headers under `include/` and nested library
include folders. Bundled ARM PROS SDK headers are replaced only in a temporary
copy, leaving the team repository intact. You can instead pass
individual `.cpp` files and `-I/path/to/include` flags. For a public GitHub repository, first run `./sim code-audit GITHUB_URL DIR`
and pass `DIR/source` as the project folder. The audit pins a commit and saves
the source; build and run is a separate, explicit action. Private teams can
pass a local checkout. The simulator profile must map each used smart motor port to its
wheel or mechanism and give the IMU's port under `sensors.imu`.

This is an **early, limited PROS autonomous path**, not general PROS
compatibility. Implemented calls: `pros::Motor` open-loop move/voltage, wheel
position and velocity, tare; `pros::Imu` heading/rotation;
`pros::millis()` and `pros::delay()`. A neutral master Controller is present for
code shared between modes, but virtual driver input and `opcontrol()` are not
implemented. Unsupported APIs fail at compilation or throw an explicit runtime
error. In particular brake mode, motor groups, tasks, pneumatics, rotation
sensors, GPS, and LCD are pending. A program must yield using `pros::delay()`;
one that does not yield for two seconds is stopped. Team code runs in a child
process, so a crash or hang does not freeze the simulator. Only build and run
code you trust, because this executes native C++ on your Mac.

The run path does not parse or translate autonomous algorithms. Source builds
against a small host compatibility header; motor output is sent through the
same simulator wheel and mechanism physics as manual driving, and simulated
sensor frames return to the team's code. Its current coverage is proven by the
small fixture in `tests/fixtures/pros_basic.cpp`. It does **not** yet run HoloLib,
LemLib, EZ-Template, JAR-Template or RW-Template without adapting/expanding
their SDK calls. LemLib and EZ use PROS, while JAR and RW use the separate, currently
limited [VEXcode facade](VEXCODE_COMPATIBILITY.md). The long-term contract and acceptance criteria are in
[TEAM_CODE_RUNTIME.md](TEAM_CODE_RUNTIME.md).

## 1516X HoloLib compatibility audit

The public HoloLib snapshot at revision `d553e7a606591b7014afae6d09c96f6e7bad61ef`
was checked against this facade. Its original `autonomous()` is not runnable yet:
it uses Distance sensors, PROS tasks and mutexes, LCD calls, ADI digital outputs,
and motor velocity/brake/encoder APIs outside this first subset. The snapshot's
`src/main.cpp` also declares a rear-right drive port of `-17`, while the
tracked 1516X simulator profile assigns that wheel to port `19`; confirm the
current robot wiring before using this program as a simulation reference.
The compile failure is reported rather than substituting a scripted route.
