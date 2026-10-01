# Run PROS autonomous source on a virtual robot

`./sim pros-run --headless robots/YOUR_ROBOT/robot.json path/to/your/src/main.cpp`
compiles the given original PROS C++ source for macOS and calls its
`initialize()` and `autonomous()` functions. Omit `--headless` for the simulator
window. Additional `.cpp` files and `-I/path/to/include` flags can follow the
first source. The simulator profile must map each used smart motor port to its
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
their SDK calls. LemLib and EZ use PROS, while JAR and RW need a separate VEXcode
facade. The long-term contract and acceptance criteria are in
[TEAM_CODE_RUNTIME.md](TEAM_CODE_RUNTIME.md).
