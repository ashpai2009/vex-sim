# Running your own autonomous C++ code

The simulator has two autonomous paths. The built-in routine editor writes a
portable JSON sequence. A desktop plug-in runs C++ control code that you compile
for macOS. A limited [PROS source path](PROS_COMPATIBILITY.md) now compiles
original `autonomous()` code for supported virtual devices. Both paths send commands to the same simulated drivetrain, motors,
mechanisms and game objects; neither moves the robot by teleporting it.

## Start from a GitHub robot project

```sh
./sim code-audit https://github.com/OWNER/ROBOT robots/local/my-code-audit
```

You can also paste the public repository URL into **Bring your robot code** in Robot Studio.
This pins a public repository to the HEAD commit it read, copies a bounded source
snapshot and writes `CODE_AUDIT.md` plus an **unreviewed**
`controls-proposal.json`. You can give a local project folder in place of the
URL, including a private repository you already cloned. The audit finds candidate
motor ports, controller bindings, drivetrain declarations, library references and
`autonomous()` entry points. It does not compile or run any imported code.
Review the proposal against your CAD profile. For a PROS project, try the
original source with `./sim pros-run --headless PROFILE AUDIT_DIR/source` as
described in [PROS compatibility](PROS_COMPATIBILITY.md). For a VEXcode project, try `./sim vex-run --headless PROFILE AUDIT_DIR/source`
with the current [VEXcode subset](VEXCODE_COMPATIBILITY.md). For code outside
either subset, adapt portable control logic to the plug-in interface below. The sample adapter is a small, working starting point. The PROS subset does not yet cover HoloLib, LemLib or EZ in full; the VEXcode
subset does not yet run JAR or RW default projects end to end.

## Edit an autonomous routine in the repository

`routines/native-auton-starter.cpp` is a working C++ source file that you can copy
into a robot package and edit. It receives simulated sensor state each control tick
and returns motor commands. No simulator internals need editing. Run your file with:

```sh
./sim code-run --headless robots/example/robot.json routines/native-auton-starter.cpp
./sim code-run robots/example/robot.json routines/native-auton-starter.cpp
```

The first command compiles and checks the route without graphics; the second opens
the normal Auton Simulator start picker. Substitute your imported robot profile and
adapter path. Add your own portable `.cpp` sources and `-I` include paths after the
adapter filename. Building and running native code is an explicit action; the GitHub
audit itself never executes downloaded sources. The starter demonstrates the API,
not real PROS/LemLib runtime compatibility.

## Try the plug-in path

From this repository on a Mac with the simulator dependencies installed:

```sh
./sim build
./tools/build-auton-plugin.sh build/my-auton.dylib tests/fixtures/sample_auton_plugin.cpp
./sim auton-plugin robots/example/robot.json build/my-auton.dylib 5
./sim example --auton-plugin=build/my-auton.dylib
```

The headless run prints the final pose and fails if the code exceeds its time
limit. The graphical run opens the normal start picker: select **Auton Simulator**,
choose a quadrant, a wall contact point, and heading, then start the code. `Y`
starts or stops the plug-in after entering the field. `F7` still opens the built-in
routine editor; running an edited routine switches to that routine for the session.

The sample adapter calls a separate C++ control class in
[`tests/fixtures/sample_drive_library.hpp`](../tests/fixtures/sample_drive_library.hpp).
It is compiled and exercised against actual simulator physics in the
`external-auton` and `auton-plugin-headless` tests. Replace that class with the
desktop-compilable parts of your own robot library.

## Connect a team library

Write a small adapter that includes
[`include/vexsim/auton_plugin.h`](../include/vexsim/auton_plugin.h) and exports
`vexsim_auton_abi`, `vexsim_auton_reset`, and `vexsim_auton_step` as C functions.
The sample adapter is a working starting point. Build it with your own source and
include paths:

```sh
./tools/build-auton-plugin.sh build/team-auton.dylib \
  path/to/adapter.cpp path/to/team/controller.cpp -Ipath/to/team/include
./sim drive robots/YOUR_ROBOT --auton-plugin=build/team-auton.dylib
```

The profile must already describe that robot's drivetrain, gear ratios, motor
assignments and moving CAD bodies. A plug-in cannot infer those from a C++
repository. Import a mated Onshape assembly first if necessary, then review its
robot profile and motor map. The plug-in sees simulated IMU, wheel encoders,
odometry, lift/claw state, imported joint state and debugging ground truth.
It returns normalized `forward`, `strafe` and `turn` effort, or direct effort for
each configured wheel when the team's motion controller already does the wheel
mixing. It can also request built-in mechanism effort, named imported-body
actions, or a Match Load. Named actions must
match the robot profile; pose targets must stay within its measured joint travel.
The host rejects non-finite or out-of-range commands before applying them.

With direct wheel outputs, `wheel_stop` sets each wheel motor's zero-voltage
behavior: 0 keeps the simulator's brake toggle, 1 coasts, 2 brakes. A hold is a
position loop that your plug-in closes through `wheel_effort`.

The sensor frame also lists every profile motor's own encoder in `motors`
(cartridge-output degrees and RPM, positive for a positive command before the
profile's reversal; `mapped` is 0 when nothing measurable is driven).

The C interface is versioned (ABI 4 added `wheel_stop` and `motors`). Rebuild your plug-in after an ABI change; a library
with the wrong version is rejected at load time. The simulator owns time and calls
your adapter repeatedly with `dt_s`; avoid wall-clock sleeps in `step` because
they stall the render/control loop. Load only code you trust: a native plug-in
executes in the simulator process with your user permissions.

## Existing VEX libraries

LemLib is built around PROS devices and calls such as `Chassis::moveToPoint`.
RW-Template and JAR-Template target VEXcode/V5 projects. Their competition
programs do not compile as macOS plug-ins unchanged because the robot SDK,
devices, competition lifecycle and task scheduling are absent from this host
interface. Keep your original V5 project as the robot source of truth. For now,
compile the portable motion/controller classes and write an adapter from this
header to their sensor and motor calls. The first limited PROS and VEXcode compatibility layers are described in
[PROS_COMPATIBILITY.md](PROS_COMPATIBILITY.md) and
[VEXCODE_COMPATIBILITY.md](VEXCODE_COMPATIBILITY.md).
The plug-in interface is a real code execution path, but it is not a claim that
arbitrary LemLib, RW-Template or JAR-Template repositories already run without
adaptation.

References: [LemLib chassis API](https://lemlib.readthedocs.io/en/stable/api/chassis.html),
[RW-Template source](https://github.com/richardbwang/RW-Template),
[JAR-Template source](https://github.com/JacksonAreaRobotics/JAR-Template).
