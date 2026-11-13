# Run a team's own V5 program in the simulator

## The experience we are building

A team imports its CAD and gives Robot Studio a GitHub repository URL (or a local
checkout). Studio pins a commit, inspects the build and hardware declarations,
asks the team to confirm uncertain ports, wheel geometry, gear ratios, sensors
and mechanism joints, then builds a **desktop simulation target** from the team's
source. In the simulator the team selects Driver Practice or an autonomous entry,
chooses the legal start pose and runs its normal code. The team edits that source,
rebuilds the simulation target and tries again. It never edits the physics engine.

The same program should own its PID, odometry, path planning, input shaping and
mechanism sequencing. The simulator owns time, virtual V5 devices, field state,
contacts and scoring. Motor output crosses a narrow device boundary; a library
cannot move the robot by writing a pose. Driver and autonomous modes use the
same device and physics path. All library state is reset between runs.

## What exists today, and the gap

- Robot Studio imports STEP or mated Onshape CAD. A saved GitHub code audit can
  supply the source for Onshape motor/control proposals without another download.
- `./sim code-audit URL DIR` pins a public GitHub HEAD and saves a bounded source
  snapshot. It finds candidate motor declarations and `autonomous()` definitions.
  The proposal is explicitly unreviewed and **does not execute** code.
- `./sim code-run PROFILE ADAPTER.cpp` compiles and runs a user-authored desktop
  plug-in. `--headless` proves the same adapter through the physics engine.
- A partial PROS 4 host facade runs original `autonomous()` source via
  `./sim pros-run`: motors and mechanism encoders, brake modes, IMU, screen,
  and deterministic tasks and mutexes. The 1516X HoloLib/liftlib repository
  runs unchanged to completion; its heading accuracy has not been compared
  with the real robot. LemLib and EZ-Template are untried and need `MotorGroup`.
  A separate first VEXcode facade runs a small original-source autonomous
  program using motors, wheel encoders, IMU and timing. JAR/RW default source
  still needs more devices and lifecycle support; the native adapter route
  remains available.

### Saved Autons build cache

`tools/build-pros-program.py` (used by `pros-run`, `vex-run`, `save-auton` and
the window's Saved Autons list) compiles each source file to its own object,
in parallel, under `PROGRAM.cache/` beside the program: the mirrored source
(ARM SDK headers removed), the generated `pros_port_map.hpp`, objects and
`build.log`. An object is reused only if its compile command and the content of
every file the compiler read for it are unchanged, so:

- an unchanged rerun compiles and links nothing; the window's timestamp check
  against `build.stamp` skips the builder entirely and starts the program;
- a profile edit runs a quick check that regenerates the port map; only a
  change to ports, assignments, reversal, cartridges or IMU port/calibration
  recompiles (the runtime file that includes the map), while mass, friction
  or geometry edits reuse everything;
- a team-source or SDK-facade change recompiles only the files that read it.

Team code is built at `-O2` like before; `--opt O0|O1` exists for experiments.
On HoloLib all three levels produced identical simulation results, but `-O0`
saved only about a quarter of the heavy files' time because parsing Eigen
dominates. The window shows the build stage, file count, elapsed time and log
path; Esc cancels. The first compiler errors appear on failure, and a build
stops after 15 minutes (`VEXSIM_AUTON_BUILD_TIMEOUT_S`) rather than leaving
"Building" up. A file whose time is
set into the past (for example copied with `cp -p`) can escape the window's
timestamp check; touch it, or run `./sim save-auton` again, to force a check.

### Editing in the window

The window's code panel (F8, or E in the Saved Autons list) edits a code auton's
files, builds with Cmd+B, shows errors at `file:line`, runs with Cmd+R and records a
timestamped trace; see [Code panel](CODE_WORKSPACE.md). Its edits live in
`team-program.edits/` beside the cache and are laid over the mirror with
`--overlay`; the team checkout changes only on a confirmed Save to Source. The
freshness check includes the overlay folder, so an edit triggers a rebuild.

A parser is useful for setup and diagnostics; it cannot discover the behavior of
arbitrary C++ or replace the runtime and linker that its library expects. The
implementation below is the required step from source audit to original-code
execution.

## Execution architecture

1. **Inspect, pin and classify.** Keep the GitHub commit SHA and source snapshot;
   identify PROS, VEXcode or a portable desktop project from build files and
   includes. Record original license/dependencies. Report missing sources,
   precompiled ARM-only libraries, unsupported device classes and ambiguous
   hardware mappings before offering Run. Never fetch a newer branch implicitly.
2. **Build outside the engine.** Generate a disposable host build directory for
   the selected snapshot plus team edits. Use the project's source files and a
   simulator SDK facade, with a small generated competition wrapper. Do not
   modify the team's repo. A failed compile returns the actual file, line and
   unsupported API; it must not silently replace the program with a sample.
3. **Virtual V5 device layer.** Map each declared smart/ADI port to the reviewed
   robot profile. Implement motor command modes, reversal, cartridge/gear ratio,
   velocity/position feedback, brake/coast, encoders, IMU, tracking rotations,
   controller sticks/buttons and digital pneumatics with the units and error
   behavior of the selected SDK. (Pneumatics: a 3-wire output reaches a piston body
   whose profile states its `adi_port`; any other port refuses. VEXcode velocity spins
   are velocity targets, closed loop on the simulated encoder.) Sensor reads come from the simulated state,
   not ground truth unless a real device would provide that value.
4. **Competition lifecycle and time.** Call the team's `initialize`,
   `competition_initialize`, `autonomous` and `opcontrol` as appropriate. Drive
   `millis` and `delay` from the fixed simulation clock. A blocking autonomous
   routine must not block physics or rendering; it runs behind a deterministic
   tick barrier. A virtual controller feeds `opcontrol` during Driver Practice.
   Define task/thread support deliberately and reject unsupported concurrency.
5. **Transport and isolation.** Prefer a separate worker process for compiled
   team code. Exchange timestamped device reads and motor/ADI writes at the
   control period. Bound output and CPU time, neutralize motors on crash or
   disconnect, and show diagnostics in the UI. Native source is executed only
   after an explicit Build and Run action, never merely from a GitHub paste.
6. **Simulation fidelity.** Device outputs feed the existing wheel and mechanism
   motor laws; wheel slip, game pieces and collisions feed sensor state back.
   Autonomous and manual use the same 500 Hz physics and 100 Hz control timing.
   Test fixed-step repeatability and the behavior under low render frame rates.

## Compatibility tiers

| Team program | First viable route | Acceptance standard |
| --- | --- | --- |
| Portable C++ controller | Existing native plug-in plus small adapter | Controller class runs against simulated sensors and motors. |
| PROS program / custom PROS library | Host-buildable PROS facade | Original `autonomous()` and `opcontrol()` compile; common motor, IMU, controller, timing and task calls act on the virtual robot. |
| LemLib or EZ-Template | Same PROS facade, with library source built for the host | A real template example completes a route through its own odometry/PID, with unsupported APIs listed. |
| VEXcode / JAR or RW template | Separate VEXcode C++ facade | An original example builds and drives through VEXcode motor/controller/inertial APIs. |
| Hardware-specific binary-only or unsupported SDK | Explicit adapter or error | No false “supported” state or substitute routine. |

The source projects confirm the first split: [LemLib](https://github.com/LemLib/LemLib)
and [EZ-Template](https://github.com/EZ-Robotics/EZ-Template) use PROS, while
[JAR-Template](https://github.com/JacksonAreaRobotics/JAR-Template) and
[RW-Template](https://github.com/richardbwang/RW-Template) are VEXcode projects.
A custom library is supported when its source can be built for the Mac and all
hardware APIs it calls have a compatible facade. Code tied to a V5 ARM binary
or unmodeled device needs source or an adapter; a GitHub URL alone cannot fix it.

## Work order and proof

1. Freeze the device-command contract and write a tiny **ordinary PROS program**
   using a motor, controller, IMU, `delay`, `autonomous()` and `opcontrol()`.
   Build it against a minimal facade without changing the program's source.
2. Send real port-level motor commands into the existing simulator and return
   sensor reads. Test wheel reversal, gearing, brake, encoder/IMU units, wall
   contact, reset and paused simulation. Driver and auton must both work.
3. Add deterministic scheduling for blocking moves and common PROS tasks; then
   compile one sourced LemLib example and one EZ-Template example. Record each
   unsupported call and close it or mark that project unsupported.
4. Build the VEXcode facade and repeat against JAR and RW examples. Keep separate
   SDK adapters sharing one device/physics backend.
5. Put Build, Run Driver, Run Auton, Stop, errors and run traces in Robot Studio
   and the simulator. Keep the CLI path for reproducible headless regression.
6. Compare routes and stop/turn/strafe/settle traces against controlled real
   robot footage and measurements. Document which parameters were measured and
   which remain provisional; successful compilation is not physics calibration.

For every supported example, test the **original** competition source and its
library rather than a reimplementation of its algorithm. A pass requires the
program to issue device commands, move the matching imported robot, read back
sensors, finish or time out visibly, and repeat deterministically. A failed build
or missing device must explain exactly what the team needs to provide.
