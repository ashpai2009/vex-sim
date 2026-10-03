# Add your robot

You can add a robot without changing the simulator's C++ code. Start with **Robot Studio**
on a Mac: double-click `Robot-Studio.command` or run `./sim studio` from the repository.
The page runs locally and puts your imported package under `robots/local/<name>/`. That
directory is ignored by Git. A fresh clone without the private 1516X render assets opens
Studio by default when you run `./sim`.

## Choose the source you have

| You have | What to use | What you can drive immediately |
| --- | --- | --- |
| A `.step` or `.stp` export | **Local STEP** in Studio | A provisional drive base with your CAD as a rigid visual shell. Wheels can use CAD positions when identified. |
| A mated Onshape assembly | **Onshape assembly** in Studio | A robot with CAD-derived rigid groups, joints and visual meshes, after the importer and your review pass. |

A STEP file contains shapes and part placements, but does not describe controller ports,
which parts are connected by a joint, or how a chain transmits motion. The STEP path
therefore does **not** make its lift, claw or intake move. For articulated mechanisms,
add the correct mates, limits and relations in Onshape, then use the assembly-tab URL.
See [the CAD checklist](ONSHAPE_IMPORT.md#what-the-cad-needs-the-checklist-for-whoever-is-building-it).

## From CAD and `opcontrol()` to driving

1. **Prepare the CAD.** Put the robot upright and identify its forward direction. For
   Onshape, fix the chassis, fasten rigid groups, mate every movable axle or slider,
   set physical travel limits, and name the mechanisms. A chain or belt needs a relation
   or a checked manual correction; visible teeth alone do not prove the transmission.
2. **Open Studio.** Select a local STEP file, or paste a mated Onshape **assembly-tab**
   URL. Give the robot a name. For Onshape, enter read-only API credentials in the local
   page. They are held in memory for this session rather than written into the package.
3. **Supply controls for Onshape.** Choose the local folder containing your PROS or
   VEXcode C/C++ project, including `src/`, `include/` and `lib/`. The importer reads
   motor declarations, ports, cartridges, drive sides and recognizable button logic
   from these files. If your library hides those facts, upload a normalized controls
   JSON or enter ports and buttons in Studio. The [Onshape guide](ONSHAPE_IMPORT.md)
   has a complete JSON example.
4. **Enter measured facts.** Check the drive type and wheel radius, total mass with
   battery, cartridge, motor-to-wheel ratio, and mechanism travel. CAD and code may
   leave these unknown. Do not treat a generated estimate as a measurement.
5. **Import and review.** Click **Import and check robot**. Read
   `robots/local/<name>/IMPORT_REPORT.md`, especially its **Must fix** and **Check
   these** decisions. Correct the CAD or the generated setup/assignment files and
   rebuild when a joint, motor or body is wrong. The importer runs headless driving
   and mechanism-travel checks; these checks do not establish real-world accuracy.
   Onshape decisions taken without a measurement (motor pairing by tie-break, joint
   travel from mate limits, a 1:1 ratio for a motor on the joint axis, ports,
   cartridges and total mass) are under "Check these", shown as **NOT MEASURED** in
   the simulator and listed in `package.json` until a review is recorded with
   `tools/robot-package.py seal`. See [Known review gaps](IMPORT_YOUR_ROBOT.md#known-review-gaps-what-still-looks-verified-but-is-not);
   press every mechanism button in the simulator and confirm the right body moves.
   Before accepting a new mated robot, run
   `./sim check-robot robots/local/<name> --program /path/to/matching/team-code`.
   Read `ACCEPTANCE.md`: **FAIL** needs a fix and **REVIEW** needs a person to
   confirm or measure it. The check runs the original autonomous and driver code
   where the simulator supports that project's SDK, but passing is not real-robot calibration.
6. **Drive and share.** Use **Drive selected**, or run
   `./sim drive robots/local/<name>`. After review, package it for a teammate with
   `./sim bundle robots/local/<name>`. They can run
   `./sim install PACKAGE.zip robots/local/<new-name>` and drive the installed robot.

The package contains `robot.json`, generated geometry and the import report. Robot
Studio and the command-line tools can load different packages with the same simulator
binary. A bundled robot includes only its runtime profile, field and render assets by
default; source CAD and team code require `--include-source`. Inspect the archive and
rights to its contents before distributing it.

## Your code: configuration or execution?

Uploading `opcontrol()` supplies **configuration**, not a running robot program. The
importer parses supported source patterns; the simulator then drives the virtual
motors with its own model. An arbitrary PROS, HoloLib, LemLib, RW-Template or
JAR-Template project does not execute unchanged on the Mac. If the parser cannot
recognize your team's abstraction, provide a [controls JSON](ONSHAPE_IMPORT.md#what-the-program-needs)
with the same ports, cartridges and bindings. This makes the robot driveable without
editing simulator internals, but does not reproduce your library's PID, odometry,
task scheduler or autonomous behavior.

For autonomous work, the built-in routine editor is available in the simulator. To
run **desktop-compiled** controller code, use the versioned
[native plug-in interface](CUSTOM_AUTONOMOUS_CODE.md) and a small adapter around
portable parts of your library. It is a separate step from CAD import. The plug-in
executes native code in the simulator process, so load only code you trust. Original
PROS/VEXcode `autonomous()` source can run against the virtual devices through
`./sim pros-run`, `./sim vex-run` or Saved Autons, for a subset of each SDK; see the
[team-code runtime](TEAM_CODE_RUNTIME.md) and [PROS compatibility](PROS_COMPATIBILITY.md).
It trusts the profile's ports, gearing and reversal, so review the import first.

## More control from the command line

If your team already uses a local checkout of its robot-code repository:

```sh
./sim import robots/myteam \
  --url "ONSHAPE_ASSEMBLY_TAB_URL" \
  --program-root /path/to/your/robot-code \
  --max-calls 40
./sim drive robots/myteam
```

Use `--controls-file /path/to/controls.json` when parsing your code cannot express
your wiring, or repeat `--program /path/to/file.cpp` for individual files. You can
pass `--mass-kg` and `--external-ratio` when measured. An unchanged cached Onshape
snapshot is reused; the configured `--max-calls` is a hard ceiling on API requests.
Read [Onshape import](ONSHAPE_IMPORT.md) for caching, API setup, rebuilds and the
full CAD-mate checklist. A STEP-only manual pipeline is in
[Import your own robot](IMPORT_YOUR_ROBOT.md).

## What still needs real-robot validation

Successful import means the profile can load and pass its automated checks. It does
not prove that floor intake, flexwheel grip, chain slack, suspension, friction,
piece interaction or controller latency match your hardware. Generic imported
rollers currently spin and collide, but the 1516X's specialized Pin/Cup handling
is not automatically inferred from another CAD. Compare measured runs against the
simulation using the [measurement protocol](MEASUREMENT_PROTOCOL.md) and record
assumptions in the package's report.

**Open-source release note:** the repository currently has no `LICENSE` file. The
owner needs to choose and add a license before others can rely on permission to
copy, modify or redistribute the simulator. A robot bundle's CAD and team code may
carry separate rights, even after the simulator itself is licensed.
