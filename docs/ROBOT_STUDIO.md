# Robot Studio: add CAD and drive

Run `./sim studio` on macOS. A fresh clone without the team's private 1516X assets opens Studio when you run `./sim`. Nobody needs to fork the simulator or edit its C++ source to add a robot. Studio stores imported robots under `robots/local/<name>/`, which Git ignores.

## Local STEP file

Choose a `.step` or `.stp` file and enter the few values CAD cannot provide reliably: tank or X-drive, CAD forward direction (Z must point up), drive-wheel radius, whole-robot mass, drive cartridge, and external reduction. Click **Import and check robot**. The app converts and optimizes the CAD, builds a driveable profile, then drives the robot in headless physics before offering **Drive selected**. It keeps the original STEP privately and writes `IMPORT_REPORT.md` beside the profile. If the import fails, the partial package is not installed over an existing robot.

The STEP path is intentionally a **quick-drive approximation**: all CAD geometry is attached rigidly to the chassis, while four provisional physics wheels provide motion. The visual CAD can be detailed, but it does not reveal which parts rotate together, where axle-bearing joints are, motor ports, controller buttons, chain ratios, or flexwheel-to-game-piece behavior. The fallback marks these properties provisional. It does not pretend that a rigid STEP upload has created functioning lifts, claws or intakes.

## Mated Onshape assembly

Paste an **assembly-tab** URL and choose the local folder containing the robot's PROS/VEXcode C/C++ project. If you do not want to upload code, expand **Enter motor ports and buttons here** and give the left/right drive ports, cartridges, and a name/ports/buttons for each mechanism. Studio creates the controls mapping for you. A controls JSON can also supplement or replace unrecognized custom libraries. Enter read-only Onshape API keys into Studio for this session; the UI never saves them or puts them in a command line. The existing mated-assembly pipeline imports rigid groups, joints, limits, mate gear/rack relations, visual meshes, controller mappings and drivetrain information; it tests forward driving and mechanism travel. Review `IMPORT_REPORT.md` for inferred or missing assignments. If the articulated import stops after fetching usable CAD, Studio also builds a separate **quick-drive** package from that CAD. The failed mated assembly and its report remain available for fixing and retrying; the quick-drive package explicitly treats all parts as rigid. The importer caps calls and reuses cached snapshots; see [Onshape import](ONSHAPE_IMPORT.md) for details.

An assembly with missing or incorrect mates cannot accurately reveal its mechanisms. Motor-to-axle connections, belts, chains, rubber contacts, masses and controller semantics can still require confirmation. A robot-code folder is read for configuration; the simulator does not execute arbitrary PROS libraries. Autonomous code has its own [desktop plug-in adapter](CUSTOM_AUTONOMOUS_CODE.md).

## Share without source CAD

After review, run `./sim bundle robots/local/<name>`. The bundle contains the profile and render meshes needed to drive, while excluding source CAD and team code by default. A teammate can use `./sim install PACKAGE.zip robots/local/<another-name>`. Always inspect licenses and permissions before publishing someone else's CAD or code.

The current Studio is a local browser setup page, not a hosted upload service. A common app can load many robot packages; each team keeps its own geometry and settings. Predictive physics still requires measurements and real-world comparison, especially for mechanisms and game-piece contact.
