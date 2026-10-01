# Robot Studio: add CAD and drive

For a short start-to-finish checklist covering CAD, `opcontrol()`, review, driving and
sharing, read [Add your robot](ADD_YOUR_ROBOT.md). This page documents Studio's
individual import paths and their limits.

Double-click `Robot-Studio.command` in Finder or run `./sim studio` on macOS. A fresh clone without the team's private 1516X assets opens Studio when you run `./sim`. Nobody needs to fork the simulator or edit its C++ source to add a robot. Studio stores imported robots under `robots/local/<name>/`, which Git ignores.

## Local STEP file

Choose a `.step` or `.stp` file and enter the few values CAD cannot provide reliably: tank or X-drive, CAD forward direction (Z must point up), drive-wheel radius (leave **auto** to inspect named CAD wheels), whole-robot mass, drive cartridge, and external reduction. When identifiable, four X-drive or four-to-eight tank wheel centres come from CAD; otherwise the importer uses four explicitly provisional corner wheels. Click **Import and check robot**. On first use, Studio creates the pinned CAD environment if Python 3.12 is installed; if it is missing, Studio shows the one-time `brew install python@3.12` instruction. The app converts and optimizes the CAD, builds a driveable profile, then drives the robot in headless physics before offering **Drive selected**. Converted CAD is cached by source hash under ignored `.deps/step-cache/`, so changing driver settings or importing the same CAD again does not repeat tessellation. The converter may omit unmeshable visual faces smaller than 1 mm²; their count and combined area are recorded in `IMPORT_REPORT.md`. It keeps the original STEP privately and writes `IMPORT_REPORT.md` beside the profile. If the import fails, the partial package is not installed over an existing robot.

The STEP path is intentionally a **quick-drive approximation**: all CAD geometry is attached rigidly to the chassis, while four provisional physics wheels provide motion. The visual CAD can be detailed, but it does not reveal which parts rotate together, where axle-bearing joints are, motor ports, controller buttons, chain ratios, or flexwheel-to-game-piece behavior. The fallback marks these properties provisional. It does not pretend that a rigid STEP upload has created functioning lifts, claws or intakes.

## Mated Onshape assembly

Paste an **assembly-tab** URL and choose the local folder containing the robot's PROS/VEXcode C/C++ project. Studio uses the name you entered for the imported robot. If you know its measured mass or drive motor-to-wheel ratio, enter them; blank fields keep the CAD-derived values. If you do not want to upload code, expand **Enter motor ports and buttons here**. Choose tank and enter left/right drive ports, or choose four-wheel X-drive and enter the front-left, front-right, rear-left and rear-right ports individually. Then give each mechanism's name, ports, cartridge and buttons. Pneumatic clamps and other solenoids can be entered by name, 3-wire port A–H and toggle/extend/retract button. The X-drive's wheel-to-port labels are preserved in the profile even when port numbers are out of order. Studio creates the controls mapping for you. A controls JSON can also supplement or replace unrecognized custom libraries; its optional `motors[].wheel` value uses those same four X-drive labels. Enter read-only Onshape API keys into Studio for this session; the UI never saves them or puts them in a command line. The existing mated-assembly pipeline imports rigid groups, joints, limits, mate gear/rack relations, visual meshes, controller mappings and drivetrain information; it tests forward driving and mechanism travel. Review `IMPORT_REPORT.md` for inferred or missing assignments. If the articulated import stops after fetching usable CAD, Studio also builds a separate **quick-drive** package from that CAD. The failed mated assembly and its report remain available for fixing and retrying; the quick-drive package explicitly treats all parts as rigid. The importer caps calls and reuses cached snapshots; see [Onshape import](ONSHAPE_IMPORT.md) for details.

An assembly with missing or incorrect mates cannot accurately reveal its mechanisms. Motor-to-axle connections, belts, chains, rubber contacts, masses and controller semantics can still require confirmation. A robot-code folder is read for configuration; the simulator does not execute arbitrary PROS libraries. Autonomous code has its own [desktop plug-in adapter](CUSTOM_AUTONOMOUS_CODE.md).

## Share without source CAD

After review, run `./sim bundle robots/local/<name>`. The bundle contains the profile and render meshes needed to drive, while excluding source CAD and team code by default. A teammate can use `./sim install PACKAGE.zip robots/local/<another-name>`. Always inspect licenses and permissions before publishing someone else's CAD or code.

The current Studio is a local browser setup page, not a hosted upload service. A common app can load many robot packages; each team keeps its own geometry and settings. Predictive physics still requires measurements and real-world comparison, especially for mechanisms and game-piece contact.

## Reuse a GitHub code audit with Onshape CAD

In **Bring your robot code**, paste a public GitHub repository and inspect it.
Robot Studio saves a pinned, bounded source snapshot and an unreviewed controls
proposal under `robots/local/code-audits/<name>/`. When importing a mated Onshape
assembly, choose that completed audit in **Or use a saved GitHub code audit**. The
importer reads the saved source for port and button proposals; it does not fetch
the repository a second time. Review the generated robot report and correct
missing motor or mechanism facts before driving. This source selection configures
the robot; executing autonomous code still uses the explicit desktop plug-in path
in [Custom autonomous code](CUSTOM_AUTONOMOUS_CODE.md).
