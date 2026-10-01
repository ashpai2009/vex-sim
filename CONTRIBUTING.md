# Contributing

This repository contains a simulator, robot profiles, import tools and game-specific
field behavior. Contributions should keep those boundaries clear so a new team can
add a robot without changing simulator internals. Start with
[Add your robot](docs/ADD_YOUR_ROBOT.md) if you want to drive your own CAD. Use this
guide when changing the simulator itself.

## Find the right place

| Area | Contents |
| --- | --- |
| `src/`, `include/vexsim/` | Native simulation, field, renderer support and public C++ interfaces |
| `apps/simulator/` | Desktop and headless entry points |
| `tools/` | CAD conversion, Onshape fetch/import, robot-package and validation tools |
| `robots/example/` | Public runnable example profile |
| `robots/1516X/` | Tracked 1516X profile/field; private STEP and generated render assets are local |
| `routines/` | Portable built-in autonomous routines |
| `tests/` | Native and Python regression cases and synthetic CAD/import fixtures |
| `docs/` | User setup, schemas, physics assumptions, calibration and validation evidence |

Keep team CAD, Onshape fetches, private program sources, local packages and generated
assets out of Git unless you have the right to redistribute them. The normal
`robots/local/` workflow is ignored by Git. Check `git status` before every commit;
other contributors may have uncommitted work in the same checkout.

## Build and test

The desktop target currently uses macOS, CMake, MuJoCo and GLFW. From the repo root:

```sh
./tools/bootstrap-macos.sh
./sim build
./sim test
./sim example --smoke
```

`./sim test` runs CTest from `build/`, where its test definitions live. The public
example does not require the team's private 1516X CAD pack. For a pure headless build,
use `cmake -S . -B build -DVEXSIM_BUILD_GUI=OFF` followed by
`cmake --build build -j 4` and `(cd build && ctest --output-on-failure)`.
The [validation workflow](docs/VALIDATION.md) covers field, mechanism, render and
performance checks. Run targeted tests for a change, then the full suite before
asking others to review it. Report the command, platform and any missing private
asset when a test cannot run.

## Changes that affect imported robots

Treat `robot.json`, `controls.json`, `bodies.json` and package manifests as contracts.
Read [the import contract](docs/IMPORT_CONTRACT.md) before changing a schema or unit.
Add a versioned migration or explicit error for incompatible inputs; do not silently
reinterpret an older package. Check a public synthetic import fixture as well as
the 1516X profile, because a change that works for the team's robot can break
another team's joint tree or drivetrain. Keep uncertain CAD-derived quantities
marked provisional in the import report.

Source parsing and code execution are separate features. `opcontrol()` import reads
wiring and bindings; it must not silently claim to run an arbitrary team library.
The optional native autonomous plug-in has a versioned ABI and executes trusted
desktop code. Document any ABI change and update its sample adapter and tests.

## Physics and graphics evidence

For a physics change, identify the real behavior it represents, the parameters and
units, the starting state, and a repeatable test. A visually plausible clip is not
proof of predictive physics. When tuning against hardware, record measurements,
uncertainty and held-out runs as described in
[the measurement protocol](docs/MEASUREMENT_PROTOCOL.md).

For graphics, compare the same camera pose and robot profile before and after.
Document the quality setting, screen resolution and measured frame times. Keep
render meshes separate from collision geometry: appearance changes should not
alter contact or the physics timestep unless the change explicitly intends to do
so. The [realism blueprint](docs/REALISM_BLUEPRINT.md) states the longer-term target.

## Review checklist

- The change describes its user-visible effect and any provisional assumptions.
- Tests cover a meaningful failure mode, and the relevant suites pass.
- New UI text and docs distinguish measured behavior from estimates.
- No private CAD, API key, robot code or generated cache enters the commit.
- New robot packages can still be installed without editing the simulator source.

This repository does not yet have a `LICENSE` file. The owner must select and add a
license before a public release that invites copying, modification or redistribution.
Do not assume a contributor's robot CAD or code has the same license as the simulator.
