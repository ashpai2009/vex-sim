# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

Native C++20 + MuJoCo VEX V5 robot simulator for macOS. Currently a driving slice with a **provisional, uncalibrated** example robot — not a validated digital twin. `ROADMAP.md` tracks milestones (M0–M4 done; V1+ pending); `docs/` holds the detailed architecture, physics, CAD and validation notes.

## Build and test

```sh
./tools/bootstrap-macos.sh                      # checksum-verified MuJoCo/GLFW/json into .deps/ (idempotent)
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release  # add -DVEXSIM_BUILD_GUI=OFF to skip the window
cmake --build build -j 4
(cd build && ctest --output-on-failure)
(cd build && ctest -R physics --output-on-failure)   # single test: config|physics|camera|visual-assets|native-mujoco
```

CMake 3.15+ is required; if it is not on PATH try `export PATH="/usr/local/Cellar/cmake/3.15.5/bin:$PATH"`. Builds link MuJoCo via an rpath into the repo's `.deps/` — the tree is not relocatable or packaged.

Running things:

```sh
./build/vex-sim robots/example/robot.json                  # GUI; --smoke self-drives, verifies pause/step/reset, writes /private/tmp/vex-sim-smoke.ppm, exits
./build/vex-sim-headless robots/example/robot.json forward 2 /tmp/forward.csv
```

Headless modes: `forward|strafe|turn|coast|brake|idle`. Every run settles 0.25 s first; `coast`/`brake` release commands at t=1 s. CSV is 100 Hz ground truth + per-wheel telemetry — the main tool for physics regressions.

The Python CAD tools are **optional and offline**; the simulator and bootstrap have no Python dependency. They live in their own venv and their tests are plain scripts, not in CTest:

```sh
python3.12 -m venv .deps/cad-venv && .deps/cad-venv/bin/python -m pip install -r tools/cad-requirements.txt
.deps/cad-venv/bin/python tests/cad_conversion_tests.py    # also cad_optimization_tests.py, cad_packing_tests.py
```

## Architecture

Strict layering, enforced by CMake targets:

- `vexsim_config` (`src/config.cpp`) — JSON profile loading plus an aggressive `Config::validate()` that rejects non-finite, out-of-range and physically inconsistent values (inertia triangle inequality, robot-fits-field, control period an integer multiple of timestep, wheel Jacobian spanning X/Y/yaw). New profile fields belong here with validation, not just a parse.
- `vexsim_core` (`src/simulation.cpp`, `model.cpp`, `visuals.cpp`) — everything physical. Depends on MuJoCo and json only. **Never** on GLFW, PROS or rendering.
- `apps/simulator/main.cpp` (GLFW window, input, camera, overlays) and `headless.cpp` (deterministic CSV runs) are thin clients of the core.

Data flow: validated JSON profile → generated MJCF string (`make_model`) → `mj_loadXML` from an in-memory VFS → per-tick motor voltages → wheel torques and contact-limited traction → integration → `State` telemetry → renderer or CSV.

Key invariants to preserve when editing:

- **Clock**: integer ticks at 500 Hz physics, controls sampled every 5 ticks (100 Hz). The render loop uses a wall-clock accumulator, caps catch-up work and reports backlog; it must never change `dt`. `reset()` clears MuJoCo state, wheel telemetry, latched commands and tick count.
- **Visuals are not physics**. `visuals.cpp` and imported CAD meshes emit render-only geoms (`contype=0 conaffinity=0 mass=0 group=2`); collision stays a handful of primitives. The renderer may read `render_data()` but must not touch `qpos`/`qvel`. V in the GUI shows the real collision proxies.
- **Ground truth is separate** from any future IMU/odometry estimate, and the core knows nothing about PROS or LemLib (see `docs/PROS_COMPATIBILITY.md` for the intended facade boundary).
- Body naming is a contract shared with CAD import and tests: `chassis`, `wheel0..3` (FL, FR, RL, RR), `support0..3`, `hinge0..3`, `floor`, `field`. Frames are +X right, +Y forward, +Z up, counterclockwise-positive heading.

`cad_preview: true` profiles are static inspection only: the GUI disables drive/pause/step, overlays say physics is disabled, and `Simulation::step` / headless refuse to run so guessed physics can never be reported as results. Only clear the flag after a verified body/mass mapping exists.

## CAD pipeline (offline, `tools/`)

`convert-step.py` (STEP → material-batched OBJ + `assembly.json`) → `optimize-cad.py` (LOD reduction, per-piece bounds checks) → `pack-cad-meshes.py` (split under MuJoCo's 200k-face STL limit) → `make-cad-preview.py` (generate a `cad_preview` profile). It preserves names, placements, colors and source hashes; it deliberately infers **no** joints, mass, inertia or collision geometry. Limits: 32 mesh entries, 64 MiB per file, 128 MiB total. Full details in `docs/CAD_IMPORT.md`.

Mesh paths in a profile must stay beneath that profile's directory; absolute paths, `..` and escaping symlinks are rejected, and the visual-asset tests cover those rejections.

## Conventions

- Source is deliberately dense — compact multi-statement lines, minimal comments reserved for non-obvious invariants. Match the surrounding style rather than reformatting.
- MJCF/number generation uses `std::locale::classic()` and `setprecision(17)`; keep that when emitting XML.
- Never commit build products, `.deps/`, private CAD, or anything under `assets/local/`, `assets/generated/`, `local-assets/`. Those are gitignored.
- Project policy recorded in the roadmap: commit and push after each completed subtask, each commit buildable, describing what was verified.
- Accuracy claims must stay honest — call provisional values provisional, and don't describe simulated results as measured robot accuracy (`docs/VALIDATION.md`, `docs/CALIBRATION.md`).
