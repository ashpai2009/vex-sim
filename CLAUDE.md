# Claude handoff — VEX Sim

Native C++20/MuJoCo VEX V5 simulator for macOS. The aim is a reusable robot simulator: a team imports CAD and a reviewed robot profile, then drives or tests its own code. Physics and imported mechanisms remain provisional until checked against real robot measurements. Read `docs/IMPORT_YOUR_ROBOT.md`, `docs/TEAM_CODE_RUNTIME.md`, and `docs/VALIDATION_LEDGER.md` for the current contracts; `plan.md` contains historical notes and may be stale.

## Build and work safely

```sh
./sim build
./sim test
./sim example                 # works without the private 1516X CAD
./sim studio                  # robot import UI
```

`./sim` normally opens the 1516X robot when its private assets are installed. Its launcher bootstraps pinned dependencies. Keep CAD and generated assets out of Git. Before changing files, inspect `git status` and the current source: other agents may be editing this shared tree. Do not stage, revert, or commit their work. The owner wants each completed, buildable subtask committed and pushed to `main`; run relevant tests before each commit. Do not commit a broken intermediate slice.

Core boundaries: `src/config.cpp` validates profiles; `src/model.cpp` emits MJCF; `src/simulation.cpp` owns physical state; `apps/simulator/` handles the GUI and headless clients. Render meshes are separate from collision proxies. The physics clock is fixed at 500 Hz; rendering or latency work must not vary that timestep. Keep profile port, gearing, reversal, inertia, joint, and sensor mappings explicit and validated. Never present guessed parameters or a source file that merely compiled as measured robot accuracy.

## Team-code status

```sh
./sim code-audit GITHUB_URL DIR           # saves a pinned source snapshot; does not execute it
./sim pros-run --headless PROFILE PROJECT # original PROS autonomous source
./sim vex-run --headless PROFILE PROJECT  # original VEXcode autonomous source
./sim code-run --headless PROFILE ADAPTER.cpp # native adapter for unsupported libraries
```

The PROS and VEXcode paths compile team source in a temporary host copy and run `autonomous()` against virtual motors/encoders/IMU in a timed child process. They support only a subset of each SDK; see `docs/PROS_COMPATIBILITY.md` and `docs/VEXCODE_COMPATIBILITY.md`. Source execution is explicit and runs native C++ on the Mac, so use trusted code. A successful compile, repo audit, or built-in routine is **not** proof that a team's original autonomous works.

Current evidence: small PROS and VEXcode fixtures run deterministically through physics. Public JAR and RW template source compiles; a configured JAR `drive_test()` ran but returned about 6 cm off target. RW's configured example stops at unsupported dynamic motor `brake`/`hold`. The public 1516X HoloLib source does not run unchanged: it needs tasks, mutexes, sensors, LCD/ADI and more motor calls, and its rear-right port `-17` conflicts with the tracked profile's port `19`. Confirm actual wiring before changing the profile. Neither full JAR/RW default autonomous nor HoloLib has passed an original-source physics route.

## Next work, in order

1. Implement wheel coast/brake/hold from simulated encoder position and velocity, with a drive-stop-hold regression. Rerun the configured RW example and report the next actual blocker.
2. Extend PROS for HoloLib with deterministic task/mutex behavior and real mapped sensor feedback; reject unsupported calls clearly rather than inventing readings. Resolve the port mismatch with robot evidence.
3. Complete VEXcode device APIs and competition lifecycle needed by configured JAR/RW; test their original routines end-to-end against matching profiles. Calibrate route errors using measured robot data.
4. Add a clear Studio Build/Run flow with compiler errors and execution trace. Preserve explicit review of CAD joints, motor assignments, and physical parameters before claiming an imported robot is ready to drive.

Relevant implementation: `tools/build-pros-program.py`, `tools/pros-runtime.cpp`, `src/pros_bridge.cpp`, `include/vexsim/pros_compat/`, `include/vexsim/vexcode_compat/`; regression scripts in `tests/pros_compat_tests.py` and `tests/vexcode_compat_tests.py`.
