# VEX V5 simulator

Native C++20/MuJoCo simulator under incremental development. See [ROADMAP.md](ROADMAP.md) for the plan and [docs/PHYSICS.md](docs/PHYSICS.md) for the realistic-drive model, assumptions and accuracy gates.

The example robot is provisional and is not yet a calibrated digital twin.

## macOS build

Install Xcode Command Line Tools (`xcode-select --install`) and CMake 3.15+ (`brew install cmake`). Then:

```sh
./tools/bootstrap-macos.sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
(cd build && ctest --output-on-failure)
```

Bootstrap downloads checksum-verified MuJoCo 3.3.7 universal2, GLFW 3.4 source and nlohmann/json 3.11.3 into `.deps/`. It does not install global packages. Native MuJoCo gravity and configuration validation tests are available in this initial build. See [DEPENDENCIES.md](DEPENDENCIES.md).

## Headless physics / telemetry

```sh
./build/vex-sim-headless robots/example/robot.json forward 2 /tmp/forward.csv
./build/vex-sim-headless robots/example/robot.json strafe 2
./build/vex-sim-headless robots/example/robot.json turn 2
./build/vex-sim-headless robots/example/robot.json brake 2 /tmp/brake.csv
./build/vex-sim-headless robots/example/robot.json coast 2 /tmp/coast.csv
```

Headless runs settle for 0.25 s; coast/brake modes disconnect commands at t=1 s. CSV records ground truth and per-wheel voltage, encoder angle/speed, torque, normal load, force and slip at 100 Hz. Determinism is tested on the same build/platform; cross-platform bit identity is not promised.
