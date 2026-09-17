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
