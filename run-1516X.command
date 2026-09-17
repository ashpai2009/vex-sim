#!/bin/bash
# Double-click in Finder, or run from a terminal. Always builds and opens 1516X.
set -euo pipefail
cd "$(dirname "$0")"
export LC_ALL=C
cmake_tool=$(command -v cmake || true)
if [[ -z "$cmake_tool" ]]; then
  for candidate in /opt/homebrew/bin/cmake /usr/local/bin/cmake /usr/local/Cellar/cmake/3.15.5/bin/cmake; do
    if [[ -x "$candidate" ]]; then cmake_tool="$candidate"; break; fi
  done
fi
if [[ -z "$cmake_tool" ]]; then
  echo 'CMake 3.15+ is required. Install it with: brew install cmake' >&2
  exit 1
fi
./tools/bootstrap-macos.sh
"$cmake_tool" -S . -B build -DCMAKE_BUILD_TYPE=Release
"$cmake_tool" --build build -j 4
exec ./build/vex-sim robots/1516X/robot.json "$@"
