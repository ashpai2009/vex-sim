#!/bin/bash
# Build a trusted desktop C++ autonomous adapter against the simulator's C ABI.
# Usage: ./tools/build-auton-plugin.sh OUT.dylib ADAPTER.cpp [other .cpp / -I / -L / -l arguments]
set -euo pipefail
if [[ $# -lt 2 ]]; then
  echo 'Usage: ./tools/build-auton-plugin.sh OUT.dylib ADAPTER.cpp [other sources / compiler flags]' >&2
  exit 2
fi
root=$(cd "$(dirname "$0")/.." && pwd)
output=$1
shift
mkdir -p "$(dirname "$output")"
"${CXX:-clang++}" -std=c++20 -O2 -dynamiclib -fPIC -I"$root/include" "$@" -o "$output"
echo "Built autonomous plug-in: $output"
