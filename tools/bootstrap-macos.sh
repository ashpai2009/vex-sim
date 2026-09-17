#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
[[ "$(uname -s)" == Darwin ]] || { echo 'V0 bootstrap supports macOS only'; exit 1; }
mkdir -p .deps/include-3.4.0 .deps/json
fetch() {
  local url="$1" output="$2" hash="$3"
  if [[ ! -f "$output" ]]; then curl -fL --retry 3 "$url" -o "$output"; fi
  local actual
  actual=$(shasum -a 256 "$output" | cut -d ' ' -f 1)
  [[ "$actual" == "$hash" ]] || { echo "Checksum mismatch: $output. Delete it and retry."; exit 1; }
}
fetch 'https://github.com/google-deepmind/mujoco/releases/download/3.4.0/mujoco-3.4.0-macos-universal2.dmg' .deps/mujoco-3.4.0.dmg 4697ccedc9e92135f5aae758458588801141efc78a9c92c699ed9df8d7b498e0
if [[ ! -d .deps/mujoco-3.4.0/mujoco.framework ]]; then
  mount_dir=$(mktemp -d "${TMPDIR:-/tmp}/vex-mujoco.XXXXXX")
  trap 'hdiutil detach "$mount_dir" >/dev/null 2>&1 || true; rmdir "$mount_dir" 2>/dev/null || true' EXIT
  hdiutil attach -nobrowse -readonly -mountpoint "$mount_dir" .deps/mujoco-3.4.0.dmg >/dev/null
  mkdir -p .deps/mujoco-3.4.0
  cp -R "$mount_dir/mujoco.framework" .deps/mujoco-3.4.0/
  hdiutil detach "$mount_dir" >/dev/null
  rmdir "$mount_dir"
  trap - EXIT
fi
ln -sfn ../mujoco-3.4.0/mujoco.framework/Headers .deps/include-3.4.0/mujoco
# Source archive/header hashes are pinned in DEPENDENCIES.md.
fetch 'https://github.com/glfw/glfw/archive/refs/tags/3.4.tar.gz' .deps/glfw-3.4.tar.gz c038d34200234d071fae9345bc455e4a8f2f544ab60150765d7704e08f3dac01
if [[ ! -d .deps/glfw-3.4 ]]; then tar -xzf .deps/glfw-3.4.tar.gz -C .deps; fi
fetch 'https://github.com/nlohmann/json/releases/download/v3.11.3/json.hpp' .deps/json/json.hpp 9bea4c8066ef4a1c206b2be5a36302f8926f7fdc6087af5d20b417d0cf103ea6
echo 'Dependencies ready. Configure with cmake -S . -B build -DCMAKE_BUILD_TYPE=Release'
