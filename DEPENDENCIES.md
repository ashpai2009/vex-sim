# Pinned dependencies

- MuJoCo 3.4.0 official macOS universal2 framework (Apache-2.0). SHA256: `4697ccedc9e92135f5aae758458588801141efc78a9c92c699ed9df8d7b498e0`.
- GLFW 3.4 source archive (zlib). SHA256: `c038d34200234d071fae9345bc455e4a8f2f544ab60150765d7704e08f3dac01`.
- nlohmann/json 3.11.3 single header (MIT). SHA256: `9bea4c8066ef4a1c206b2be5a36302f8926f7fdc6087af5d20b417d0cf103ea6`.

Bootstrap verifies hashes before use; dependencies are excluded from Git. MuJoCo is deliberately pinned to a known release instead of floating latest. Its framework includes Intel and Apple Silicon slices; each app build targets the host architecture. CMake 3.15+ and Xcode Command Line Tools are required. Python is not used by the simulator or bootstrap.
