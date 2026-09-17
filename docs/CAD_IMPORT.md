# CAD visuals and future mechanisms

The native simulator now loads local OBJ and binary STL visual meshes for the chassis, four wheels and field. No CAD converter is required at startup. STEP conversion remains offline and is not implemented. Use an existing CAD application's mesh export, or an optional future FreeCAD/OpenCascade utility. Store source CAD, converted visual meshes, and derived collision meshes under gitignored `assets/local/`, `assets/generated/`, or a profile's `local-assets/` directory until redistribution rights are confirmed.

Add `visual_meshes` to a robot profile. Files must be beneath that profile's directory; absolute paths, `..`, and escaping symlinks are rejected. For a profile at `robots/user/robot.json`, put its meshes in `robots/user/local-assets/`. Alternatively put the profile and all exports together in `assets/local/`.

```json
"visual_meshes": [
  {
    "body": "chassis",
    "file": "local-assets/chassis.obj",
    "scale": [0.001, 0.001, 0.001],
    "position_m": [0, 0, 0],
    "rotation_deg": [0, 0, 0],
    "rgba": [0.65, 0.67, 0.70, 1]
  }
]
```

Scale 0.001 is appropriate only if the export's vertex coordinates are millimeters; use 1 for meters. Alignment offsets are meters and rotations are XYZ Euler degrees. Body conventions are +X right, +Y forward, +Z up. Body names are `chassis`, `wheel0` (FL), `wheel1` (FR), `wheel2` (RL), `wheel3` (RR), and `field` (world frame). Multiple mesh entries on a body support separately colored assemblies. A body with imported meshes replaces its generic visuals. Chassis CAD should exclude wheel parts if wheels must visibly rotate; import those on their corresponding wheel bodies. This is an explicit manifest, not automatic joint inference.

OBJ material libraries/external textures are not imported; color comes from `rgba`. Binary STL is supported by the native MuJoCo loader; export ASCII STL as binary before loading. Maximum 32 mesh entries, 64 MiB per file, 128 MiB total. Imports are read into a MuJoCo virtual filesystem under generated safe names. Parser errors report the original source mapping.

Imported field geometry replaces generic field visuals while retaining the practice room. It does **not** create goal/loader/toggle collision bodies or scoring. The original floor/perimeter physics proxies remain active. Robot visuals likewise do not change its inertia, COM, collisions, motor configuration or mechanisms. Press V to compare collision proxies with visual detail before trusting practice results.

Visual geometry is detailed but non-colliding. Collision geometry is a small collection of primitives or verified convex hulls. One rigid assembly is one physics body; do not simulate every fastener. Raw CAD does not identify functioning mechanisms automatically.

A versioned manifest will name bodies/components and declare mass/inertia, parent/child joints, axes, limits, actuators, ratios, and sensor locations. Validate finite numeric values, mass, axes, relative asset paths, mesh types and containment before generating MJCF. Never execute asset-provided scripts. Generated meshes/model files should record input hashes and converter version.

Wheel drive direction and collision support must come from explicit drivetrain configuration. Mass properties require material/measurement data; visual STEP shape alone is insufficient. Official Override assets should be obtained locally and checked against official dimensions before replacing development placeholders.
