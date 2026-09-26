# CAD visuals and future mechanisms

The native simulator loads local OBJ and binary STL visual meshes for the chassis, four wheels and field. No CAD converter is required at startup. Optional offline STEP conversion uses `tools/convert-step.py` with OpenCascade. Store source CAD, converted visual meshes, and derived collision meshes under gitignored `assets/local/`, `assets/generated/`, or a profile's `local-assets/` directory until redistribution rights are confirmed.

## Offline STEP conversion

Use Python 3.12 in an isolated environment; this does not change the native application's dependencies:

```sh
python3.12 -m venv .deps/cad-venv
.deps/cad-venv/bin/python -m pip install -r tools/cad-requirements.txt
.deps/cad-venv/bin/python tests/cad_conversion_tests.py
.deps/cad-venv/bin/python tools/convert-step.py \
  assets/local/robot/1516XBot.step assets/local/robot/converted
```

The output directory must be new. Default absolute chord tolerance is 0.25 mm and angular tolerance is 15 degrees; `--linear-mm` and `--angular-deg` set these explicitly. Output coordinates are meters, independent of STEP source units. Assembly instances retain their accumulated placements. Faces retain their normals and winding. Output includes material-batched OBJ files and `assembly.json` with part names/hierarchy, component bounds, transforms, source SHA-256, converter version, settings, triangle/byte counts and `visual_meshes` entries. Source colors are retained up to the material limit (default 24, maximum 32); rarer styles beyond that limit map to the nearest retained RGBA and the mapping is recorded.

Initial output is a **single rigid visual assembly** attached to `chassis`. It does not infer drive-wheel membership, wheel axes, mechanism joints, collision shapes, mass or inertia. Use its inventory to make a verified body manifest before assigning moving components. Alignment and ground-plane placement must be checked in a rendered preview. Large meshes may require coarser tessellation or splitting into verified body/material groups to fit the 64 MiB per-file / 128 MiB total native limit.

Add `visual_meshes` to a robot profile. Files must be beneath that profile's directory; absolute paths, `..`, and escaping symlinks are rejected. For a profile at `robots/user/robot.json`, put its meshes in `robots/user/local-assets/`. Alternatively put the profile and all exports together in `assets/local/`.

```json
"visual_meshes": [
  {
    "body": "chassis",
    "file": "local-assets/chassis.obj",
    "scale": [0.001, 0.001, 0.001],
    "position_m": [0, 0, 0],
    "rotation_deg": [0, 0, 0],
    "rgba": [0.65, 0.67, 0.70, 1],
    "material": "aluminum"
  }
]
```

Scale 0.001 is appropriate only if the export's vertex coordinates are millimeters; use 1 for meters. Alignment offsets are meters and rotations are XYZ Euler degrees. Body conventions are +X right, +Y forward, +Z up. Body names are `chassis`, `wheel0` (FL), `wheel1` (FR), `wheel2` (RL), `wheel3` (RR), and `field` (world frame). Multiple mesh entries on a body support separately colored assemblies. `tools/map-assembly.py` and `tools/make-robot-profile.py` generate these entries from a reviewed body manifest; see [body mapping](BODY_MAPPING.md). A body with imported meshes replaces its generic visuals. Chassis CAD should exclude wheel parts if wheels must visibly rotate; import those on their corresponding wheel bodies. This is an explicit manifest, not automatic joint inference.

OBJ material libraries/external textures are not imported; color comes from `rgba`. The optional `material` selects render-only lighting response: `aluminum` (default), `rubber`, `polymer`, or `acrylic`. It does not set mass, friction or collision response. The 1516X profile explicitly tags its identified rubber and polymer mesh groups; other imported CAD defaults to aluminum until reviewed. Binary STL is supported by the native MuJoCo loader; export ASCII STL as binary before loading. Maximum 96 mesh entries, 64 MiB per file, 128 MiB total. Imports are read into a MuJoCo virtual filesystem under generated safe names. Parser errors report the original source mapping.

Imported field geometry replaces generic field visuals while retaining the neutral studio ground. It does **not** create goal/loader/toggle collision bodies or scoring. The original floor/perimeter physics proxies remain active. Robot visuals likewise do not change its inertia, COM, collisions, motor configuration or mechanisms. Press V to compare collision proxies with visual detail before trusting practice results.

Visual geometry is detailed but non-colliding. Collision geometry is a small collection of primitives or verified convex hulls. One rigid assembly is one physics body; do not simulate every fastener. Raw CAD does not identify functioning mechanisms automatically.

A versioned manifest will name bodies/components and declare mass/inertia, parent/child joints, axes, limits, actuators, ratios, and sensor locations. Validate finite numeric values, mass, axes, relative asset paths, mesh types and containment before generating MJCF. Never execute asset-provided scripts. Generated meshes/model files should record input hashes and converter version.

Wheel drive direction and collision support must come from explicit drivetrain configuration. Mass properties require material/measurement data; visual STEP shape alone is insufficient. Official Override assets should be obtained locally and checked against official dimensions before replacing development placeholders.

## Static inspection before physics mapping

Set `"cad_preview": true` in a local profile to inspect an imported rigid robot assembly. The GUI starts static and disables drive, pause/step and provisional proxy display; its overlays explicitly say physics is disabled. The simulation API rejects stepping these profiles, so headless driving cannot silently use guessed physics either. Default procedural wheel visuals are suppressed because the imported assembly already contains its wheels. Camera orbit/zoom/recenter remains available. `--smoke` verifies rendering and disabled stepping, and writes the app's framebuffer after two wall-clock seconds. Set this flag to false only after creating and verifying the corresponding physical robot/body mapping.

Create a local preview profile beside the exports:

```sh
.deps/cad-venv/bin/python tools/make-cad-preview.py \
  assets/local/robot/converted/assembly.json robots/example/robot.json \
  assets/local/robot/converted/preview.json
./build/vex-sim assets/local/robot/converted/preview.json
```

`--rotation-deg X Y Z` sets an explicit intrinsic XYZ alignment in degrees, matching MJCF. The tool centers rotated bounds horizontally, puts their bottom at floor height, and sizes the camera to the assembly. It keeps the base physics values only as a disabled placeholder; `cad_preview` prevents running them. Bounding-box alignment establishes a preview, not wheel contact geometry or a center of mass. Verify which axis is up and which direction is the robot's front before mapping physical bodies.

The converter retries missing triangulations at tighter tolerances and inventories zero-area faces. By default, a remaining nonzero-area face failure stops export. For visual previews of source CAD with unmeshable slivers, `--skip-unmeshed-below-mm2 0.25` explicitly allows failed faces up to 0.25 mm² to be omitted. The maximum permitted threshold is 1 mm². Each affected component records omitted face areas, the settings record the threshold, and export prints the total omitted count/area. Review that evidence before accepting the preview; this option does not repair the source CAD and must not justify collision/mass calculations from incomplete visual meshes.

## Large CAD and render meshes

Oversized raw exports now retain `assembly.json` before reporting the native size limit. Reduce them with the optional offline optimizer:

```sh
.deps/cad-venv/bin/python tests/cad_optimization_tests.py
.deps/cad-venv/bin/python tools/optimize-cad.py \
  assets/local/robot/converted assets/local/robot/converted/assembly.json \
  assets/local/robot/render
.deps/cad-venv/bin/python tools/pack-cad-meshes.py \
  assets/local/robot/render/assembly.json assets/local/robot/native
.deps/cad-venv/bin/python tools/make-cad-preview.py \
  assets/local/robot/native/assembly.json robots/example/robot.json \
  assets/local/robot/native/preview.json
```

Optimization operates separately on each component, material and connected mesh piece. It welds coordinates on a 1 μm grid, allocates triangles proportionally with a minimum per piece, and adaptively retries less reduction before retaining a piece unchanged. Default requested keep ratio is 0.06; output may retain more to satisfy bounds checks. Each piece's bounds must remain within 1 mm of the source. Those bounds checks do **not** guarantee surface error, feature retention or contact accuracy; inspect the visual preview. Outputs are binary STL material batches with per-component statistics, raw OBJ hashes, dependency versions and source metadata. All components and disconnected pieces remain represented. These are visual meshes; use separately verified geometry for collision or mass properties.

If an older failed export omitted its metadata, `convert-step.py SOURCE NEW_INVENTORY --inventory-only` recovers names/styles/counts without writing vertices. Use the same tessellation/material/sliver settings as the raw export. Supply its `assembly.json` to the optimizer alongside the raw OBJ directory. Material and component triangle counts must match; mismatches stop the pipeline. Inventory-only or oversized raw manifests cannot be passed directly to the preview-profile generator.

MuJoCo also limits each STL file to 200,000 faces. The lossless `pack-cad-meshes.py` step copies triangle records into balanced batches (default maximum 190,000 faces) and preserves colors; it rejects output needing more than 64 files. `--bodies bodies.json` additionally splits each material batch by the body its components were mapped to, so wheel geometry can be attached to the wheel bodies that rotate; every non-excluded component must be claimed by exactly one body. `--exclude-component ID` explicitly separates verified non-robot objects before packing. Exclusions are inventoried and retained component bounds determine the preview alignment; the source STEP and earlier full exports remain unchanged. Do not exclude robot hardware based solely on a filename pattern.
