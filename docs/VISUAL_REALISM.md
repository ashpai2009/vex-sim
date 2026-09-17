# Visual realism target

The user's current priority is a Minecraft-like third-person follow view and ultra-realistic presentation. The original V0 graphics were a proof of mechanics. This update advances presentation; it does not claim that a generic procedural robot is the user's actual competition robot or that the empty field is Override.

## Implemented

- Default low chase camera follows both position and heading; mouse orbit/zoom, F recenter, C free orbit, O overhead.
- Profile-backed camera distance/elevation/target offsets/smoothing; short-angle yaw wrapping and exponential smoothing.
- Open metal frame with through openings, hardware, four motors, electronics and cable routing.
- Visibly rotating two-row roller-style omni wheels. Individual roller spin is cosmetic, not simulated.
- Fine deterministic foam albedo, 36 tile seams, metal/acrylic perimeter, shadows and a neutral practice room.
- Chassis boxes combined into per-material triangle meshes, retaining geometric detail and flat normals with fewer draw calls.
- Local OBJ/binary STL visual assemblies on chassis/wheel/world bodies, explicit unit scale/alignment/colors and path containment.

The generated details are illustrative proportions, not official VEX part models. Visual objects use zero collision masks and mass; the earlier physics proxies/inertias remain unchanged. Geometry, grain and lighting are generated reproducibly, without redistributed official CAD.

## What ultra-realistic still needs

1. Actual robot CAD exported per rigid assembly, including wheels as separate parts, plus real dimensions/mass/COM/inertia.
2. Official Override geometry and verified placement, collision proxies for its static structures, then separately modeled interactive objects.
3. Accurate material/texture data. The current conventional MuJoCo OpenGL lighting is not a photorealistic material pipeline. Normal/roughness maps, richer surface effects and environment lighting would require a dedicated rendering path while keeping MuJoCo as the native physics backend.
4. Real driving measurements to fit motor/contact/braking behavior. More polygons do not validate physical predictions.

Current mesh imports do not load OBJ material libraries/textures, infer joints, create mechanisms or replace physics collision models. Rendering from a single whole-robot STL would leave its wheels visually rigid unless the export is split by body. See [CAD_IMPORT.md](CAD_IMPORT.md).

## Official field source

[VEX competition resources](https://www.vexrobotics.com/v5/competition) link to the [official field CAD archive](https://link.vex.com/docs/26-27/v5rc/field-cad). A direct local download attempt in this session returned HTTP 403. No official CAD was obtained or guessed into the scene. FreeCAD/Blender were not installed on the validation host. A locally obtained archive or OBJ/STL export is the next available source input; keep it in ignored local directories.

Native renderer settings are documented by [MuJoCo 3.3.7](https://mujoco.readthedocs.io/en/3.3.7/XMLreference.html). Future renderer decisions should be benchmarked against this laptop before adopting a new dependency.
