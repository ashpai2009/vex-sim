# Visual realism target

The user's current priority is a Minecraft-like third-person follow view and ultra-realistic presentation. The original V0 graphics were a proof of mechanics. This update advances presentation; it does not claim that a generic procedural robot is the user's actual competition robot or that the empty field is Override.

## Implemented

- Default low chase camera follows both position and heading; mouse orbit/zoom, F recenter, C spectator orbit, O cycles views. The spectator preset frames the full field at a 42° downward angle; it does not replace the chase camera.
- Profile-backed camera distance/elevation/target offsets/smoothing; short-angle yaw wrapping and exponential smoothing.
- Open metal frame with through openings, hardware, four motors, electronics and cable routing.
- Visibly rotating two-row roller-style omni wheels. Individual roller spin is cosmetic, not simulated.
- Fine deterministic foam albedo, 36 tile seams, metal/acrylic perimeter, contact shadows and a neutral open studio backdrop. F3 cycles fast/studio/reflections; F5 requests native scene resolution.
- Pin and Cup render contours use 24 and 32 circumferential segments respectively. Their coarser collision geometry is unchanged, so the visual refinement does not change contacts.
- Chassis boxes combined into per-material triangle meshes, retaining geometric detail and flat normals with fewer draw calls.
- Optional offline STEP conversion preserves placements, part names and source colors; inventories source geometry defects and records conversion settings/hashes. Static previews explicitly disable unmapped physics.
- Local OBJ/binary STL visual assemblies on chassis/wheel/world bodies, explicit unit scale/alignment/colors/surface materials and path containment. The 1516X profile now distinguishes identified rubber and plastic from aluminum in specular response; the CAD RGBA stays intact.

The generated details are illustrative proportions, not official VEX part models. Visual objects use zero collision masks and mass; the earlier physics proxies/inertias remain unchanged. Geometry, grain and lighting are generated reproducibly, without redistributed official CAD.

## What ultra-realistic still needs

1. The user-provided 1516X STEP assembly is available locally. It still needs verified rigid-body/wheel/axis mapping plus measured mass/COM/inertia; an initial static whole-assembly preview does not complete this requirement.
2. Official Override geometry and verified placement, collision proxies for its static structures, then separately modeled interactive objects.
3. Accurate material/texture data. The current conventional MuJoCo OpenGL lighting is not a photorealistic material pipeline. Normal/roughness maps, richer surface effects and environment lighting would require a dedicated rendering path while keeping MuJoCo as the native physics backend.
4. Real driving measurements to fit motor/contact/braking behavior. More polygons do not validate physical predictions.

Current mesh imports do not load OBJ material libraries/textures, infer joints, create mechanisms or replace physics collision models. Rendering from a single whole-robot STL would leave its wheels visually rigid unless the export is split by body. See [CAD_IMPORT.md](CAD_IMPORT.md).

## Official field source

[VEX competition resources](https://www.vexrobotics.com/v5/competition) link to the [official field CAD archive](https://link.vex.com/docs/26-27/v5rc/field-cad). A direct local download attempt in this session returned HTTP 403. No complete official field archive was obtained or guessed into the scene. The user-provided robot STEP includes local Override game-kit geometry, which is explicitly separated from the robot-only preview. FreeCAD/Blender were not installed on the validation host; an isolated OpenCascade Python environment now supports optional offline STEP conversion. A locally obtained archive or OBJ/STL export is the next available source input; keep it in ignored local directories.

Native renderer settings are documented by [MuJoCo 3.4.0](https://mujoco.readthedocs.io/en/3.4.0/XMLreference.html). Future renderer decisions should be benchmarked against this laptop before adopting a new dependency.

## Demo rendering check (2026-10-02)

At a 2400 × 1600 window, the default adaptive scene rendered at 1200 × 800 and scaled up. A native-resolution smoke run rendered at 2400 × 1600 with two window samples. Both passed the simulator smoke route with 836 submitted scene geoms after the Pin/Cup refinement, but this host showed only about 5–6 FPS in those offscreen runs; window swap alone took roughly 104–115 ms per frame. Those numbers include concurrent development workloads and are not a stable GPU benchmark. Do not force native resolution as the default without repeatable frame-time evidence. The remaining blur and stair-stepped shadows are mainly raster and shadow-quality limits, not a lack of triangles in the imported robot CAD. The supplied reference images are studio CAD renders, so matching their material and lighting quality requires more than higher mesh resolution.
