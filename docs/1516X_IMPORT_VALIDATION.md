# 1516X local CAD validation

The user's Onshape AP242 `1516XBot.step` was read with pinned cadquery-ocp-novtk 7.9.3.1.1. Source CAD, all exported meshes, local profiles and framebuffer previews are gitignored; none are pushed to GitHub. Tooling, regression tests, plans and validation are committed after each completed subtask.

## Export and preparation

- Full assembly: 783 component instances, 24 source colors, 7,688,283 raw triangles. Absolute chord tolerance 0.25 mm, angular tolerance 15 degrees. Raw OBJ export was approximately 827 MiB, exceeding native byte limits.
- Sixteen source sliver faces remained unmeshable after tighter retries: total omitted area 2.31132 mm², largest 0.252032 mm². The explicit allowed threshold was 1 mm²; all omissions are recorded per component. These visual exports do not repair source geometry or qualify for mass/contact calculations.
- Adaptive reduction operates per component/color/connected piece, welds on a 1 μm grid, and retries more triangles when bounds change by over 1 mm. Bounds alone do not bound surface error. Original STEP remains available for verified collision/mass work.
- Full optimized assembly: 1,933,102 triangles, 92.2 MiB. Lossless packing yielded 30 STL files with fewer than 200,000 faces each, satisfying MuJoCo's STL parser limit and the profile's 32-file limit.
- The STEP also contains seven `276-9250` game-kit components, including loose pieces and a cup 13.6 cm below the wheel bottoms in the source pose. [VEX identifies this kit as Override field/game elements](https://www.vexrobotics.com/276-9250.html). IDs 59, 231, 232, 243, 345, 367 and 435 are excluded **only in the robot-only derived variant**, and the exclusions remain in its manifest. Full assembly exports/previews remain available. Their original pose must not dictate the robot's floor alignment or move rigidly with its chassis in later driving physics.
- Robot-only variant: 776 components, 1,467 connected material pieces, 23 retained colors, 1,847,127 triangles, 88.1 MiB, 29 packed STL files. Source bounds span 0.409689 × 0.443816 × 0.468516 m. These are whole visual bounds, not measured chassis dimensions, inertia or effective wheel radius.

## Native verification

All five native suites passed: configuration, native MuJoCo smoke, chase camera, physics and visual assets. Offline tests passed for STEP nested transforms/instances/names/colors/units/winding, preview floor alignment and native Euler agreement, mesh reduction with disconnected tiny-piece retention and count matching, and lossless packing/color retention/explicit exclusions/truncated-file rejection.

Both actual full-assembly and robot-only profiles loaded and rendered in the native GLFW/MuJoCo window. `--smoke` wrote the application's framebuffer and verified that physics controls remain disabled. The robot-only low third-person frame was inspected: upright robot, detailed CAD frame/electronics/gears/manipulator, corrected source-object separation, closer framing and approximately 48 FPS in the captured sample. This is a short run, not a sustained performance guarantee. The robot-only bounding minimum establishes static preview floor alignment; individual wheel contact and physical proxy agreement are not yet validated.

Normal example driving smoke also passed: third-person force-driven motion, pause, single step and reset. Headless driving rejects CAD-preview profiles before expensive model compilation. The simulation API independently rejects stepping them.

## Local launch

From the repository directory:

```sh
./build/vex-sim assets/local/robot/robot-only/preview.json
```

Full source-assembly preview: `assets/local/robot/native/preview.json`. Robot-only metadata: `assets/local/robot/robot-only/assembly.json`. Saved robot-only framebuffer: `assets/generated/1516X-third-person.png`. These files depend on the user's local CAD and are intentionally absent from a fresh clone.

## Remaining mapping

The inventory includes four 3.25-inch omni wheel components in diagonal placements. Visual STEP placements establish neither the effective rolling radius nor shaft orientation/motor assignment by themselves; verify drive axes, moving wheel/shaft membership and gearing. The imported robot is currently one static visual assembly. Mass/COM/inertia, collision proxies, actuated mechanisms, drive motor/cartridge settings and measured acceleration/braking/turning data remain to be configured and calibrated. The base example values are inactive placeholders in `cad_preview` mode. Conventional MuJoCo lighting remains; a photorealistic material renderer and full Override field are separate open goals.
