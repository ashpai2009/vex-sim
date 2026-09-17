# 1516X local CAD validation

The user's Onshape AP242 `1516XBot.step` was read with pinned cadquery-ocp-novtk 7.9.3.1.1. Source CAD, all exported meshes, local profiles and framebuffer previews are gitignored; none are pushed to GitHub. Tooling, regression tests, plans and validation are committed after each completed subtask.

## Export and preparation

- Full assembly: 783 component instances, 24 source colors, 7,688,283 raw triangles. Absolute chord tolerance 0.25 mm, angular tolerance 15 degrees. Raw OBJ export was approximately 827 MiB, exceeding native byte limits.
- Sixteen source sliver faces remained unmeshable after tighter retries: total omitted area 2.31132 mm², largest 0.252032 mm². The explicit allowed threshold was 1 mm²; all omissions are recorded per component. These visual exports do not repair source geometry or qualify for mass/contact calculations.
- Adaptive reduction operates per component/color/connected piece, welds on a 1 μm grid, and retries more triangles when bounds change by over 1 mm. Bounds alone do not bound surface error. Original STEP remains available for verified collision/mass work.
- Full optimized assembly: 1,933,102 triangles, 92.2 MiB. Lossless packing yielded 30 STL files with fewer than 200,000 faces each, satisfying MuJoCo's STL parser limit and the profile's file limit.
- The STEP also contains seven `276-9250` game-kit components, including loose pieces and a cup 13.6 cm below the wheel bottoms in the source pose. [VEX identifies this kit as Override field/game elements](https://www.vexrobotics.com/276-9250.html). IDs 59, 231, 232, 243, 345, 367 and 435 are excluded **only in the robot-only derived variant**, and the exclusions remain in its manifest. Full assembly exports/previews remain available. Their original pose must not dictate the robot's floor alignment or move rigidly with its chassis in later driving physics.
- Robot-only variant: 776 components, 1,467 connected material pieces, 23 retained colors, 1,847,127 triangles, 88.1 MiB, 29 packed STL files. Source bounds span 0.409689 × 0.443816 × 0.468516 m. These are whole visual bounds, not measured chassis dimensions, inertia or effective wheel radius.

## Native verification

All five native suites passed: configuration, native MuJoCo smoke, chase camera, physics and visual assets. Offline tests passed for STEP nested transforms/instances/names/colors/units/winding, preview floor alignment and native Euler agreement, mesh reduction with disconnected tiny-piece retention and count matching, and lossless packing/color retention/explicit exclusions/truncated-file rejection.

Both actual full-assembly and robot-only profiles loaded and rendered in the native GLFW/MuJoCo window. `--smoke` wrote the application's framebuffer and verified that physics controls remain disabled. The robot-only low third-person frame was inspected: upright robot, detailed CAD frame/electronics/gears/manipulator, corrected source-object separation, closer framing and approximately 48 FPS in the captured sample. This is a short run, not a sustained performance guarantee. The robot-only bounding minimum establishes static preview floor alignment; individual wheel contact and physical proxy agreement are not yet validated.

Normal example driving smoke also passed: third-person force-driven motion, pause, single step and reset. Headless driving rejects CAD-preview profiles before expensive model compilation. The simulation API independently rejects stepping them.

## Local launch

From the repository directory:

```sh
./build/vex-sim assets/local/robot/robot-only/preview.json   # static preview
./build/vex-sim assets/local/robot/robot-bodies/robot.json   # mapped, driving
```

Full source-assembly preview: `assets/local/robot/native/preview.json`. Robot-only metadata: `assets/local/robot/robot-only/assembly.json`. Saved framebuffers: `assets/generated/1516X-third-person.png` (static preview) and `assets/generated/1516X-mapped-driving.png` (mapped bodies driving under physics). These files depend on the user's local CAD and are intentionally absent from a fresh clone.

## Body mapping and driving profile

`tools/map-assembly.py` mapped the robot-only export to a chassis and four wheel bodies, and all ten of its checks passed. The four 3.25-inch omni wheels sit on 45-degree radial axles at a common height, giving drive angles 45/135/135/45, a 229.0 mm track, a 256.4 mm wheelbase and a 41.38 mm rolling radius from the manufacturer's stated 260 mm travel, which agrees with the modelled outer diameter to 0.11 mm. The axle axis is recovered from the placements by conditioning of the mixing matrix, not from part names; see [BODY_MAPPING.md](BODY_MAPPING.md). The remaining 772 components stay rigid on the chassis until their mechanisms are mapped individually.

Geometric drivetrain evidence, recorded for review and **not confirmed by the team**: each corner carries a 72T gear on the wheel axle meshing with a 36T gear at 57.5 mm against a 57.15 mm nominal centre distance, implying a 2:1 wheel-side reduction, and the inventory holds four 276-4840 motors at the drivetrain plane, one per corner, alongside three more 11 W and two 5.5 W motors higher in the assembly. CAD part names do not establish the installed cartridge, the wired motor count or motor reversal settings.

The generated profile drives on its own wheels with a 600 rpm cartridge through that 2:1 reduction (300 rpm wheels, 1.30 m/s unloaded) and a provisional 8.0 kg mass. Its chassis collision proxy is a single box whose floor is 18 mm above the wheel contact plane; 21 chassis components reach below that floor and one sprocket reaches 2.66 mm below the wheels themselves, so contact results near the floor are not trustworthy yet. Packed meshes were re-split per body, so the CAD wheels rotate with their hinges; headless runs with and without the meshes produce identical trajectories, confirming the imports stay render-only. The profile names eleven provisional parameters, which the overlay and headless runner print.

## Remaining mapping

Mass, centre of mass and inertia are still unmeasured, the mechanism joints are unmapped, and no acceleration, speed, turning or stopping result has been compared against the real robot. Measured drive data and the team's confirmation of cartridge, gearing, motor count and mass are the gate before this profile may be called calibrated. Conventional MuJoCo lighting remains; a photorealistic material renderer and full Override field are separate open goals.
