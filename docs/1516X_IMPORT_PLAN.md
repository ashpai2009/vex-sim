# 1516X robot import

The user supplied `assets/local/robot/1516XBot.step`, an Onshape AP242 assembly. Source CAD and generated robot assets stay local and gitignored. Commit and push after each completed implementation subtask.

1. Add a reproducible offline OpenCascade STEP conversion tool in an isolated Python environment. Preserve assembly transforms, names and source colors; record source hash, converter version, tessellation settings and geometric bounds. Output a component inventory and material-batched OBJ files suitable for the native renderer. Do not infer joints or mass from names.
2. Validate conversion on a small synthetic assembly before converting the user's assembly. Check units, placement, face orientation and color grouping. Inspect the real robot preview to establish ground plane and forward direction.
3. Create a local visual preview profile with explicit alignment and camera framing. Verify native mesh loading and render the actual assembly. Keep the preview clearly labeled if it still uses provisional physics or a single rigid visual assembly.
4. Use the component inventory to identify drive wheels and mechanisms. Map rotating visual parts to matching bodies only after verifying their axes and membership. Add the required drivetrain model and collision shapes in separate working commits; do not apply the example X-drive to a different real drivetrain as though it were calibrated.
5. Validate geometry/proxies and obtain measured robot mass, gearing, motor configuration and drive-response data for calibration. Actual drivetrain/mechanism physics and a richer material renderer remain separate milestones from visual CAD import.

Acceptance for the initial import: source assembly opens, visible shape/colors survive export, generated files remain within native mesh limits, the third-person view frames the robot, and all native regression suites still pass. Report visual fidelity and remaining physical limitations independently.
