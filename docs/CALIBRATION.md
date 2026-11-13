# Calibration strategy

Use the [measurement protocol](MEASUREMENT_PROTOCOL.md) to replace estimates systematically. Geometry from CAD and drawings is useful evidence; masses, motor curves, materials, flexwheel pressure and exact loaded seating still require real measurements.

Measure total/moving mass, COM, inertia, rolling radius, gearing, lift travel/deployment and wrist zero first. Record battery conditions and timestamped motor/sensor telemetry with independent video position. Run straight, strafe, turn, coast/brake and mechanism cycles at several commands and payloads.

Fit motor response and losses against known mass, then traction, passive roller resistance and stopping behavior. Fit Pin/Cup contact and nesting against tip, slide, roll, drop and stack measurements. Check shaft load and equal reaction during feeding/holding; do not conceal geometric conflicts by weakening contacts or adding falling impulses.

Keep raw data, fit revision, source uncertainty and versioned profiles. Validate with held-out runs and report distance, heading, time, pose and piece-position errors. Check smaller timesteps for the populated robot/payload after parameter changes using `tools/check-mechanism-timestep.py`. Numerical convergence establishes a modeled limit, not real-world transfer accuracy.

The current profile remains provisional until independent real-robot comparisons pass agreed tolerances. Drive response (motor response, acceleration, braking, steering balance) now has an automatic fit-and-validate workflow on the driver-evaluation runs: see [drive response calibration](DRIVE_RESPONSE_CALIBRATION.md). Grip, slip and mechanism fitting, and the in-app calibration workspace, remain future tools.
