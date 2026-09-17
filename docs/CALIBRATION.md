# Calibration plan

Collect real robot total mass, wheel diameter/material, wheel positions, COM, drivetrain type, cartridge RPM, external reduction, motor count and brake setting. Profile placeholders are not measurements.

Log timestamp, applied voltage, encoder positions/RPM, position/heading and velocities. Run straight, strafe, turn, coast/brake and combined motion tests on the actual foam field at several commands. Measure distance/time independently of wheel odometry to observe slip. Repeat runs with consistent battery conditions and record uncertainty.

Fit radius/reduction and free speed from steady motion, motor response/efficiency from acceleration, slip and roller resistance from lateral/combined motion, bearing/electrical braking from stopping. Fit mass/inertia from measurements before compensating for them with friction. Use held-out runs for validation to avoid tuning only one maneuver.

Future tools will compare real/sim CSV and optimize identifiable parameters. Report speed, acceleration, stopping-distance and heading errors. Keep fitted profiles separate from the provisional example and retain source data/version metadata.
