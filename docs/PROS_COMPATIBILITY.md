# PROS compatibility (future)

Do not implement a shim in V0. First establish trustworthy mechanics and a stable device interface. A separate desktop library will implement only the PROS APIs used by actual robot code: Motor/MotorGroup, Imu, Rotation, Controller, delay and millis, then competition lifecycle and basic tasks if necessary.

Translate V5 units and reversing/braking semantics at this boundary. Simulator time drives delays and sensor updates. Cooperative deterministic scheduling is preferred for repeatable autonomous runs; arbitrary native tasks may need restrictions clearly documented. Keep ground truth separate from simulated device readings.

Compile competition source against either real PROS or the desktop facade with minimal target selection. Prove a small ordinary PROS program first. Then compile ordinary LemLib against the facade and implement missing PROS semantics there; never put LemLib-specific behavior into physics. Unsupported APIs must fail clearly rather than silently return fabricated values.
