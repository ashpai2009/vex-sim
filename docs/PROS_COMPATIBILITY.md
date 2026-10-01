# PROS desktop compatibility

The intended user journey and execution design are in
[Run a team's own V5 program](TEAM_CODE_RUNTIME.md). The first compatibility
milestone is an ordinary PROS competition program compiled for the host against
virtual V5 devices, without editing that program's source.

The facade must match the PROS functions used by the tested project, including
motor commands and feedback, IMU, rotations, controller, digital outputs,
`millis`, `delay`, competition entry points and a deliberately defined subset of
tasks. All timing follows simulation ticks. Motor outputs feed the existing
physics model; device reads return simulated sensor values. Missing calls fail
at build or at runtime with a named diagnostic. Do not silently supply dummy
sensor values or skip a library's PID/odometry logic.

A PROS-only facade can also support libraries such as LemLib and EZ-Template when
their source builds on macOS. VEXcode projects need a separate facade backed by
the same simulator device layer. The native plug-in described in
[CUSTOM_AUTONOMOUS_CODE.md](CUSTOM_AUTONOMOUS_CODE.md) remains the working path
for portable C++ and custom adapters while original-code compatibility is built.
