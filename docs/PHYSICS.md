# Physics and realism

The goal is realistic, measurable drive response. V0 is a physically motivated model with provisional parameters, not a calibrated prediction for an unknown competition robot.

## Coordinates and units

SI throughout: meters, kg, seconds, radians, N, N·m, V. World/body at zero yaw: +X right, +Y forward, +Z up. Positive yaw is counterclockwise viewed from above (nose turns toward -X). Wheel rolling direction is unit vector d; positive wheel angular velocity means positive rolling speed along d (bottom surface velocity is opposite d). Axle a = (-d.y, d.x, 0). CSV headings are radians; display converts explicitly to degrees. External ratio G means motor-output revolutions per wheel revolution, so speed is divided by G and torque multiplied by G.

## Bodies and integration

MuJoCo handles a free six-degree chassis, gravity, wall/body collisions, and four hinged wheels. Total profile mass includes wheel mass; chassis mass is the remainder. Chassis box dimensions initially determine its inertia, which must later be replaced by measured/CAD-derived mass properties. Wheel inertia includes configurable reflected drivetrain inertia. Contact support uses a spherical envelope so omni-wheel roller detail does not cause chatter; visible wheel cylinders are visual only. This envelope is an approximation, especially against walls/obstacles.

Default fixed dt = 0.002 s, control dt = 0.010 s, implicit-fast integration. Validate smaller dt before accepting drive parameters. Collision solver settings are centralized and documented in the profile. No direct pose/velocity setting during driving.

## Motor

Initial output-shaft law: tau = stall_torque * (voltage / nominal_voltage - motor_speed / free_speed), limited by configurable maximum torque. Motor speed = wheel speed * G. Wheel drive torque = tau * G * efficiency. This represents back EMF and finite torque; it is not an exact V5 firmware model. Zero voltage in coast mode disconnects electrical braking; brake mode retains back-EMF damping. Mechanical bearing drag is configurable. Supply is fixed. V0 omits current regulation, thermal limiting, gear backlash and hold-position firmware. Parameters are versioned/calibratable, and provisional values are explicitly labeled.

VEX lists 100/200/600 RPM cartridges and 11W motors, but those labels alone do not define a measured torque-speed/firmware curve. Do not present provisional stall torque as an official spec. Native MuJoCo DC motor modeling is a future option when electrical/firmware measurements justify it; the initial configurable shaft law is intentionally smaller.

## Omni contact model

Use native normal contact forces with wheel-floor tangential friction disabled to avoid double-counting. At a currently active wheel-floor contact, compute contact-point velocity, rim speed, and slip along the projected wheel drive direction. Driven force Fd = mu_d * N * tanh(slip / slip_speed). Passive roller resistance Fr = -mu_r * N * tanh(v_roller / roller_slip_speed). Limit combined force to an ellipse. Add configurable rolling resistance opposing contact speed. Apply the tangential force at the physical contact point to the wheel body: MuJoCo carries both chassis translation and wheel reaction torque. Motor torque acts on the hinge. Slip changes wheel speed; airborne wheels spin without ground propulsion.

N is the previous completed tick's wheel-floor normal force, gated by current contact, so normal-load coupling has one timestep lag. Cold-start contacts acquire load after one tick. This explicit approximation needs convergence tests and is a known limit for impacts/fast load transfer. Reject propulsion on walls and inactive contact gaps. Loads are never permanently assumed to equal mg/4. World gravity supplies normal support; measured contact loads permit load transfer.

## Validation and known limits

Test forward/strafe/yaw symmetry, lower-friction traction limits, no airborne traction, speed response, coast versus brake, gravity/rest, wall stopping, deterministic reruns, and dt halving. A smooth slip law permits low-speed creep and requires measured fitting. Tire compliance, roller impacts, uneven terrain and real V5 closed-loop firmware are omitted. The empty 12-foot square is a development field, not an accurate Override layout.

Sources: [MuJoCo contact/solver model](https://mujoco.readthedocs.io/en/latest/computation/), [MuJoCo native simulation API](https://mujoco.readthedocs.io/en/latest/programming/simulation.html), [VEX cartridges](https://www.vexrobotics.com/276-4840.html), [VEX motor performance](https://kb.vex.com/hc/en-us/articles/360044325872-Understanding-V5-Smart-Motor-11W-Performance).
