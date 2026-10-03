# Robot profile, schema version 1

Copy `robots/example/robot.json` to a new robot directory and edit values; no engine recompilation is required. Core physics/input fields are required; `camera` and `visual_meshes` are optional. Unknown additional fields are ignored. Unsupported schema/drivetrain types, missing fields, malformed JSON and invalid physical values fail with the profile filename and reason. Version must be integer 1. `drivetrain_type` is `x_drive` (exactly four wheels spanning X, Y and yaw) or `tank` (two to eight wheels, all rolling fore-aft; a strafe command does nothing, as on the real base).

The example is intentionally provisional. Apart from unit definitions and the nominal cartridge speed, its robot/motor/material values are assumptions. Mass is the whole robot including four wheels. Chassis mass is the remainder after wheel bodies, the full moving assembly and chassis-parent rollers; intermediate stages and wrist rollers are included in the moving assembly. Without `com_offset_m` and `chassis_inertia_kg_m2` a uniform box of `width_m` x `length_m` x `height_m` sets chassis inertia about the body origin.

| Parameters | Meaning / units |
| --- | --- |
| `mass_kg` | Total mass, kg |
| `width_m`, `length_m`, `height_m` | Chassis collision box dimensions, m |
| `wheel_radius_m`, `wheel_width_m`, `wheel_mass_kg` | Wheel radius/visual width/mass |
| `wheel_axial_inertia_kg_m2`, `wheel_radial_inertia_kg_m2` | Wheel rigid-body inertias, kg·m²; must satisfy triangle inequality |
| `reflected_inertia_kg_m2` | Motor/gearing inertia reflected to each wheel hinge, kg·m²; separate from body inertia |
| `wheel_offset_z_m` | Wheel hub height relative to chassis center |
| `wheels` | X-drive: four entries in FL/FR/RL/RR order. Tank: two to eight, every `drive_angle_deg` 90. Each has hub `x_m`,`y_m`, rolling `drive_angle_deg` measured from body +X toward +Y, optional `coupled_to` for a 1:1 chained wheel, and optional `tread`: `omni` (default) or `traction` |
| `timestep_s`, `control_period_s` | Fixed physics/control periods; control must be an integer multiple |
| `contact_time_s` | Contact solver reference time, >= 2 physics steps |
| `gravity_m_s2` | Positive downward gravity magnitude |
| `field_side_m`, `wall_height_m`, `wall_thickness_m` | Development field dimensions; 3.6576 m = 12 ft |
| `collision_friction` | Native body/perimeter friction; wheel-floor tangential friction is explicitly disabled |
| `nominal_voltage_v`, `supply_voltage_v` | Motor curve reference and fixed supplied voltage |
| `free_speed_rpm`, `stall_torque_nm`, `max_torque_nm` | Cartridge/output-shaft motor law, provisional until measured |
| `external_ratio`, `efficiency` | Motor-output rev / wheel rev, torque efficiency in (0,1] |
| `bearing_drag_nm_per_rad_s` | Per-wheel mechanical viscous drag |
| `drive_friction`, `roller_friction` | Driven and passive roller traction coefficients |
| `slip_speed_m_s`, `roller_slip_speed_m_s` | Smooth contact law scales; higher values mean softer traction near zero slip |
| `rolling_resistance`, `resistance_speed_m_s` | Additional force/normal-load coefficient and smoothing speed |
| `start_x_m`,`start_y_m`,`start_z_m`,`start_heading_deg` | Initial free-body pose; can start above floor to test gravity |
| `drive_keys` | Six unique uppercase letters: forward, reverse, right, left, CCW, CW; app hotkeys P/N/R/B/C/O/F/V are reserved |
| `input_scale` | Driver command scale in (0,1] |
| `brake` | Default electrical brake at zero command; false disconnects motor damping |

For a traction tread the contact model uses `drive_friction` laterally, so a tank resists sideways movement and pays more scrub during a turn. Omni wheels use `roller_friction` laterally. These coefficients are model parameters, not measured constants for every tile or wheel. Set each wheel's tread to match the real robot; Robot Studio's STEP path offers the same choice, while X-drive requires omni rollers. Confirm coast distance, lateral shove and point turn on a dry field before claiming calibration.

The four wheel Jacobian must span X/Y/yaw. Rolling direction and hinge sign are derived together. Positive command uses positive rolling speed. Reduction divides free wheel speed and multiplies torque. The motor port map, reversing, equal drive motor counts and compatible gamepad bindings are implemented; see the optional fields below.

Optional `physics` is `"detailed"` (the default) or `"standard"`. Detailed reads every friction, drag, efficiency and inertia figure from the profile. Standard keeps only what a team knows about its robot (mass, size, wheel layout and size, cartridges, gearing, mechanism masses and travel) and fixes the rest to one shared set for every robot: `drive_friction` 0.9, `roller_friction` 0.035, slip speeds 0.12/0.06 m/s, `rolling_resistance` 0.012 at 0.05 m/s, `bearing_drag_nm_per_rad_s` 0.001, drive `efficiency` 0.85, `collision_friction` 0.4, 12 V, mechanism efficiency 0.8, lift damping 6 N s/m, claw damping 0.35 N m s, and the fixed 500 Hz clock. Drive stall torque is the V5 specification (2.1 N m × 100 / cartridge rpm). Rotor inertia is 5×10⁻⁴ kg m² at a 600 rpm output, reflected through the cartridge and `external_ratio`. Wheel inertia is 0.6 m r² axially. `free_speed_rpm` comes from the drive motors when it is omitted; `wheel_mass_kg`, field, start and `brake` keys take defaults. Setting any fixed key under standard physics is an error rather than an override, so no profile can quietly tune it. The constants are typical values, not measurements. On the 1516X HoloLib autonomous, a drive friction of 0.6 or 1.2, three times the rolling or roller resistance, or 8 kg instead of 6.44 kg each moved the final pose by under 0.5 in and 3° (run time changed by up to 1 s): the team's PID loops absorb them.

Optional `com_offset_m` is the chassis centre of mass in body axes, default `[0,0,0]`, and must lie inside the chassis extents. Optional `chassis_inertia_kg_m2` is the diagonal chassis inertia about that centre of mass, in body axes, excluding the four wheel bodies; each entry must be positive, satisfy the triangle inequality and stay below the chassis mass at its largest extent. Supplying it replaces the uniform-box estimate. Both describe the chassis body only; wheel inertias stay separate.

Optional `collision_boxes` is an array of up to 64 chassis proxies, each `{"size_m": [x,y,z], "position_m": [x,y,z], "heading_deg": 0}` in body axes. `heading_deg` rotates the box around local Z and must be finite within ±360°. Omitting it keeps the single box from `width_m`/`length_m`/`height_m` at the body origin. No proxy may reach below the wheel contact plane at `wheel_offset_z_m - wheel_radius_m`, so the robot is always carried by its wheels rather than by its frame. Proxies are boxes by design: render meshes are never used as collision geometry.

Optional `provisional` is an array of up to 32 parameter names that are not yet measured. They are printed by the headless runner and shown in the GUI overlay, replacing the generic provisional banner, so an uncalibrated profile states exactly which of its values are assumptions. It changes no physics.

Optional `sensors.odometry` models the robot's own position estimate: `enabled`, `update_hz` (default 100, capped at the physics rate) and `use_imu_heading` (default true, which requires `sensors.imu` enabled). It integrates encoder deltas through the X-drive kinematics the team's `EncoderEKFOdometry` uses, and reports `state.odometry` separately from ground truth along with `error_m`, the distance between them. The estimate drifts whenever a wheel slips, because it counts wheel turns the robot never converted into motion. It is not a replica of their EKF: the simulator integrates directly, so the two agree on clean motion but not on filter response under slip.

Wheel encoders are reported per wheel as `encoder_deg` and `encoder_rpm`, in motor-shaft units past `external_ratio`, continuous rather than wrapped, and zeroable with `tare_encoders()` as a V5 program's tare does.

Optional `sleep_tolerance` (default 0.005, range (0, 0.1]) is the MuJoCo velocity threshold below which a game piece may sleep. It applies to Override fields only. Raising it settles pieces sooner and cuts solver work; raising it too far freezes a piece that is still genuinely moving, so change it with a measured settling check rather than by feel.

Optional `motors` is the robot's port map: each entry needs `name`, `port` (1..21, unique, or `null` for a mechanism motor whose port the team has not decided; it still drives its mechanism but no team program can address it, and a drive motor may not be null), optional `power_w` (`11` default or `5.5`; a 5.5 W motor needs `cartridge_rpm` 200 and is refused as a drive motor, because the drive law has one 11 W curve), `cartridge_rpm` (100, 200 or 600), `assignment` (`wheel0`..`wheel3` or a mechanism name) and optional `reversed`. Drive motors must all use the same cartridge as `free_speed_rpm`, every wheel needs the same motor count, their torques add, and motors on one wheel must agree about `reversed`. A reversed drive motor drives that corner backwards, exactly as miswiring would. Mechanism assignments are recorded but are not yet wired to individual mechanism motors.

Optional `mechanisms` describes a cascade `lift` and a `claw`; see [DRIVER_SETUP.md](DRIVER_SETUP.md) for the actual team controls and [PHYSICS.md](PHYSICS.md) for their approximations. The lift is one linear gearing from motor through `gear_ratio`, `spool_radius_m` and `stage_multiplier` to the carriage, with gravity feedforward and station keeping; the claw is a hinge between `min_angle_deg` and `max_angle_deg` that captures a game piece within `intake_reach_m` while its intake runs. The profile is rejected if the lift's stall force cannot hold its own carriage.

Optional `controls` sets the driver model: `device` (`auto`, `keyboard`, `gamepad`), `field_centric`, `movement_curve` and `rotation_curve` (`deadband`, `exponent`, `minimum_output` as fractions of stick travel), `heading_hold` (`kp`, `ki`, `kd` in joystick counts per degree, `max_output_counts`, `tolerance_deg`, `settle_s`), stick bindings `forward`/`strafe`/`turn` (`axis` plus `invert`) and `buttons`. Optional `mechanism_keys` accepts six or eight unique uppercase letters: lift up/down, claw up/down, floor intake/eject, then optional independent gripper in/out. With `wrist_presets` the two claw keys select 0°/−90° and both +10°. With `coupled_intakes`, floor keys drive the floor and claw together; the final two keys are unused for independent gripping.

Optional `sensors.imu` models a V5 inertial sensor: `enabled`, `port` (1..21), `update_hz` (default 100), `noise_deg`, `drift_deg_per_s`, `calibrate_s` and `seed`. Its reading is deliberately separate from ground truth. `rotation_deg` is continuous and unwrapped, matching what PROS `get_rotation` returns and what odometry integrates; `heading_deg` is the same value wrapped into [0, 360). Both run clockwise from the field's forward axis, the opposite sense to the simulator's counterclockwise ground-truth heading, matching HoloLib's `vexToMathRadians` conversion of `90 - vexDegrees`. Noise is drawn from a seeded generator so a run repeats exactly, and drift is a constant rate bias, which is the error a real IMU mostly suffers. During `calibrate_s` after a reset the sensor reads zero and reports `calibrating`. `mounted_upside_down` (default false) models a face-down IMU, which reads yaw with the opposite sign so its heading increases counterclockwise; set it when the real robot's code compensates for that (HoloLib's `thetaOutputScale = -1`, for example). It changes only the device reading; the simulator's own odometry estimate stays clockwise.

Optional `field_file` names a field definition beneath the profile directory; see [FIELD.md](FIELD.md).

Optional `camera` settings are `distance_m` (default 1.15), `elevation_deg` (-20), `target_height_m` (0.07 above chassis origin), `lookahead_m` (0.12 forward), and `smoothing_s` (0.08). Each key may be omitted independently. Distance is 0.4..8 m; elevation -65..-5 deg; smoothing (0,2] s; offsets [0,2] m.

Optional `visual_meshes` is an array of up to 96 local OBJ/binary STL assemblies. Each declares `body` and profile-relative `file`; `scale`, `position_m`, `rotation_deg`, `rgba`, and render-only `material` have defaults. See [CAD_IMPORT.md](CAD_IMPORT.md) for exact semantics, limits and examples. Scale/alignment affects appearance only.

Treat reflected inertia and slip scales as physical/calibration parameters. An arbitrary tiny inertia paired with stiff traction can make explicit contact forces unstable even when the profile is syntactically valid. Run the tests and timestep comparison for changed profiles. Parser validation does not prove numerical stability or measured realism.

`cad_preview` is an optional boolean, default false. True denotes a static imported CAD inspection profile with unverified physics mapping: stepping/headless driving is rejected, default wheel visuals are hidden, and the GUI exposes camera inspection controls with physics-disabled overlays. Base drivetrain/mass values are required by the schema for model construction but are inactive placeholders in this mode. See docs/CAD_IMPORT.md for offline STEP conversion and preview alignment.

## Paired lift, aperture and roller coupling

Lift `channels` counts moving sections including the final carriage; 1516X uses 2 moving sections plus its fixed pair. `stage_mass_kg` per intermediate pair is included in `carriage_mass_kg`; final mass excludes the wrist and intermediate sections. `stage_size_m`, `stage_com_offset_m`, `inertia_size_m` and `com_offset_m` optionally replace the generic inertia/COM estimates.

Lift `collision_boxes` apply in the final carriage frame. `stage_collision_boxes` apply in each intermediate body frame, whose rest origin is `position_m` with Z reduced by `size_m[2]/2`. Each accepts up to eight positive finite boxes. Omitting them retains the generic carriage proxy and visual-only intermediate rails. These massless proxies do not alter explicitly specified inertia.

Claw `grip_position_m` overrides the generic site. `floor_intake_direction` is ±1 in chassis Y. Feed reach, speed and force cap corridor assistance. Optional `collision_boxes` supplies up to sixteen wrist-local boxes; alternatively `collision_aperture` specifies positive `radius_m`, plate `size_m` and `position_m`, leaving a circular opening in local XY. Choose only one representation. The rigid circular rim remains active for held pieces; flexwheel compliance is scoped separately.

Rollers declare `name`, `parent` (`chassis`/`claw`), `command`, `position_m`, radius, width, mass and cartridge. `linked_to` names an earlier or later source roller; signed nonzero `chain_ratio` relates output to input speed. Couplings transmit load and remove the linked roller's independent motor. Missing sources and cycles are rejected. Wheels on one shaft use +1; opposite shafts can use −1. Rear ratio/polarity in 1516X is provisional.

`controls.wrist_presets` selects latched three-pose wrist input. `controls.coupled_intakes` shares intake commands and the one-Pin/one-Cup claw capacity. `physics_threads` is an integer 1–8, default 1; 1516X currently uses 2. `model_cache` defaults true, loading a compiled model keyed by generated XML, MuJoCo version and local mesh metadata; false forces compilation. Graphics quality does not change these physical settings.

Claw `reach_extension_m` defaults to zero and accepts 0–0.15 m. It moves the entire wrist and its rollers forward, with visible supports connecting the original carriage mount to the new hinge. The actual practice profile uses 0.05 m to clear the Goal approach limit. This is a simulated mount change, not a measurement from the supplied STEP. It is provisional until loaded reach is measured.

`keep_upright` (default false) selects a chassis constrained to X/Y translation, yaw and a small vertical contact allowance. The 1516X practice profile enables it at the owner’s request. This prevents flips explicitly; use false for free-body balance calibration.

## Imported mechanisms: `bodies` and `controls.actions`

The frames, units, joint direction and gear-ratio sign these fields use, and the file
each one arrives from, are set out in [the import contract](IMPORT_CONTRACT.md).

The `mechanisms` block above is the 1516X's own lift and claw, hand-built and calibrated. `bodies` is how every other robot states its mechanisms instead of being forced into that shape. A four-bar, a turret, a two-stage arm, a tilting hopper and a cascade are all the same thing here: a parent, an axis, a pivot, measured travel, and a ratio to the motor that drives it. The two coexist; a profile that has no `mechanisms` block pays nothing for its existence.

`bodies` is an array of up to 24 entries, each hanging off `chassis` or off another entry:

| Key | Meaning |
| --- | --- |
| `name` | Unique, and the name a `visual_meshes` entry attaches to. `lift`, `claw` and `wrist_mount` are only taken when the built-in mechanisms are enabled |
| `parent` | `chassis`, or another body. Cycles are rejected |
| `joint` | `hinge`, `slide` or `fixed` |
| `axis` | Joint axis **in the parent frame**, which is the frame CAD reports a pivot in. Normalised on load, and carried into the body frame if `rest_rotation_deg` is non-zero |
| `pivot_m` | Joint origin in the parent frame, at rest |
| `rest_rotation_deg` | Body orientation at rest relative to the parent, Euler XYZ |
| `min`, `max`, `start` | Travel and resting pose in the joint's own units: **degrees for a hinge, metres for a slide**. Always measured; a CAD pivot axis states where a joint is and never how far it turns |
| `mass_kg`, `com_offset_m`, `inertia_size_m` | Mass, its centre in the body frame, and the extents it is spread over. `inertia_size_m` is required: a mass with no extents has no inertia |
| `collision_boxes` | Up to 8 body-local proxies, same shape as the chassis ones. Boxes by design; render meshes are never collision geometry |
| `command` | The action name this joint answers to. Omitted leaves it passive: it still moves, nothing drives it |
| `joint: "builtin"` | Only in a body manifest, never in a profile: `chassis` and `wheel0..wheel3` are bodies the engine already owns and moves, and the manifest only says which CAD components ride on them |
| `motors`, `cartridge_rpm`, `efficiency` | The V5 motors geared to it. `motors` must match how many entries in `motors` are assigned to this body |
| `output_per_motor_rev` | Joint revolutions per motor revolution for a hinge; metres of travel per motor revolution for a slide. A 12T driving a 60T is `0.2`; a 38 mm spool through 1:1 is `0.2393` |
| `damping`, `hold`, `hold_kp`, `hold_kd` | Joint damping, and whether the joint holds the pose it was left at. Zero gains derive them from the joint's own stall |
| `reflected_inertia` | Rotor inertia reflected to the joint. Zero derives it from the gearing, which is almost always right |
| `linked_to`, `link_ratio` | Rigidly tie this joint to another at a fixed ratio: a cascade stage, a chained roller, a linked four-bar side. A linked joint follows and cannot also be driven. Between two hinges or two slides the magnitude is 0.05–20; a hinge following a slide (or the reverse) is radians per metre, 0.001–1000 |
| `motor_power_w` | `11` (default, a cartridge motor) or `5.5` (276-4842, fixed 200 rpm, so `cartridge_rpm` must be 200). The 5.5 W stall torque is taken as half the 11 W 200 rpm figure, the ratio of rated powers; it is a nominal value, not a measured curve. Every motor wired to the body must state the same `power_w` |
| `continuous` | A hinge with no end stop (a roller, flex-wheel or toggle shaft). `min`/`max` then only bound the display; `hold` must be false |
| `ratchet_from`, `ratchet_direction` | A one-way clutch. The body has no `command` or motor of its own: while the command of body `ratchet_from` has the sign `ratchet_direction` (1 or -1), that body's motor drives this joint through `output_per_motor_rev`; the other way it slips and the joint coasts to rest (a fixed 0.1 s spin-down of its own geared inertia, a model constant). `hold` must be false. A claw whose motor closes the jaws and spins its flex wheels inward, but opens without spinning them, is a jaw hinge with the command and a continuous flex-wheel hinge with `ratchet_from` the jaw. Torque is not split between the two paths, so a jaw at its stop does not slow the flex wheels |
| `actuator`, `pneumatic_force` | `motor` (default) or `pneumatic`. A pneumatic body is a solenoid-fed cylinder: it drives to `min` or `max` with a fixed push (`pneumatic_force`, N for a slide, N m for a hinge; 0 takes 50 N / 3 N m), needs no motor, and tops out near 1.5 m/s or 15 rad/s |

The derived figure is one number standing in for every V5 motor, so a joint that uses it
is recorded as provisional and named at every run; measure and state `reflected_inertia`
for a mechanism whose response you care about. Reflected inertia is not optional physics. A reduction multiplies rotor inertia by the square of the ratio, so a 20:1 arm carries far more of its motors' inertia than of its own link's. Leaving it out lets an undamped geared joint gain hundreds of degrees per second in one 2 ms step at stall, bounce off both limits, and read as a mechanism that cannot move at all. The derived value uses 5 × 10⁻⁴ kg·m² per motor at its own output shaft, which is what the drivetrain's measured `reflected_inertia_kg_m2` of 0.002 implies behind its 2:1 reduction.

Holding is done against the solver rather than against the geometry: at zero command the joint cancels its own `qfrc_bias` and closes the remaining error. Nothing in that path has to know the mechanism's shape, which is what lets an arbitrary linkage hold station.

`controls.actions` is how the driver reaches them: up to 32 bindings of `action` (a body's `command`) to one of three inputs, plus a signed `value`:

- `buttons` — a list; all must be held at once.
- `key` — one uppercase A-Z, an **alternative** to the buttons and not a condition on them, so the same binding says "R1 on the controller, or I on the keyboard".
- `axis` — `left_x`, `left_y`, `right_x`, `right_y`, `trigger_l` or `trigger_r`, with a `deadband` (default 0.05). The command is proportional to how far the axis is pushed, rescaled past the deadband so it does not start with a step. An axis binding is neither shadowed by a chord nor shadows one, and it cannot also be latched: an axis says how hard to run, not where to stop.

A binding may also `latch` with a `target` pose in the joint's own units, which persists after the button is released. On a pneumatic body a binding may instead `toggle`: each press flips the piston to its other end, and holding the button does not flip it again.

The buttons a mechanism may name are the twelve a V5 Controller actually has: `a`, `b`, `x`, `y`, `l1`, `r1`, `l2`, `r2` and the four d-pad directions. `start` and `back` are deliberately excluded even though a desktop gamepad has them and the app's own brake/reset/pause/recenter may use them — a mechanism bound to a button the real controller lacks works in practice and cannot exist on the robot.

Every button in a chord must be held for its binding to fire, and **a binding whose button set is a strict subset of another matching binding's is shadowed and does not fire**. That is what makes a chord a gesture of its own: bind L1 to "wrist down", L2 to "wrist up" and L1+L2 to "wrist to match-load", and holding both runs only the third. Without the shadowing rule the two single-button bindings would both fire and their +1 and −1 would cancel, so the chord would silently do nothing. Shadowing compares button sets rather than counting buttons, so an unrelated action held at the same time is unaffected. Opposed jogs on one action do cancel, the way holding both lift buttons does.

A latched binding on a body with `hold: false` is refused. A latch asks for a pose and expects it to be kept; a joint that holds nothing keeps none, so the request would be accepted and quietly do nothing. A free-spinning roller has no pose to ask for — jog it instead.

The profile is refused when a body is driven but no motor is wired to it, when a motor is assigned to a body that does not exist or is not driven, when a body's stated motor count disagrees with how many are wired, when a driven body has no binding at all, when two bindings share a button combination, when a latched target lies outside the measured travel, or when the stated gearing cannot hold the joint's own mass at full reach. A mechanism the driver cannot reach is the most common way an import looks finished and is not, so it is refused rather than reported.

Telemetry reports each imported joint as a `JointState`: `position`, `speed`, `voltage`, the `target` it is being driven or held to, its `min` and `max`, and `driven`, which is true while a driver input is asking for it. A joint holding a pose and a joint being driven to one are identical in position alone, which is most of what a driver needs to tell apart. The driving overlay shows name, now/ask and range for up to six joints and marks the driven one; `[F4]` lists them all with voltages beside the profile's unmeasured parameters.

`./build/vex-sim-headless PROFILE controller SCRIPT` drives the profile itself from a scripted V5 Controller, through its own stick axes and `controls.actions` bindings and no team code, and prints the pose, chassis tilt and every imported joint at the end of each script segment (format: one line per segment, `UNTIL_S [left_y=N] [right_x=N] [buttons=r1,l2]`, as in `tests/fixtures/ratchet_claw.script`). It ends with the peak tilt and chassis height, which is how a mechanism that launches or tips the chassis shows up.

`./build/vex-sim-headless PROFILE mechanisms 2` drives every imported joint to both ends of its measured travel, then lets go for a second and checks it held. `./build/vex-sim PROFILE --audit-poses DIR` drives them to rest, halfway, both limits and a combined pose, checks each settles and that no body is non-finite, below the tiles or a metre off the robot, renders a frame per pose, and requires every driven body to be in a genuinely different pose at its maximum — judging a hinge on its orientation and a slide on its position, because a hinge's own origin sits on its pivot and never translates. The time budget comes from each mechanism's own free speed, so a 100 rpm turret through a 5:1 is not judged against a 600 rpm spool.
