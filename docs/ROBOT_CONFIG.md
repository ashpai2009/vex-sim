# Robot profile, schema version 1

Copy `robots/example/robot.json` to a new robot directory and edit values; no engine recompilation is required. Core physics/input fields are required; `camera` and `visual_meshes` are optional. Unknown additional fields are ignored. Unsupported schema/drivetrain types, missing fields, malformed JSON and invalid physical values fail with the profile filename and reason. Version must be integer 1. V0 supports exactly four X-drive wheels.

The example is intentionally provisional. Apart from unit definitions and the nominal cartridge speed, its robot/motor/material values are assumptions. Mass is the whole robot including four wheels. Chassis mass is total minus wheel mass. A uniform box sets initial chassis inertia/COM; arbitrary mass properties will follow with actual robot data.

| Parameters | Meaning / units |
| --- | --- |
| `mass_kg` | Total mass, kg |
| `width_m`, `length_m`, `height_m` | Chassis collision box dimensions, m |
| `wheel_radius_m`, `wheel_width_m`, `wheel_mass_kg` | Wheel radius/visual width/mass |
| `wheel_axial_inertia_kg_m2`, `wheel_radial_inertia_kg_m2` | Wheel rigid-body inertias, kg·m²; must satisfy triangle inequality |
| `reflected_inertia_kg_m2` | Motor/gearing inertia reflected to each wheel hinge, kg·m²; separate from body inertia |
| `wheel_offset_z_m` | Wheel hub height relative to chassis center |
| `wheels` | Four entries in FL/FR/RL/RR order: hub `x_m`,`y_m`, rolling `drive_angle_deg` measured from body +X toward +Y |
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

The four wheel Jacobian must span X/Y/yaw. Rolling direction and hinge sign are derived together. Positive command uses positive rolling speed. Reduction divides free wheel speed and multiplies torque. Wheel-level motor ports, reversing, multiple motors per wheel, gamepads and independent motor data are later profile extensions, not silently implemented features.

Optional `camera` settings are `distance_m` (default 1.15), `elevation_deg` (-20), `target_height_m` (0.07 above chassis origin), `lookahead_m` (0.12 forward), and `smoothing_s` (0.08). Each key may be omitted independently. Distance is 0.4..8 m; elevation -65..-5 deg; smoothing (0,2] s; offsets [0,2] m.

Optional `visual_meshes` is an array of up to 32 local OBJ/binary STL assemblies. Each declares `body` and profile-relative `file`; `scale`, `position_m`, `rotation_deg`, and `rgba` have defaults. See [CAD_IMPORT.md](CAD_IMPORT.md) for exact semantics, limits and examples. Scale/alignment affects appearance only.

Treat reflected inertia and slip scales as physical/calibration parameters. An arbitrary tiny inertia paired with stiff traction can make explicit contact forces unstable even when the profile is syntactically valid. Run the tests and timestep comparison for changed profiles. Parser validation does not prove numerical stability or measured realism.

`cad_preview` is an optional boolean, default false. True denotes a static imported CAD inspection profile with unverified physics mapping: stepping/headless driving is rejected, default wheel visuals are hidden, and the GUI exposes camera inspection controls with physics-disabled overlays. Base drivetrain/mass values are required by the schema for model construction but are inactive placeholders in this mode. See docs/CAD_IMPORT.md for offline STEP conversion and preview alignment.
