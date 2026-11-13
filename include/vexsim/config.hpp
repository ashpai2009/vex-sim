#pragma once
#include "vexsim/field.hpp"
#include <array>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace vexsim {
struct WheelConfig {
  double x_m{}, y_m{}, drive_angle_deg{};
  // Index of a wheel this one is chained or geared to 1:1, or -1. A tank side of
  // three wheels on one chain turns as one; a coupled wheel may carry no motor.
  int coupled_to{-1};
  // Omni rollers release sideways motion; traction tread scrubs across the tile.
  // Defaults to omni so existing profiles retain their previous behavior.
  std::string tread{"omni"};
};
struct CameraConfig {
  double distance_m{1.15}, elevation_deg{-20}, target_height_m{0.07};
  double lookahead_m{0.12}, smoothing_s{0.08};
  // Obstruction avoidance is opt-in. Pulling the eye toward a robot that starts
  // against a field wall makes Free Practice open as an unusable close-up.
  bool avoid_obstructions{false};
  double min_distance_m{0.45}, clearance_m{0.08};
};
struct MotorConfig {
  std::string name, assignment;   // assignment: wheel0..wheel3, or a mechanism name.
  int port{};                     // V5 smart port, 1..21; 0 when the profile states it as null.
  bool reversed{};
  double cartridge_rpm{};
  // A mechanism motor whose port the team has not decided yet is written with
  // "port": null. It still powers its mechanism, but no team program can address
  // it, so an unassigned port is never mistaken for a guessed one.
  bool port_assigned{true};
  // Rated output: 11 W (cartridge motor, 276-4840) or 5.5 W (276-4842, fixed
  // 200 rpm, no cartridge). The two share a speed but not a torque.
  double power_w{11};
};
struct AxisBinding {
  std::string axis;               // left_x, left_y, right_x, right_y, trigger_l, trigger_r, none.
  bool invert{};
};
// Joystick shaping in normalised units. Defaults mirror a 127-count V5 stick
// with a 5-count deadzone, a near-linear power curve and a 5-count floor.
struct DriveCurve {
  double deadband{5. / 127}, exponent{1.01}, minimum_output{5. / 127};
};
// Heading hold gains are joystick counts per degree of error, matching the
// units a V5 program uses, and its output is clamped in counts as well.
struct HeadingHold {
  bool enabled{true};
  double kp{.15}, ki{.01}, kd{.01};
  double max_output_counts{40}, tolerance_deg{.5}, settle_s{.15};
};
// One controller gesture mapped to one named action. Every button in `buttons`
// must be held at once for the binding to fire, and when several bindings match
// the one holding the most buttons wins. That is what makes a chord a gesture of
// its own rather than a coincidence: a profile can bind L1 to "wrist down", L2 to
// "wrist up" and L1+L2 to "wrist to match-load", and holding both runs only the
// third. Without the longest-match rule the two single-button bindings would both
// fire and cancel each other out, which is how a real chord silently does nothing.
struct ActionBinding {
  std::string action;             // The `command` name of a body in `bodies`.
  std::vector<std::string> buttons;
  // An analog axis instead of buttons: a trigger or a stick drives the joint
  // proportionally rather than at full speed, which is how a fine intake or a
  // slow-approach lift is actually driven. A binding is buttons or an axis, never
  // both, because they answer the same action with two different intents.
  std::string axis;               // left_x, left_y, right_x, right_y, trigger_l, trigger_r.
  double deadband{.05};           // Fraction of travel below which the axis reads as zero.
  int key{};                      // Optional keyboard fallback, one uppercase A-Z.
  double value{1};                // Signed command while held; -1 runs the joint the other way.
  // A latched binding asks for a pose and keeps it after the button is let go,
  // which is how preset wrist positions behave. `target` is in the joint's own
  // units: degrees for a hinge, metres for a slide.
  bool latch{};
  double target{};
  // Each press flips the joint between its two ends, the way teams wire a piston to
  // one button. Only meaningful for a pneumatic body.
  bool toggle{};
};
struct Controls {
  std::string device{"auto"};     // auto, keyboard or gamepad.
  bool field_centric{true};
  DriveCurve movement, rotation{5. / 127, 1.028, 5. / 127};
  HeadingHold heading_hold;
  // Simulator yaw is counter-clockwise positive, so a V5 right stick pushed right
  // (+127) must be inverted to turn clockwise, as every imported profile states.
  // The default had invert false, which turned a robot without a `controls.turn`
  // (the example robot) left on a right stick; tools/controller-check.py found it.
  AxisBinding forward{"left_y", true}, strafe{"left_x"}, turn{"right_x", true};
  // Gamepad buttons by name; empty leaves that action on the keyboard only.
  std::string brake, reset, pause, recenter;
  std::string lift_up{"r1"}, lift_down{"r2"}, claw_up{"l1"}, claw_down{"l2"};
  std::string intake{"y"}, eject{"b"}, grip{"y"}, release{"b"};
  bool wrist_presets{}, coupled_intakes{}; // 1516X: fixed poses and shared Y/B command.
  // Generic bindings, one per action a `bodies` joint answers to. These coexist
  // with the named lift/claw buttons above: an imported robot that has neither a
  // lift nor a claw drives everything from here.
  std::vector<ActionBinding> actions;
};
// A cascade lift driven by a spool: motor -> gear_ratio -> spool -> cable, with
// the cascade multiplying cable travel. One linear gearing constant covers the
// whole chain, so the carriage behaves like a geared motor with gravity on it.
struct CollisionBox {
  std::array<double,3> size_m{}, position_m{};
  double heading_deg{}; // Horizontal orientation; size is in the rotated frame.
  // Full orientation for a mechanism body's proxy, MuJoCo xyz Euler degrees in the
  // body frame. A tilted claw's plates and angled jaw arms are boxes along their own
  // edges; axis-aligned boxes staircase across them and stand centimetres proud.
  std::array<double,3> rotation_deg{};
};
// A round collision proxy between two points of a body's own frame: a flex wheel,
// roller or gear. A spinning wheel must be round to its contacts; a box spinning on
// the same axle sweeps its corners well outside the tread and flicks whatever it meets.
struct CollisionCylinder {
  std::array<double,3> from_m{}, to_m{};
  double radius_m{};
};
struct LiftConfig {
  bool enabled{};
  int motors{2};
  double cartridge_rpm{600}, gear_ratio{12. / 84}, spool_radius_m{.0381}, stage_multiplier{1};
  double travel_m{.9}, carriage_mass_kg{2}, efficiency{.8}, damping_n_s_m{6};
  // Station keeping when the driver lets go: gravity feedforward alone is
  // neutrally stable, so the carriage also holds the height it was left at.
  double hold_kp_v_per_m{31}, hold_kd_v_per_m_s{15};
  std::array<double,3> position_m{0, -.02, .06}, size_m{.09, .09, .12};
  double stage_mass_kg{.002}; // Per intermediate pair, included in carriage mass.
  std::array<double,3> stage_size_m{}, stage_com_offset_m{}, inertia_size_m{}, com_offset_m{};
  std::vector<CollisionBox> collision_boxes, stage_collision_boxes; // Body-local paired rail proxies.
  int channels{4};                       // Cascade sections, drawn as nested rails.
};
// A claw that rotates between pointing at the floor and pointing away from the
// robot, and holds one game piece while its intake runs.
struct ClawConfig {
  double reach_extension_m{}; // Optional forward wrist mount extension; zero keeps source CAD.
  bool enabled{};
  int motors{1};
  double cartridge_rpm{200}, gear_ratio{1. / 5}, mass_kg{.8}, efficiency{.8};
  double length_m{.14}, width_m{.12}, damping_nm_s{.35};
  double min_angle_deg{-90}, max_angle_deg{0};   // -90 points down, 0 points away.
  double start_angle_deg{-90};                  // Stowed at the floor by default.
  std::array<double,3> position_m{0, .14, 0};
  double intake_reach_m{.09}, hold_force_n{60};
  std::array<double,3> grip_position_m{}; // Zero uses the generic mouth centre.
  // The floor intake draws Pins horizontally into a claw that is pointing at the
  // ground; the claw does not reach out for them. feed_reach_m is how far in
  // front of the grip the rollers can still drag a Pin, and feed_force_n how hard.
  double feed_reach_m{.28}, feed_force_n{6}, feed_speed_m_s{.5};
  int floor_intake_direction{1}; // Outward chassis Y direction; actual floor intake is rear-facing.
  int capacity{1};
  std::vector<CollisionBox> collision_boxes; // Wrist-local open frame proxies.
  CollisionBox aperture_frame; // Thin frame with a round opening, in wrist XY.
  double aperture_radius_m{}; // Zero leaves the round-aperture proxy disabled.
};
struct RollerConfig {
  std::string name, parent{"chassis"}, command{"intake"};
  std::array<double,3> position_m{};
  double radius_m{.0254}, width_m{.0127}, mass_kg{.025}, cartridge_rpm{600};
  // Two flexwheels facing each other across a claw have to turn opposite ways to
  // draw a piece in between them; turning the same way would just spit it out.
  bool reversed{};
  std::string linked_to; // Another roller hinge; no extra motor is attached.
  double chain_ratio{1}; // Signed output/input angular ratio; provisional unless measured.
};
// One moving part of an imported robot, as a body hanging off its parent by a
// single joint. The fixed lift/claw/roller structures above are the hand-built
// 1516X mechanism and stay exactly as they are; `bodies` is how a robot the
// simulator has never seen states its own mechanisms instead of being forced
// into that shape. A four-bar, a turret, a two-stage arm and a tilting hopper
// are all the same thing here: a parent, an axis, a pivot, measured limits and
// a gear ratio to the motor that drives it.
// A string lift's drum: the motor turns the spool through `gear_ratio` (motor turns
// per spool turn), and each turn winds 2 pi r of string, where r starts at
// `radius_m` at the bottom of travel and grows by `growth_m_per_turn` as the string
// layers on itself. `backlash_deg` is motor-side slack before the string pulls; it
// needs `series_stiffness` (it is a dead band in that spring). Growth and backlash
// are rarely measured: leave them 0 until they are.
struct SpoolSpec {
  double radius_m{}, growth_m_per_turn{}, gear_ratio{1}, backlash_deg{};
};
struct BodySpec {
  std::string name;                 // Unique, and the name a visual mesh attaches to.
  std::string parent{"chassis"};    // chassis, or another entry in `bodies`.
  std::string joint{"hinge"};       // hinge, slide or fixed.
  std::array<double,3> axis{1,0,0}; // Joint axis in the parent frame; normalised on load.
  std::array<double,3> pivot_m{};   // Joint origin in the parent frame, at rest.
  std::array<double,3> rest_rotation_deg{}; // Body orientation at rest, relative to the parent.
  // Travel and starting pose in the joint's own units: degrees for a hinge,
  // metres for a slide. A pivot axis recovered from CAD does not state how far
  // the joint turns, so these are always measured, never derived.
  double min{}, max{}, start{};
  double mass_kg{};
  std::array<double,3> com_offset_m{}, inertia_size_m{};
  std::vector<CollisionBox> collision_boxes;
  std::vector<CollisionCylinder> collision_cylinders;
  // Actuation. An empty command leaves the joint passive: it still moves, but
  // nothing drives it, which is the honest representation of a linkage whose
  // motor has not been identified yet.
  std::string command;
  // "motor", or "pneumatic": a solenoid-fed cylinder that drives the joint to one end
  // of its travel or the other with a fixed push and needs no motor at all.
  std::string actuator{"motor"};
  double pneumatic_force{};   // N for a slide, N m for a hinge; zero takes a typical VEX value.
  // The 3-wire port ("A".."H") whose solenoid fires this piston, so team code's
  // pros::adi::DigitalOut / VEXcode digital_out reaches it. Empty: team code cannot.
  std::string adi_port;
  int motors{1};
  double cartridge_rpm{600};
  // Joint output per motor revolution: revolutions for a hinge, metres for a
  // slide. A 1:5 wrist reduction is 0.2; a 38 mm spool through a 1:1 is 0.2393.
  double output_per_motor_rev{1};
  double efficiency{.8}, damping{};
  // Hold the pose the joint was left at, with gravity feedforward, as a V5
  // program's hold does. Without it a geared arm sags the moment the button is
  // released and the profile reads as a broken mechanism rather than an unheld one.
  bool hold{true};
  double hold_kp{}, hold_kd{};  // Zero uses a gain derived from the joint's own stall.
  // Rigidly tie this joint to another body's joint at a fixed ratio, which is
  // how a cascade stage, a chained roller or a linked four-bar side behaves.
  std::string linked_to;
  double link_ratio{1};
  // A nonlinear link: this joint = c0 + c1 x + ... + c4 x^4 of the leader's joint x,
  // both in SI joint units (rad or m) measured from 0. Replaces link_ratio. A
  // cylinder pinned between a carriage and a swinging claw turns and extends this
  // way; a fixed ratio lets its rod drift off the pin it should stay on.
  std::vector<double> link_polynomial;
  // Rated power of the motors on this joint: 11 or 5.5 W. A 5.5 W motor runs at a
  // fixed 200 rpm with about half the torque of an 11 W green cartridge.
  double motor_power_w{11};
  // A hinge with no end stop -- a roller or flex-wheel shaft that turns as long
  // as it is driven. min/max then only bound the displayed range.
  bool continuous{};
  // A one-way clutch: this joint has no motor of its own and is driven by the
  // motor of body `ratchet_from` only while that body's command has the sign
  // `ratchet_direction`; the other way it freewheels. A claw whose motor closes
  // the jaws and spins intake flex wheels inward, but opens without spinning
  // them, is this. `output_per_motor_rev` is the gearing from that motor.
  std::string ratchet_from;
  int ratchet_direction{};
  // What the clutch does when the shaft is back-driven (turned against its
  // engaging direction faster than the source motor turns it). "locked" is a
  // ratchet or one-way clutch: its pawl catches, and the held source motor resists
  // up to its own stall torque, so a piece cannot roll the flex wheels outward.
  // "free" disengages completely whenever the source is not commanded to engage
  // (a clutch that only couples under power). Overrunning in the engaging
  // direction is free either way.
  std::string ratchet_backdrive{"locked"};
  // Series elasticity between the motor and the joint, N m/rad for a hinge or N/m
  // for a slide; zero (the default) couples them rigidly. A claw that squeezes
  // through flex wheels stores its grip in their compression: the motor holds its
  // own shaft, not the jaw, so a V5 HOLD keeps the squeeze after the button is let
  // go. Rigid wheel contact is far stiffer than a 30A flex wheel, so without this
  // a held jaw lost almost all of its grip the moment the close command stopped.
  double series_stiffness{};
  // Optional string spool for a motor-driven slide; replaces output_per_motor_rev.
  bool has_spool{};
  SpoolSpec spool;
  // Reflected inertia of the motor's own rotor at this joint, in kg m^2 for a
  // hinge and kg for a slide. Zero derives it from the gearing, which is almost
  // always what you want: a reduction multiplies rotor inertia by the square of
  // the ratio, so a 20:1 arm carries far more of its motors' inertia than of its
  // own link's. Leaving it out entirely is not an option -- an undamped geared
  // joint driven at stall then gains hundreds of degrees per second in one
  // timestep, bounces off both limits and reads as a mechanism that cannot move.
  double reflected_inertia{};
};
// A V5 inertial sensor. Its reading is deliberately separate from ground truth:
// noise and drift are what make odometry a hard problem worth practising against.
struct ImuConfig {
  bool enabled{};
  int port{};
  double update_hz{100};            // The V5 IMU is polled, not continuous.
  double noise_deg{};               // Standard deviation of per-sample angle noise.
  double drift_deg_per_s{};         // Constant yaw bias, the dominant real error.
  double calibrate_s{};             // Seconds after reset during which it reads zero.
  unsigned seed{1};                 // Fixed so a run repeats exactly.
  // A V5 IMU mounted face-down reads yaw with the opposite sign: its heading
  // then increases counterclockwise. Team code written for such a robot flips
  // its own turn output, so the simulated device must read the same way.
  bool mounted_upside_down{};
};
// Wheel odometry, as the team's EncoderEKFOdometry computes it: encoder deltas
// through an X-drive kinematics matrix, with the IMU supplying heading.
struct OdometryConfig {
  bool enabled{};
  double update_hz{100};       // The team's odometry task runs at 100 Hz.
  bool use_imu_heading{true};  // Their EKF lets the IMU dominate heading.
};
// A V5 Rotation sensor on a passive tracking wheel (sensors.rotation). The team
// program reads it through pros::Rotation; the simulator treats the wheel as ideal:
// it rolls exactly with the chassis at its point, with no slip or backlash. That is
// a model of a well-sprung tracking wheel, not a measurement of one.
struct RotationSensorConfig {
  int port{};
  double x_m{}, y_m{};      // contact point in the chassis frame (as wheels' x_m, y_m)
  double angle_deg{90};     // rolling direction, as wheels' drive_angle_deg (90 = forward)
  double diameter_m{};      // e.g. 0.06985 for a 2.75 in omni
};
struct VisualMesh {
  std::string body;
  std::filesystem::path file;
  std::array<double,3> scale{1,1,1}, position_m{}, rotation_deg{};
  std::array<double,4> rgba{.65,.67,.70,1};
  std::string material{"aluminum"}; // Render-only surface response; preserves source RGBA.
};
// Drivetrain response calibration (quality Step 3), fitted from real voltage runs by
// `tools/driver-eval.py fit`. Optional under either physics mode; every default leaves
// the drive law exactly as it was. All values act at runtime, not in the generated
// model, so changing them never recompiles CAD meshes. Wheel-tile grip and omni slip
// are not here: they belong to Step 4.
struct DriveResponse {
  bool present{};
  std::string source;               // Required when present: where the values came from.
  double torque_scale{1};           // [-] multiplies drive stall and maximum torque.
  double free_speed_scale{1};       // [-] multiplies drive free speed (back-EMF constant).
  double friction_torque_nm{0};     // [N m per motor, cartridge output] Coulomb loss.
  double viscous_drag_nm_per_rad_s{0}; // [N m s/rad per motor, cartridge output].
  double brake_scale{1};            // [-] multiplies short-circuit braking at zero volts.
  double command_delay_s{0};        // [s] command-to-motor latency, a whole number of physics steps.
  double side_balance{0};           // [-] left torque x(1+b), right x(1-b); tank only.
  double yaw_inertia_scale{1};      // [-] multiplies the chassis yaw inertia.
};
// Wheel-tile and wall contact calibration (quality Step 4), fitted by
// `tools/contact-eval.py fit` from pull, glide, wall and drift tests. Optional under
// either physics mode; each value present replaces the profile (or standard) value,
// and an absent value leaves it alone. All act at runtime. Motor response (Step 3),
// mass and yaw inertia are never adjusted here.
struct ContactResponse {
  bool present{};
  std::string source;                         // Required when present.
  std::optional<double> drive_friction;       // [-] peak wheel-tile friction along the wheel.
  std::optional<double> roller_friction;      // [-] omni roller resistance across the wheel.
  std::optional<double> slip_speed_m_s;       // [m/s] slip at which drive grip reaches tanh(1).
  std::optional<double> roller_slip_speed_m_s;// [m/s] roller speed at which roller resistance reaches tanh(1).
  std::optional<double> rolling_resistance;   // [-] rolling resistance coefficient at the hub.
  std::optional<double> wall_friction;        // [-] robot-to-perimeter-wall friction (default: collision_friction).
};
// Speed below which the Coulomb loss is smoothed, at the motor's cartridge output.
inline constexpr double drive_friction_smoothing_rad_s = 2.0;
struct Config {
  bool cad_preview{}; // Static visual inspection; stepping is disabled.
  DriveResponse drive_response;
  ContactResponse contact_response;
  // Unmeasured parameters, named by the profile and reported in telemetry so a
  // provisional robot is never mistaken for a calibrated one.
  std::vector<std::string> provisional;
  // "detailed" reads every friction, drag, efficiency and inertia figure from the
  // profile. "standard" fixes them to one shared set of VEX-typical constants and
  // derives motor torque and inertias from the cartridge, gearing, mass and size,
  // so a robot with no measurements is not tuned by guesses.
  std::string physics{"detailed"};
  std::array<double,3> com_offset_m{};          // Chassis centre of mass in body axes.
  std::array<double,3> chassis_inertia_kg_m2{}; // About the chassis COM; empty means uniform box.
  bool has_chassis_inertia{};
  CameraConfig camera;
  std::filesystem::path asset_root, field_file;
  Field field;
  bool has_field{};
  std::vector<VisualMesh> visual_meshes;
  // Explicit chassis proxies; empty means one box from width/length/height at the body origin.
  std::vector<CollisionBox> collision_boxes;
  ImuConfig imu;
  OdometryConfig odometry;
  std::vector<RotationSensorConfig> rotation_sensors;
  LiftConfig lift;
  ClawConfig claw;
  std::vector<RollerConfig> rollers;
  std::vector<BodySpec> bodies;
  std::vector<MotorConfig> motors;
  // Drive motors per wheel and their wiring sign; defaults are one forward motor each.
  std::vector<int> wheel_motors{1,1,1,1};
  std::vector<double> wheel_sign{1,1,1,1};
  // "x_drive" (four wheels spanning X, Y and yaw) or "tank" (two to eight wheels
  // all driving fore-aft; a strafe command does nothing, as on the real base).
  std::string drivetrain_type{"x_drive"};
  Controls controls;
  std::string name;
  double mass_kg{}, width_m{}, length_m{}, height_m{}, wheel_radius_m{}, wheel_width_m{};
  double wheel_mass_kg{}, wheel_axial_inertia_kg_m2{}, wheel_radial_inertia_kg_m2{};
  double reflected_inertia_kg_m2{};
  double wheel_offset_z_m{}, timestep_s{}, control_period_s{}, contact_time_s{};
  double gravity_m_s2{}, field_side_m{}, wall_height_m{}, wall_thickness_m{}, collision_friction{};
  double nominal_voltage_v{}, supply_voltage_v{}, free_speed_rpm{}, stall_torque_nm{};
  double max_torque_nm{}, external_ratio{}, efficiency{}, bearing_drag_nm_per_rad_s{};
  double drive_friction{}, roller_friction{}, slip_speed_m_s{}, roller_slip_speed_m_s{};
  double rolling_resistance{}, resistance_speed_m_s{};
  double start_x_m{}, start_y_m{}, start_z_m{}, start_heading_deg{};
  std::vector<WheelConfig> wheels{4};
  std::array<int, 6> drive_keys{}; // forward, reverse, right, left, CCW, CW
  // lift up/down, claw up/down, intake, eject, grip, release.
  std::array<int, 8> mechanism_keys{'I','K','J','L','G','H','Z','X'};
  double input_scale{};
  bool brake{};
  bool keep_upright{}; // Practice constraint: suppress chassis roll/pitch and powered climbing.
  int physics_threads{1}; // Small contact islands can be slower with a worker pool.
  // MuJoCo recompiles every CAD mesh on each launch, which costs 19 s on this
  // robot. The compiled model is cached under ~/Library/Caches/vex-sim keyed by
  // the generated XML and the mesh files; set this false to always recompile.
  bool model_cache{true};
  // Renderer-only quality selected by the app: normal 1024, --high-quality 2048.
  // It is not a physics/profile parameter and is deliberately not read from JSON.
  int shadow_map_size{1024};
  // MuJoCo sleep velocity threshold for game pieces. Higher settles more pieces
  // sooner and cuts solver work; too high freezes a piece that is still moving.
  double sleep_tolerance{.005};
  int control_ticks() const;
  void validate() const;
};
Config load_config(const std::filesystem::path& path, bool omit_visual_meshes = false);
// Standard-physics figures. V5 Smart Motor specification: 2.1 N m at stall with
// the 100 rpm cartridge, scaling inversely with cartridge speed.
inline double standard_stall_torque_nm(double cartridge_rpm) { return 2.1 * 100 / cartridge_rpm; }
// Mechanism motor stall torque by cartridge and rated power. The 5.5 W motor has
// no published torque curve here; it is taken as half the 11 W motor at the same
// 200 rpm, the ratio of their rated powers, and is a nominal value, not a measurement.
inline double motor_stall_nm(double cartridge_rpm, double power_w) {
  const double full = cartridge_rpm == 100 ? 2.1 : cartridge_rpm == 200 ? 1.05 : .35;
  return power_w < 8 ? full * .5 : full;
}
// Rotor inertia at the output shaft of a 600 rpm cartridge, the figure the
// drivetrain's 0.002 kg m^2 behind a 2:1 implies. A slower cartridge gears the
// same rotor down further, and inertia reflects as the square of the ratio.
inline constexpr double standard_rotor_inertia_600_kg_m2 = 5e-4;
inline double standard_reflected_inertia_kg_m2(double cartridge_rpm, double external_ratio, int motors) {
  const double ratio = 600 / cartridge_rpm * external_ratio;
  return motors * standard_rotor_inertia_600_kg_m2 * ratio * ratio;
}
inline constexpr double standard_wheel_axial_inertia_factor = .6; // Of m r^2: rim and rollers dominate.
}
