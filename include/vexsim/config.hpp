#pragma once
#include "vexsim/field.hpp"
#include <array>
#include <filesystem>
#include <string>
#include <vector>

namespace vexsim {
struct WheelConfig {
  double x_m{}, y_m{}, drive_angle_deg{};
};
struct CameraConfig {
  double distance_m{1.15}, elevation_deg{-20}, target_height_m{0.07};
  double lookahead_m{0.12}, smoothing_s{0.08};
  // Pull the chase eye in when a wall or a mechanism would come between it and
  // the robot, instead of letting the view pass through the obstruction. The
  // eye never comes closer than min_distance_m, so it degrades to a tight
  // third-person shot rather than snapping inside the chassis.
  bool avoid_obstructions{true};
  double min_distance_m{0.45}, clearance_m{0.08};
};
struct MotorConfig {
  std::string name, assignment;   // assignment: wheel0..wheel3, or a mechanism name.
  int port{};                     // V5 smart port, 1..21.
  bool reversed{};
  double cartridge_rpm{};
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
struct Controls {
  std::string device{"auto"};     // auto, keyboard or gamepad.
  bool field_centric{true};
  DriveCurve movement, rotation{5. / 127, 1.028, 5. / 127};
  HeadingHold heading_hold;
  AxisBinding forward{"left_y", true}, strafe{"left_x"}, turn{"right_x"};
  // Gamepad buttons by name; empty leaves that action on the keyboard only.
  std::string brake, reset, pause, recenter;
  std::string lift_up{"r1"}, lift_down{"r2"}, claw_up{"l1"}, claw_down{"l2"};
  std::string intake{"y"}, eject{"b"}, grip{"y"}, release{"b"};
  bool wrist_presets{}, coupled_intakes{}; // 1516X: fixed poses and shared Y/B command.
};
// A cascade lift driven by a spool: motor -> gear_ratio -> spool -> cable, with
// the cascade multiplying cable travel. One linear gearing constant covers the
// whole chain, so the carriage behaves like a geared motor with gravity on it.
struct CollisionBox {
  std::array<double,3> size_m{}, position_m{};
  double heading_deg{}; // Horizontal orientation; size is in the rotated frame.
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
};
// Wheel odometry, as the team's EncoderEKFOdometry computes it: encoder deltas
// through an X-drive kinematics matrix, with the IMU supplying heading.
struct OdometryConfig {
  bool enabled{};
  double update_hz{100};       // The team's odometry task runs at 100 Hz.
  bool use_imu_heading{true};  // Their EKF lets the IMU dominate heading.
};
struct VisualMesh {
  std::string body;
  std::filesystem::path file;
  std::array<double,3> scale{1,1,1}, position_m{}, rotation_deg{};
  std::array<double,4> rgba{.65,.67,.70,1};
};
struct Config {
  bool cad_preview{}; // Static visual inspection; stepping is disabled.
  // Unmeasured parameters, named by the profile and reported in telemetry so a
  // provisional robot is never mistaken for a calibrated one.
  std::vector<std::string> provisional;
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
  LiftConfig lift;
  ClawConfig claw;
  std::vector<RollerConfig> rollers;
  std::vector<MotorConfig> motors;
  // Drive motors per wheel and their wiring sign; defaults are one forward motor each.
  std::array<int,4> wheel_motors{1,1,1,1};
  std::array<double,4> wheel_sign{1,1,1,1};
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
  std::array<WheelConfig, 4> wheels{};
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
  // MuJoCo sleep velocity threshold for game pieces. Higher settles more pieces
  // sooner and cuts solver work; too high freezes a piece that is still moving.
  double sleep_tolerance{.005};
  int control_ticks() const;
  void validate() const;
};
Config load_config(const std::filesystem::path& path, bool omit_visual_meshes = false);
}
