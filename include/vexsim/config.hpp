#pragma once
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
};
struct VisualMesh {
  std::string body;
  std::filesystem::path file;
  std::array<double,3> scale{1,1,1}, position_m{}, rotation_deg{};
  std::array<double,4> rgba{.65,.67,.70,1};
};
struct Config {
  bool cad_preview{}; // Static visual inspection; stepping is disabled.
  CameraConfig camera;
  std::filesystem::path asset_root;
  std::vector<VisualMesh> visual_meshes;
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
  double input_scale{};
  bool brake{};
  int control_ticks() const;
  void validate() const;
};
Config load_config(const std::filesystem::path& path);
}
