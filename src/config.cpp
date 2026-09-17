#include "vexsim/config.hpp"
#include <json.hpp>
#include <cmath>
#include <fstream>
#include <set>
#include <stdexcept>

namespace vexsim {
int Config::control_ticks() const { return static_cast<int>(std::llround(control_period_s / timestep_s)); }
void Config::validate() const {
  auto positive = [](double v, const char* key) {
    if (!std::isfinite(v) || v <= 0) throw std::runtime_error(std::string(key) + " must be finite and positive");
  };
  auto nonnegative = [](double v, const char* key) {
    if (!std::isfinite(v) || v < 0) throw std::runtime_error(std::string(key) + " must be finite and nonnegative");
  };
#define POS(key) positive(key, #key)
  POS(mass_kg); POS(width_m); POS(length_m); POS(height_m); POS(wheel_radius_m); POS(wheel_width_m);
  POS(camera.distance_m); POS(camera.smoothing_s);
  POS(wheel_mass_kg); POS(wheel_axial_inertia_kg_m2); POS(wheel_radial_inertia_kg_m2);
  POS(reflected_inertia_kg_m2);
  POS(timestep_s); POS(control_period_s); POS(contact_time_s); POS(gravity_m_s2);
  POS(field_side_m); POS(wall_height_m); POS(wall_thickness_m);
  POS(nominal_voltage_v); POS(supply_voltage_v); POS(free_speed_rpm); POS(stall_torque_nm);
  POS(max_torque_nm); POS(external_ratio); POS(efficiency); POS(slip_speed_m_s);
  POS(roller_slip_speed_m_s); POS(resistance_speed_m_s); POS(drive_friction);
#undef POS
#define NONNEG(key) nonnegative(key, #key)
  NONNEG(bearing_drag_nm_per_rad_s); NONNEG(roller_friction); NONNEG(rolling_resistance); NONNEG(collision_friction);
  NONNEG(camera.target_height_m); NONNEG(camera.lookahead_m);
#undef NONNEG
  if(camera.distance_m < .4 || camera.distance_m > 8 || !std::isfinite(camera.elevation_deg) ||
    camera.elevation_deg < -65 || camera.elevation_deg > -5 || camera.smoothing_s > 2 ||
    camera.target_height_m > 2 || camera.lookahead_m > 2)
    throw std::runtime_error("camera values out of range: distance .4..8 m, elevation -65..-5 deg, smoothing <=2 s, offsets <=2 m");
  if (efficiency > 1 || input_scale <= 0 || input_scale > 1 || !std::isfinite(input_scale))
    throw std::runtime_error("efficiency and input_scale must be in (0, 1]");
  if (timestep_s > 0.01 || timestep_s < 0.0001 || control_period_s > 0.1)
    throw std::runtime_error("timestep_s must be 0.0001..0.01; control_period_s <= 0.1");
  const double ticks = control_period_s / timestep_s;
  if (ticks < 1 || std::abs(ticks - std::round(ticks)) > 1e-8)
    throw std::runtime_error("control_period_s must be an integer multiple of timestep_s");
  if (contact_time_s < 2 * timestep_s) throw std::runtime_error("contact_time_s must be >= 2*timestep_s");
  if (mass_kg <= 4 * wheel_mass_kg) throw std::runtime_error("mass_kg must exceed total wheel mass");
  if (wheel_axial_inertia_kg_m2 > 2 * wheel_radial_inertia_kg_m2)
    throw std::runtime_error("wheel inertia violates the rigid-body triangle inequality");
  if (width_m >= field_side_m || length_m >= field_side_m) throw std::runtime_error("robot does not fit field");
  for (double v : {start_x_m, start_y_m, start_z_m, start_heading_deg, wheel_offset_z_m})
    if (!std::isfinite(v)) throw std::runtime_error("pose and wheel offset must be finite");
  if (start_z_m <= 0 || std::abs(start_x_m) + width_m / 2 >= field_side_m / 2 ||
      std::abs(start_y_m) + length_m / 2 >= field_side_m / 2)
    throw std::runtime_error("starting pose must be above the floor and inside the field");
  for (const auto& w : wheels) {
    if (!std::isfinite(w.x_m) || !std::isfinite(w.y_m) || !std::isfinite(w.drive_angle_deg))
      throw std::runtime_error("wheel positions and direction must be finite");
    if (std::abs(w.x_m) >= field_side_m / 2 || std::abs(w.y_m) >= field_side_m / 2)
      throw std::runtime_error("wheel position is outside field bounds");
  }
  // The wheel Jacobian must span planar X/Y/yaw motion for an X-drive.
  double gram[3][3]{};
  for (const auto& w : wheels) {
    const double angle=w.drive_angle_deg*3.14159265358979323846/180;
    const double dx=std::cos(angle),dy=std::sin(angle);
    const double row[3]{dx,dy,w.x_m*dy-w.y_m*dx};
    for(int i=0;i<3;++i)for(int k=0;k<3;++k)gram[i][k]+=row[i]*row[k];
  }
  const double determinant=gram[0][0]*(gram[1][1]*gram[2][2]-gram[1][2]*gram[2][1])
    -gram[0][1]*(gram[1][0]*gram[2][2]-gram[1][2]*gram[2][0])
    +gram[0][2]*(gram[1][0]*gram[2][1]-gram[1][1]*gram[2][0]);
  if(determinant<1e-10)throw std::runtime_error("x_drive wheel layout must span X/Y/yaw motion");
  std::set<int> keys;
  for (int key : drive_keys) if (key < 'A' || key > 'Z' || !keys.insert(key).second)
    throw std::runtime_error("driver keys must be unique uppercase A-Z characters");
  for(int key:drive_keys)if(std::string("PNRBCOFV").find(static_cast<char>(key))!=std::string::npos)
    throw std::runtime_error("drive_keys conflicts with a reserved app control: P,N,R,B,C,O,F,V");
}
Config load_config(const std::filesystem::path& path) {
  try {
    std::ifstream stream(path);
    if (!stream) throw std::runtime_error("could not open file");
    const auto j = nlohmann::json::parse(stream);
    if (!j.at("schema_version").is_number_integer() || j.at("schema_version").get<int>() != 1)
      throw std::runtime_error("unsupported schema_version; expected integer 1");
    if (j.at("drivetrain_type").get<std::string>() != "x_drive")
      throw std::runtime_error("V0 supports x_drive only");
    Config c;
    c.name = j.at("name").get<std::string>();
    if(j.contains("camera")) {
      const auto& v=j.at("camera");
      if(!v.is_object())throw std::runtime_error("camera must be an object");
      c.camera.distance_m=v.value("distance_m",c.camera.distance_m);
      c.camera.elevation_deg=v.value("elevation_deg",c.camera.elevation_deg);
      c.camera.target_height_m=v.value("target_height_m",c.camera.target_height_m);
      c.camera.lookahead_m=v.value("lookahead_m",c.camera.lookahead_m);
      c.camera.smoothing_s=v.value("smoothing_s",c.camera.smoothing_s);
    }
    if (c.name.empty() || c.name.size() > 80) throw std::runtime_error("name must contain 1..80 characters");
#define GET(key) c.key = j.at(#key).get<double>()
    GET(mass_kg); GET(width_m); GET(length_m); GET(height_m); GET(wheel_radius_m); GET(wheel_width_m);
    GET(wheel_mass_kg); GET(wheel_axial_inertia_kg_m2); GET(wheel_radial_inertia_kg_m2);
    GET(reflected_inertia_kg_m2);
    GET(wheel_offset_z_m); GET(timestep_s); GET(control_period_s); GET(contact_time_s); GET(gravity_m_s2);
    GET(field_side_m); GET(wall_height_m); GET(wall_thickness_m); GET(collision_friction);
    GET(nominal_voltage_v); GET(supply_voltage_v); GET(free_speed_rpm); GET(stall_torque_nm);
    GET(max_torque_nm); GET(external_ratio); GET(efficiency); GET(bearing_drag_nm_per_rad_s);
    GET(drive_friction); GET(roller_friction); GET(slip_speed_m_s); GET(roller_slip_speed_m_s);
    GET(rolling_resistance); GET(resistance_speed_m_s);
    GET(start_x_m); GET(start_y_m); GET(start_z_m); GET(start_heading_deg); GET(input_scale);
#undef GET
    c.brake = j.at("brake").get<bool>();
    if (j.at("wheels").size() != 4) throw std::runtime_error("wheels must have exactly four entries");
    for (size_t i = 0; i < 4; ++i) {
      const auto& w = j.at("wheels").at(i);
      c.wheels[i] = {w.at("x_m").get<double>(), w.at("y_m").get<double>(), w.at("drive_angle_deg").get<double>()};
    }
    if (j.at("drive_keys").size() != 6) throw std::runtime_error("drive_keys must contain six entries");
    for (size_t i = 0; i < 6; ++i) {
      const auto key = j.at("drive_keys").at(i).get<std::string>();
      if (key.size() != 1) throw std::runtime_error("each drive_keys entry must be one uppercase character");
      c.drive_keys[i] = key[0];
    }
    c.validate();
    return c;
  } catch (const std::exception& e) {
    throw std::runtime_error("Robot profile '" + path.string() + "': " + e.what());
  }
}
}
