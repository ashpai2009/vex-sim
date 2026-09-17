#include "vexsim/simulation.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace vexsim {
std::array<double, 4> mix_drive(const Config& c, Command command) {
  for (double v : {command.forward, command.strafe, command.turn})
    if (!std::isfinite(v)) throw std::runtime_error("drive commands must be finite");
  command.forward = std::clamp(command.forward, -1.0, 1.0);
  command.strafe = std::clamp(command.strafe, -1.0, 1.0);
  command.turn = std::clamp(command.turn, -1.0, 1.0);
  double max_lever = 0;
  for (const auto& w : c.wheels) max_lever = std::max(max_lever,
    std::abs(w.x_m * std::sin(radians(w.drive_angle_deg)) - w.y_m * std::cos(radians(w.drive_angle_deg))));
  if (max_lever < 1e-6) throw std::runtime_error("wheel layout cannot generate yaw torque");
  std::array<double, 4> result{};
  double largest = 1;
  for (size_t i = 0; i < 4; ++i) {
    const auto& w = c.wheels[i];
    const double dx = std::cos(radians(w.drive_angle_deg)), dy = std::sin(radians(w.drive_angle_deg));
    const double lever = w.x_m * dy - w.y_m * dx;
    result[i] = command.forward * dy + command.strafe * dx + command.turn * lever / max_lever;
    largest = std::max(largest, std::abs(result[i]));
  }
  for (auto& v : result) v /= largest;
  return result;
}
double motor_torque(const Config& c, double voltage, double wheel_speed, bool brake) {
  if (!brake && std::abs(voltage) < 1e-12)
    return -c.bearing_drag_nm_per_rad_s * wheel_speed;
  const double motor_speed = wheel_speed * c.external_ratio;
  const double free_speed = c.free_speed_rpm * 2 * pi / 60;
  const double torque = std::clamp(c.stall_torque_nm * (voltage / c.nominal_voltage_v - motor_speed / free_speed),
    -c.max_torque_nm, c.max_torque_nm);
  return torque * c.external_ratio * c.efficiency - c.bearing_drag_nm_per_rad_s * wheel_speed;
}
static std::string make_model(const Config& c) {
  std::ostringstream x;
  x.imbue(std::locale::classic()); x << std::setprecision(17);
  x << "<mujoco model='vexsim'><compiler angle='radian'/>"
    << "<option timestep='" << c.timestep_s << "' gravity='0 0 " << -c.gravity_m_s2
    << "' integrator='implicitfast' cone='elliptic' iterations='100' tolerance='1e-10'/>"
    << "<default><geom solref='" << c.contact_time_s << " 1' friction='" << c.collision_friction
    << " 0.005 0.0001'/></default><asset>"
    << "<texture name='floor_tex' type='2d' builtin='checker' rgb1='.23 .24 .25' rgb2='.28 .29 .30' width='256' height='256'/>"
    << "<material name='floor_mat' texture='floor_tex' texrepeat='6 6' texuniform='true'/></asset><worldbody>"
    << "<light pos='0 0 4' dir='0 0 -1' diffuse='.8 .8 .8'/>"
    << "<geom name='floor' type='box' pos='0 0 -.05' size='" << c.field_side_m / 2 << ' ' << c.field_side_m / 2
    << " .05' material='floor_mat' contype='1' conaffinity='6'/>";
  const double side = c.field_side_m / 2, thick = c.wall_thickness_m / 2;
  for (int i = 0; i < 4; ++i) {
    const bool along_x = i < 2;
    const double position = (i % 2 ? -1 : 1) * (side + thick);
    x << "<geom name='wall" << i << "' type='box' pos='" << (along_x ? position : 0) << ' '
      << (along_x ? 0 : position) << ' ' << c.wall_height_m / 2 << "' size='"
      << (along_x ? thick : side + c.wall_thickness_m) << ' ' << (along_x ? side : thick) << ' '
      << c.wall_height_m / 2 << "' rgba='.65 .68 .72 1' contype='4' conaffinity='6'/>";
  }
  const double yaw = radians(c.start_heading_deg);
  const double mass = c.mass_kg - 4 * c.wheel_mass_kg;
  x << "<body name='chassis' pos='" << c.start_x_m << ' ' << c.start_y_m << ' ' << c.start_z_m
    << "' quat='" << std::cos(yaw / 2) << " 0 0 " << std::sin(yaw / 2) << "'><freejoint/>"
    << "<inertial pos='0 0 0' mass='" << mass << "' diaginertia='"
    << mass * (c.length_m*c.length_m + c.height_m*c.height_m) / 12 << ' '
    << mass * (c.width_m*c.width_m + c.height_m*c.height_m) / 12 << ' '
    << mass * (c.width_m*c.width_m + c.length_m*c.length_m) / 12 << "'/>"
    << "<geom name='chassis_box' type='box' size='" << c.width_m/2 << ' ' << c.length_m/2 << ' ' << c.height_m/2
    << "' rgba='.16 .38 .65 1' contype='4' conaffinity='5'/>"
    << "<geom type='box' pos='0 " << c.length_m*.35 << ' ' << c.height_m*.51
    << "' size='.035 .015 .002' rgba='1 .75 .2 1' contype='0' conaffinity='0'/>";
  for (size_t i = 0; i < 4; ++i) {
    const auto& w = c.wheels[i];
    const double dx = std::cos(radians(w.drive_angle_deg)), dy = std::sin(radians(w.drive_angle_deg));
    const double ax = -dy, ay = dx;
    const double q = std::sqrt(.5);
    x << "<body name='wheel" << i << "' pos='" << w.x_m << ' ' << w.y_m << ' ' << c.wheel_offset_z_m << "'>"
      << "<joint name='hinge" << i << "' type='hinge' axis='" << ax << ' ' << ay << " 0' armature='"
      << c.reflected_inertia_kg_m2 << "'/>"
      << "<inertial pos='0 0 0' quat='" << q << ' ' << -ay*q << ' ' << ax*q << " 0' mass='"
      << c.wheel_mass_kg << "' diaginertia='" << c.wheel_radial_inertia_kg_m2 << ' ' << c.wheel_radial_inertia_kg_m2
      << ' ' << c.wheel_axial_inertia_kg_m2 << "'/>"
      << "<geom type='cylinder' size='" << c.wheel_radius_m << ' ' << c.wheel_width_m/2 << "' zaxis='"
      << ax << ' ' << ay << " 0' rgba='.12 .12 .13 1' contype='0' conaffinity='0'/>"
      << "<geom type='sphere' size='" << c.wheel_radius_m * .15 << "' pos='" << dx*c.wheel_radius_m*.75
      << ' ' << dy*c.wheel_radius_m*.75 << " 0' rgba='1 .6 .15 1' contype='0' conaffinity='0'/>"
      << "<geom name='support" << i << "' group='3' type='sphere' size='" << c.wheel_radius_m
      << "' rgba='.3 .9 .3 .3' condim='1' contype='2' conaffinity='5'/></body>";
  }
  x << "</body></worldbody><contact>";
  for (size_t i = 0; i < 4; ++i)
    x << "<pair geom1='floor' geom2='support" << i << "' condim='1' solref='" << c.contact_time_s << " 1'/>";
  x << "</contact></mujoco>";
  return x.str();
}
Simulation::Simulation(Config config) : config_(std::move(config)), brake_(config_.brake) {
  config_.validate();
  (void)mix_drive(config_, {});
  const auto xml = make_model(config_);
  mjVFS vfs; mj_defaultVFS(&vfs);
  if (mj_addBufferVFS(&vfs, "robot.xml", xml.c_str(), static_cast<int>(xml.size()+1))) {
    mj_deleteVFS(&vfs); throw std::runtime_error("Could not allocate generated model");
  }
  char error[2048]{};
  model_.reset(mj_loadXML("robot.xml", &vfs, error, sizeof(error)));
  mj_deleteVFS(&vfs);
  if (!model_) throw std::runtime_error(std::string("Could not compile robot MJCF: ") + error);
  data_.reset(mj_makeData(model_.get()));
  if (!data_) throw std::runtime_error("Could not allocate MuJoCo data");
  chassis_ = mj_name2id(model_.get(), mjOBJ_BODY, "chassis");
  floor_ = mj_name2id(model_.get(), mjOBJ_GEOM, "floor");
  for (size_t i = 0; i < 4; ++i) {
    body_[i] = mj_name2id(model_.get(), mjOBJ_BODY, ("wheel"+std::to_string(i)).c_str());
    geom_[i] = mj_name2id(model_.get(), mjOBJ_GEOM, ("support"+std::to_string(i)).c_str());
    const int joint = mj_name2id(model_.get(), mjOBJ_JOINT, ("hinge"+std::to_string(i)).c_str());
    dof_[i] = model_->jnt_dofadr[joint]; qpos_[i] = model_->jnt_qposadr[joint];
  }
  jacobian_.resize(static_cast<size_t>(3 * model_->nv));
  reset();
}
void Simulation::reset() {
  mj_resetData(model_.get(), data_.get());
  ticks_ = 0; wheels_ = {}; loads_ = {}; voltages_ = {}; brake_ = config_.brake;
  mj_forward(model_.get(), data_.get());
}
void Simulation::apply_contacts() {
  auto* m = model_.get(); auto* d = data_.get();
  const auto* rotation = d->xmat + 9 * chassis_;
  // Sphere support produces a single floor contact per wheel.
  for (int k = 0; k < d->ncon; ++k) {
    const auto& contact = d->contact[k];
    if (contact.efc_address < 0 || contact.dist > 0) continue;
    for (size_t i = 0; i < 4; ++i) {
      if (!((contact.geom[0] == floor_ && contact.geom[1] == geom_[i]) ||
            (contact.geom[1] == floor_ && contact.geom[0] == geom_[i]))) continue;
      const double load = loads_[i];
      wheels_[i].load_n = load;
      if (load <= 0) continue;
      const double dx = std::cos(radians(config_.wheels[i].drive_angle_deg));
      const double dy = std::sin(radians(config_.wheels[i].drive_angle_deg));
      double wx = rotation[0]*dx + rotation[1]*dy, wy = rotation[3]*dx + rotation[4]*dy;
      const double norm = std::hypot(wx, wy);
      if (norm < 1e-8) continue;
      wx /= norm; wy /= norm;
      mj_jac(m, d, jacobian_.data(), nullptr, contact.pos, body_[i]);
      double vx = 0, vy = 0;
      for (int j = 0; j < m->nv; ++j) {
        vx += jacobian_[j] * d->qvel[j];
        vy += jacobian_[m->nv+j] * d->qvel[j];
      }
      const double slip = -(vx*wx + vy*wy);
      const double roller_speed = -vx*wy + vy*wx;
      double driven = config_.drive_friction*load*std::tanh(slip/config_.slip_speed_m_s);
      double roller = -config_.roller_friction*load*std::tanh(roller_speed/config_.roller_slip_speed_m_s);
      const double ellipse = std::hypot(driven/(config_.drive_friction*load),
        config_.roller_friction > 0 ? roller/(config_.roller_friction*load) : 0);
      if (ellipse > 1) { driven /= ellipse; roller /= ellipse; }
      mjtNum force[3]{driven*wx - roller*wy, driven*wy + roller*wx, 0};
      // Rolling resistance depends on hub velocity, not slipping surface velocity.
      mj_jac(m, d, jacobian_.data(), nullptr, d->xpos+3*body_[i], body_[i]);
      double hubx = 0, huby = 0;
      for (int j = 0; j < m->nv; ++j) { hubx += jacobian_[j]*d->qvel[j]; huby += jacobian_[m->nv+j]*d->qvel[j]; }
      const double hub_speed = std::hypot(hubx, huby);
      if (hub_speed > 1e-9) {
        const double resistance = config_.rolling_resistance*load*std::tanh(hub_speed/config_.resistance_speed_m_s);
        force[0] -= resistance*hubx/hub_speed; force[1] -= resistance*huby/hub_speed;
      }
      mj_applyFT(m, d, force, nullptr, contact.pos, body_[i], d->qfrc_applied);
      wheels_[i].force_n = std::hypot(force[0], force[1]); wheels_[i].slip_m_s = slip;
    }
  }
}
void Simulation::capture_loads() {
  loads_ = {};
  for (int k = 0; k < data_->ncon; ++k) {
    const auto& contact = data_->contact[k];
    if (contact.efc_address < 0) continue;
    for (size_t i = 0; i < 4; ++i) if (
      (contact.geom[0] == floor_ && contact.geom[1] == geom_[i]) ||
      (contact.geom[1] == floor_ && contact.geom[0] == geom_[i])) {
      mjtNum f[6]{}; mj_contactForce(model_.get(), data_.get(), k, f);
      loads_[i] += std::max(0.0, f[0]);
    }
  }
}
void Simulation::step(Command command) {
  if (ticks_ % static_cast<std::uint64_t>(config_.control_ticks()) == 0) {
    voltages_ = mix_drive(config_, command);
    for (auto& v : voltages_) v *= config_.supply_voltage_v;
  }
  mj_step1(model_.get(), data_.get());
  mju_zero(data_->qfrc_applied, model_->nv);
  for (size_t i = 0; i < 4; ++i) {
    wheels_[i] = {};
    wheels_[i].voltage_v = voltages_[i];
    wheels_[i].torque_nm = motor_torque(config_, voltages_[i], data_->qvel[dof_[i]], brake_);
    data_->qfrc_applied[dof_[i]] = wheels_[i].torque_nm;
  }
  apply_contacts();
  mj_step2(model_.get(), data_.get());
  capture_loads();
  ++ticks_;
  // Refresh transforms for rendering/telemetry after integration. Captured loads
  // still come from the completed split step, not this auxiliary forward solve.
  mj_forward(model_.get(), data_.get());
  for (int i = 0; i < model_->nq; ++i)
    if (!std::isfinite(data_->qpos[i])) throw std::runtime_error("Non-finite physics state; check profile/timestep");
  for (int i = 0; i < mjNWARNING; ++i)
    if (data_->warning[i].number) throw std::runtime_error("MuJoCo warning " + std::to_string(i) + "; check profile/timestep");
}
State Simulation::state() const {
  State s; s.time_s = static_cast<double>(ticks_)*config_.timestep_s;
  s.x_m = data_->qpos[0]; s.y_m = data_->qpos[1]; s.z_m = data_->qpos[2];
  const auto* q = data_->qpos+3;
  s.heading_rad = std::atan2(2*(q[0]*q[3]+q[1]*q[2]), 1-2*(q[2]*q[2]+q[3]*q[3]));
  s.vx_m_s = data_->qvel[0]; s.vy_m_s = data_->qvel[1];
  const auto* r = data_->xmat+9*chassis_;
  s.yaw_rate_rad_s = r[6]*data_->qvel[3]+r[7]*data_->qvel[4]+r[8]*data_->qvel[5];
  s.wheels = wheels_;
  for (size_t i = 0; i < 4; ++i) { s.wheels[i].position_rad = data_->qpos[qpos_[i]]; s.wheels[i].speed_rad_s = data_->qvel[dof_[i]]; }
  return s;
}
void csv_header(std::ostream& out) {
  out << "time_s,x_m,y_m,z_m,heading_rad,vx_m_s,vy_m_s,yaw_rate_rad_s";
  for (int i = 0; i < 4; ++i) for (const char* field : {"voltage_v","position_rad","speed_rad_s","torque_nm","load_n","force_n","slip_m_s"})
    out << ",wheel" << i << '_' << field;
  out << '\n';
}
void csv_row(std::ostream& out, const State& s) {
  out << std::setprecision(12) << s.time_s << ',' << s.x_m << ',' << s.y_m << ',' << s.z_m << ',' << s.heading_rad
    << ',' << s.vx_m_s << ',' << s.vy_m_s << ',' << s.yaw_rate_rad_s;
  for (const auto& w : s.wheels) out << ',' << w.voltage_v << ',' << w.position_rad << ',' << w.speed_rad_s << ','
    << w.torque_nm << ',' << w.load_n << ',' << w.force_n << ',' << w.slip_m_s;
  out << '\n';
}
}
