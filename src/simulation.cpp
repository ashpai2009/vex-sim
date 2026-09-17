#include "vexsim/simulation.hpp"
#include "vexsim/model.hpp"
#include "vexsim/visuals.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <fstream>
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
Simulation::Simulation(Config config) : config_(std::move(config)), brake_(config_.brake) {
  config_.validate();
  (void)mix_drive(config_, {});
  const auto xml = make_model(config_);
  mjVFS vfs; mj_defaultVFS(&vfs);
  if (mj_addBufferVFS(&vfs, "robot.xml", xml.c_str(), static_cast<int>(xml.size()+1))) {
    mj_deleteVFS(&vfs); throw std::runtime_error("Could not allocate generated model");
  }
  char error[2048]{};
  try{
    for(size_t i=0;i<config_.visual_meshes.size();++i){
      const auto& mesh=config_.visual_meshes[i];
      std::ifstream input(mesh.file,std::ios::binary|std::ios::ate);
      const auto count=input.tellg();
      if(!input || count<=0 || count>64*1024*1024)throw std::runtime_error("Cannot read visual mesh: "+mesh.file.string());
      std::vector<char> bytes(static_cast<size_t>(count));input.seekg(0);input.read(bytes.data(),count);
      if(!input || mj_addBufferVFS(&vfs,mesh_vfs_name(mesh,i).c_str(),bytes.data(),static_cast<int>(bytes.size())))
        throw std::runtime_error("Cannot load visual mesh into MuJoCo VFS: "+mesh.file.string());
    }
    model_.reset(mj_loadXML("robot.xml", &vfs, error, sizeof(error)));
  }catch(...){mj_deleteVFS(&vfs);throw;}
  mj_deleteVFS(&vfs);
  if (!model_) {
    std::string message=std::string("Could not compile robot MJCF: ")+error;
    for(size_t i=0;i<config_.visual_meshes.size();++i)message+="\n"+mesh_vfs_name(config_.visual_meshes[i],i)+" -> "+config_.visual_meshes[i].file.string();
    throw std::runtime_error(message);
  }
  apply_surface_textures(model_.get());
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
  if(config_.cad_preview)throw std::runtime_error("CAD preview has no verified physics mapping; stepping is disabled");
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
