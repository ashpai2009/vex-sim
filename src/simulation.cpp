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
  // Each axis is scaled by the best any wheel can contribute to it, so a full
  // single-axis command reaches full motor output. Without this an X-drive tops
  // out at cos(45) of its supply voltage when driving straight.
  double max_lever = 0, max_forward = 0, max_strafe = 0;
  for (const auto& w : c.wheels) {
    const double dx = std::cos(radians(w.drive_angle_deg)), dy = std::sin(radians(w.drive_angle_deg));
    max_lever = std::max(max_lever, std::abs(w.x_m * dy - w.y_m * dx));
    max_forward = std::max(max_forward, std::abs(dy));
    max_strafe = std::max(max_strafe, std::abs(dx));
  }
  if (max_lever < 1e-6) throw std::runtime_error("wheel layout cannot generate yaw torque");
  if (max_forward < 1e-6 || max_strafe < 1e-6) throw std::runtime_error("wheel layout cannot translate in X and Y");
  std::array<double, 4> result{};
  double largest = 1;
  for (size_t i = 0; i < 4; ++i) {
    const auto& w = c.wheels[i];
    const double dx = std::cos(radians(w.drive_angle_deg)), dy = std::sin(radians(w.drive_angle_deg));
    const double lever = w.x_m * dy - w.y_m * dx;
    result[i] = command.forward * dy / max_forward + command.strafe * dx / max_strafe
      + command.turn * lever / max_lever;
    largest = std::max(largest, std::abs(result[i]));
  }
  for (auto& v : result) v /= largest;
  return result;
}
double motor_torque(const Config& c, double voltage, double wheel_speed, bool brake, int motors) {
  if (motors < 1) throw std::runtime_error("a driven wheel needs at least one motor");
  if (!brake && std::abs(voltage) < 1e-12)
    return -c.bearing_drag_nm_per_rad_s * wheel_speed;
  const double motor_speed = wheel_speed * c.external_ratio;
  const double free_speed = c.free_speed_rpm * 2 * pi / 60;
  const double torque = std::clamp(c.stall_torque_nm * (voltage / c.nominal_voltage_v - motor_speed / free_speed),
    -c.max_torque_nm, c.max_torque_nm);
  return torque * motors * c.external_ratio * c.efficiency - c.bearing_drag_nm_per_rad_s * wheel_speed;
}
double lift_leverage(const LiftConfig& lift) {
  // Cable speed is spool speed times radius; the cascade multiplies carriage travel.
  return 1 / (lift.stage_multiplier * lift.gear_ratio * lift.spool_radius_m);
}
namespace {
double geared_motor_torque(double voltage, double speed_rad_s, double stall_nm, double free_rpm,
                           int motors, double efficiency, double supply_v) {
  const double free_speed = free_rpm * 2 * pi / 60;
  const double torque = std::clamp(stall_nm * (voltage / supply_v - speed_rad_s / free_speed), -stall_nm, stall_nm);
  return torque * motors * efficiency;
}
double cartridge_stall(double rpm) { return rpm == 100 ? 2.1 : rpm == 200 ? 1.05 : .35; }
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
  if(config_.has_field && config_.field.pieces.size()>40)thread_pool_.reset(mju_threadPoolCreate(4));
  apply_surface_textures(model_.get());
  data_.reset(mj_makeData(model_.get()));
  if (!data_) throw std::runtime_error("Could not allocate MuJoCo data");
  chassis_ = mj_name2id(model_.get(), mjOBJ_BODY, "chassis");
  // Game pieces are free bodies too, so the chassis is not always first in qpos.
  const int chassis_joint = mj_name2id(model_.get(), mjOBJ_JOINT, "chassis_free");
  if (chassis_ < 0 || chassis_joint < 0) throw std::runtime_error("chassis body missing from the generated model");
  chassis_qpos_ = model_->jnt_qposadr[chassis_joint];
  chassis_dof_ = model_->jnt_dofadr[chassis_joint];
  floor_ = mj_name2id(model_.get(), mjOBJ_GEOM, "floor");
  for (size_t i = 0; i < 4; ++i) {
    body_[i] = mj_name2id(model_.get(), mjOBJ_BODY, ("wheel"+std::to_string(i)).c_str());
    geom_[i] = mj_name2id(model_.get(), mjOBJ_GEOM, ("support"+std::to_string(i)).c_str());
    const int joint = mj_name2id(model_.get(), mjOBJ_JOINT, ("hinge"+std::to_string(i)).c_str());
    dof_[i] = model_->jnt_dofadr[joint]; qpos_[i] = model_->jnt_qposadr[joint];
  }
  if (config_.lift.enabled) {
    const int joint = mj_name2id(model_.get(), mjOBJ_JOINT, "lift_slide");
    if (joint < 0) throw std::runtime_error("lift joint missing from the generated model");
    lift_dof_ = model_->jnt_dofadr[joint]; lift_qpos_ = model_->jnt_qposadr[joint];
    if (config_.claw.enabled) {
      const int hinge = mj_name2id(model_.get(), mjOBJ_JOINT, "claw_hinge");
      if (hinge < 0) throw std::runtime_error("claw joint missing from the generated model");
      claw_dof_ = model_->jnt_dofadr[hinge]; claw_qpos_ = model_->jnt_qposadr[hinge];
      claw_body_ = mj_name2id(model_.get(), mjOBJ_BODY, "claw");
      grip_site_ = mj_name2id(model_.get(), mjOBJ_SITE, "claw_grip");
    }
  }
  if (config_.has_field) {
    for (size_t i = 0; i < config_.field.pieces.size(); ++i) {
      const auto name = "piece" + std::to_string(i);
      const int body = mj_name2id(model_.get(), mjOBJ_BODY, name.c_str());
      const int joint = mj_name2id(model_.get(), mjOBJ_JOINT, (name + "_free").c_str());
      if (body < 0 || joint < 0) throw std::runtime_error("game piece missing from the generated model: " + name);
      piece_active_.push_back(!config_.field.pieces[i].match_load);
      piece_body_.push_back(body);
      piece_qpos_.push_back(model_->jnt_qposadr[joint]);
      piece_dof_.push_back(model_->jnt_dofadr[joint]);
    }
    zone_counts_.assign(config_.field.zones.size(), 0);
  }
  jacobian_.resize(static_cast<size_t>(3 * model_->nv));
  for(const auto& roller:config_.rollers){const int joint=mj_name2id(model_.get(),mjOBJ_JOINT,(roller.name+"_hinge").c_str());
    if(joint<0)throw std::runtime_error("roller joint missing");roller_dof_.push_back(model_->jnt_dofadr[joint]);}
  if(config_.has_field)for(const auto& s:config_.field.structures)if(s.shape=="override_loader"){
    const int joint=mj_name2id(model_.get(),mjOBJ_JOINT,(s.name+"_slide").c_str());
    loader_body_.push_back(mj_name2id(model_.get(),mjOBJ_BODY,s.name.c_str()));
    loader_dof_.push_back(model_->jnt_dofadr[joint]);loader_qpos_.push_back(model_->jnt_qposadr[joint]);loader_target_.push_back(0);
  }
  reset();
}
void Simulation::reset() {
  mj_resetData(model_.get(), data_.get());
  ticks_ = 0; wheels_ = {}; loads_ = {}; voltages_ = {}; brake_ = config_.brake; mechanisms_ = {}; lift_target_m_ = 0;
  if (claw_qpos_ >= 0) data_->qpos[claw_qpos_] = radians(config_.claw.start_angle_deg);
  claw_target_rad_=radians(config_.claw.start_angle_deg);
  held_piece_=-1;field_state_={};std::fill(zone_counts_.begin(),zone_counts_.end(),0);
  for(size_t i=0;i<piece_active_.size();++i)piece_active_[i]=!config_.field.pieces[i].match_load;
  std::fill(loader_target_.begin(),loader_target_.end(),0);
  if(thread_pool_ && !data_->threadpool)mju_bindThreadPool(data_.get(),thread_pool_.get());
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
    // A reversed drive motor drives its corner backwards, exactly as miswiring would.
    for (size_t i = 0; i < 4; ++i) voltages_[i] *= config_.supply_voltage_v*config_.wheel_sign[i];
  }
  mj_step1(model_.get(), data_.get());
  mju_zero(data_->qfrc_applied, model_->nv);
  for (size_t i = 0; i < 4; ++i) {
    wheels_[i] = {};
    wheels_[i].voltage_v = voltages_[i];
    wheels_[i].torque_nm = motor_torque(config_, voltages_[i], data_->qvel[dof_[i]], brake_, config_.wheel_motors[i]);
    data_->qfrc_applied[dof_[i]] = wheels_[i].torque_nm;
  }
  for(size_t i=0;i<piece_active_.size();++i)if(!piece_active_[i] && !(model_->opt.enableflags & mjENBL_SLEEP))
    data_->qfrc_applied[piece_dof_[i]+2]+=model_->body_mass[piece_body_[i]]*config_.gravity_m_s2;
  for(size_t i=0;i<loader_dof_.size();++i){const int d=loader_dof_[i],q=loader_qpos_[i];
    data_->qfrc_applied[d]+=std::clamp(.3*config_.gravity_m_s2+180*(loader_target_[i]-data_->qpos[q])-14*data_->qvel[d],-30.,30.);}
  for(size_t i=0;i<roller_dof_.size();++i){const auto& roller=config_.rollers[i];
    const double input=roller.command=="toggle"?command.toggle_roller:command.intake;
    if(!std::isfinite(input))throw std::runtime_error("roller commands must be finite");
    const int dof=roller_dof_[i];
    data_->qfrc_applied[dof]+=geared_motor_torque(std::clamp(input,-1.,1.)*config_.supply_voltage_v,data_->qvel[dof],
      cartridge_stall(roller.cartridge_rpm),roller.cartridge_rpm,1,.85,config_.supply_voltage_v)*.5;
  }
  apply_mechanisms(command);
  apply_grip(command);
  apply_contacts();
  mj_step2(model_.get(), data_.get());
  capture_loads();
  ++ticks_;
  // Rendering needs current poses, not a second collision detection and force solve.
  // Contacts/loads retain the completed physics step; step1 refreshes them next tick.
  mj_kinematics(model_.get(), data_.get());
  mj_comPos(model_.get(), data_.get());
  mj_camlight(model_.get(), data_.get());
  update_score();
  for (int i = 0; i < model_->nq; ++i)
    if (!std::isfinite(data_->qpos[i])) throw std::runtime_error("Non-finite physics state; check profile/timestep");
  for (int i = 0; i < mjNWARNING; ++i)
    if (data_->warning[i].number) throw std::runtime_error("MuJoCo warning " + std::to_string(i) + "; check profile/timestep");
}
void Simulation::apply_mechanisms(const Command& command) {
  if (lift_dof_ < 0) return;
  const auto& lift = config_.lift;
  const double leverage = lift_leverage(lift);
  const double speed = data_->qvel[lift_dof_];
  const double voltage = std::clamp(command.lift, -1.0, 1.0) * config_.supply_voltage_v;
  // Gravity feedforward holds station at zero command, as a V5 lift program does.
  const double hold = lift.carriage_mass_kg * config_.gravity_m_s2 / (leverage * lift.efficiency);
  const double stall = cartridge_stall(lift.cartridge_rpm);
  const double height = data_->qpos[lift_qpos_];
  double command_v = voltage;
  if (std::abs(command.lift) < 1e-9) {
    const double free_speed = lift.cartridge_rpm * 2 * pi / 60;
    const double feedforward = hold / (stall * lift.motors) * config_.supply_voltage_v
      + speed * leverage / free_speed * config_.supply_voltage_v;
    const double station = lift.hold_kp_v_per_m * (lift_target_m_ - height) - lift.hold_kd_v_per_m_s * speed;
    command_v = std::clamp(feedforward + station, -config_.supply_voltage_v, config_.supply_voltage_v);
  } else {
    lift_target_m_ = std::clamp(height, 0.0, lift.travel_m);
  }
  const double torque = geared_motor_torque(command_v, speed * leverage, stall, lift.cartridge_rpm,
                                            lift.motors, lift.efficiency, config_.supply_voltage_v);
  const double force = torque * leverage;
  data_->qfrc_applied[lift_dof_] += force;
  mechanisms_.lift_voltage_v = command_v; mechanisms_.lift_force_n = force;
  if (claw_dof_ < 0) return;
  const auto& claw = config_.claw;
  const double claw_speed = data_->qvel[claw_dof_];
  const double claw_voltage = std::clamp(command.claw, -1.0, 1.0) * config_.supply_voltage_v;
  const double claw_stall = cartridge_stall(claw.cartridge_rpm);
  const double reduction = 1 / claw.gear_ratio;
  double claw_torque = geared_motor_torque(claw_voltage, claw_speed * reduction, claw_stall,
                                           claw.cartridge_rpm, claw.motors, claw.efficiency,
                                           config_.supply_voltage_v) * reduction;
  // The claw's own weight pulls it toward the floor; holding it out costs torque.
  const double angle = data_->qpos[claw_qpos_];
  const double gravity_torque = claw.mass_kg * config_.gravity_m_s2 * claw.length_m / 2 * std::cos(angle);
  if (std::abs(command.claw) < 1e-9) claw_torque += gravity_torque+std::clamp(4*(claw_target_rad_-angle)-.3*claw_speed,-claw_stall*reduction,claw_stall*reduction);
  else claw_target_rad_=std::clamp(angle,radians(claw.min_angle_deg),radians(claw.max_angle_deg));
  data_->qfrc_applied[claw_dof_] += claw_torque;
  mechanisms_.claw_voltage_v = claw_voltage;
}
void Simulation::apply_grip(const Command& command) {
  if (grip_site_ < 0 || piece_body_.empty()) return;
  const auto& claw = config_.claw;
  const auto* grip = data_->site_xpos + 3 * grip_site_;
  mechanisms_.intake_command = command.intake;
  if (command.intake < -1e-9) held_piece_ = -1;            // Reversing the intake ejects.
  if (held_piece_ < 0 && command.intake > 1e-9) {
    // A running intake picks up the nearest piece inside the claw's reach.
    double best = claw.intake_reach_m;
    for (size_t i = 0; i < piece_body_.size(); ++i) {
      if(!piece_active_[i])continue;
      const auto& type=config_.field.pieces[i].type;
      if(type!="pin" && config_.field.find_type(type)->shape!="override_pin")continue;
      const auto* position = data_->xpos + 3 * piece_body_[i];
      const double distance = std::sqrt(std::pow(position[0]-grip[0], 2) + std::pow(position[1]-grip[1], 2)
                                        + std::pow(position[2]-grip[2], 2));
      if (distance < best) { best = distance; held_piece_ = static_cast<int>(i); }
    }
  }
  mechanisms_.held = held_piece_ >= 0 ? 1 : 0;
  if (held_piece_ < 0) return;
  // The piece is pulled to the claw by a capped spring-damper, so its weight
  // loads the lift and a hard enough knock strips it out of the claw.
  const size_t index = static_cast<size_t>(held_piece_);
  const int body = piece_body_[index];
  const double mass = model_->body_mass[body];
  const double omega = 45;
  const double stiffness = mass * omega * omega, damping = 2 * mass * omega;
  const auto* position = data_->xpos + 3 * body;
  mj_jac(model_.get(), data_.get(), jacobian_.data(), nullptr, position, body);
  mjtNum force[3]{};
  double magnitude = 0;
  for (int axis = 0; axis < 3; ++axis) {
    const double velocity = data_->qvel[piece_dof_[index] + axis];
    force[axis] = stiffness * (grip[axis] - position[axis]) - damping * velocity;
    magnitude += force[axis] * force[axis];
  }
  magnitude = std::sqrt(magnitude);
  if (magnitude > claw.hold_force_n) {
    for (auto& value : force) value *= claw.hold_force_n / magnitude;
    if (magnitude > 3 * claw.hold_force_n) { held_piece_ = -1; mechanisms_.held = 0; return; }
  }
  mj_applyFT(model_.get(), data_.get(), force, nullptr, position, body, data_->qfrc_applied);
  const mjtNum reaction[3]{-force[0], -force[1], -force[2]};
  mj_applyFT(model_.get(), data_.get(), reaction, nullptr, grip, claw_body_, data_->qfrc_applied);
}
int Simulation::match_stock(int loader,bool cup) const {
  if(loader<0 || loader>=static_cast<int>(loader_body_.size()))return 0;
  const std::string alliance=loader<2?"red":"blue";
  int count=0;
  for(size_t i=0;i<piece_active_.size();++i)if(!piece_active_[i]){
    const auto& p=config_.field.pieces[i];
    if(p.alliance==alliance && p.type==(cup?"cup":"pin"))++count;
  }
  return count;
}
void Simulation::toggle_loader(int loader){
  if(loader>=0 && loader<static_cast<int>(loader_target_.size()))loader_target_[loader]=loader_target_[loader]>.1?0:.2185;
}
bool Simulation::introduce_match_load(int loader,bool cup,bool flipped){
  if(config_.cad_preview || loader<0 || loader>=static_cast<int>(loader_body_.size()))return false;
  const std::string alliance=loader<2?"red":"blue";
  const auto* mouth=data_->xpos+3*loader_body_[loader];
  for(size_t i=0;i<piece_active_.size();++i)if(!piece_active_[i]){
    const auto& p=config_.field.pieces[i];
    if(p.alliance!=alliance || p.type!=(cup?"cup":"pin"))continue;
    const auto* type=config_.field.find_type(p.type);
    const double z=mouth[2]+.365+type->height_m/2+.01;
    for(size_t other=0;other<piece_active_.size();++other)if(piece_active_[other]){
      const auto* location=data_->xpos+3*piece_body_[other];
      if(std::hypot(location[0]-mouth[0],location[1]-mouth[1])<.09 && std::abs(location[2]-z)<.17)return false;
    }
    auto* pose=data_->qpos+piece_qpos_[i];pose[0]=mouth[0];pose[1]=mouth[1];pose[2]=z;
    pose[3]=flipped?0:1;pose[4]=flipped?1:0;pose[5]=pose[6]=0;
    mju_zero(data_->qvel+piece_dof_[i],6);piece_active_[i]=true;
    mj_forward(model_.get(),data_.get());return true;
  }
  return false;
}
void Simulation::update_score() {
  if (!config_.has_field) return;
  std::fill(zone_counts_.begin(), zone_counts_.end(), 0);
  field_state_ = {};
  field_state_.pieces = static_cast<int>(std::count(piece_active_.begin(),piece_active_.end(),true));
  for (size_t i = 0; i < piece_body_.size(); ++i) {
    if (!piece_active_[i] || static_cast<int>(i) == held_piece_) continue;
    const auto* position = data_->xpos + 3 * piece_body_[i];
    const auto& piece = config_.field.pieces[i];
    for (size_t z = 0; z < config_.field.zones.size(); ++z) {
      const auto& zone = config_.field.zones[z];
      bool inside = true;
      for (int axis = 0; axis < 3; ++axis)
        inside = inside && std::abs(position[axis] - zone.position_m[axis]) <= zone.size_m[axis] / 2;
      if (!inside) continue;
      ++zone_counts_[z];
      ++field_state_.scored;
      for (const auto& [type, value] : zone.points) {
        if (type != piece.type) continue;
        field_state_.points_total += value;
        if (zone.alliance == "red") field_state_.points_red += value;
        else if (zone.alliance == "blue") field_state_.points_blue += value;
      }
      break;   // A piece scores in the first zone that contains it.
    }
  }
}
State Simulation::state() const {
  State s; s.time_s = static_cast<double>(ticks_)*config_.timestep_s;
  s.x_m = data_->qpos[chassis_qpos_]; s.y_m = data_->qpos[chassis_qpos_+1]; s.z_m = data_->qpos[chassis_qpos_+2];
  const auto* q = data_->qpos+chassis_qpos_+3;
  s.heading_rad = std::atan2(2*(q[0]*q[3]+q[1]*q[2]), 1-2*(q[2]*q[2]+q[3]*q[3]));
  s.vx_m_s = data_->qvel[chassis_dof_]; s.vy_m_s = data_->qvel[chassis_dof_+1];
  const auto* r = data_->xmat+9*chassis_;
  s.yaw_rate_rad_s = r[6]*data_->qvel[chassis_dof_+3]+r[7]*data_->qvel[chassis_dof_+4]+r[8]*data_->qvel[chassis_dof_+5];
  s.wheels = wheels_;
  s.mechanisms = mechanisms_;
  s.field = field_state_;
  if (lift_dof_ >= 0) {
    s.mechanisms.lift_height_m = data_->qpos[lift_qpos_];
    s.mechanisms.lift_speed_m_s = data_->qvel[lift_dof_];
  }
  if (claw_dof_ >= 0) {
    s.mechanisms.claw_angle_deg = data_->qpos[claw_qpos_] * 180 / pi;
    s.mechanisms.claw_speed_deg_s = data_->qvel[claw_dof_] * 180 / pi;
  }
  for (size_t i = 0; i < 4; ++i) { s.wheels[i].position_rad = data_->qpos[qpos_[i]]; s.wheels[i].speed_rad_s = data_->qvel[dof_[i]]; }
  return s;
}
void csv_header(std::ostream& out) {
  out << "time_s,x_m,y_m,z_m,heading_rad,vx_m_s,vy_m_s,yaw_rate_rad_s"
      << ",lift_m,lift_speed_m_s,lift_voltage_v,claw_deg,claw_speed_deg_s,intake,held"
      << ",points_red,points_blue,pieces_scored";
  for (int i = 0; i < 4; ++i) for (const char* field : {"voltage_v","position_rad","speed_rad_s","torque_nm","load_n","force_n","slip_m_s"})
    out << ",wheel" << i << '_' << field;
  out << '\n';
}
void csv_row(std::ostream& out, const State& s) {
  out << std::setprecision(12) << s.time_s << ',' << s.x_m << ',' << s.y_m << ',' << s.z_m << ',' << s.heading_rad
    << ',' << s.vx_m_s << ',' << s.vy_m_s << ',' << s.yaw_rate_rad_s
    << ',' << s.mechanisms.lift_height_m << ',' << s.mechanisms.lift_speed_m_s << ',' << s.mechanisms.lift_voltage_v
    << ',' << s.mechanisms.claw_angle_deg << ',' << s.mechanisms.claw_speed_deg_s << ',' << s.mechanisms.intake_command
    << ',' << s.mechanisms.held << ',' << s.field.points_red << ',' << s.field.points_blue << ',' << s.field.scored;
  for (const auto& w : s.wheels) out << ',' << w.voltage_v << ',' << w.position_rad << ',' << w.speed_rad_s << ','
    << w.torque_nm << ',' << w.load_n << ',' << w.force_n << ',' << w.slip_m_s;
  out << '\n';
}
}
