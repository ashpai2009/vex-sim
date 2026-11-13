#include "vexsim/simulation.hpp"
#include <mutex>
#include "vexsim/model.hpp"
#include "vexsim/visuals.hpp"
#include "vexsim/start_placement.hpp"
#include "vexsim/override_scoring.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <fstream>
#include <locale>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <cstdint>
#include <cstdio>
#include <unistd.h>
#include <cstdlib>
#include <filesystem>
#include <vector>

namespace vexsim {
namespace {
// Compiling this robot's 944k mesh vertices costs MuJoCo about 19 s on an i7-7820HQ,
// every single launch, and the result is a pure function of the generated XML and
// the mesh bytes. It is cached as MuJoCo's own binary model, which loads in 0.6 s.
// The key covers the XML, each mesh file's path, size and modification time, and
// the MuJoCo version, so any change to any of them recompiles instead.
std::uint64_t fold(std::uint64_t hash, const void* bytes, size_t count) {
  const auto* data = static_cast<const unsigned char*>(bytes);
  for (size_t i = 0; i < count; ++i) { hash ^= data[i]; hash *= 0x100000001b3ull; }
  return hash;
}
std::uint64_t fold(std::uint64_t hash, const std::string& text) { return fold(hash, text.data(), text.size()); }
std::filesystem::path model_cache_directory() {
  std::error_code ignored;
  if (const char* home = std::getenv("HOME")) {
    const auto caches = std::filesystem::path(home)/"Library"/"Caches"/"vex-sim";
    std::filesystem::create_directories(caches, ignored);
    if (std::filesystem::is_directory(caches, ignored)) return caches;
  }
  // An empty path (no usable directory) disables the cache rather than writing
  // into the current directory.
  auto temp = std::filesystem::temp_directory_path(ignored);
  return ignored ? std::filesystem::path{} : temp;
}
// An entry is as large as the compiled meshes (393 MB for this robot), so only
// the current model and one predecessor are kept.
void prune_model_cache(const std::filesystem::path& directory, const std::filesystem::path& keep) {
  std::error_code ignored;
  std::vector<std::pair<std::filesystem::file_time_type, std::filesystem::path>> entries;
  for (const auto& entry : std::filesystem::directory_iterator(directory, ignored))
    if (entry.path().extension() == ".mjb" && entry.path() != keep)
      entries.push_back({entry.last_write_time(ignored), entry.path()});
  std::sort(entries.begin(), entries.end(), [](const auto& a, const auto& b){ return a.first > b.first; });
  for (size_t i = 1; i < entries.size(); ++i) std::filesystem::remove(entries[i].second, ignored);
}
}
namespace {
constexpr double grasp_userdata_tag=1516.2027;
constexpr int userdata_chassis=3,userdata_start_count=4,userdata_start_bodies=5;
mjfConFilt previous_contact_filter=nullptr;
bool body_descends_from(const mjModel* m,int body,int ancestor) {
  while(body>0){if(body==ancestor)return true;body=m->body_parentid[body];}
  return false;
}
int grasp_contact_filter(const mjModel* m,mjData* d,int g1,int g2) {
  // Installing mjcb_contactfilter replaces MuJoCo's own geom contype/conaffinity
  // test; only its body-level broadphase prune remains. Until Step 5 nothing put
  // the test back, so any two geoms on bodies that passed the prune could collide
  // whatever their bits said: the 1516X Toggle flexwheels (32/17) struck the
  // perimeter (4/6) rigidly. Applied first, exactly as MuJoCo's default would.
  if(!(m->geom_contype[g1]&m->geom_conaffinity[g2])&&!(m->geom_contype[g2]&m->geom_conaffinity[g1]))return 1;
  if(m->nuserdata>=userdata_start_bodies && d->userdata[0]==grasp_userdata_tag) {
    const int b1=m->geom_bodyid[g1],b2=m->geom_bodyid[g2];
    for(int slot=1;slot<=2;++slot) {
      const int held=static_cast<int>(d->userdata[slot])-1;
      if(held>=0 && ((b1==held && (m->geom_contype[g2]&8)) ||
        (b2==held && (m->geom_contype[g1]&8))))return 1;
    }
    const int chassis=static_cast<int>(d->userdata[userdata_chassis])-1;
    const int count=std::clamp(static_cast<int>(d->userdata[userdata_start_count]),0,
                               m->nuserdata-userdata_start_bodies);
    if(chassis>=0)for(int i=0;i<count;++i){
      const int ignored=static_cast<int>(d->userdata[userdata_start_bodies+i])-1;
      if(ignored>=0&&((body_descends_from(m,b1,chassis)&&body_descends_from(m,b2,ignored))||
                      (body_descends_from(m,b2,chassis)&&body_descends_from(m,b1,ignored))))return 1;
    }
  }
  return previous_contact_filter?previous_contact_filter(m,d,g1,g2):0;
}
void install_grasp_filter() {
  static std::once_flag once;
  std::call_once(once,[]{previous_contact_filter=mjcb_contactfilter;mjcb_contactfilter=grasp_contact_filter;});
}
// MuJoCo's default warning handler prints to stdout, which corrupts the JSON that
// the headless tools print there (for example a failed best-effort cache write).
// Warnings go to stderr and MuJoCo's log file instead, unless an app set its own.
void install_warning_handler() {
  static std::once_flag once;
  std::call_once(once,[]{
    if(mju_user_warning)return;
    mju_user_warning=[](const char* message){
      std::fprintf(stderr,"MuJoCo warning: %s\n",message);
      mju_writeLog("WARNING",message);
    };
  });
}
}
std::vector<double> mix_drive(const Config& c, Command command) {
  for (double v : {command.forward, command.strafe, command.turn})
    if (!std::isfinite(v)) throw std::runtime_error("drive commands must be finite");
  command.forward = std::clamp(command.forward, -1.0, 1.0);
  command.strafe = std::clamp(command.strafe, -1.0, 1.0);
  command.turn = std::clamp(command.turn, -1.0, 1.0);
  // A tank base has no strafe authority at all: every wheel drives fore-aft and
  // omni rollers only let the side slide. The command is dropped, not faked.
  const bool tank = c.drivetrain_type == "tank";
  if (tank) command.strafe = 0;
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
  if (max_forward < 1e-6 || (!tank && max_strafe < 1e-6)) throw std::runtime_error("wheel layout cannot translate in X and Y");
  std::vector<double> result(c.wheels.size());
  double largest = 1;
  for (size_t i = 0; i < c.wheels.size(); ++i) {
    const auto& w = c.wheels[i];
    const double dx = std::cos(radians(w.drive_angle_deg)), dy = std::sin(radians(w.drive_angle_deg));
    const double lever = w.x_m * dy - w.y_m * dx;
    result[i] = command.forward * dy / max_forward + (tank ? 0 : command.strafe * dx / max_strafe)
      + command.turn * lever / max_lever;
    largest = std::max(largest, std::abs(result[i]));
  }
  for (auto& v : result) v /= largest;
  return result;
}
double motor_torque(const Config& c, double voltage, double wheel_speed, bool brake, int motors, double side_gain) {
  if (motors < 1) throw std::runtime_error("a driven wheel needs at least one motor");
  const auto& k = c.drive_response;  // Defaults (scales 1, losses 0) reproduce the plain law exactly.
  const double motor_speed = wheel_speed * c.external_ratio;
  // Drivetrain losses fitted in Step 3, per motor at its cartridge output. They act
  // whether the motor drives, brakes or coasts, as gearbox friction does.
  const double loss = k.friction_torque_nm * std::tanh(motor_speed / drive_friction_smoothing_rad_s)
                    + k.viscous_drag_nm_per_rad_s * motor_speed;
  if (!brake && std::abs(voltage) < 1e-12)
    return -loss * motors * c.external_ratio - c.bearing_drag_nm_per_rad_s * wheel_speed;
  const double free_speed = c.free_speed_rpm * k.free_speed_scale * 2 * pi / 60;
  const double stall = c.stall_torque_nm * k.torque_scale * side_gain;
  const double limit = c.max_torque_nm * k.torque_scale * side_gain;
  // Short-circuit braking is the back-EMF term with no applied voltage.
  const double emf = std::abs(voltage) < 1e-12 ? k.brake_scale * motor_speed / free_speed : motor_speed / free_speed;
  const double torque = std::clamp(stall * (voltage / c.nominal_voltage_v - emf), -limit, limit);
  // Same operation order as before the calibration existed, so unset values are bit-identical.
  return torque * motors * c.external_ratio * c.efficiency - loss * motors * c.external_ratio
    - c.bearing_drag_nm_per_rad_s * wheel_speed;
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
  install_grasp_filter();
  install_warning_handler();
  config_.validate();
  (void)mix_drive(config_, {});
  const auto xml = make_model(config_);
  mjVFS vfs; mj_defaultVFS(&vfs);
  if (mj_addBufferVFS(&vfs, "robot.xml", xml.c_str(), static_cast<int>(xml.size()+1))) {
    mj_deleteVFS(&vfs); throw std::runtime_error("Could not allocate generated model");
  }
  char error[2048]{};
  std::filesystem::path cached;
  if (config_.model_cache && !config_.visual_meshes.empty()) {
    std::error_code ignored;
    std::uint64_t key = fold(0xcbf29ce484222325ull, xml);
    key = fold(key, std::string(mj_versionString()));
    for (const auto& mesh : config_.visual_meshes) {
      key = fold(key, mesh.file.string());
      const auto size = static_cast<std::uint64_t>(std::filesystem::file_size(mesh.file, ignored));
      key = fold(key, &size, sizeof(size));
      const auto written = std::filesystem::last_write_time(mesh.file, ignored).time_since_epoch().count();
      key = fold(key, &written, sizeof(written));
    }
    std::ostringstream name; name.imbue(std::locale::classic());
    name << "model-" << std::hex << key << '-' << std::dec << xml.size() << ".mjb";
    const auto directory = model_cache_directory();
    if (!directory.empty()) cached = directory/name.str();
    if (!cached.empty() && std::filesystem::exists(cached, ignored)) {
      model_.reset(mj_loadModel(cached.string().c_str(), nullptr));
      // A truncated or foreign file must never become the robot: fall through
      // to a full compile instead, and replace the entry.
      if (model_ && mj_name2id(model_.get(), mjOBJ_BODY, "chassis") < 0) model_.reset();
      if (!model_) std::filesystem::remove(cached, ignored);
    }
  }
  if (!model_) try{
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
  if (model_ && !cached.empty() && !std::filesystem::exists(cached)) {
    std::error_code ignored;
    // Best effort: a read-only or full cache directory must not stop a run.
    // Per-process, so two simulators warming the same cache cannot truncate
    // each other's half-written file.
    const auto partial = std::filesystem::path(cached)
      .replace_extension("." + std::to_string(static_cast<long long>(::getpid())) + ".partial");
    mj_saveModel(model_.get(), partial.string().c_str(), nullptr, 0);
    if (std::filesystem::file_size(partial, ignored) > 0 && !ignored) {
      std::filesystem::rename(partial, cached, ignored);
      if (ignored) std::filesystem::remove(partial, ignored);
      else prune_model_cache(cached.parent_path(), cached);
    } else std::filesystem::remove(partial, ignored);
  }
  if (!model_) {
    std::string message=std::string("Could not compile robot MJCF: ")+error;
    for(size_t i=0;i<config_.visual_meshes.size();++i)message+="\n"+mesh_vfs_name(config_.visual_meshes[i],i)+" -> "+config_.visual_meshes[i].file.string();
    throw std::runtime_error(message);
  }
  if(config_.physics_threads>1)thread_pool_.reset(mju_threadPoolCreate(config_.physics_threads));
  apply_surface_textures(model_.get());
  data_.reset(mj_makeData(model_.get()));
  if (!data_) throw std::runtime_error("Could not allocate MuJoCo data");
  chassis_ = mj_name2id(model_.get(), mjOBJ_BODY, "chassis");
  // Game pieces are free bodies too, so the chassis is not always first in qpos.
  const int chassis_joint = mj_name2id(model_.get(), mjOBJ_JOINT, "chassis_free");
  if (chassis_ < 0 || chassis_joint < 0) throw std::runtime_error("chassis body missing from the generated model");
  chassis_qpos_ = model_->jnt_qposadr[chassis_joint];
  chassis_dof_ = model_->jnt_dofadr[chassis_joint];
  // Step 3 yaw inertia, applied to this run's model after the cache is written, so
  // the cached compiled model never depends on a calibration value.
  if (config_.drive_response.yaw_inertia_scale != 1)
    model_->body_inertia[3*chassis_+2] *= config_.drive_response.yaw_inertia_scale;
  floor_ = mj_name2id(model_.get(), mjOBJ_GEOM, "floor");
  for (int w = 0; w < 4; ++w) walls_[w] = mj_name2id(model_.get(), mjOBJ_GEOM, ("wall"+std::to_string(w)).c_str());
  // Step 4 wall friction, at runtime so the compiled model and its cache never change.
  // A higher priority makes MuJoCo use the wall's friction for every contact with it.
  if (config_.contact_response.wall_friction)
    for (int g : walls_) if (g >= 0) {
      model_->geom_friction[3*g] = *config_.contact_response.wall_friction;
      model_->geom_priority[g] = 10;
    }
  const size_t wheel_count = config_.wheels.size();
  if (config_.wheel_motors.size() != wheel_count || config_.wheel_sign.size() != wheel_count)
    throw std::runtime_error("wheel_motors and wheel_sign must list one entry per wheel");
  body_.assign(wheel_count, -1); geom_.assign(wheel_count, -1); dof_.assign(wheel_count, -1); qpos_.assign(wheel_count, -1);
  wheels_.assign(wheel_count, {}); loads_.assign(wheel_count, 0); voltages_.assign(wheel_count, 0);
  side_gain_.assign(wheel_count, 1.0);
  for (size_t i = 0; i < wheel_count; ++i) if (config_.drive_response.side_balance != 0)
    side_gain_[i] = config_.wheels[i].x_m < 0 ? 1 + config_.drive_response.side_balance : 1 - config_.drive_response.side_balance;
  delay_ticks_ = static_cast<int>(std::llround(config_.drive_response.command_delay_s / config_.timestep_s));
  delayed_.assign(static_cast<size_t>(delay_ticks_), {std::vector<double>(wheel_count, 0.), {}});
  encoder_previous_rad_.assign(wheel_count, 0); encoder_tare_rad_.assign(wheel_count, 0);
  for (size_t i = 0; i < wheel_count; ++i) {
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
  for (size_t i = 0; i < config_.bodies.size(); ++i) {
    const auto& body = config_.bodies[i];
    ImportedJoint entry;entry.body = i;
    if (mj_name2id(model_.get(), mjOBJ_BODY, body.name.c_str()) < 0)
      throw std::runtime_error("imported body missing from the generated model: " + body.name);
    if (body.joint != "fixed") {
      const int joint = mj_name2id(model_.get(), mjOBJ_JOINT, (body.name + "_joint").c_str());
      if (joint < 0) throw std::runtime_error("imported joint missing from the generated model: " + body.name);
      entry.dof = model_->jnt_dofadr[joint]; entry.qpos = model_->jnt_qposadr[joint];
      // Generalised leverage: motor radians per unit of joint travel. For a hinge
      // that is the plain reduction; for a slide it is the turns-per-metre of the
      // spool, rack or chain the profile measured.
      entry.scale = body.joint == "slide" ? 1 : pi / 180;
      entry.leverage = body.joint == "slide" ? 2 * pi / body.output_per_motor_rev : 1 / body.output_per_motor_rev;
    }
    imported_.push_back(entry);
  }
  imported_target_.assign(config_.bodies.size(), 0.0);
  imported_voltage_.assign(config_.bodies.size(), 0.0);
  imported_driven_.assign(config_.bodies.size(), false);
  ratchet_pawl_.assign(config_.bodies.size(), std::nan(""));
  rotor_position_.assign(config_.bodies.size(), std::nan(""));
  rotor_speed_.assign(config_.bodies.size(), 0.); rotor_load_.assign(config_.bodies.size(), 0.);
  piston_extended_.assign(config_.bodies.size(), 0); piston_pressed_.assign(config_.bodies.size(), 0);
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
    auto register_pair=[&](const std::array<int,2>& pair){
      const auto name="nested_"+std::to_string(pair[0])+"_"+std::to_string(pair[1]);
      const int equality=mj_name2id(model_.get(),mjOBJ_EQUALITY,name.c_str());
      if (equality<0) throw std::runtime_error("nested Cup+Pin constraint missing");
      nested_pairs_.push_back({pair[0],pair[1],equality});
      return equality;
    };
    for (const auto& pair:upright_cup_pin_pairs(config_.field)) register_pair(pair);
    // Reserved nested match-load stock. The weld exists so a Loader can dispense a
    // Pin already seated in a Cup as one object, but it stays off until that
    // happens, or the two reserve bodies would be welded together off the field.
    for (const auto& pair:match_load_cup_pin_pairs(config_.field)) {
      match_pairs_.push_back(nested_pairs_.size());
      register_pair(pair);
    }
    zone_counts_.assign(config_.field.zones.size(), 0);
  }
  jacobian_.resize(static_cast<size_t>(3 * model_->nv));
  for(const auto& roller:config_.rollers){const int joint=mj_name2id(model_.get(),mjOBJ_JOINT,(roller.name+"_hinge").c_str());
    if(joint<0)throw std::runtime_error("roller joint missing");roller_dof_.push_back(model_->jnt_dofadr[joint]);
    roller_geom_.push_back(mj_name2id(model_.get(),mjOBJ_GEOM,(roller.name+"_contact").c_str()));}
  if(config_.has_field)for(const auto& toggle:config_.field.toggles)if(toggle.rotary){
    const int body=mj_name2id(model_.get(),mjOBJ_BODY,toggle.name.c_str());
    const int joint=mj_name2id(model_.get(),mjOBJ_JOINT,(toggle.name+"_hinge").c_str());
    if(body>=0&&joint>=0){toggle_body_.push_back(body);toggle_dof_.push_back(model_->jnt_dofadr[joint]);
      toggle_qpos_.push_back(model_->jnt_qposadr[joint]);}
  }
  if(config_.has_field)for(const auto& structure:config_.field.structures)if(structure.shape=="override_goal"){
    const int body=mj_name2id(model_.get(),mjOBJ_BODY,structure.name.c_str());
    if(body>=0){goal_body_.push_back(body);goal_top_m_.push_back(structure.position_m[2]+structure.size_m[2]);
      // Alliance Goal colour (decides each Quadrant's colour for RSC3), read from the
      // Goal's drawn colour: saturated red or blue; the neutral Goals are gray.
      const auto& c=structure.rgba;
      goal_colour_.push_back(c[0]>.5&&c[0]>3*c[2]?'r':c[2]>.5&&c[2]>3*c[0]?'b':'n');}
  }
  if(config_.has_field)for(const auto& s:config_.field.structures)if(s.shape=="override_loader"){
    const int joint=mj_name2id(model_.get(),mjOBJ_JOINT,(s.name+"_slide").c_str());
    loader_body_.push_back(mj_name2id(model_.get(),mjOBJ_BODY,s.name.c_str()));
    loader_dof_.push_back(model_->jnt_dofadr[joint]);loader_qpos_.push_back(model_->jnt_qposadr[joint]);loader_target_.push_back(0);
  }
  for(const auto& motor:config_.motors){
    MotorSource source;const auto& name=motor.assignment;
    if(name.rfind("wheel",0)==0&&name.size()>5){
      const size_t wheel=std::stoul(name.substr(5));
      if(wheel<qpos_.size())source={qpos_[wheel],dof_[wheel],config_.external_ratio};
    } else if(name=="lift"&&lift_dof_>=0)source={lift_qpos_,lift_dof_,lift_leverage(config_.lift)};
    else if(name=="claw"&&claw_dof_>=0)source={claw_qpos_,claw_dof_,1/config_.claw.gear_ratio};
    else {
      for(const auto& entry:imported_)if(entry.dof>=0&&config_.bodies[entry.body].name==name){
        source={entry.qpos,entry.dof,entry.leverage,static_cast<int>(entry.body)};break;}
      // A roller turns at its motor's speed; a mirrored roller turns the other way.
      const std::string command=name=="toggle_roller"?"toggle":name;
      if(source.qpos<0)for(size_t r=0;r<config_.rollers.size();++r){
        const auto& roller=config_.rollers[r];
        if(roller.linked_to.empty()&&(roller.command==command||roller.name==name)){
          const int joint=mj_name2id(model_.get(),mjOBJ_JOINT,(roller.name+"_hinge").c_str());
          source={model_->jnt_qposadr[joint],roller_dof_[r],roller.reversed?-1.:1.};break;
        }
      }
    }
    motor_source_.push_back(source);
  }
  motor_tare_.assign(motor_source_.size(),0);
  reset();
}
void Simulation::tare_encoders(){
  for(size_t i=0;i<qpos_.size();++i)encoder_tare_rad_[i]=data_->qpos[qpos_[i]];
  for(size_t i=0;i<motor_source_.size();++i)
    if(motor_source_[i].qpos>=0)motor_tare_[i]=data_->qpos[motor_source_[i].qpos];
}
bool Simulation::select_preload(const std::string& alliance) {
  if(alliance!="red"&&alliance!="blue")throw std::runtime_error("Preload alliance must be red or blue");
  if(ticks_!=0||grip_site_<0||claw_body_<0)return false;
  const bool available=std::any_of(config_.field.pieces.begin(),config_.field.pieces.end(),
    [&](const PieceInstance& piece){return piece.preload&&piece.alliance==alliance;});
  if(!available)return false;
  preload_alliance_=alliance;
  seat_preload();
  return true;
}
void Simulation::seat_preload() {
  if(preload_alliance_.empty()||grip_site_<0)return;
  mj_forward(model_.get(),data_.get());
  int chosen=-1;
  for(size_t i=0;i<config_.field.pieces.size();++i){
    const auto& piece=config_.field.pieces[i];if(!piece.preload)continue;
    piece_active_[i]=false;
    for(int a=0;a<7;++a)data_->qpos[piece_qpos_[i]+a]=model_->qpos0[piece_qpos_[i]+a];
    for(int a=0;a<6;++a)data_->qvel[piece_dof_[i]+a]=0;
    if(piece.alliance==preload_alliance_)chosen=static_cast<int>(i);
  }
  if(chosen<0)return;
  held_[0]={};held_[0].index=chosen;
  held_[1]={};ejecting_={-1,-1};
  // Start the preload exactly where a floor-fed Pin settles once intaken:
  // aligned with the lowered claw and held at the wrist rollers' capture point,
  // which is the hold target once seating finishes. Nothing drags it into place.
  const int q=piece_qpos_[chosen];
  const auto* grip=data_->site_xpos+3*grip_site_;
  const auto* wrist=data_->xmat+9*claw_body_;
  mjtNum mouth[3]{};int wrist_rollers=0;
  for(const auto& roller:config_.rollers)if(roller.command=="gripper"&&roller.parent=="claw"){
    const int body=mj_name2id(model_.get(),mjOBJ_BODY,roller.name.c_str());
    for(int a=0;a<3;++a)mouth[a]+=data_->xpos[3*body+a];++wrist_rollers;
  }
  auto& offset=held_[0].offset;
  if(wrist_rollers){
    for(auto& value:mouth)value/=wrist_rollers;
    mjtNum delta[3];mju_sub3(delta,mouth,grip);mju_mulMatTVec(offset.data(),wrist,delta,3,3);
  }
  mjtNum world[3];mju_mulMatVec(world,wrist,offset.data(),3,3);
  for(int a=0;a<3;++a)data_->qpos[q+a]=grip[a]+world[a];
  // Axis along the wrist, as the flexwheels align a captured Pin.
  for(int a=0;a<4;++a)data_->qpos[q+3+a]=data_->xquat[4*claw_body_+a];
  held_[0].relative_quat={1,0,0,0};
  piece_active_[chosen]=true;
  data_->userdata[1]=piece_body_[chosen]+1;data_->userdata[2]=0;
  mechanisms_.held=1;mechanisms_.held_pin=true;mechanisms_.held_cup=false;
  mj_forward(model_.get(),data_.get());
}
void Simulation::place_robot(double x_m, double y_m, double heading_deg) {
  if(!std::isfinite(x_m)||!std::isfinite(y_m)||!std::isfinite(heading_deg))
    throw std::runtime_error("start pose must be finite");
  // Validate the robot's actual projected starting footprint at this heading.
  // A circumscribed radius made valid wall-contact starts impossible for a
  // rectangular chassis, especially when it was rotated.
  const auto footprint=start_footprint(config_,heading_deg);
  const double inner=config_.field_side_m/2;
  constexpr double tolerance=1e-6;
  if(x_m+footprint.min_x< -inner-tolerance||x_m+footprint.max_x>inner+tolerance||
     y_m+footprint.min_y< -inner-tolerance||y_m+footprint.max_y>inner+tolerance)
    throw std::runtime_error("start pose puts the robot through the perimeter wall");
  start_grace_body_.clear();sync_start_contact_grace();
  const double yaw=radians(heading_deg),start_yaw=radians(config_.start_heading_deg);
  if(config_.keep_upright){
    // The two slide axes were baked to the start heading, so the placement is
    // expressed in that basis rather than in world X/Y.
    const double dx=x_m-config_.start_x_m,dy=y_m-config_.start_y_m;
    data_->qpos[chassis_qpos_+0]=dx*std::cos(start_yaw)-dy*std::sin(start_yaw);
    data_->qpos[chassis_qpos_+1]=dx*std::sin(start_yaw)+dy*std::cos(start_yaw);
    data_->qpos[chassis_qpos_+3]=std::remainder(yaw-start_yaw,2*pi);
    for(int a=0;a<4;++a)data_->qvel[chassis_dof_+a]=0;
  }else{
    data_->qpos[chassis_qpos_+0]=x_m;data_->qpos[chassis_qpos_+1]=y_m;
    data_->qpos[chassis_qpos_+2]=config_.start_z_m;
    data_->qpos[chassis_qpos_+3]=std::cos(yaw/2);
    data_->qpos[chassis_qpos_+4]=data_->qpos[chassis_qpos_+5]=0;
    data_->qpos[chassis_qpos_+6]=std::sin(yaw/2);
    for(int a=0;a<6;++a)data_->qvel[chassis_dof_+a]=0;
  }
  // Odometry and the IMU integrate from where the robot now stands, the way a
  // program that tares at the start of autonomous does.
  previous_heading_rad_=yaw;odometry_state_.x_m=x_m;odometry_state_.y_m=y_m;
  odometry_heading_deg_=-heading_deg;odometry_state_.heading_deg=-heading_deg;
  odometry_state_.vx_m_s=odometry_state_.vy_m_s=odometry_state_.error_m=0;
  true_rotation_deg_=imu_reading_deg_=imu_sampled_deg_=0;
  mj_forward(model_.get(),data_.get());
  // The footprint above is a bound built from the profile; the solver acts on the
  // actual collision geometry. Any robot proxy left more than 1 mm inside the
  // perimeter would be pushed out on the first step, so the pose is refused.
  for(int i=0;i<data_->ncon;++i){
    const auto& contact=data_->contact[i];if(contact.dist>=-.001)continue;
    const bool wall1=std::find(walls_.begin(),walls_.end(),contact.geom1)!=walls_.end();
    const bool wall2=std::find(walls_.begin(),walls_.end(),contact.geom2)!=walls_.end();
    if(wall1==wall2)continue;
    if(robot_body(model_->geom_bodyid[wall1?contact.geom2:contact.geom1])){
      const char* name=mj_id2name(model_.get(),mjOBJ_GEOM,wall1?contact.geom2:contact.geom1);
      throw std::runtime_error(std::string("start pose puts ")+(name?name:"a robot part")+" through the perimeter wall");
    }
  }
  if(!preload_alliance_.empty()&&ticks_==0)seat_preload();
  // The picker may set the robot against a loose Scoring Object or a Toggle.
  // Remember only the objects touched by this pose. They keep colliding with
  // the floor and the rest of the field, but not this robot until it has moved
  // clear, avoiding the launch/topple impulse from an initial interpenetration.
  for(int i=0;i<data_->ncon;++i){
    const auto& contact=data_->contact[i];if(contact.dist>0)continue;
    const int b1=model_->geom_bodyid[contact.geom1],b2=model_->geom_bodyid[contact.geom2];
    const int other=robot_body(b1)&&!robot_body(b2)?b2:robot_body(b2)&&!robot_body(b1)?b1:-1;
    if(other>=0&&start_grace_candidate(other)&&!start_contact_graced(other))
      start_grace_body_.push_back(other);
  }
  // A welded upright Pin-in-Cup pair must be protected as a unit. Otherwise the
  // untouched half can transfer the very setup impulse this grace is preventing.
  for(const auto& pair:nested_pairs_)if(data_->eq_active[pair.equality]&&
      (start_contact_graced(piece_body_[pair.cup])||start_contact_graced(piece_body_[pair.pin]))) {
    if(!start_contact_graced(piece_body_[pair.cup]))start_grace_body_.push_back(piece_body_[pair.cup]);
    if(!start_contact_graced(piece_body_[pair.pin]))start_grace_body_.push_back(piece_body_[pair.pin]);
  }
  sync_start_contact_grace();
  tare_encoders();
}
bool Simulation::robot_body(int body) const {
  return body_descends_from(model_.get(),body,chassis_);
}
bool Simulation::start_grace_candidate(int body) const {
  return std::find(piece_body_.begin(),piece_body_.end(),body)!=piece_body_.end()||
         std::find(toggle_body_.begin(),toggle_body_.end(),body)!=toggle_body_.end();
}
bool Simulation::start_contact_graced(int body) const {
  return std::find(start_grace_body_.begin(),start_grace_body_.end(),body)!=start_grace_body_.end();
}
void Simulation::sync_start_contact_grace() {
  if(!data_||model_->nuserdata<userdata_start_bodies)return;
  data_->userdata[0]=grasp_userdata_tag;
  data_->userdata[userdata_chassis]=chassis_+1;
  const int capacity=model_->nuserdata-userdata_start_bodies;
  const int count=std::min<int>(start_grace_body_.size(),capacity);
  data_->userdata[userdata_start_count]=count;
  for(int i=0;i<capacity;++i)data_->userdata[userdata_start_bodies+i]=i<count?start_grace_body_[i]+1:0;
}
void Simulation::update_start_contact_grace() {
  if(start_grace_body_.empty())return;
  std::erase_if(start_grace_body_,[&](int ignored){
    for(int robot_geom=0;robot_geom<model_->ngeom;++robot_geom){
      if(!robot_body(model_->geom_bodyid[robot_geom]))continue;
      for(int object_geom=0;object_geom<model_->ngeom;++object_geom){
        if(!body_descends_from(model_.get(),model_->geom_bodyid[object_geom],ignored))continue;
        const bool collides=(model_->geom_contype[robot_geom]&model_->geom_conaffinity[object_geom])||
                            (model_->geom_contype[object_geom]&model_->geom_conaffinity[robot_geom]);
        if(collides&&mj_geomDistance(model_.get(),data_.get(),robot_geom,object_geom,.004,nullptr)<=.003)
          return false;
      }
    }
    return true;
  });
  sync_start_contact_grace();
}
std::string Simulation::start_contact_violation() const {
  for(int i=0;i<data_->ncon;++i){
    const auto& contact=data_->contact[i];
    if(contact.dist>0)continue;
    const int body1=model_->geom_bodyid[contact.geom1];
    const int body2=model_->geom_bodyid[contact.geom2];
    const bool first=robot_body(body1),second=robot_body(body2);
    if(first==second)continue;
    const int other=first?body2:body1;
    if(other==0)continue; // the tile floor and perimeter are world geoms.
    if(start_grace_candidate(other))continue;
    const char* name=mj_id2name(model_.get(),mjOBJ_BODY,other);
    return name?name:"unnamed field object";
  }
  return {};
}
void Simulation::reset() {
  mj_resetData(model_.get(), data_.get());start_grace_body_.clear();
  ticks_ = 0; wheels_.assign(wheels_.size(), {}); std::fill(loads_.begin(), loads_.end(), 0.); std::fill(voltages_.begin(), voltages_.end(), 0.); wheel_stop_.clear(); brake_ = config_.brake; mechanisms_ = {};
  delayed_.assign(static_cast<size_t>(delay_ticks_), {std::vector<double>(voltages_.size(), 0.), {}}); lift_target_m_ = 0; profile_ = {};
  if (claw_qpos_ >= 0) data_->qpos[claw_qpos_] = radians(config_.claw.start_angle_deg);
  claw_target_rad_=radians(config_.claw.start_angle_deg);
  for (size_t i = 0; i < imported_.size(); ++i) {
    const auto& entry = imported_[i];
    if (entry.qpos < 0) continue;
    const double start = config_.bodies[entry.body].start * entry.scale;
    data_->qpos[entry.qpos] = start;
    imported_target_[i] = start;
    imported_voltage_[i] = 0;
    imported_driven_[i] = false;
    ratchet_pawl_[i] = std::nan("");
    rotor_position_[i] = std::nan(""); rotor_speed_[i] = 0; rotor_load_[i] = 0;
    piston_pressed_[i] = 0;
    const auto& spec = config_.bodies[entry.body];
    piston_extended_[i] = spec.start > (spec.min + spec.max) / 2;
  }
  release_piece();guide_until_s_.assign(piece_body_.size(),-1);field_state_={};std::fill(zone_counts_.begin(),zone_counts_.end(),0);
  true_rotation_deg_=imu_reading_deg_=imu_sampled_deg_=0;imu_ticks_=0;
  odometry_ticks_=0;odometry_state_={};odometry_state_.enabled=config_.odometry.enabled;odometry_heading_deg_=0;
  std::fill(encoder_previous_rad_.begin(),encoder_previous_rad_.end(),0.);std::fill(encoder_tare_rad_.begin(),encoder_tare_rad_.end(),0.);
  imu_random_=config_.imu.seed;imu_state_={};previous_heading_rad_=radians(config_.start_heading_deg);
  for(size_t i=0;i<piece_active_.size();++i)piece_active_[i]=!config_.field.pieces[i].match_load;
  for(size_t index:match_pairs_)data_->eq_active[nested_pairs_[index].equality]=0;
  for(auto& pair:nested_pairs_)pair.tension_steps=0;
  std::fill(loader_target_.begin(),loader_target_.end(),0);
  if(thread_pool_ && !data_->threadpool)mju_bindThreadPool(data_.get(),thread_pool_.get());
  mj_forward(model_.get(), data_.get());
  seat_preload();
  sync_start_contact_grace();
  // Motor encoders power on at zero wherever their mechanism starts.
  for(size_t i=0;i<motor_source_.size();++i)
    motor_tare_[i]=motor_source_[i].qpos>=0?data_->qpos[motor_source_[i].qpos]:0;
}
void Simulation::apply_contacts() {
  auto* m = model_.get(); auto* d = data_.get();
  const auto* rotation = d->xmat + 9 * chassis_;
  // Sphere support produces a single floor contact per wheel.
  for (int k = 0; k < d->ncon; ++k) {
    const auto& contact = d->contact[k];
    if (contact.efc_address < 0 || contact.dist > 0) continue;
    for (size_t i = 0; i < geom_.size(); ++i) {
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
      const double lateral_friction=config_.wheels[i].tread=="traction"?
        config_.drive_friction:config_.roller_friction;
      double driven = config_.drive_friction*load*std::tanh(slip/config_.slip_speed_m_s);
      double roller = -lateral_friction*load*std::tanh(roller_speed/config_.roller_slip_speed_m_s);
      const double ellipse = std::hypot(driven/(config_.drive_friction*load),
        lateral_friction > 0 ? roller/(lateral_friction*load) : 0);
      if (ellipse > 1) { driven /= ellipse; roller /= ellipse; }
      // This friction is integrated explicitly. During a wall jam the previous
      // normal impulse can be enormous; never let one step of slip correction
      // reverse the slip and inject energy. Include wheel rotational inertia.
      const double effective_mass=1/(double(geom_.size())/config_.mass_kg+config_.wheel_radius_m*config_.wheel_radius_m/
        (config_.wheel_axial_inertia_kg_m2+config_.reflected_inertia_kg_m2));
      const double driven_limit=.5*effective_mass*std::abs(slip)/config_.timestep_s;
      const double roller_limit=.5/double(geom_.size())*config_.mass_kg*std::abs(roller_speed)/config_.timestep_s;
      driven=std::clamp(driven,-driven_limit,driven_limit);
      roller=std::clamp(roller,-roller_limit,roller_limit);
      mjtNum force[3]{driven*wx - roller*wy, driven*wy + roller*wx, 0};
      mj_applyFT(m, d, force, nullptr, contact.pos, body_[i], d->qfrc_applied);
      // Rolling resistance depends on hub velocity, not slipping surface velocity, and
      // acts at the hub. Applied at the contact patch (as it was until Step 4) it also
      // spun the wheel forward, and the slip friction handed the force straight back:
      // a free wheel kept about a fifth of it and a driven wheel at steady speed none.
      mj_jac(m, d, jacobian_.data(), nullptr, d->xpos+3*body_[i], body_[i]);
      double hubx = 0, huby = 0;
      for (int j = 0; j < m->nv; ++j) { hubx += jacobian_[j]*d->qvel[j]; huby += jacobian_[m->nv+j]*d->qvel[j]; }
      const double hub_speed = std::hypot(hubx, huby);
      mjtNum resist[3]{0, 0, 0};
      if (hub_speed > 1e-9) {
        const double resistance = config_.rolling_resistance*load*std::tanh(hub_speed/config_.resistance_speed_m_s);
        resist[0] = -resistance*hubx/hub_speed; resist[1] = -resistance*huby/hub_speed;
        mj_applyFT(m, d, resist, nullptr, d->xpos+3*body_[i], body_[i], d->qfrc_applied);
      }
      wheels_[i].force_n = std::hypot(force[0]+resist[0], force[1]+resist[1]); wheels_[i].slip_m_s = slip;
    }
  }
}
void Simulation::capture_loads() {
  std::fill(loads_.begin(), loads_.end(), 0.);
  for (int k = 0; k < data_->ncon; ++k) {
    const auto& contact = data_->contact[k];
    if (contact.efc_address < 0) continue;
    for (size_t i = 0; i < geom_.size(); ++i) if (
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
    if(command.wheel_effort.empty())voltages_ = mix_drive(config_, command);
    else{
      if(command.wheel_effort.size()!=config_.wheels.size())
        throw std::runtime_error("direct wheel command must provide one effort per configured wheel");
      for(double effort:command.wheel_effort)if(!std::isfinite(effort)||std::abs(effort)>1)
        throw std::runtime_error("direct wheel efforts must be finite and in [-1, 1]");
      voltages_=command.wheel_effort;
    }
    if(!command.wheel_stop.empty()&&(command.wheel_effort.empty()||command.wheel_stop.size()!=config_.wheels.size()))
      throw std::runtime_error("wheel stop modes need direct wheel efforts, one per configured wheel");
    wheel_stop_=command.wheel_stop;
    // A reversed drive motor drives its corner backwards, exactly as miswiring would.
    for (size_t i = 0; i < voltages_.size(); ++i) voltages_[i] *= config_.supply_voltage_v*config_.wheel_sign[i];
  }
  if(config_.controls.coupled_intakes){command.gripper=command.intake;command.toggle_roller=command.intake;}
  data_->userdata[0]=grasp_userdata_tag;
  for(int i=0;i<2;++i){const int index=held_[i].index>=0?held_[i].index:ejecting_[i];
    data_->userdata[1+i]=index>=0?piece_body_[index]+1:0;}
  const auto step1_start=std::chrono::steady_clock::now();
  mj_step1(model_.get(), data_.get());
  profile_.collision_s+=std::chrono::duration<double>(std::chrono::steady_clock::now()-step1_start).count();
  mju_zero(data_->qfrc_applied, model_->nv);
  if (ledger_enabled_) {
    // The ledger describes the state MuJoCo has just evaluated in step1: the
    // energies of this step's starting state and the work booked before it.
    ledger_ = ledger_pending_;
    ledger_.kinetic_j = data_->energy[1]; ledger_.potential_j = data_->energy[0];
    ledger_.toggle_law_force_n = ledger_.toggle_law_stored_j = 0; ledger_.steps = ticks_;
    for (int b = 1; b < model_->nbody; ++b) if (robot_body(b)) {
      mjtNum v[6]{}; mj_objectVelocity(model_.get(), data_.get(), mjOBJ_BODY, b, v, 1);
      const auto* inertia = model_->body_inertia + 3 * b;
      ledger_.robot_kinetic_j += .5 * model_->body_mass[b] * (v[3]*v[3] + v[4]*v[4] + v[5]*v[5])
                               + .5 * (inertia[0]*v[0]*v[0] + inertia[1]*v[1]*v[1] + inertia[2]*v[2]*v[2]);
    }
    // Rotor inertia reflected through the gearing (MuJoCo armature) spins with the
    // wheels and mechanisms, and MuJoCo's own kinetic energy includes it.
    for (int j = 0; j < model_->nv; ++j) if (robot_body(model_->dof_bodyid[j]))
      ledger_.robot_kinetic_j += .5 * model_->dof_armature[j] * data_->qvel[j] * data_->qvel[j];
    std::fill(ledger_force_.begin(), ledger_force_.end(), 0.);
    std::fill(ledger_snapshot_.begin(), ledger_snapshot_.end(), 0.);
    std::copy(data_->qvel, data_->qvel + model_->nv, ledger_velocity_.begin());
  }
  // Step 3 command latency: the motors act on what was commanded delay_ticks_ physics
  // steps ago. Zero delay uses the current command directly, as before.
  const std::vector<double>* applied = &voltages_;
  const std::vector<Command::Stop>* applied_stop = &wheel_stop_;
  if (delay_ticks_ > 0) {
    delayed_.emplace_back(voltages_, wheel_stop_);
    while (delayed_.size() > static_cast<size_t>(delay_ticks_) + 1) delayed_.pop_front();
    applied = &delayed_.front().first;
    applied_stop = &delayed_.front().second;
  }
  for (size_t i = 0; i < wheels_.size(); ++i) {
    wheels_[i] = {};
    wheels_[i].voltage_v = (*applied)[i];
    const auto stop = applied_stop->empty() ? Command::Stop::Default : (*applied_stop)[i];
    const bool brake = stop == Command::Stop::Default ? brake_ : stop == Command::Stop::Brake;
    // A wheel with no motor of its own rides its chain and only drags.
    wheels_[i].torque_nm = config_.wheel_motors[i] > 0 ?
      motor_torque(config_, (*applied)[i], data_->qvel[dof_[i]], brake, config_.wheel_motors[i], side_gain_[i]) :
      -config_.bearing_drag_nm_per_rad_s * data_->qvel[dof_[i]];
    data_->qfrc_applied[dof_[i]] = wheels_[i].torque_nm;
  }
  ledger_mark(ledger_drive);
  for(size_t i=0;i<piece_active_.size();++i)if(!piece_active_[i] && !(model_->opt.enableflags & mjENBL_SLEEP))
    data_->qfrc_applied[piece_dof_[i]+2]+=model_->body_mass[piece_body_[i]]*config_.gravity_m_s2;
  for(size_t i=0;i<loader_dof_.size();++i){const int d=loader_dof_[i],q=loader_qpos_[i];
    data_->qfrc_applied[d]+=std::clamp(.3*config_.gravity_m_s2+180*(loader_target_[i]-data_->qpos[q])-14*data_->qvel[d],-30.,30.);}
  ledger_mark(ledger_assist);
  for(size_t i=0;i<roller_dof_.size();++i){const auto& roller=config_.rollers[i];
    if(!roller.linked_to.empty())continue; // Chain constraints transfer this load to the source motor.
    // A reversed roller turns the other way for the same command, which is how a
    // pair facing each other across the claw pulls a piece in rather than out.
    const double sign=roller.reversed?-1.:1.;
    const double input=sign*(roller.command=="toggle"?command.toggle_roller:
      roller.command=="gripper"?command.gripper:command.intake);
    if(!std::isfinite(input))throw std::runtime_error("roller commands must be finite");
    const int dof=roller_dof_[i];
    data_->qfrc_applied[dof]+=geared_motor_torque(std::clamp(input,-1.,1.)*config_.supply_voltage_v,data_->qvel[dof],
      cartridge_stall(roller.cartridge_rpm),roller.cartridge_rpm,1,.85,config_.supply_voltage_v)*
      (config_.controls.coupled_intakes?1.:.5);
  }
  ledger_mark(ledger_mechanism);
  // Deforming flexwheel against the triangular Toggle: compliant pressure and
  // slipping transmission, replacing the rigid cylinder/triangle contact only.
  // This bounds normal energy while keeping reaction forces and motor loading.
  // The bar is treated as the cylinder its blade tips sweep (30.2 mm), so the
  // pressure is a function of distance from the axis alone and a turning bar
  // cannot pump the wheel; the wheel is pushed only once its undeformed surface
  // overlaps that cylinder. Until Step 5 pressure began 4 mm outside it, which
  // pushed the robot through air even with a blade tip facing the wheel. Facing
  // a flat side (15.1 mm from the axis) the swept cylinder still engages up to
  // 15 mm early: a deliberate approximation of a flexwheel conforming to a
  // turning bar, kept because a rigid single-point triangle contact detents the
  // bar on a face (docs/IMPACT_VALIDATION.md). Constants are unmeasured.
  for(size_t r=0;r<config_.rollers.size();++r)if(config_.rollers[r].command=="toggle"&&roller_geom_[r]>=0){
    const int wheel=model_->geom_bodyid[roller_geom_[r]];const auto* at=data_->xpos+3*wheel;
    for(size_t t=0;t<toggle_body_.size();++t){const int bar=toggle_body_[t];
      if(start_contact_graced(bar))continue;
      const auto* center=data_->xpos+3*bar;const auto* rotation=data_->xmat+9*bar;
      mjtNum delta[3],normal[3],point[3];mju_sub3(delta,at,center);
      const double along=delta[0]*rotation[0]+delta[1]*rotation[3]+delta[2]*rotation[6];
      if(std::abs(along)>.3301+config_.rollers[r].width_m/2)continue;
      for(int k=0;k<3;++k){point[k]=center[k]+along*rotation[3*k];normal[k]=at[k]-point[k];}
      const double distance=mju_normalize3(normal),gap=distance-config_.rollers[r].radius_m-.0302;
      if(gap>=0||distance<1e-6)continue;
      if(ledger_enabled_){  // Elastic part of the pressure: 450 N/m up to its 12 N limit, then constant.
        const double knee=12./450,squeeze=-gap;
        ledger_.toggle_law_stored_j+=squeeze<=knee?.5*450*squeeze*squeeze:.5*12*knee+12*(squeeze-knee);
      }
      mjtNum velocity[6]{};mj_objectVelocity(model_.get(),data_.get(),mjOBJ_BODY,wheel,velocity,0);
      const double normal_speed=normal[0]*velocity[3]+normal[1]*velocity[4]+normal[2]*velocity[5];
      const double pressure=std::clamp(-450*gap-8*normal_speed,0.,12.);
      mjtNum force[3];mju_scl3(force,normal,pressure);
      if(ledger_enabled_)ledger_.toggle_law_force_n+=pressure;
      mj_applyFT(model_.get(),data_.get(),force,nullptr,at,wheel,data_->qfrc_applied);
      mju_scl3(force,force,-1);mj_applyFT(model_.get(),data_.get(),force,nullptr,point,bar,data_->qfrc_applied);
      constexpr double radius=.0302;
      const auto* wheel_rotation=data_->xmat+9*wheel;
      const double alignment=wheel_rotation[0]*rotation[0]+wheel_rotation[3]*rotation[3]+wheel_rotation[6]*rotation[6];
      const double target=std::clamp(-alignment*data_->qvel[roller_dof_[r]]*config_.rollers[r].radius_m/radius,-4.,4.);
      const double traction=std::clamp(.025*(data_->qvel[toggle_dof_[t]]-target)/radius,-std::min(2.,pressure),std::min(2.,pressure));
      data_->qfrc_applied[roller_dof_[r]]-=alignment*traction*config_.rollers[r].radius_m;
      data_->qfrc_applied[toggle_dof_[t]]-=traction*radius;
    }
  }
  // Each custom phase is charged separately; the clock calls cost tens of
  // nanoseconds against a step measured in milliseconds.
  const auto mark=[]{return std::chrono::steady_clock::now();};
  const auto since=[](auto start){return std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();};
  ledger_mark(ledger_toggle);
  auto phase=mark();
  apply_mechanisms(command);
  apply_imported(command);
  ledger_mark(ledger_mechanism);
  profile_.mechanism_s+=since(phase);phase=mark();
  apply_grip(command);
  ledger_mark(ledger_assist);
  profile_.grip_s+=since(phase);phase=mark();
  apply_contacts();
  ledger_mark(ledger_tile);
  if (external_active_) {
    // Test harness pull: world-axis force at a chassis-fixed point.
    const auto* r = data_->xmat + 9*chassis_;
    const auto* o = data_->xpos + 3*chassis_;
    mjtNum point[3], force[3]{external_force_[0], external_force_[1], external_force_[2]}, torque[3]{0, 0, 0};
    for (int a = 0; a < 3; ++a)
      point[a] = o[a] + r[3*a]*external_point_[0] + r[3*a+1]*external_point_[1] + r[3*a+2]*external_point_[2];
    mj_applyFT(model_.get(), data_.get(), force, torque, point, chassis_, data_->qfrc_applied);
  }
  ledger_mark(ledger_external);
  profile_.traction_s+=since(phase);phase=mark();
  mj_step2(model_.get(), data_.get());
  profile_.mujoco_s+=since(phase);
  if (ledger_enabled_) {
    // Work over the step: each force times the mean of the velocities it acted
    // between. With MuJoCo's velocity update this sums exactly to the change in
    // kinetic energy, up to the implicit damping and configuration terms.
    const int nv = model_->nv; const double dt = model_->opt.timestep;
    auto work = [&](const mjtNum* force) {
      double sum = 0;
      for (int j = 0; j < nv; ++j) sum += force[j] * (ledger_velocity_[j] + data_->qvel[j]) / 2;
      return sum * dt;
    };
    double* phases[ledger_phases]{&ledger_pending_.drive_j, &ledger_pending_.mechanism_j, &ledger_pending_.tile_friction_j,
                                  &ledger_pending_.toggle_law_j, &ledger_pending_.field_assist_j, &ledger_pending_.external_j};
    double* positive[ledger_phases]{nullptr, nullptr, &ledger_pending_.tile_friction_positive_j,
                                    &ledger_pending_.toggle_law_positive_j, &ledger_pending_.field_assist_positive_j, nullptr};
    for (int p = 0; p < ledger_phases; ++p) {
      const double w = work(ledger_force_.data() + static_cast<size_t>(p) * nv);
      *phases[p] += w;
      if (positive[p] && w > 0) *positive[p] += w;
    }
    ledger_pending_.passive_j += work(data_->qfrc_passive);
    const double constraint = work(data_->qfrc_constraint);
    ledger_pending_.constraint_j += constraint;
    if (constraint > 0) ledger_pending_.constraint_positive_j += constraint;
  }
  capture_loads();
  // A nested upright pair remains one stack while standing or carried. Once
  // either part falls over, break the constraint and keep two free bodies.
  // A pair an imported claw is squeezing is held as surely as one in the built-in
  // claw's slots, even though no slot records it: a gripped pair leaning in the
  // jaws has not fallen over (docs/CLAW_TRIALS.md).
  auto gripped=[&](int index){
    if(config_.bodies.empty())return false;
    const int body=piece_body_[index];
    for(int k=0;k<data_->ncon;++k){const int b1=model_->geom_bodyid[data_->contact[k].geom[0]],b2=model_->geom_bodyid[data_->contact[k].geom[1]];
      if((b1==body&&robot_body(b2))||(b2==body&&robot_body(b1)))return true;}
    return false;
  };
  // Two ways an ungripped pair separates: either member leaning past 15 deg (a
  // safeguard: a tipped pair is no longer seated), or the weld pulling the Pin
  // into the Cup by more than half the lighter member's weight for 10 ms, which
  // only happens when something draws them apart (a Pin pulled out, a Cup left
  // hanging): contact could not hold them, so neither does the weld. Held or
  // gripped pairs stay together; whether a real Pin-in-Cup carries load in
  // tension (a friction fit) is unmeasured (docs/TEAM_PHYSICAL_MEASUREMENTS.md).
  for (auto& pair:nested_pairs_) {
    if(!data_->eq_active[pair.equality]){pair.tension_steps=0;continue;}
    if(is_held(pair.cup)||is_held(pair.pin)||gripped(pair.cup)||gripped(pair.pin)){pair.tension_steps=0;continue;}
    const auto* cup=data_->xmat+9*piece_body_[pair.cup];
    const auto* pin=data_->xmat+9*piece_body_[pair.pin];
    const double lighter=std::min(model_->body_mass[piece_body_[pair.cup]],model_->body_mass[piece_body_[pair.pin]]);
    pair.tension_steps=nested_weld_tension(pair)>.5*lighter*config_.gravity_m_s2?pair.tension_steps+1:0;
    if(std::abs(cup[8])<std::cos(radians(15)) || std::abs(pin[8])<std::cos(radians(15)) ||
       pair.tension_steps*config_.timestep_s>=.01-1e-9){
      data_->eq_active[pair.equality]=0;pair.tension_steps=0;
    }
  }
  keep_leaning_pieces_awake();
  ++ticks_;++profile_.steps;
  // Rendering needs current poses, not a second collision detection and force solve.
  // Contacts/loads retain the completed physics step; step1 refreshes them next tick.
  mj_kinematics(model_.get(), data_.get());
  mj_comPos(model_.get(), data_.get());
  mj_camlight(model_.get(), data_.get());
  update_start_contact_grace();
  {const auto start=mark();update_imu();update_odometry();update_score();profile_.score_s+=since(start);}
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
  double gravity_mass=lift.carriage_mass_kg;
  for(int i=1;i<lift.channels;++i)gravity_mass-=lift.stage_mass_kg*(1-double(i)/lift.channels);
  const double hold = gravity_mass * config_.gravity_m_s2 / (leverage * lift.efficiency);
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
  switch (command.wrist_pose) {
    case WristPose::Perpendicular: claw_target_rad_=radians(-90); break;
    case WristPose::Parallel: claw_target_rad_=0; break;
    case WristPose::MatchLoading: claw_target_rad_=radians(10); break;
    case WristPose::Keep: break;
  }
  claw_target_rad_=std::clamp(claw_target_rad_,radians(claw.min_angle_deg),radians(claw.max_angle_deg));
  double claw_voltage = std::clamp(command.claw, -1.0, 1.0) * config_.supply_voltage_v;
  const double claw_stall = cartridge_stall(claw.cartridge_rpm);
  const double reduction = 1 / claw.gear_ratio;
  const double angle = data_->qpos[claw_qpos_];
  if (command.wrist_pose!=WristPose::Keep || std::abs(command.claw)<1e-9) {
    const double gravity_torque=claw.mass_kg*config_.gravity_m_s2*claw.length_m/2*std::cos(angle);
    const double desired=gravity_torque+4*(claw_target_rad_-angle)-.3*claw_speed;
    const double available=claw_stall*claw.motors*claw.efficiency*reduction;
    const double motor_free=claw.cartridge_rpm*2*pi/60;
    claw_voltage=std::clamp(config_.supply_voltage_v*(desired/available+claw_speed*reduction/motor_free),
      -config_.supply_voltage_v,config_.supply_voltage_v);
  } else claw_target_rad_=std::clamp(angle,radians(claw.min_angle_deg),radians(claw.max_angle_deg));
  const double claw_torque=geared_motor_torque(claw_voltage,claw_speed*reduction,claw_stall,
    claw.cartridge_rpm,claw.motors,claw.efficiency,config_.supply_voltage_v)*reduction;
  data_->qfrc_applied[claw_dof_] += claw_torque;
  mechanisms_.claw_voltage_v = claw_voltage;
}
// Imported mechanisms. Nothing here knows what the mechanism is for: it reads the
// joint, asks the solver what gravity is doing to it, and answers with as much
// torque as the stated motors and gearing can actually produce.
void Simulation::apply_imported(const Command& command) {
  for (size_t i = 0; i < imported_.size(); ++i) {
    const auto& entry = imported_[i];
    if (entry.dof < 0) continue;
    const auto& body = config_.bodies[entry.body];
    if (!body.ratchet_from.empty()) {
      // One-way clutch: the source motor turns this joint only while its command
      // has the engaging sign. The other way the clutch slips and the joint keeps
      // only its own damping, so opening a claw does not spin its flex wheels.
      const auto source = std::find_if(config_.bodies.begin(), config_.bodies.end(),
                                       [&](const auto& b) { return b.name == body.ratchet_from; });
      const ActionCommand* request = nullptr;
      for (const auto& action : command.actions) if (action.name == source->command) { request = &action; break; }
      const double value = request && !request->latch ? std::clamp(request->value, -1.0, 1.0) : 0.;
      const bool engaged = value * body.ratchet_direction > 1e-9;
      const double speed = data_->qvel[entry.dof];
      imported_driven_[i] = engaged;
      imported_target_[i] = data_->qpos[entry.qpos];
      imported_voltage_[i] = engaged ? value * config_.supply_voltage_v : 0;
      if (engaged)
        data_->qfrc_applied[entry.dof] += geared_motor_torque(imported_voltage_[i], speed * entry.leverage,
            motor_stall_nm(source->cartridge_rpm, source->motor_power_w), source->cartridge_rpm, source->motors,
            source->efficiency, config_.supply_voltage_v) * entry.leverage;
      // A slipping clutch still drags: pawl, gear mesh and bearings bring a coasting
      // shaft to rest. Modelled as a 0.1 s spin-down of its own geared inertia, a
      // fixed model constant rather than a measurement.
      else data_->qfrc_applied[entry.dof] -= body_armature(body) / .1 * speed;
      // The pawl. Slip is the shaft's angle against the source motor's, in motor
      // radians, signed so that the engaging direction is positive. Overrunning
      // forward carries the pawl with it; turning back by more than the tooth
      // backlash catches, and the motor, which is holding, resists with a stiff
      // spring capped at its own stall torque. Without this a released claw let a
      // held Pin roll its flex wheels outward and fall (docs/CLAW_TRIALS.md). The
      // 2 degree backlash and the spring are model constants, not measurements;
      // the backlash also keeps the source's own end-stop rebound from kicking the
      // shaft round.
      {
        const auto& src = imported_[static_cast<size_t>(source - config_.bodies.begin())];
        const double direction = body.ratchet_direction;
        // Behind a series spring the pawl sits on the motor side, with the rotor.
        const size_t s_index = static_cast<size_t>(source - config_.bodies.begin());
        const bool elastic = source->series_stiffness > 0 && !std::isnan(rotor_position_[s_index]);
        const double source_angle = elastic ? rotor_position_[s_index] : data_->qpos[src.qpos];
        const double source_speed = elastic ? rotor_speed_[s_index] : data_->qvel[src.dof];
        const double slip = direction * (data_->qpos[entry.qpos] * entry.leverage - source_angle * src.leverage);
        const double slip_rate = direction * (speed * entry.leverage - source_speed * src.leverage);
        constexpr double backlash = 2 * pi / 180;
        double& pawl = ratchet_pawl_[i];
        if (engaged || std::isnan(pawl) || slip > pawl) pawl = slip;
        else if (body.ratchet_backdrive == "locked" && slip < pawl - backlash) {
          // Stiffness and damping on the geared rotor inertia, well inside what an
          // explicit 2 ms step keeps stable; the cap is the motor holding at stall.
          const double inertia = body_armature(body) + 1e-6;
          const double stiffness = inertia * 4e4, damping = 2 * std::sqrt(stiffness * inertia);
          const double hold = motor_stall_nm(source->cartridge_rpm, source->motor_power_w) * source->motors * source->efficiency;
          const double motor_torque = std::clamp(stiffness * (pawl - backlash - slip) - damping * slip_rate, 0., hold);
          // Motor torque reaches the shaft through its gearing, and its reaction
          // loads the source joint the motor is holding.
          data_->qfrc_applied[entry.dof] += direction * motor_torque * entry.leverage;
          if (elastic) rotor_load_[s_index] -= direction * motor_torque * src.leverage;
          else data_->qfrc_applied[src.dof] -= direction * motor_torque * src.leverage;
        }
      }
      continue;
    }
    if (body.command.empty()) continue;   // Passive linkage: it moves, nothing drives it.
    const double position = data_->qpos[entry.qpos], speed = data_->qvel[entry.dof];
    const double low = body.min * entry.scale, high = body.max * entry.scale;
    const ActionCommand* request = nullptr;
    for (const auto& action : command.actions) if (action.name == body.command) { request = &action; break; }
    imported_driven_[i] = request != nullptr;
    if (body.actuator == "pneumatic") {
      // A double-acting cylinder: full pressure one way or the other, never between.
      // A toggle flips on the press; a held button sets the end its sign names.
      const bool pressed = request && request->toggle;
      if (pressed && !piston_pressed_[i]) piston_extended_[i] = !piston_extended_[i];
      piston_pressed_[i] = pressed;
      if (request && !request->toggle && request->latch) piston_extended_[i] = request->target * entry.scale > (low + high) / 2;
      else if (request && !request->toggle && std::abs(request->value) > 1e-9) piston_extended_[i] = request->value > 0;
      const double push = body.pneumatic_force > 0 ? body.pneumatic_force : (body.joint == "slide" ? 50. : 3.);
      imported_target_[i] = piston_extended_[i] ? high : low;
      // Exhaust flow limits the stroke speed. Damping sized so an unloaded stroke tops
      // out near 1.5 m/s (15 rad/s on a hinge): a VEX cylinder fires in a tenth of a second.
      const double top_speed = body.joint == "slide" ? 1.5 : 15.;
      data_->qfrc_applied[entry.dof] += (piston_extended_[i] ? push : -push) - push * speed / top_speed;
      imported_voltage_[i] = 0;
      continue;
    }
    const double stall = motor_stall_nm(body.cartridge_rpm, body.motor_power_w);
    const double capacity = stall * body.motors * body.efficiency;
    const double free_speed = body.cartridge_rpm * 2 * pi / 60;
    // A spool's leverage changes as string winds on: motor radians per metre now.
    const double leverage = body.has_spool ? spool_leverage(body.spool, position - low) : entry.leverage;
    // A series-elastic joint: the motor drives and holds its own rotor, and the
    // joint feels only the spring between them. Everything below then reads the
    // rotor's position and speed where a rigid joint reads its own.
    const bool elastic = body.series_stiffness > 0;
    if (elastic && std::isnan(rotor_position_[i])) { rotor_position_[i] = data_->qpos[entry.qpos]; rotor_speed_[i] = speed; }
    const double drive_position = elastic ? rotor_position_[i] : position;
    const double drive_speed = elastic ? rotor_speed_[i] : speed;
    double voltage = 0;
    if (request && !request->latch && std::abs(request->value) > 1e-9) {
      voltage = std::clamp(request->value, -1.0, 1.0) * config_.supply_voltage_v;
      imported_target_[i] = std::clamp(drive_position, low, high);
    } else if (body.hold) {
      if (request && request->latch) imported_target_[i] = std::clamp(request->target * entry.scale, low, high);
      // Cancel whatever gravity and Coriolis are doing to this joint, then close the
      // remaining error. Taking the bias force from the solver instead of deriving a
      // holding torque from the mechanism's geometry is what lets an arbitrary
      // linkage hold station: nothing in this function has to know its shape.
      const double travel = std::max(high - low, 1e-6);
      const double gain = body.hold_kp > 0 ? body.hold_kp : capacity * std::abs(leverage) / (.1 * travel);
      double damping = body.hold_kd > 0 ? body.hold_kd : gain * .1;
      // A series-elastic rotor is light: an explicit damper stronger than its
      // inertia over half a step diverges, so the hold's damping is capped there.
      if (elastic) damping = std::min(damping, .5 * rotor_inertia(body) / config_.timestep_s);
      const double desired = data_->qfrc_bias[entry.dof] + gain * (imported_target_[i] - drive_position) - damping * drive_speed;
      voltage = std::clamp(config_.supply_voltage_v * (desired / (capacity * leverage)
                                                       + drive_speed * leverage / free_speed),
                           -config_.supply_voltage_v, config_.supply_voltage_v);
    } else imported_target_[i] = std::clamp(drive_position, low, high);
    const double torque = geared_motor_torque(voltage, drive_speed * leverage, stall, body.cartridge_rpm,
                                              body.motors, body.efficiency, config_.supply_voltage_v);
    if (elastic) {
      // Spring and a modest damper (half critical on the rotor) between rotor and
      // joint; the rotor integrates semi-implicitly at the physics step, well inside
      // its stability limit for any stiffness the validator allows.
      const double inertia = rotor_inertia(body);
      const double k = body.series_stiffness, c = std::sqrt(k * inertia);
      // Spool backlash: motor-side slack, a dead band before the string pulls.
      const double slack = body.has_spool ? body.spool.backlash_deg * pi / 180 / leverage / 2 : 0;
      const double stretch = rotor_position_[i] - position;
      const double engaged = stretch > slack ? stretch - slack : stretch < -slack ? stretch + slack : 0;
      const double spring = k * engaged + (engaged != 0 ? c * (rotor_speed_[i] - speed) : 0);
      const double net = torque * leverage - spring + rotor_load_[i];
      rotor_load_[i] = 0;
      rotor_speed_[i] += config_.timestep_s * net / inertia;
      rotor_position_[i] += config_.timestep_s * rotor_speed_[i];
      data_->qfrc_applied[entry.dof] += spring;
      imported_voltage_[i] = voltage;
      continue;
    }
    data_->qfrc_applied[entry.dof] += torque * leverage;
    imported_voltage_[i] = voltage;
  }
}
void Simulation::release_piece(bool eject) {
  if(eject){
    bool started=false;
    for(int slot=0;slot<2;++slot)if(held_[slot].index>=0){
      ejecting_[slot]=held_[slot].index;started=true;
      mjtNum delta[3],local[3];
      mju_sub3(delta,data_->xpos+3*piece_body_[ejecting_[slot]],data_->xpos+3*claw_body_);
      mju_mulMatTVec(local,data_->xmat+9*claw_body_,delta,3,3);
      eject_direction_[slot]=local[2]<config_.claw.aperture_frame.position_m[2]?-1:1;
    }
    if(started)eject_started_s_=data_->time;
    guide_until_s_.resize(piece_body_.size(),-1);
    for(const auto& held:held_)if(held.index>=0)guide_until_s_[held.index]=data_->time+.6;
  }else ejecting_={-1,-1};
  held_={};
  for(int slot=0;slot<2;++slot)data_->userdata[slot+1]=ejecting_[slot]>=0?piece_body_[ejecting_[slot]]+1:0;
}
void Simulation::keep_leaning_pieces_awake() {
  // Until Step 8 a resting-posture torque stood any nearly still piece below a
  // fixed angle (12.2 deg Pin, 18 deg Cup) back up and pushed any piece beyond it
  // over with 1.5 times its weight moment. Contact alone already gives the drawn
  // balance angles (atan(17.8/82.5) = 12.2 deg Pin, atan(40.1/82.25) = 26.0 deg
  // Cup); the torque masked two defects instead: MuJoCo putting a slowly moving
  // piece to sleep at a lean, and a Cup rolling friction large enough to hold one
  // there (docs/PIECE_TRIALS.md). The 18 deg Cup angle also knocked over Cups
  // released between 18 and 26 deg, which stand back up.
  //
  // This applies no force. A Pin or Cup touching only the floor, leaning between
  // standing and lying, is never at rest: contact either stands it up or lays it
  // down. Near its balance angle it moves slowly enough for MuJoCo to sleep it
  // after mjMINAWAKE quiet steps, so its sleep countdown is restarted until it is
  // upright or down. A piece touching a Goal, another piece or the robot may be
  // propped there and sleeps normally.
  if(!lean_sleep_guard_||piece_body_.empty()||!(model_->opt.enableflags&mjENBL_SLEEP))return;
  std::vector<int> piece_of(model_->nbody,-1);
  for(size_t i=0;i<piece_body_.size();++i)piece_of[piece_body_[i]]=static_cast<int>(i);
  // 1: touches the floor; 2: touches anything else.
  std::vector<int> touch(piece_body_.size(),0);
  for(int k=0;k<data_->ncon;++k){
    const auto& contact=data_->contact[k];if(contact.efc_address<0)continue;
    const int b1=model_->geom_bodyid[contact.geom1],b2=model_->geom_bodyid[contact.geom2];
    if(piece_of[b1]>=0)touch[piece_of[b1]]|=b2==0?1:2;
    if(piece_of[b2]>=0)touch[piece_of[b2]]|=b1==0?1:2;
  }
  for(size_t i=0;i<piece_body_.size();++i){
    if(touch[i]!=1||!piece_active_[i]||is_held(static_cast<int>(i)))continue;
    const int tree=model_->body_treeid[piece_body_[i]];
    if(tree<0||data_->tree_asleep[tree]>=0)continue;
    const double up=std::abs(data_->xmat[9*piece_body_[i]+8]);
    // Between 1 deg and 70 deg: a lying Pin rests about 75 deg from vertical on
    // its flange and one tip, a lying Cup at 90 deg on both rims.
    if(up<std::cos(radians(1))&&up>std::cos(radians(70)))data_->tree_asleep[tree]=-(mjMINAWAKE+1);
  }
}
double Simulation::nested_weld_tension(const NestedPair& pair) const {
  // Force the weld applies to the Pin along the Cup axis, positive when it pulls
  // the Pin into the Cup: what it would take to hold the pair together when
  // something draws them apart. Contact carries a seated Pin's weight and its
  // sideways loads; only this pull is something contact cannot provide.
  const int nv=model_->nv,dof=piece_dof_[pair.pin];
  const bool sparse=mj_isSparse(model_.get());
  double force[3]{};
  for(int row=0;row<data_->nefc;++row){
    if(data_->efc_type[row]!=mjCNSTR_EQUALITY||data_->efc_id[row]!=pair.equality)continue;
    const double f=data_->efc_force[row];
    if(sparse){
      const int start=data_->efc_J_rowadr[row];
      for(int k=0;k<data_->efc_J_rownnz[row];++k){const int col=data_->efc_J_colind[start+k];
        if(col>=dof&&col<dof+3)force[col-dof]+=data_->efc_J[start+k]*f;}
    }else for(int a=0;a<3;++a)force[a]+=data_->efc_J[static_cast<size_t>(row)*nv+dof+a]*f;
  }
  const auto* cup=data_->xmat+9*piece_body_[pair.cup];
  const auto* cp=data_->xpos+3*piece_body_[pair.cup];const auto* pp=data_->xpos+3*piece_body_[pair.pin];
  double axis[3]{cup[2],cup[5],cup[8]};
  if((pp[0]-cp[0])*axis[0]+(pp[1]-cp[1])*axis[1]+(pp[2]-cp[2])*axis[2]<0)for(auto& a:axis)a=-a;
  return -(force[0]*axis[0]+force[1]*axis[1]+force[2]*axis[2]);
}
void Simulation::apply_grip(const Command& command) {
  if(grip_site_<0 || piece_body_.empty())return;
  const auto& claw=config_.claw;
  const auto* grip=data_->site_xpos+3*grip_site_;
  const auto* wrist=data_->xmat+9*claw_body_;
  const auto* chassis=data_->xmat+9*chassis_;
  const double gripper=config_.controls.coupled_intakes?command.intake:
    (command.gripper!=0?command.gripper:command.intake); // Older generic profiles use one intake axis.
  mechanisms_.intake_command=command.intake;
  if(gripper<0)release_piece(true);
  const bool floor_ready=lift_qpos_>=0 && data_->qpos[lift_qpos_]<=.008 &&
    std::abs(data_->qpos[claw_qpos_]-radians(-90))<=radians(6);
  const bool cup_floor_ready=lift_qpos_>=0&&data_->qpos[lift_qpos_]<=.03&&
    std::abs(data_->qpos[claw_qpos_]-radians(-90))<=radians(20);
  mjtNum floor_mouth[3]{};int rollers=0;
  for(const auto& roller:config_.rollers)if(roller.command=="intake" && roller.parent=="chassis") {
    const int body=mj_name2id(model_.get(),mjOBJ_BODY,roller.name.c_str());
    for(int a=0;a<3;++a)floor_mouth[a]+=data_->xpos[3*body+a];++rollers;
  }
  for(int a=0;a<3;++a)floor_mouth[a]=rollers?floor_mouth[a]/rollers:grip[a];
  // Initial engagement happens at the wrist rollers, while the retained
  // object's centre can sit further through the plate. A CAD-aligned anchor
  // must not move the intake's physical capture mouth away from its shafts.
  mjtNum capture_mouth[3]{};int wrist_rollers=0;
  for(const auto& roller:config_.rollers)if(roller.command=="gripper" && roller.parent=="claw") {
    const int body=mj_name2id(model_.get(),mjOBJ_BODY,roller.name.c_str());
    for(int a=0;a<3;++a)capture_mouth[a]+=data_->xpos[3*body+a];++wrist_rollers;
  }
  for(int a=0;a<3;++a)capture_mouth[a]=wrist_rollers?capture_mouth[a]/wrist_rollers:grip[a];
  // Flexible rubber does not turn rigid at button release. Keep only the
  // departing member's flexwheel contacts compliant during the short exit,
  // applying motor-limited belt traction and equal reaction, without changing
  // any pose or disabling the plate/field contacts. Held flags clear at B.
  int source=-1;for(size_t r=0;r<config_.rollers.size();++r)
    if(config_.rollers[r].command=="gripper"&&config_.rollers[r].linked_to.empty()){source=int(r);break;}
  mjtNum wrist_velocity[6]{};mj_objectVelocity(model_.get(),data_.get(),mjOBJ_BODY,claw_body_,wrist_velocity,0);
  for(int slot=0;slot<2;++slot){const int index=ejecting_[slot];if(index<0)continue;
    const int body=piece_body_[index];const auto* position=data_->xpos+3*body;
    const auto* type=config_.field.find_type(config_.field.pieces[index].type);
    if(gripper>=0||source<0||data_->time-eject_started_s_>.45||mju_dist3(position,capture_mouth)>type->height_m/2+.055){ejecting_[slot]=-1;continue;}
    const auto& roller=config_.rollers[source];const double sign=roller.reversed?-1:1;
    const double speed=std::clamp(-sign*data_->qvel[roller_dof_[source]]*roller.radius_m,0.,roller.cartridge_rpm*2*pi/60*roller.radius_m);
    mjtNum velocity[6]{},delta[3],spin[3];mj_objectVelocity(model_.get(),data_.get(),mjOBJ_BODY,body,velocity,0);
    mju_sub3(delta,position,data_->xipos+3*claw_body_);mju_cross(spin,wrist_velocity,delta);
    const double direction=eject_direction_[slot];
    const double along=direction*((velocity[3]-wrist_velocity[3]-spin[0])*wrist[2]+(velocity[4]-wrist_velocity[4]-spin[1])*wrist[5]+(velocity[5]-wrist_velocity[5]-spin[2])*wrist[8]);
    const double limit=std::min(claw.hold_force_n/2,cartridge_stall(roller.cartridge_rpm)*.85/roller.radius_m/2);
    const double traction=std::clamp(model_->body_mass[body]*60*(speed-along),-limit,limit);
    data_->qfrc_applied[roller_dof_[source]]+=sign*traction*roller.radius_m;
    mjtNum force[3]{direction*wrist[2]*traction,direction*wrist[5]*traction,direction*wrist[8]*traction};
    mj_applyFT(model_.get(),data_.get(),force,nullptr,position,body,data_->qfrc_applied);
    for(auto& value:force)value=-value;
    mj_applyFT(model_.get(),data_.get(),force,nullptr,position,claw_body_,data_->qfrc_applied);
  }
  // Release guide. A payload let go within 35 mm of a Goal socket used to catch
  // the rim and perch or topple: a lone Pin seated only within 10 mm of the low
  // Goal's axis, a nested Pin+Cup within 10 mm of any. For a short window after
  // B, a bounded, critically damped sideways pull centres it over the socket so a
  // near miss drops in. Nothing is pulled once it is already centred.
  for(size_t i=0;i<guide_until_s_.size();++i){
    if(data_->time>guide_until_s_[i])continue;
    const int body=piece_body_[i];const auto* p=data_->xipos+3*body;
    int best=-1;double best_offset=.04;
    for(size_t g=0;g<goal_body_.size();++g){const auto* goal=data_->xpos+3*goal_body_[g];
      const double offset=std::hypot(p[0]-goal[0],p[1]-goal[1]),above=p[2]-goal_top_m_[g];
      if(offset<best_offset&&above>-.03&&above<.25){best=int(g);best_offset=offset;}}
    if(best<0)continue;
    const auto* goal=data_->xpos+3*goal_body_[best];
    mjtNum velocity[6]{};mj_objectVelocity(model_.get(),data_.get(),mjOBJ_BODY,body,velocity,0);
    const double mass=model_->body_mass[body],limit=3*mass*config_.gravity_m_s2;
    mjtNum force[3]{std::clamp(mass*(1600*(goal[0]-p[0])-80*velocity[3]),-limit,limit),
                    std::clamp(mass*(1600*(goal[1]-p[1])-80*velocity[4]),-limit,limit),0};
    mj_applyFT(model_.get(),data_.get(),force,nullptr,p,body,data_->qfrc_applied);
  }
  double grip_lever=.025;
  if(wrist_rollers){
    mjtNum delta[3],centre[3];mju_sub3(delta,capture_mouth,data_->xpos+3*claw_body_);
    mju_mulMatTVec(centre,wrist,delta,3,3);
    for(const auto& roller:config_.rollers)if(roller.command=="gripper"&&roller.parent=="claw")
      grip_lever=std::max(grip_lever,std::hypot(roller.position_m[0]-centre[0],roller.position_m[1]-centre[1]));
  }
  auto pin_aligned=[&](int body) {
    const auto* axis=data_->xmat+9*body;
    return std::abs(axis[2]*chassis[1]+axis[5]*chassis[4]+axis[8]*chassis[7])>=std::cos(radians(30)) && std::abs(axis[8])<.3;
  };
  auto floor_corridor=[&](int body) {
    const auto* p=data_->xpos+3*body;mjtNum delta[3]{p[0]-floor_mouth[0],p[1]-floor_mouth[1],p[2]-floor_mouth[2]};
    const double side=delta[0]*chassis[0]+delta[1]*chassis[3]+delta[2]*chassis[6];
    const double ahead=claw.floor_intake_direction*(delta[0]*chassis[1]+delta[1]*chassis[4]+delta[2]*chassis[7]);
    const double transfer=std::max(.11,-claw.floor_intake_direction*((grip[0]-floor_mouth[0])*chassis[1]+(grip[1]-floor_mouth[1])*chassis[4]));
    return std::abs(side)<.045 && ahead>=-transfer-.015 && ahead<=std::min(claw.feed_reach_m,.12) && p[2]<.10;
  };
  // Roller contact assistance models compliant flexwheel pressure only within
  // their reachable corridor. Equal reaction loads the robot; no qpos is changed.
  // Remembered so the front flexwheels below never pull on the same piece the
  // Pin feed is already seating. Two assists driving one body is how the carried
  // Pin diverged before, and it diverged here too until this was added.
  int feeding=-1;
  if(std::abs(command.intake)>0 && floor_ready) {
    int candidate=-1;double closest=1e9;
    for(size_t i=0;i<piece_body_.size();++i) {
      const auto* type=config_.field.find_type(config_.field.pieces[i].type);
      const bool handoff=held_[0].index==static_cast<int>(i);
      if(held_[0].index>=0&&!handoff)continue;
      if(!piece_active_[i] || start_contact_graced(piece_body_[i]) || type->shape!="override_pin" || (!handoff&&!pin_aligned(piece_body_[i])) || !floor_corridor(piece_body_[i]))continue;
      const auto* p=data_->xpos+3*piece_body_[i];const double range=std::hypot(p[0]-grip[0],p[1]-grip[1]);
      if(range<closest){closest=range;candidate=static_cast<int>(i);}
    }
    feeding=candidate;
    if(candidate>=0){
      const auto* position=data_->xpos+3*piece_body_[candidate];
      // Belt traction approaches its commanded surface speed; a constant pull
      // would accelerate a light Pin far beyond the intake motor's free speed.
      mjtNum piece_velocity[6]{},robot_velocity[6]{};
      mj_objectVelocity(model_.get(),data_.get(),mjOBJ_BODY,piece_body_[candidate],piece_velocity,0);
      mj_objectVelocity(model_.get(),data_.get(),mjOBJ_BODY,chassis_,robot_velocity,0);
      mjtNum offset[3],spin[3];mju_sub3(offset,position,data_->xipos+3*chassis_);mju_cross(spin,robot_velocity,offset);
      const double transport=-claw.floor_intake_direction*((piece_velocity[3]-robot_velocity[3]-spin[0])*chassis[1]+
        (piece_velocity[4]-robot_velocity[4]-spin[1])*chassis[4]);
      int source=-1;double surface_rate=command.intake,lever=0,sign=1;
      for(size_t r=0;r<config_.rollers.size();++r)if(config_.rollers[r].command=="intake"&&config_.rollers[r].linked_to.empty()){
        source=int(r);const auto& roller=config_.rollers[r];sign=roller.reversed?-1:1;
        const double free=roller.cartridge_rpm*2*pi/60;
        surface_rate=sign*data_->qvel[roller_dof_[r]]/free;lever=claw.feed_speed_m_s/free;break;
      }
      const double magnitude=claw.feed_force_n*std::clamp(surface_rate-transport/claw.feed_speed_m_s,-1.,1.);
      mjtNum force[3]{-claw.floor_intake_direction*chassis[1]*magnitude,-claw.floor_intake_direction*chassis[4]*magnitude,0};
      // The opposed floor flexwheels also centre an angled Pin before it reaches
      // the diagonal chassis braces. Use their existing pressure budget and
      // damp lateral speed so a glancing entry does not cross to the far rail.
      mjtNum mouth_delta[3];mju_sub3(mouth_delta,position,floor_mouth);
      const double side=mouth_delta[0]*chassis[0]+mouth_delta[1]*chassis[3]+mouth_delta[2]*chassis[6];
      const double lateral=(piece_velocity[3]-robot_velocity[3]-spin[0])*chassis[0]+
                           (piece_velocity[4]-robot_velocity[4]-spin[1])*chassis[3];
      const double centring=surface_rate>0?std::clamp(-side/.045-3*lateral/claw.feed_speed_m_s,-1.,1.)*
        claw.feed_force_n*.35:0.;
      force[0]+=chassis[0]*centring;force[1]+=chassis[3]*centring;
      // Intake pressure also supports the Pin above the bottom chassis rails.
      // A purely horizontal belt dragged its narrow tip into the rear channel
      // web. Estimate the compliant guide height from the intake shaft plane;
      // retain rigid chassis contacts and limit total pressure to the same
      // feed budget. This guiding path still needs real loaded measurements.
      const auto* type=config_.field.find_type(config_.field.pieces[candidate].type);
      const double guide_height=floor_mouth[2]-type->radius_m/2;
      if(rollers && surface_rate>0 && guide_height>position[2]){
        const double vertical=piece_velocity[5]-robot_velocity[5]-spin[2];
        force[2]=std::clamp(model_->body_mass[piece_body_[candidate]]*
          (400*(guide_height-position[2])-40*vertical+9.81),0.,claw.feed_force_n/2);
      }
      const double norm=mju_norm3(force);
      if(norm>claw.feed_force_n)mju_scl3(force,force,claw.feed_force_n/norm);
      // The shaft feels the delivered longitudinal traction, after the shared
      // pressure cap has apportioned it with centering and vertical guidance.
      const double delivered=-claw.floor_intake_direction*(force[0]*chassis[1]+force[1]*chassis[4]);
      if(source>=0)data_->qfrc_applied[roller_dof_[source]]-=sign*delivered*lever;
      mj_applyFT(model_.get(),data_.get(),force,nullptr,position,piece_body_[candidate],data_->qfrc_applied);
      for(auto& f:force)f=-f;
      mj_applyFT(model_.get(),data_.get(),force,nullptr,position,chassis_,data_->qfrc_applied);
      // Paired rollers press on opposite sides of an end-first Pin. Their
      // limited yaw couple straightens a glancing approach while both intake
      // stages overlap; a gripper-held Pin can still be guided in this corridor.
      const auto* axis=data_->xmat+9*piece_body_[candidate];
      const double across=axis[2]*chassis[0]+axis[5]*chassis[3];
      const double along=axis[2]*chassis[1]+axis[5]*chassis[4];
      const double relative_yaw=piece_velocity[2]-robot_velocity[2];
      mjtNum torque[3]{0,0,surface_rate>0?std::clamp(.25*across*along-.01*relative_yaw,
        -claw.feed_force_n*.02,claw.feed_force_n*.02):0.};
      mj_applyFT(model_.get(),data_.get(),nullptr,torque,position,piece_body_[candidate],data_->qfrc_applied);
      torque[2]=-torque[2];
      mj_applyFT(model_.get(),data_.get(),nullptr,torque,position,chassis_,data_->qfrc_applied);
    }
  }
  // Front intake flexwheels (entry_*). These are a deliberate addition that is
  // not in the source CAD: the owner asked for wheels on the first stage of the
  // intake so it draws Cups and Pins in instead of shoving them along the tiles.
  //
  // They get the same compliant-traction treatment the Pin feed and the Toggle
  // wheels get, and for the same reason: a rigid cylinder either misses a piece
  // or interferes with it, so raw contact cannot model a squashing flexwheel.
  // Measured before this was added, driving the intake into a centred piece with
  // the intake running moved it exactly as far as with the intake off. The force
  // is bounded, the reaction loads the chassis, and nothing is captured or
  // repositioned here: seating a piece remains the claw's job. Unlike the Pin
  // feed this accepts any piece type and a wider corridor, because a sweeper's
  // purpose is to gather from off the centreline.
  mjtNum entry_mouth[3]{};int entry_rollers=0;
  for(const auto& roller:config_.rollers)
    if(roller.command=="intake" && roller.parent=="chassis" && roller.name.rfind("entry",0)==0) {
      const int body=mj_name2id(model_.get(),mjOBJ_BODY,roller.name.c_str());
      if(body<0)continue;
      for(int a=0;a<3;++a)entry_mouth[a]+=data_->xpos[3*body+a];++entry_rollers;
    }
  // Nothing is swept while the claw already has a payload: a driver running the
  // intake to hold what they are carrying should not also be dragging the floor,
  // and sweeping during a carry disturbed the scripted Cup routes.
  // A true fallback: it runs only when the Pin feed has found nothing to seat and
  // the claw is carrying nothing. It can therefore never compete with the intake
  // logic that owns capture, which is what broke the scripted routes when the two
  // could act in the same frame.
  if(entry_rollers && command.intake>0 && feeding<0 && held_[0].index<0 && held_[1].index<0) {
    for(int a=0;a<3;++a)entry_mouth[a]/=entry_rollers;
    int source=-1;double sign=1;
    for(size_t r=0;r<config_.rollers.size();++r)
      if(config_.rollers[r].command=="intake"&&config_.rollers[r].linked_to.empty()) {
        source=int(r);sign=config_.rollers[r].reversed?-1:1;break;
      }
    const double free=source>=0?config_.rollers[source].cartridge_rpm*2*pi/60:0;
    const double surface_rate=source>=0&&free>0?sign*data_->qvel[roller_dof_[source]]/free:0;
    if(surface_rate>0) {
      mjtNum robot_velocity[6]{};
      mj_objectVelocity(model_.get(),data_.get(),mjOBJ_BODY,chassis_,robot_velocity,0);
      // One piece at a time. A sweeper can only drive what it is touching, and
      // applying the assist to everything in the corridor at once put several
      // force budgets and their chassis reactions into one jam, which diverged.
      int swept=-1;double nearest=1e9;
      for(size_t i=0;i<piece_body_.size();++i) {
        if(!piece_active_[i] || start_contact_graced(piece_body_[i]) || is_held(static_cast<int>(i)) || static_cast<int>(i)==feeding)continue;
        // A nested pair is welded together; driving one half of a constrained
        // body pair is the other way this used to diverge.
        bool bonded=false;
        for(const auto& pair:nested_pairs_)
          if(data_->eq_active[pair.equality] && (pair.cup==static_cast<int>(i)||pair.pin==static_cast<int>(i)))bonded=true;
        if(bonded)continue;
        const int body=piece_body_[i];const auto* position=data_->xpos+3*body;
        // Hand-off rule: the sweeper gathers only what the main intake will not
        // take yet. An end-on Pin is already the Pin feed's job, and sweeping it
        // too made two assists move one piece, which broke capture on the scripted
        // routes. Cups, which the Pin feed refuses outright, and Pins lying across
        // the mouth, which it refuses for alignment, are what is left.
        const auto* kind=config_.field.find_type(config_.field.pieces[i].type);
        // Cups only. The Pin path already has an owner: the Pin feed seats aligned
        // Pins, and the claw's approach window depends on a misaligned Pin staying
        // where the driver put it, so sweeping Pins moved them out from under two
        // validated behaviours. A Cup has no owner at all today, which is the gap
        // the front wheels were asked to close.
        if(!kind || kind->shape!="override_cup")continue;
        mjtNum delta[3]{position[0]-entry_mouth[0],position[1]-entry_mouth[1],position[2]-entry_mouth[2]};
        const double side=delta[0]*chassis[0]+delta[1]*chassis[3]+delta[2]*chassis[6];
        const double ahead=claw.floor_intake_direction*(delta[0]*chassis[1]+delta[1]*chassis[4]+delta[2]*chassis[7]);
        // Only ahead of the wheels. Anything closer has reached the intake proper,
        // where the Pin feed and the claw own it; overlapping the two corridors
        // made both pull on one piece and the solver diverged.
        if(std::abs(side)>.075 || ahead<-.02 || ahead>.16 || position[2]>.12)continue;
        const double range=mju_dist3(position,entry_mouth);
        if(range<nearest){nearest=range;swept=static_cast<int>(i);}
      }
      if(swept>=0) {
        const size_t i=static_cast<size_t>(swept);
        const int body=piece_body_[i];const auto* position=data_->xpos+3*body;
        mjtNum delta[3]{position[0]-entry_mouth[0],position[1]-entry_mouth[1],position[2]-entry_mouth[2]};
        const double side=delta[0]*chassis[0]+delta[1]*chassis[3]+delta[2]*chassis[6];
        mjtNum piece_velocity[6]{},offset[3],spin[3];
        mj_objectVelocity(model_.get(),data_.get(),mjOBJ_BODY,body,piece_velocity,0);
        mju_sub3(offset,position,data_->xipos+3*chassis_);mju_cross(spin,robot_velocity,offset);
        const double transport=-claw.floor_intake_direction*((piece_velocity[3]-robot_velocity[3]-spin[0])*chassis[1]+
          (piece_velocity[4]-robot_velocity[4]-spin[1])*chassis[4]);
        // Belt traction falls off as the piece approaches the commanded surface
        // speed, so a light Cup cannot be accelerated past what the motor can do.
        const double budget=claw.feed_force_n/2;   // small sweeper wheels, provisional
        const double magnitude=budget*std::clamp(surface_rate-transport/claw.feed_speed_m_s,-1.,1.);
        if(magnitude>0) {
        // Off-axis pieces are also steered toward the centreline, which is what a
        // funnel does. Position alone overshot badly in measurement, sliding a
        // 55 mm off-axis Pin 190 mm across and out the far side, so the term is
        // damped against the piece's own lateral speed and the total force is
        // then held inside the same budget.
        const double lateral=(piece_velocity[3]-robot_velocity[3]-spin[0])*chassis[0]+
                             (piece_velocity[4]-robot_velocity[4]-spin[1])*chassis[3];
        // The velocity weight is three times the position weight: applying the
        // sweep at wheel height tips pieces, which makes round ones roll, and a
        // position-only term let a centred Pin wander 83 mm off axis.
        const double centring=std::clamp(-side/.075-3*lateral/claw.feed_speed_m_s,-1.,1.)*budget*.35;
        mjtNum force[3]{
          -claw.floor_intake_direction*chassis[1]*magnitude+chassis[0]*centring,
          -claw.floor_intake_direction*chassis[4]*magnitude+chassis[3]*centring,0};
        const double total=mju_norm3(force);
        if(total>budget)mju_scl3(force,force,budget/total);
        // Apply toward the wheel's height rather than through the centre of mass,
        // so a tall upright Cup tips and is then swept in: through the centre it
        // merely slid, and measured only 36 mm of travel while staying upright.
        // The lever arm is capped at 25 mm. Clamping to the piece's half height
        // instead allowed a 61 mm arm on a lying Cup, and 3 N at 61 mm on a body
        // whose inertia is about 1e-4 kg m^2 is an angular acceleration near
        // 1800 rad/s^2, which is what made the solver diverge.
        mjtNum at[3]{position[0],position[1],
          position[2]+std::clamp(entry_mouth[2]-position[2],-.025,.025)};
        mj_applyFT(model_.get(),data_.get(),force,nullptr,at,body,data_->qfrc_applied);
        for(auto& f:force)f=-f;
        mj_applyFT(model_.get(),data_.get(),force,nullptr,at,chassis_,data_->qfrc_applied);
        if(source>=0)
          data_->qfrc_applied[roller_dof_[source]]-=sign*magnitude*claw.feed_speed_m_s/free;
        }
      }
    }
  }
  auto bonded_partner=[&](int index){
    for(const auto& pair:nested_pairs_)if(data_->eq_active[pair.equality]) {
      if(pair.cup==index)return pair.pin;
      if(pair.pin==index)return pair.cup;
    }
    return -1;
  };
  if(gripper>0)for(int slot:{1,0}) {
    if(held_[slot].index>=0)continue;
    double closest=1e9;int candidate=-1;
    for(size_t i=0;i<piece_body_.size();++i) {
      if(!piece_active_[i] || start_contact_graced(piece_body_[i]) || is_held(static_cast<int>(i)))continue;
      const auto& piece=config_.field.pieces[i];const auto* type=config_.field.find_type(piece.type);
      const bool cup=piece.type=="cup" || type->shape=="override_cup";
      if(cup!=(slot==1))continue;
      if(!cup && piece.type!="pin" && type->shape!="override_pin")continue;
      if(cup && !config_.controls.coupled_intakes && command.gripper<=0)continue;
      const int body=piece_body_[i];const auto* position=data_->xpos+3*body;
      // A floor Cup cannot seat while the wrist is still lowering into its
      // pickup pose. Latching early stores a tilted frame and wedges its rim.
      if(cup&&position[2]<.12&&!cup_floor_ready && bonded_partner(static_cast<int>(i))!=held_[0].index)continue;
      const bool floor_pin=type->shape=="override_pin"&&position[2]<.12;
      const bool floor_feed=floor_pin&&floor_ready&&pin_aligned(body)&&floor_corridor(body);
      // Direct wrist pickup is also possible on the claw side; the rear
      // conveyor gate must not exclude a Pin already touching the wrist.
      const bool direct_floor_pin=floor_pin&&floor_ready&&pin_aligned(body)&&
        mju_dist3(position,capture_mouth)<claw.intake_reach_m;
      if(floor_pin&&!floor_feed&&!direct_floor_pin && bonded_partner(static_cast<int>(i))<0)continue;
      const int other=held_[1-slot].index;
      const mjtNum* reference=capture_mouth;
      if(other>=0) {
        const auto* at=data_->xpos+3*piece_body_[other];const auto* axis=data_->xmat+9*piece_body_[other];
        const auto* rotation=data_->xmat+9*body;mjtNum delta[3]{position[0]-at[0],position[1]-at[1],position[2]-at[2]};
        const double axial=delta[0]*axis[2]+delta[1]*axis[5]+delta[2]*axis[8];
        const double radial=std::sqrt(std::max(0.,mju_dot3(delta,delta)-axial*axial));
        const double aligned=std::abs(axis[2]*rotation[2]+axis[5]*rotation[5]+axis[8]*rotation[8]);
        if(radial>.015 || aligned<.95 || std::abs(axial)>.145 || std::abs(axial)<.02)continue;
        reference=at;
      }
      double distance=mju_dist3(position,reference);
      if(cup&&other<0){
        // A long Cup can touch the flexwheels at either end while its centre
        // remains outside the old spherical capture window.
        const auto* axis=data_->xmat+9*body;mjtNum delta[3],surface[3];mju_sub3(delta,reference,position);
        const double along=std::clamp(delta[0]*axis[2]+delta[1]*axis[5]+delta[2]*axis[8],-type->height_m/2+.01,type->height_m/2-.01);
        for(int a=0;a<3;++a)surface[a]=position[a]+along*axis[3*a+2];
        distance=mju_dist3(surface,reference);
      }
      // Once the rear rollers have an eligible Pin, the four-wheel claw can
      // begin its compliant handoff across the full configured feed corridor.
      // Requiring the Pin to reach the wrist's short direct-capture radius first
      // left ordinary field pickups stalled inside the chassis passage.
      const double reach=other>=0?.145:floor_feed?claw.feed_reach_m+.15:claw.intake_reach_m;
      if(distance<reach&&distance<closest){closest=distance;candidate=static_cast<int>(i);}
    }
    if(candidate>=0) {
      auto& held=held_[slot];held.index=candidate;
      const auto* type=config_.field.find_type(config_.field.pieces[candidate].type);
      if(wrist_rollers && type->shape=="override_pin" && floor_ready && data_->xpos[3*piece_body_[candidate]+2]<.12){
        // A floor-fed flange remains on the shaft side of the plate. Its
        // 80.3 mm flange cannot be pulled through a 63.5 mm aperture. The CAD
        // example Pin is on the opposite face and is not the floor-feed seat.
        mjtNum delta[3]{capture_mouth[0]-grip[0],capture_mouth[1]-grip[1],capture_mouth[2]-grip[2]};
        mju_mulMatTVec(held.offset.data(),wrist,delta,3,3);
        held.seating=claw.aperture_radius_m>0;
      }
      if(slot==1 && held_[0].index<0 && wrist_rollers && claw.aperture_radius_m>0){
        // Keep the Cup on its approach face. Its 80.2 mm rim cannot pass
        // through the 63.5 mm plate opening. Either face can retain its narrow
        // end without dragging the flared rim through the rigid plate.
        mjtNum delta[3],local[3];mju_sub3(delta,capture_mouth,grip);
        mju_mulMatTVec(held.offset.data(),wrist,delta,3,3);
        mju_sub3(delta,grip,data_->xpos+3*claw_body_);mju_mulMatTVec(local,wrist,delta,3,3);
        mjtNum cup_delta[3],cup_local[3];mju_sub3(cup_delta,data_->xpos+3*piece_body_[candidate],data_->xpos+3*claw_body_);
        mju_mulMatTVec(cup_local,wrist,cup_delta,3,3);
        const double face=cup_local[2]<claw.aperture_frame.position_m[2]?-1:1;
        held.offset[2]=claw.aperture_frame.position_m[2]+face*(type->height_m/2+.005)-local[2];
        held.seating=cup_floor_ready&&data_->xpos[3*piece_body_[candidate]+2]<.12;
      }
      if(held_[1-slot].index>=0) {
        // Both members use one retention frame. Measuring the second member
        // from the grip site lost their nesting when the first member seated.
        const auto& other=held_[1-slot];
        const auto* p=data_->xpos+3*piece_body_[candidate];
        const auto* at=data_->xpos+3*piece_body_[other.index];
        mjtNum delta[3],relative[3];mju_sub3(delta,p,at);
        mju_mulMatTVec(relative,wrist,delta,3,3);
        for(int a=0;a<3;++a)held.offset[a]=other.offset[a]+relative[a];
        held.follows_slot=1-slot;
      }
      mjtNum inverse[4];mju_negQuat(inverse,data_->xquat+4*claw_body_);
      mju_mulQuat(held.relative_quat.data(),inverse,data_->xquat+4*piece_body_[candidate]);
      if(wrist_rollers && claw.aperture_radius_m>0 &&
         (type->shape=="override_pin"||type->shape=="override_cup")){
        // Opposed flexwheels align a captured Pin or Cup with the wrist, whether
        // it arrived from the floor or a Goal. Preserve its end polarity; the
        // capped compliant torque below turns the free body into place.
        const auto* pin=data_->xmat+9*piece_body_[candidate];
        const double polarity=pin[2]*wrist[2]+pin[5]*wrist[5]+pin[8]*wrist[8];
        mjtNum axis[3]{0,0,polarity>=0?1.:-1.};mju_quatZ2Vec(held.relative_quat.data(),axis);
      }
    }
  }
  mechanisms_.held=(held_[0].index>=0)+(held_[1].index>=0);
  mjtNum grip_velocity[6]{};mj_objectVelocity(model_.get(),data_.get(),mjOBJ_SITE,grip_site_,grip_velocity,0);
  auto seating_target=[&](HeldPiece& held) {
    auto local_target=held.offset;
    const int body=piece_body_[held.index];const auto* position=data_->xpos+3*body;
    if(held.seating){
      mjtNum delta[3],local[3];mju_sub3(delta,position,data_->xpos+3*claw_body_);
      mju_mulMatTVec(local,wrist,delta,3,3);
      const auto* pin=data_->xmat+9*body;
      const double aligned=std::abs(pin[2]*wrist[2]+pin[5]*wrist[5]+pin[8]*wrist[8]);
      const auto* type=config_.field.find_type(config_.field.pieces[held.index].type);
      const double lateral=std::hypot(local[0]-claw.aperture_frame.position_m[0],local[1]-claw.aperture_frame.position_m[1]);
      mjtNum grip_delta[3],grip_local[3];mju_sub3(grip_delta,grip,data_->xpos+3*claw_body_);
      mju_mulMatTVec(grip_local,wrist,grip_delta,3,3);
      // A tilted Cup rim sweeps farther than its axial half-height. Back it
      // clear of the plate while the rollers center and lift it, then seat.
      const bool cup=type->shape=="override_cup";
      // Seat the piece against the face it is actually on. Both an Override Pin's
      // 80.3 mm mid flange and a Cup's 80.2 mm rim are wider than the 63.5 mm
      // plate opening, so neither can be drawn through it: a target on the far
      // face is a target the compliance can never reach. A Pin used to be given
      // one anyway, so `seating` never cleared and the Pin sat on the plate in a
      // permanent approach state for the whole carry.
      const double face=held.offset[2]+grip_local[2]>claw.aperture_frame.position_m[2]?1:-1;
      const double clearance=cup?.035:.005;
      const double seated_z=claw.aperture_frame.position_m[2]+face*(type->height_m/2+clearance)-grip_local[2];
      if(lateral<.008 && aligned>.98)held.seating=false;
      else local_target[2]=seated_z;
    }
    return local_target;
  };
  std::array<std::array<mjtNum,3>,2> local_targets{};
  for(int slot=0;slot<2;++slot)if(held_[slot].index>=0)local_targets[slot]=seating_target(held_[slot]);
  for(int slot=0;slot<2;++slot){const auto& held=held_[slot];
    if(held.index<0||held.follows_slot<0)continue;
    const int leader=held.follows_slot;
    if(held_[leader].index<0){release_piece();break;}
    for(int a=0;a<3;++a)local_targets[slot][a]=local_targets[leader][a]+held.offset[a]-held_[leader].offset[a];
  }
  for(int slot=0;slot<2;++slot) {
    auto& held=held_[slot];if(held.index<0)continue;
    const int index=held.index,body=piece_body_[index];const auto* position=data_->xpos+3*body;
    const auto& local_target=local_targets[slot];
    // Compliance guides the flange up on the intake face before the narrow
    // end enters the opening. All movement still comes from bounded forces.
    mjtNum offset[3],target[3];mju_mulMatVec(offset,wrist,local_target.data(),3,3);
    for(int a=0;a<3;++a)target[a]=grip[a]+offset[a];
    mjtNum velocity[6]{};mj_objectVelocity(model_.get(),data_.get(),mjOBJ_BODY,body,velocity,0);
    mjtNum offset_velocity[3];mju_cross(offset_velocity,grip_velocity,offset);
    const double mass=model_->body_mass[body],omega=35;
    mjtNum force[3];
    for(int a=0;a<3;++a)force[a]=mass*omega*omega*(target[a]-position[a])-2*mass*omega*(velocity[3+a]-grip_velocity[3+a]-offset_velocity[a]);
    const double magnitude=mju_norm3(force),limit=claw.hold_force_n/std::max(1,mechanisms_.held);
    const double retention_reach=held.seating?claw.feed_reach_m+.18:std::max(.08,claw.intake_reach_m);
    if(magnitude>3*limit||mju_dist3(target,position)>retention_reach){release_piece();break;}
    if(magnitude>limit)mju_scl3(force,force,limit/magnitude);
    mjtNum desired[4],inverse[4],error[4],rotation_error[3],torque[3];
    mju_mulQuat(desired,data_->xquat+4*claw_body_,held.relative_quat.data());
    mju_negQuat(inverse,data_->xquat+4*body);mju_mulQuat(error,desired,inverse);
    if(error[0]<0)for(auto& value:error)value=-value;
    mju_quat2Vel(rotation_error,error,1);
    const double inertia=(model_->body_inertia[3*body]+model_->body_inertia[3*body+1]+model_->body_inertia[3*body+2])/3;
    // The four flexwheels resist rotation across their actual contact span.
    // This compliance estimate and pressure budget still need bench calibration.
    const double angular_frequency=std::clamp(25*grip_lever/.025,25.,75.);
    for(int a=0;a<3;++a)torque[a]=inertia*angular_frequency*angular_frequency*rotation_error[a]
      -2*inertia*angular_frequency*(velocity[a]-grip_velocity[a]);
    const double torque_limit=limit*grip_lever,norm=mju_norm3(torque);
    if(norm>torque_limit)mju_scl3(torque,torque,torque_limit/norm);
    mj_applyFT(model_.get(),data_.get(),force,torque,position,body,data_->qfrc_applied);
    for(int a=0;a<3;++a){force[a]=-force[a];torque[a]=-torque[a];}
    mj_applyFT(model_.get(),data_.get(),force,torque,position,claw_body_,data_->qfrc_applied);
  }
  mechanisms_.held=(held_[0].index>=0)+(held_[1].index>=0);
  mechanisms_.held_pin=held_[0].index>=0;mechanisms_.held_cup=held_[1].index>=0;
}
int Simulation::match_stock(int loader,bool cup) const {
  if(loader<0 || loader>=static_cast<int>(loader_body_.size()))return 0;
  const std::string alliance=loader<2?"red":"blue";
  int count=0;
  for(size_t i=0;i<piece_active_.size();++i)if(!piece_active_[i]){
    const auto& p=config_.field.pieces[i];
    if(!p.preload&&p.alliance==alliance && p.type==(cup?"cup":"pin"))++count;
  }
  return count;
}
void Simulation::toggle_loader(int loader){
  if(loader>=0 && loader<static_cast<int>(loader_target_.size()))loader_target_[loader]=loader_target_[loader]>.1?0:.2185;
}
bool Simulation::introduce_match_pair(int loader,bool flipped){
  if(config_.cad_preview || loader<0 || loader>=static_cast<int>(loader_body_.size()))return false;
  const std::string alliance=loader<2?"red":"blue";
  const auto* mouth=data_->xpos+3*loader_body_[loader];
  if(!chute_clear(loader))return false;
  for(size_t index:match_pairs_){
    const auto& pair=nested_pairs_[index];
    if(piece_active_[pair.cup]||piece_active_[pair.pin])continue;
    if(config_.field.pieces[pair.cup].alliance!=alliance)continue;
    const auto* cup_type=config_.field.find_type(config_.field.pieces[pair.cup].type);
    const auto* pin_type=config_.field.find_type(config_.field.pieces[pair.pin].type);
    if(!cup_type||!pin_type)continue;
    // The Cup sits in the chute the way a single Cup would; the Pin sits in it at
    // the seat depth the field's own nested stacks use, so the pair leaves the
    // Loader as one object rather than as two that happen to touch.
    const double cup_z=mouth[2]+.365+cup_type->height_m/2+.01;
    const double seat=nested_pin_seat_m;
    auto* cup_pose=data_->qpos+piece_qpos_[pair.cup];
    cup_pose[0]=mouth[0];cup_pose[1]=mouth[1];cup_pose[2]=cup_z;
    // A Cup carrying a Pin is dispensed open end up, so `flipped` is not offered
    // here: inverted, the Pin would simply fall out on the way down.
    cup_pose[3]=1;cup_pose[4]=cup_pose[5]=cup_pose[6]=0;
    auto* pin_pose=data_->qpos+piece_qpos_[pair.pin];
    pin_pose[0]=mouth[0];pin_pose[1]=mouth[1];pin_pose[2]=cup_z+seat;
    pin_pose[3]=1;pin_pose[4]=pin_pose[5]=pin_pose[6]=0;
    mju_zero(data_->qvel+piece_dof_[pair.cup],6);
    mju_zero(data_->qvel+piece_dof_[pair.pin],6);
    piece_active_[pair.cup]=piece_active_[pair.pin]=true;
    data_->eq_active[pair.equality]=1;
    mj_forward(model_.get(),data_.get());
    (void)flipped;
    return true;
  }
  return false;
}
int Simulation::match_pair_stock(int loader) const {
  if(loader<0 || loader>=static_cast<int>(loader_body_.size()))return 0;
  const std::string alliance=loader<2?"red":"blue";
  int count=0;
  for(size_t index:match_pairs_){
    const auto& pair=nested_pairs_[index];
    if(piece_active_[pair.cup]||piece_active_[pair.pin])continue;
    if(config_.field.pieces[pair.cup].alliance==alliance)++count;
  }
  return count;
}
bool Simulation::chute_clear(int loader) const {
  const auto* mouth=data_->xpos+3*loader_body_[loader];
  for(size_t other=0;other<piece_active_.size();++other)if(piece_active_[other]){
    const auto* location=data_->xpos+3*piece_body_[other];
    const auto* other_type=config_.field.find_type(config_.field.pieces[other].type);
    const double relative_z=location[2]-mouth[2],half_height=other_type->height_m/2;
    if(std::hypot(location[0]-mouth[0],location[1]-mouth[1])<.07 &&
       relative_z>-half_height && relative_z<.365+half_height+.025)return false;
  }
  return true;
}
bool Simulation::introduce_match_load(int loader,bool cup,bool flipped){
  if(config_.cad_preview || loader<0 || loader>=static_cast<int>(loader_body_.size()))return false;
  const std::string alliance=loader<2?"red":"blue";
  const auto* mouth=data_->xpos+3*loader_body_[loader];
  for(size_t i=0;i<piece_active_.size();++i)if(!piece_active_[i]){
    const auto& p=config_.field.pieces[i];
    if(p.preload||p.alliance!=alliance || p.type!=(cup?"cup":"pin"))continue;
    const auto* type=config_.field.find_type(p.type);
    const double z=mouth[2]+.365+type->height_m/2+.01;
    // Keep a new Match Load out while another object occupies the open throat or
    // its bottom opening. The driver must let the first object leave through the
    // bottom, as SG11 requires, instead of spawning objects through it.
    if(!chute_clear(loader))return false;
    auto* pose=data_->qpos+piece_qpos_[i];pose[0]=mouth[0];pose[1]=mouth[1];pose[2]=z;
    pose[3]=flipped?0:1;pose[4]=flipped?1:0;pose[5]=pose[6]=0;
    mju_zero(data_->qvel+piece_dof_[i],6);piece_active_[i]=true;
    mj_forward(model_.get(),data_.get());return true;
  }
  return false;
}
void Simulation::update_imu() {
  const auto& imu = config_.imu;
  if (!imu.enabled) return;
  // Truth first, accumulated continuously so multiple turns do not wrap away.
  const auto* q = data_->xquat + 4*chassis_;
  const double heading = std::atan2(2*(q[0]*q[3]+q[1]*q[2]), 1-2*(q[2]*q[2]+q[3]*q[3]));
  const auto* r=data_->xmat+9*chassis_;
  const double yaw_rate=config_.keep_upright?data_->qvel[chassis_dof_+3]:
    r[6]*data_->qvel[chassis_dof_+3]+r[7]*data_->qvel[chassis_dof_+4]+r[8]*data_->qvel[chassis_dof_+5];
  double delta = heading - previous_heading_rad_;
  while (delta > pi) delta -= 2 * pi;
  while (delta < -pi) delta += 2 * pi;
  previous_heading_rad_ = heading;
  // A V5 heading runs clockwise from the field's forward axis, the opposite sense
  // to the simulator's counterclockwise maths heading, so the delta is negated.
  true_rotation_deg_ -= delta * 180 / pi;
  // A face-down IMU senses the same rotation with the opposite sign.
  const double mount = imu.mounted_upside_down ? -1 : 1;
  const double elapsed = static_cast<double>(ticks_) * config_.timestep_s;
  if (elapsed < imu.calibrate_s) {
    imu_state_ = {0, 0, 0, true};
    imu_reading_deg_ = mount * true_rotation_deg_;   // Calibration zeroes the reference.
    return;
  }
  // Drift is a constant bias on rate, which is what a real IMU mostly suffers.
  imu_reading_deg_ = mount * true_rotation_deg_ + imu.drift_deg_per_s * (elapsed - imu.calibrate_s);
  const auto period = static_cast<std::uint64_t>(
    std::max<long long>(1, std::llround(1 / (imu.update_hz * config_.timestep_s))));
  if (imu_ticks_ % period == 0) {
    double noise = 0;
    if (imu.noise_deg > 0) {
      // A small deterministic generator: the same seed must give the same run.
      imu_random_ = imu_random_ * 1664525u + 1013904223u;
      const double first = ((imu_random_ >> 8) & 0xFFFFFF) / 16777216.0;
      imu_random_ = imu_random_ * 1664525u + 1013904223u;
      const double second = ((imu_random_ >> 8) & 0xFFFFFF) / 16777216.0;
      noise = std::sqrt(-2 * std::log(std::max(first, 1e-12))) * std::cos(2 * pi * second) * imu.noise_deg;
    }
    imu_sampled_deg_ = imu_reading_deg_ + noise;
  }
  ++imu_ticks_;
  const double wrapped = std::fmod(std::fmod(imu_sampled_deg_, 360.0) + 360.0, 360.0);
  imu_state_ = {imu_sampled_deg_, wrapped, -mount * yaw_rate * 180 / pi, false};
}
void Simulation::update_odometry() {
  const auto& odometry = config_.odometry;
  odometry_state_.enabled = odometry.enabled;
  if (!odometry.enabled) return;
  const auto period = static_cast<std::uint64_t>(
    std::max<long long>(1, std::llround(1 / (odometry.update_hz * config_.timestep_s))));
  if (odometry_ticks_++ % period) return;
  const double dt = static_cast<double>(period) * config_.timestep_s;
  // Encoder deltas in metres of wheel-surface travel, exactly what the team's
  // odometry derives from motor degrees through wheel diameter and gear ratio.
  std::vector<double> travel(qpos_.size());
  for (size_t i = 0; i < qpos_.size(); ++i) {
    const double position = data_->qpos[qpos_[i]];
    travel[i] = (position - encoder_previous_rad_[i]) * config_.wheel_radius_m;
    encoder_previous_rad_[i] = position;
  }
  double local_x = 0, local_y = 0, turn = 0;
  {
    // Solve from the actual imported wheel positions and drive axes. A fixed
    // 45-degree matrix gives incorrect heading and strafe estimates for any
    // other X-drive geometry. A tank base cannot observe sideways motion, so
    // it solves only for forward travel and turn.
    const bool tank = config_.drivetrain_type == "tank";
    const int n = tank ? 2 : 3;
    double normal[3][3]{}, rhs[3]{};
    for (size_t i = 0; i < travel.size(); ++i) {
      const auto& w = config_.wheels[i];
      const double dx = std::cos(radians(w.drive_angle_deg)), dy = std::sin(radians(w.drive_angle_deg));
      const double lever = w.x_m * dy - w.y_m * dx;
      const double full[3]{dy, lever, dx};
      for (int r = 0; r < n; ++r) { rhs[r] += full[r] * travel[i]; for (int k = 0; k < n; ++k) normal[r][k] += full[r] * full[k]; }
    }
    double solution[3]{};
    if (n == 2) {
      const double det = normal[0][0]*normal[1][1] - normal[0][1]*normal[1][0];
      if (std::abs(det) > 1e-12) {
        solution[0] = (rhs[0]*normal[1][1] - rhs[1]*normal[0][1]) / det;
        solution[1] = (normal[0][0]*rhs[1] - normal[1][0]*rhs[0]) / det;
      }
    } else {
      const double det = normal[0][0]*(normal[1][1]*normal[2][2]-normal[1][2]*normal[2][1])
        - normal[0][1]*(normal[1][0]*normal[2][2]-normal[1][2]*normal[2][0])
        + normal[0][2]*(normal[1][0]*normal[2][1]-normal[1][1]*normal[2][0]);
      if (std::abs(det) > 1e-12) for (int col = 0; col < 3; ++col) {
        double m[3][3]; for (int r = 0; r < 3; ++r) for (int k = 0; k < 3; ++k) m[r][k] = k == col ? rhs[r] : normal[r][k];
        solution[col] = (m[0][0]*(m[1][1]*m[2][2]-m[1][2]*m[2][1]) - m[0][1]*(m[1][0]*m[2][2]-m[1][2]*m[2][0])
          + m[0][2]*(m[1][0]*m[2][1]-m[1][1]*m[2][0])) / det;
      }
    }
    local_y = solution[0]; turn = solution[1]; local_x = solution[2];  // turn is counterclockwise
  }
  if (odometry.use_imu_heading && config_.imu.enabled) {
    // Their EKF lets the IMU dominate heading, so the estimate inherits its drift.
    // The estimate stays clockwise-positive whichever way up the IMU is mounted.
    odometry_heading_deg_ = (config_.imu.mounted_upside_down ? -1 : 1) * imu_state_.rotation_deg;
  } else {
    odometry_heading_deg_ -= turn * 180 / pi;     // Clockwise, like a V5 heading.
  }
  // Back to the simulator's counterclockwise maths frame to integrate.
  const double heading = -odometry_heading_deg_ * pi / 180;
  const double sine = std::sin(heading), cosine = std::cos(heading);
  const double world_x = local_x * cosine - local_y * sine;
  const double world_y = local_x * sine + local_y * cosine;
  odometry_state_.x_m += world_x;
  odometry_state_.y_m += world_y;
  odometry_state_.heading_deg = std::fmod(std::fmod(odometry_heading_deg_, 360.) + 360., 360.);
  odometry_state_.vx_m_s = world_x / dt;
  odometry_state_.vy_m_s = world_y / dt;
  odometry_state_.error_m = std::hypot(odometry_state_.x_m - (data_->xpos[3*chassis_] - config_.start_x_m),
                                       odometry_state_.y_m - (data_->xpos[3*chassis_+1] - config_.start_y_m));
}
void Simulation::update_score() {
  if (!config_.has_field) return;
  std::fill(zone_counts_.begin(), zone_counts_.end(), 0);
  field_state_ = {};
  field_state_.pieces = static_cast<int>(std::count(piece_active_.begin(),piece_active_.end(),true));
  for (size_t i = 0; i < piece_body_.size(); ++i) {
    if (!piece_active_[i] || is_held(static_cast<int>(i))) continue;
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
  }  if (config_.field.game == "Override" && !goal_body_.empty()) update_official_score();
}
void Simulation::update_official_score() {
  // Pieces as SC2/SC3 see them. Held pieces are in the Robot, not Placed.
  std::vector<ScoringPin> pins;std::vector<ScoringCup> cups;
  for (size_t i = 0; i < piece_body_.size(); ++i) {
    if (!piece_active_[i] || is_held(static_cast<int>(i))) continue;
    const auto& piece = config_.field.pieces[i];
    const auto* type = config_.field.find_type(piece.type);
    if (!type) continue;
    const int b = piece_body_[i];const double* R = data_->xmat + 9 * b;const double* p = data_->xpos + 3 * b;
    const Vec3 centre{p[0], p[1], p[2]}, axis{R[2], R[5], R[8]};
    if (type->shape == "override_pin") pins.push_back({centre, axis, piece.top_color, piece.bottom_color});
    else if (type->shape == "override_cup") cups.push_back({centre, axis, true});  // gray (+z) half is the opaque one
  }
  std::vector<ScoringGoal> goals;
  for (size_t g = 0; g < goal_body_.size(); ++g) {
    const double* p = data_->xpos + 3 * goal_body_[g];
    goals.push_back({{p[0], p[1], p[2]}, goal_top_m_[g], std::hypot(p[0], p[1]) < .1, goal_colour_[g]});
  }
  // SC4: a Toggle is set when it is fully seated, "a face of the Toggle in contact and
  // parallel with its mounts", and no Robot touches it. The official side view and
  // setup drawing (docs/RULES_CHECK.md) show a seated Toggle with one face upright
  // against its wall-side mounts and two inclined faces toward the field, the upper
  // one showing its colour (Figure SC4-1: red on top means set to red). So: seated when
  // a face's normal points horizontally away from the field within 5 degrees; colour
  // from the face pointing up and into the field. Bar faces are yellow, red, blue
  // (src/override_geometry.cpp) with normals at 150, 270, 30 degrees in the section.
  std::array<char,4> toggles{{'n','n','n','n'}};
  for (size_t t = 0; t < toggle_body_.size(); ++t) {
    const int bar = toggle_body_[t];const double* R = data_->xmat + 9 * bar;const double* p = data_->xpos + 3 * bar;
    bool touched = false;
    for (int c = 0; c < data_->ncon && !touched; ++c) {
      const int b1 = model_->geom_bodyid[data_->contact[c].geom[0]], b2 = model_->geom_bodyid[data_->contact[c].geom[1]];
      if (b1 != bar && b2 != bar) continue;
      touched = body_descends_from(model_.get(), b1 == bar ? b2 : b1, chassis_);
    }
    const double out = std::hypot(p[0], p[1]);
    const double ox = out > 1e-9 ? p[0] / out : 0, oy = out > 1e-9 ? p[1] / out : 0;  // away from the field
    const char colours[3]{'Y', 'r', 'b'};
    bool seated = false;int shown = -1;double best = 0;
    for (int i = 0; i < 3; ++i) {
      const double a = 2 * pi * i / 3 + 5 * pi / 6, ly = std::cos(a), lz = std::sin(a);
      const double n[3]{R[1] * ly + R[2] * lz, R[4] * ly + R[5] * lz, R[7] * ly + R[8] * lz};
      if (n[0] * ox + n[1] * oy > std::cos(5 * pi / 180)) seated = true;
      const double up_in = n[2] - (n[0] * ox + n[1] * oy);
      if (n[2] > 0 && up_in > best) { best = up_in; shown = i; }
    }
    toggles[size_t(override_quadrant(p[0], p[1]))] = seated && !touched && shown >= 0 ? colours[shown] : 'n';
  }
  std::vector<ScoringRobot> robots;
  {
    const double* R = data_->xmat + 9 * chassis_;const double* p = data_->xpos + 3 * chassis_;
    ScoringRobot robot;robot.alliance = preload_alliance_.empty() ? "red" : preload_alliance_;
    const double hx = config_.width_m / 2, hy = config_.length_m / 2;
    const double corners[4][2]{{-hx, -hy}, {hx, -hy}, {hx, hy}, {-hx, hy}};
    for (int k = 0; k < 4; ++k)
      robot.footprint[size_t(k)] = {p[0] + R[0] * corners[k][0] + R[1] * corners[k][1], p[1] + R[3] * corners[k][0] + R[4] * corners[k][1]};
    robots.push_back(robot);
  }
  // Midfield: the central square of tape, one tile (field side / 6) across.
  const auto score = score_override(pins, cups, goals, toggles, robots, config_.field.field_side_m / 12,
                                    config_.field.skills_rules);
  field_state_.official = true;
  field_state_.official_skills_rules = score.skills_rules;field_state_.official_skills = score.skills;
  field_state_.official_red = score.red;field_state_.official_blue = score.blue;
  field_state_.official_autonomous_red = score.autonomous_red;field_state_.official_autonomous_blue = score.autonomous_blue;
  field_state_.placed_pins = score.placed_pins;field_state_.placed_cups = score.placed_cups;
  field_state_.yellow_unowned = score.yellow_unowned;field_state_.midfield_robots = score.midfield_red + score.midfield_blue;
  field_state_.toggle_set = score.toggles;
}
bool Simulation::at_rest(double speed) const {
  for (int i = 0; i < model_->nv; ++i) if (std::abs(data_->qvel[i]) > speed) return false;
  return true;
}
void Simulation::set_external_force(const std::array<double,3>& force, const std::array<double,3>& point) {
  for (double v : force) if (!std::isfinite(v)) throw std::runtime_error("external force must be finite");
  for (double v : point) if (!std::isfinite(v)) throw std::runtime_error("external force point must be finite");
  external_force_ = force; external_point_ = point; external_active_ = true;
}
void Simulation::set_energy_ledger(bool enabled) {
  ledger_enabled_ = enabled; ledger_ = ledger_pending_ = {};
  const size_t nv = static_cast<size_t>(model_->nv);
  ledger_force_.assign(enabled ? nv * ledger_phases : 0, 0.);
  ledger_snapshot_.assign(enabled ? nv : 0, 0.); ledger_velocity_.assign(enabled ? nv : 0, 0.);
  // MuJoCo then fills data->energy during step1. It changes no dynamics.
  if (enabled) model_->opt.enableflags |= mjENBL_ENERGY; else model_->opt.enableflags &= ~mjENBL_ENERGY;
}
void Simulation::ledger_mark(LedgerPhase phase) {
  if (!ledger_enabled_) return;
  const int nv = model_->nv; mjtNum* booked = ledger_force_.data() + static_cast<size_t>(phase) * nv;
  for (int j = 0; j < nv; ++j) { booked[j] += data_->qfrc_applied[j] - ledger_snapshot_[j]; ledger_snapshot_[j] = data_->qfrc_applied[j]; }
}
void Simulation::add_body_mass(const std::string& body, double kg) {
  if (!std::isfinite(kg) || kg < 0) throw std::runtime_error("payload mass must be finite and not negative");
  const int id = mj_name2id(model_.get(), mjOBJ_BODY, body.c_str());
  if (id < 0) throw std::runtime_error("no body named " + body + " for the payload");
  model_->body_mass[id] += kg;
  mj_setConst(model_.get(), data_.get());
  mj_forward(model_.get(), data_.get());
}
void Simulation::set_wheel_lock(bool locked) {
  // A very large joint damping, which the implicit integrator applies stably, holds a
  // wheel still under any tile force as a locking pin would; unlocking restores it.
  if (wheel_damping_.empty()) for (int dof : dof_) wheel_damping_.push_back(model_->dof_damping[dof]);
  for (size_t i = 0; i < dof_.size(); ++i) model_->dof_damping[dof_[i]] = locked ? 1e4 : wheel_damping_[i];
}
State Simulation::state() const {
  State s; s.time_s = static_cast<double>(ticks_)*config_.timestep_s;
  for (int k = 0; k < data_->ncon; ++k) {
    const auto& contact = data_->contact[k];
    if (contact.efc_address < 0) continue;
    const int a = contact.geom[0], b = contact.geom[1];
    const bool wall_a = std::find(walls_.begin(), walls_.end(), a) != walls_.end();
    const bool wall_b = std::find(walls_.begin(), walls_.end(), b) != walls_.end();
    if (wall_a == wall_b) continue;
    const int other = wall_a ? b : a;
    if (model_->body_rootid[model_->geom_bodyid[other]] != chassis_) continue;
    mjtNum f[6]{}; mj_contactForce(model_.get(), data_.get(), k, f);
    s.wall_force_n += std::max<mjtNum>(0, f[0]);
    s.wall_friction_n += std::hypot(f[1], f[2]);
  }
  s.x_m = data_->xpos[3*chassis_]; s.y_m = data_->xpos[3*chassis_+1]; s.z_m = data_->xpos[3*chassis_+2];
  const auto* q = data_->xquat+4*chassis_;
  s.heading_rad = std::atan2(2*(q[0]*q[3]+q[1]*q[2]), 1-2*(q[2]*q[2]+q[3]*q[3]));
  s.tilt_deg = std::acos(std::clamp(data_->xmat[9*chassis_+8], -1.0, 1.0)) * 180 / pi;
  s.vx_m_s=data_->qvel[chassis_dof_];s.vy_m_s=data_->qvel[chassis_dof_+1];
  const auto* r=data_->xmat+9*chassis_;
  s.yaw_rate_rad_s=config_.keep_upright?data_->qvel[chassis_dof_+3]:
    r[6]*data_->qvel[chassis_dof_+3]+r[7]*data_->qvel[chassis_dof_+4]+r[8]*data_->qvel[chassis_dof_+5];
  s.wheels = wheels_;
  for(size_t i=0;i<motor_source_.size();++i){
    const auto& source=motor_source_[i];MotorEncoderState motor;motor.port=config_.motors[i].port;
    if(source.qpos>=0){
      motor.mapped=true;
      motor.encoder_deg=(data_->qpos[source.qpos]-motor_tare_[i])*source.motor_per_joint*180/pi;
      motor.encoder_rpm=data_->qvel[source.dof]*source.motor_per_joint*60/(2*pi);
      if(source.body>=0&&config_.bodies[source.body].has_spool){
        // A growing spool winds more string per turn as it fills: the motor angle is
        // the integral of the changing leverage, not a fixed ratio of the travel.
        const auto& b=config_.bodies[source.body];
        motor.encoder_deg=(spool_motor_angle(b.spool,data_->qpos[source.qpos]-b.min)-spool_motor_angle(b.spool,motor_tare_[i]-b.min))*180/pi;
        motor.encoder_rpm=data_->qvel[source.dof]*spool_leverage(b.spool,data_->qpos[source.qpos]-b.min)*60/(2*pi);
      }
    }
    s.motors.push_back(motor);
  }
  s.mechanisms = mechanisms_;
  s.field = field_state_;
  s.field.loaders=std::min<int>(4,loader_qpos_.size());
  for(int i=0;i<s.field.loaders;++i)s.field.loader_height_m[i]=data_->qpos[loader_qpos_[i]];
  s.field.toggles=std::min<int>(4,toggle_qpos_.size());
  for(int i=0;i<s.field.toggles;++i)s.field.toggle_angle_deg[i]=data_->qpos[toggle_qpos_[i]]*180/pi;
  if(s.mechanisms.held>0&&!goal_body_.empty()){
    double payload_x=0,payload_y=0;int members=0;
    for(const auto& held:held_)if(held.index>=0){
      const auto* position=data_->xpos+3*piece_body_[held.index];
      payload_x+=position[0];payload_y+=position[1];++members;
    }
    payload_x/=members;payload_y/=members;
    // Which sockets already hold something. A socket that does is not a place a
    // second Pin can be dropped from the height this lift reaches, so the nearest
    // Goal and the nearest one that can take the Pin are tracked separately.
    auto occupied=[&](size_t goal_index){
      const auto* goal=data_->xpos+3*goal_body_[goal_index];
      for(size_t i=0;i<piece_body_.size();++i){
        if(!piece_active_[i])continue;
        bool payload=false;for(const auto& held:held_)if(held.index==int(i))payload=true;
        if(payload)continue;
        const auto* at=data_->xpos+3*piece_body_[i];
        if(std::hypot(at[0]-goal[0],at[1]-goal[1])<.05&&at[2]>goal_top_m_[goal_index]-.09)return true;
      }
      return false;
    };
    s.field.nearest_goal_offset_m=std::numeric_limits<double>::infinity();size_t nearest=0;
    double open_offset=std::numeric_limits<double>::infinity();size_t open=0;
    for(size_t i=0;i<goal_body_.size();++i){const auto* goal=data_->xpos+3*goal_body_[i];
      const double offset=std::hypot(payload_x-goal[0],payload_y-goal[1]);
      if(offset<s.field.nearest_goal_offset_m){s.field.nearest_goal_offset_m=offset;nearest=i;}
      if(offset<open_offset&&!occupied(i)){open_offset=offset;open=i;s.field.open_goal=true;}
    }
    s.field.nearest_goal_occupied=occupied(nearest);
    auto robot_frame=[&](size_t goal_index,double& forward,double& strafe){
      const auto* goal=data_->xpos+3*goal_body_[goal_index];
      const double dx=goal[0]-payload_x,dy=goal[1]-payload_y;
      strafe=std::cos(s.heading_rad)*dx+std::sin(s.heading_rad)*dy;
      forward=-std::sin(s.heading_rad)*dx+std::cos(s.heading_rad)*dy;
    };
    robot_frame(nearest,s.field.nearest_goal_forward_m,s.field.nearest_goal_strafe_m);
    if(s.field.open_goal){
      s.field.open_goal_offset_m=open_offset;
      robot_frame(open,s.field.open_goal_forward_m,s.field.open_goal_strafe_m);
    }
    double payload_bottom=std::numeric_limits<double>::infinity();
    for(const auto& held:held_)if(held.index>=0){
      const int body=piece_body_[held.index];const auto* position=data_->xpos+3*body;const auto* rotation=data_->xmat+9*body;
      const auto* type=config_.field.find_type(config_.field.pieces[held.index].type);
      const double axis_z=std::clamp(std::abs(rotation[8]),0.,1.);
      const double extent_z=type->height_m/2*axis_z+type->radius_m*std::sqrt(1-axis_z*axis_z);
      payload_bottom=std::min(payload_bottom,position[2]-extent_z);
    }
    s.field.nearest_goal_clearance_m=payload_bottom-goal_top_m_[nearest];
    if(s.field.open_goal)s.field.open_goal_clearance_m=payload_bottom-goal_top_m_[open];
    // A payload resting on the upper face of the horizontal plate is supported by
    // that plate once the grip lets go, so being lined up over the socket cannot
    // promise a drop. A Cup's 80.2 mm rim and an Override Pin's 80.3 mm mid flange
    // are both wider than the 63.5 mm plate opening, and reversing the rollers
    // pushes the payload further onto the plate rather than through it. Measured:
    // a Pin released from this seat directly over an empty socket stays on the
    // claw at six contacts totalling 49 N and never descends. Only a payload
    // seated on the far face of the plate can fall away from it.
    if(config_.claw.aperture_radius_m>0) {
      for(int slot=0;slot<2&&!s.field.goal_release_blocked;++slot) {
        if(held_[slot].index<0)continue;
        mjtNum delta[3],local[3];
        mju_sub3(delta,data_->xpos+3*piece_body_[held_[slot].index],data_->xpos+3*claw_body_);
        mju_mulMatTVec(local,data_->xmat+9*claw_body_,delta,3,3);
        s.field.goal_release_blocked=data_->xmat[9*claw_body_+8]>.9 &&
          local[2]>config_.claw.aperture_frame.position_m[2];
      }
    }
    // The lateral window is the socket's measured one rather than a guess. Spawning
    // an upright Pin above an empty socket and letting it fall from rest, it seats
    // from any offset out to 35-40 mm when released within 40 mm of the rim, and
    // only within 10-20 mm when released 100 mm or more above it. Repeating the
    // drop into an occupied socket, where the Pin has to balance on a seated Pin's
    // tip instead of entering a funnel, narrows the window to 15 mm.
    //
    // Release height is deliberately NOT bounded here. Those numbers are for a Pin
    // dropped from rest; a release off the claw is driven down by the gripper
    // rollers and guided by the plate opening, and the scoring regression places
    // payloads from well over 100 mm up and still seats them. Bounding the height
    // on the free-fall numbers made that regression fail, which is the evidence
    // that the two cases are not the same.
    // Without help a motor-driven single Pin released 15 mm off the low-Goal axis
    // settled on its rim. The release guide in apply_grip now seats every payload
    // on every Goal from 30 mm off axis (scoring_tests), so READY means that.
    // An empty low Goal has a broad funnel immediately below the claw. A lone
    // Pin close to that rim can seat from 35 mm off axis; taller drops and
    // occupied Goals retain their narrower measured approach window.
    const bool low_pin=s.field.nearest_goal_clearance_m<.04 && !s.field.nearest_goal_occupied &&
      held_[0].index>=0 && held_[1].index<0 &&
      config_.field.find_type(config_.field.pieces[held_[0].index].type)->shape=="override_pin";
    const double window=s.field.nearest_goal_occupied?.015:(low_pin?.038:.030);
    s.field.goal_aligned=s.field.nearest_goal_offset_m<=window&&
      s.field.nearest_goal_clearance_m>=.003&&!s.field.goal_release_blocked;
  }
  s.imu = imu_state_;
  s.odometry = odometry_state_;
  if (lift_dof_ >= 0) {
    s.mechanisms.lift_height_m = data_->qpos[lift_qpos_];
    s.mechanisms.lift_speed_m_s = data_->qvel[lift_dof_];
  }
  if (claw_dof_ >= 0) {
    s.mechanisms.claw_angle_deg = data_->qpos[claw_qpos_] * 180 / pi;
    s.mechanisms.claw_speed_deg_s = data_->qvel[claw_dof_] * 180 / pi;
  }
  s.joints.reserve(imported_.size());
  for (size_t i = 0; i < imported_.size(); ++i) {
    const auto& entry = imported_[i];
    const auto& body = config_.bodies[entry.body];
    JointState joint;joint.name = body.name;
    joint.min = body.min; joint.max = body.max;
    if (entry.qpos >= 0) {
      joint.position = data_->qpos[entry.qpos] / entry.scale;
      joint.speed = data_->qvel[entry.dof] / entry.scale;
      joint.voltage = imported_voltage_[i];
      joint.target = imported_target_[i] / entry.scale;
      joint.driven = imported_driven_[i];
    }
    s.joints.push_back(std::move(joint));
  }
  for (size_t i = 0; i < s.wheels.size(); ++i) {
    s.wheels[i].position_rad = data_->qpos[qpos_[i]];
    s.wheels[i].speed_rad_s = data_->qvel[dof_[i]];
    // What a V5 program reads: motor-shaft degrees past the external reduction,
    // continuous rather than wrapped, and offset by whatever was tared away.
    s.wheels[i].encoder_deg = (data_->qpos[qpos_[i]] - encoder_tare_rad_[i]) * config_.external_ratio * 180 / pi;
    s.wheels[i].encoder_rpm = data_->qvel[dof_[i]] * config_.external_ratio * 60 / (2 * pi);
  }
  return s;
}
void csv_header(std::ostream& out, size_t wheels) {
  out << "time_s,x_m,y_m,z_m,heading_rad,vx_m_s,vy_m_s,yaw_rate_rad_s"
      << ",lift_m,lift_speed_m_s,lift_voltage_v,claw_deg,claw_speed_deg_s,intake,held"
      << ",points_red,points_blue,pieces_scored";
  for (size_t i = 0; i < wheels; ++i) for (const char* field : {"voltage_v","position_rad","speed_rad_s","torque_nm","load_n","force_n","slip_m_s","encoder_deg","encoder_rpm"})
    out << ",wheel" << i << '_' << field;
  // Sensor readings last, and kept clearly distinct from the ground-truth columns
  // at the front: these are what the robot's own code would see. The encoder and
  // odometry columns are what make a sensor plot possible against the ground truth
  // in the same row, which is the only way to see an estimate diverge over time.
  out << ",imu_rotation_deg,imu_heading_deg,imu_yaw_rate_deg_s,imu_calibrating"
      << ",odometry_x_m,odometry_y_m,odometry_heading_deg,odometry_vx_m_s,odometry_vy_m_s,odometry_error_m\n";
}
void csv_row(std::ostream& out, const State& s) {
  out << std::setprecision(12) << s.time_s << ',' << s.x_m << ',' << s.y_m << ',' << s.z_m << ',' << s.heading_rad
    << ',' << s.vx_m_s << ',' << s.vy_m_s << ',' << s.yaw_rate_rad_s
    << ',' << s.mechanisms.lift_height_m << ',' << s.mechanisms.lift_speed_m_s << ',' << s.mechanisms.lift_voltage_v
    << ',' << s.mechanisms.claw_angle_deg << ',' << s.mechanisms.claw_speed_deg_s << ',' << s.mechanisms.intake_command
    << ',' << s.mechanisms.held << ',' << s.field.points_red << ',' << s.field.points_blue << ',' << s.field.scored;
  for (const auto& w : s.wheels) out << ',' << w.voltage_v << ',' << w.position_rad << ',' << w.speed_rad_s << ','
    << w.torque_nm << ',' << w.load_n << ',' << w.force_n << ',' << w.slip_m_s << ',' << w.encoder_deg << ',' << w.encoder_rpm;
  out << ',' << s.imu.rotation_deg << ',' << s.imu.heading_deg << ',' << s.imu.yaw_rate_deg_s
    << ',' << (s.imu.calibrating ? 1 : 0)
    << ',' << s.odometry.x_m << ',' << s.odometry.y_m << ',' << s.odometry.heading_deg
    << ',' << s.odometry.vx_m_s << ',' << s.odometry.vy_m_s << ',' << s.odometry.error_m << '\n';
}
}
