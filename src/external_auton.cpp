#include "vexsim/external_auton.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <dlfcn.h>
#include <stdexcept>
#include <string>

namespace vexsim {
namespace {
vexsim_auton_state sensor_frame(const State& state) {
  vexsim_auton_state frame{};
  frame.time_s=state.time_s;frame.x_m=state.x_m;frame.y_m=state.y_m;
  frame.heading_deg=state.heading_rad*180/pi;
  frame.vx_m_s=state.vx_m_s;frame.vy_m_s=state.vy_m_s;
  frame.yaw_rate_deg_s=state.yaw_rate_rad_s*180/pi;
  frame.imu_rotation_deg=state.imu.rotation_deg;frame.imu_heading_deg=state.imu.heading_deg;
  frame.odom_x_m=state.odometry.x_m;frame.odom_y_m=state.odometry.y_m;
  frame.odom_heading_deg=state.odometry.heading_deg;
  frame.lift_height_m=state.mechanisms.lift_height_m;
  frame.claw_angle_deg=state.mechanisms.claw_angle_deg;
  frame.held_pin=state.mechanisms.held_pin;frame.held_cup=state.mechanisms.held_cup;
  frame.wheel_count=static_cast<uint32_t>(std::min(state.wheels.size(),size_t(VEXSIM_AUTON_MAX_WHEELS)));
  for(uint32_t i=0;i<frame.wheel_count;++i){
    frame.wheel_encoder_deg[i]=state.wheels[i].encoder_deg;
    frame.wheel_encoder_rpm[i]=state.wheels[i].encoder_rpm;
  }
  frame.motor_count=static_cast<uint32_t>(std::min(state.motors.size(),size_t(VEXSIM_AUTON_MAX_MOTORS)));
  for(uint32_t i=0;i<frame.motor_count;++i){
    const auto& motor=state.motors[i];
    frame.motors[i]={motor.port,motor.mapped?1:0,motor.encoder_deg,motor.encoder_rpm};
  }
  frame.joint_count=static_cast<uint32_t>(std::min(state.joints.size(),size_t(VEXSIM_AUTON_MAX_JOINTS)));
  for(uint32_t i=0;i<frame.joint_count;++i){
    const auto& joint=state.joints[i];auto& out=frame.joints[i];
    std::strncpy(out.name,joint.name.c_str(),VEXSIM_AUTON_NAME_BYTES-1);
    out.position=joint.position;out.speed=joint.speed;out.voltage=joint.voltage;
  }
  return frame;
}
void effort(double value,const char* name) {
  if(!std::isfinite(value)||std::abs(value)>1)
    throw std::runtime_error(std::string("autonomous plug-in returned invalid ")+name+" effort; expected [-1, 1]");
}
}
ExternalAuton::ExternalAuton(const std::filesystem::path& library,const Config& profile):profile_(profile) {
  handle_=dlopen(library.c_str(),RTLD_NOW|RTLD_LOCAL);
  if(!handle_)throw std::runtime_error("could not load autonomous plug-in '"+library.string()+"': "+dlerror());
  try{
    auto symbol=[&](const char* name){
      dlerror();void* result=dlsym(handle_,name);
      if(const char* error=dlerror())throw std::runtime_error(std::string("autonomous plug-in missing ")+name+": "+error);
      return result;
    };
    auto version=reinterpret_cast<int(*)()>(symbol("vexsim_auton_abi"));
    if(version()!=VEXSIM_AUTON_ABI_VERSION)
      throw std::runtime_error("autonomous plug-in ABI version mismatch; rebuild against this simulator's auton_plugin.h");
    reset_=reinterpret_cast<int(*)(const vexsim_auton_state*)>(symbol("vexsim_auton_reset"));
    step_=reinterpret_cast<int(*)(const vexsim_auton_state*,double,vexsim_auton_command*)>(symbol("vexsim_auton_step"));
    // Optional: libraries without them run autonomous only.
    mode_=reinterpret_cast<int(*)(int32_t)>(dlsym(handle_,"vexsim_program_mode"));
    controller_=reinterpret_cast<void(*)(const vexsim_controller_input*)>(dlsym(handle_,"vexsim_controller_update"));
    error_=reinterpret_cast<const char*(*)()>(dlsym(handle_,"vexsim_auton_error"));
  }catch(...){dlclose(handle_);handle_=nullptr;throw;}
}
ExternalAuton::~ExternalAuton(){if(handle_)dlclose(handle_);}
void ExternalAuton::reset(const State& state,bool driver){
  if(driver&&!supports_driver())
    throw std::runtime_error("this plug-in has no driver-control extension (vexsim_program_mode, vexsim_controller_update)");
  if(mode_&&mode_(driver?VEXSIM_RUN_DRIVER:VEXSIM_RUN_AUTONOMOUS)!=0)
    throw std::runtime_error(std::string("plug-in cannot run ")+(driver?"driver control":"autonomous"));
  driver_=driver;
  const auto frame=sensor_frame(state);
  if(reset_(&frame)!=0)throw std::runtime_error("autonomous plug-in reset failed");
  running_=true;
  load_request_={};
}
std::optional<Command> ExternalAuton::advance(const State& state,double dt_s,const vexsim_controller_input* controller){
  if(!running_)return std::nullopt;
  if(!std::isfinite(dt_s)||dt_s<=0||dt_s>.1)throw std::runtime_error("autonomous plug-in dt must be in (0, 0.1] s");
  if(driver_){
    vexsim_controller_input input=controller?*controller:vexsim_controller_input{};
    for(auto& value:input.analog)value=std::clamp(value,-127,127);
    input.buttons&=(1u<<VEXSIM_CONTROLLER_BUTTONS)-1;
    controller_(&input);
  }
  const auto frame=sensor_frame(state);
  vexsim_auton_command out{};
  const int status=step_(&frame,dt_s,&out);
  if(status==0){running_=false;load_request_={};return std::nullopt;}
  if(status!=1){
    // A plug-in may say why (the PROS/VEXcode bridge reports how the team program died).
    const char* why=error_?error_():nullptr;
    throw std::runtime_error(why&&*why?std::string(why):"autonomous plug-in step failed with code "+std::to_string(status));
  }
  effort(out.forward,"forward");effort(out.strafe,"strafe");effort(out.turn,"turn");
  effort(out.lift,"lift");effort(out.claw,"claw");effort(out.intake,"intake");
  effort(out.gripper,"gripper");effort(out.toggle_roller,"toggle roller");
  if(out.wrist_pose<0||out.wrist_pose>3)throw std::runtime_error("autonomous plug-in returned invalid wrist pose");
  if(out.action_count>VEXSIM_AUTON_MAX_ACTIONS)throw std::runtime_error("autonomous plug-in returned too many actions");
  if(out.load_kind<0||out.load_kind>3||
     (out.load_kind!=0&&(out.load_loader<0||out.load_loader>3)))
    throw std::runtime_error("autonomous plug-in returned invalid Match Load request");
  if(out.load_kind!=0&&!profile_.has_field)
    throw std::runtime_error("autonomous plug-in requested a Match Load without a field");
  if(out.wheel_override_count!=0){
    if(out.forward!=0||out.strafe!=0||out.turn!=0)
      throw std::runtime_error("autonomous plug-in cannot mix direct wheel outputs with chassis axes");
    if(out.wheel_override_count!=profile_.wheels.size()||
       out.wheel_override_count>VEXSIM_AUTON_MAX_WHEELS)
      throw std::runtime_error("autonomous plug-in direct wheel count does not match the robot profile");
    for(uint32_t i=0;i<out.wheel_override_count;++i)effort(out.wheel_effort[i],"direct wheel");
  }
  for(uint32_t i=0;i<VEXSIM_AUTON_MAX_WHEELS;++i){
    if(out.wheel_stop[i]<0||out.wheel_stop[i]>2)
      throw std::runtime_error("autonomous plug-in returned invalid wheel stop mode");
    if(out.wheel_stop[i]!=0&&i>=out.wheel_override_count)
      throw std::runtime_error("autonomous plug-in wheel stop modes need direct wheel outputs");
  }
  load_request_={out.load_kind,out.load_loader};
  Command command{};
  command.forward=out.forward;command.strafe=out.strafe;command.turn=out.turn;
  command.lift=out.lift;command.claw=out.claw;command.intake=out.intake;
  command.gripper=out.gripper;command.toggle_roller=out.toggle_roller;
  command.wrist_pose=static_cast<WristPose>(out.wrist_pose);
  if(out.wheel_override_count)
    command.wheel_effort.assign(out.wheel_effort,out.wheel_effort+out.wheel_override_count);
  if(std::any_of(out.wheel_stop,out.wheel_stop+out.wheel_override_count,[](int32_t mode){return mode!=0;}))
    for(uint32_t i=0;i<out.wheel_override_count;++i)
      command.wheel_stop.push_back(static_cast<Command::Stop>(out.wheel_stop[i]));
  for(uint32_t i=0;i<out.action_count;++i){
    const auto& action=out.actions[i];
    if(!std::memchr(action.name,'\0',VEXSIM_AUTON_NAME_BYTES)||!action.name[0])
      throw std::runtime_error("autonomous plug-in action needs a terminated name");
    effort(action.value,"named motor");
    if(!std::isfinite(action.target))throw std::runtime_error("autonomous plug-in returned invalid pose target");
    bool known=false;
    for(const auto& body:profile_.bodies)if(body.command==action.name){
      known=true;
      if(action.latch&&(action.target<body.min||action.target>body.max))
        throw std::runtime_error("autonomous plug-in target exceeds travel of '"+body.name+"'");
    }
    if(!known)throw std::runtime_error(std::string("autonomous plug-in named unknown mechanism '")+action.name+"'");
    command.actions.push_back({action.name,action.value,action.latch!=0,action.target,action.toggle!=0});
  }
  return command;
}
}
