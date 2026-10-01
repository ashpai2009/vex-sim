#include "vexsim/pros_wire.hpp"
#include "pros/api.hpp"
#include "pros_port_map.hpp"
#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <condition_variable>
#include <chrono>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <exception>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>

void initialize() __attribute__((weak));
void initialize() {}
void autonomous() __attribute__((weak));
void autonomous() { throw std::runtime_error("project has no autonomous() entry point"); }

namespace {
struct Stop {};
struct Shared {
  std::mutex lock;
  std::condition_variable cv;
  vexsim::pros_wire::Frame frame{};
  std::array<double,22> efforts{};
  std::array<double,22> tare_deg{};
  bool yielded{},finished{},stopped{};
  double resume_at_s{};
  std::string error;
} shared;
int port_number(int port) {
  const int number=std::abs(port);
  if(number<1||number>21||!vexsim_pros_config::port_assignment[number][0])
    throw std::runtime_error("PROS motor port "+std::to_string(number)+" is not assigned in this robot profile");
  return number;
}
int wheel_for(int port){return vexsim_pros_config::port_wheel[port];}
void check_imu(int port){
  if(port!=vexsim_pros_config::imu_port)
    throw std::runtime_error("PROS IMU port does not match the robot profile");
}
void set_motor(int port,double effort){
  const int number=port_number(port);
  std::lock_guard guard(shared.lock);
  const double sign=(port<0?-1.:1.);
  shared.efforts[number]=std::clamp(effort*sign,-1.,1.);
}
bool read_exact(int fd,void* buffer,size_t bytes){
  auto* ptr=static_cast<unsigned char*>(buffer);
  while(bytes){const ssize_t got=::read(fd,ptr,bytes);
    if(got==0)return false;
    if(got<0){if(errno==EINTR)continue;return false;}
    ptr+=got;bytes-=static_cast<size_t>(got);
  }
  return true;
}
bool write_exact(int fd,const void* buffer,size_t bytes){
  const auto* ptr=static_cast<const unsigned char*>(buffer);
  while(bytes){const ssize_t sent=::write(fd,ptr,bytes);
    if(sent<0){if(errno==EINTR)continue;return false;}
    ptr+=sent;bytes-=static_cast<size_t>(sent);
  }
  return true;
}
void run_team_code(){
  try {
    initialize();
    autonomous();
  }catch(const Stop&){}
  catch(const std::exception& error){
    std::lock_guard guard(shared.lock);shared.error=error.what();
  }catch(...){std::lock_guard guard(shared.lock);shared.error="unhandled team-code exception";}
  {std::lock_guard guard(shared.lock);shared.finished=true;}
  shared.cv.notify_all();
}
void fill_command(vexsim_auton_command& command){
  command.wheel_override_count=shared.frame.sensors.wheel_count;
  std::array<int,VEXSIM_AUTON_MAX_WHEELS> wheel_count{};
  std::array<int,5> built_count{};
  for(int port=1;port<=21;++port){
    const char* assignment=vexsim_pros_config::port_assignment[port];
    if(!assignment[0])continue;
    const double effort=shared.efforts[port];
    const int wheel=wheel_for(port);
    if(wheel>=0&&static_cast<unsigned>(wheel)<command.wheel_override_count){
      command.wheel_effort[wheel]+=effort;++wheel_count[wheel];continue;
    }
    const std::string name=assignment;
    auto built=[&](double& value,int index){value+=effort;++built_count[index];};
    if(name=="lift")built(command.lift,0);
    else if(name=="claw")built(command.claw,1);
    else if(name=="intake")built(command.intake,2);
    else if(name=="gripper")built(command.gripper,3);
    else if(name=="toggle_roller")built(command.toggle_roller,4);
    else {
      unsigned index=0;
      for(;index<command.action_count;++index)
        if(name==command.actions[index].name)break;
      if(index==command.action_count){
        if(command.action_count>=VEXSIM_AUTON_MAX_ACTIONS)throw std::runtime_error("too many PROS mechanism outputs");
        std::strncpy(command.actions[index].name,assignment,VEXSIM_AUTON_NAME_BYTES-1);
        ++command.action_count;
      }
      command.actions[index].value+=effort;
    }
  }
  for(unsigned i=0;i<command.wheel_override_count;++i)
    if(wheel_count[i])command.wheel_effort[i]/=wheel_count[i];
  double* built[]{&command.lift,&command.claw,&command.intake,&command.gripper,&command.toggle_roller};
  for(int i=0;i<5;++i)if(built_count[i])*built[i]/=built_count[i];
  for(unsigned i=0;i<command.action_count;++i)
    command.actions[i].value=std::clamp(command.actions[i].value,-1.,1.);
}
}
namespace pros {
Motor::Motor(std::int8_t port,MotorGears gears):port_(port){
  const int number=port_number(port);
  if(vexsim_pros_config::port_rpm[number]!=static_cast<int>(gears))
    throw std::runtime_error("PROS motor cartridge mismatch on port "+std::to_string(number));
}
std::int32_t Motor::move(std::int32_t power) const {set_motor(port_,double(std::clamp(power,-127,127))/127.);return 1;}
std::int32_t Motor::move_voltage(std::int32_t millivolts) const {set_motor(port_,double(std::clamp(millivolts,-12000,12000))/12000.);return 1;}
double Motor::get_position() const {
  const int number=port_number(port_),wheel=wheel_for(number);
  if(wheel<0)throw std::runtime_error("PROS mechanism motor encoder is not mapped yet");
  std::lock_guard guard(shared.lock);
  if(static_cast<unsigned>(wheel)>=shared.frame.sensors.wheel_count)throw std::runtime_error("PROS motor wheel index out of range");
  const double sign=(port_<0?-1.:1.)*(vexsim_pros_config::port_reversed[number]?-1.:1.);
  return shared.frame.sensors.wheel_encoder_deg[wheel]*sign-shared.tare_deg[number];
}
double Motor::get_actual_velocity() const {
  const int wheel=wheel_for(port_number(port_));
  if(wheel<0)throw std::runtime_error("PROS mechanism motor velocity is not mapped yet");
  std::lock_guard guard(shared.lock);
  if(static_cast<unsigned>(wheel)>=shared.frame.sensors.wheel_count)throw std::runtime_error("PROS motor wheel index out of range");
  const double sign=(port_<0?-1.:1.)*(vexsim_pros_config::port_reversed[std::abs(port_)]?-1.:1.);
  return shared.frame.sensors.wheel_encoder_rpm[wheel]*sign;
}
std::int32_t Motor::tare_position() const {
  const int number=port_number(port_),wheel=wheel_for(number);
  if(wheel<0)throw std::runtime_error("PROS mechanism motor encoder is not mapped yet");
  std::lock_guard guard(shared.lock);
  const double sign=(port_<0?-1.:1.)*(vexsim_pros_config::port_reversed[number]?-1.:1.);
  shared.tare_deg[number]=shared.frame.sensors.wheel_encoder_deg[wheel]*sign;return 1;
}
std::int32_t Motor::set_brake_mode(motor_brake_mode_e_t) const {throw std::runtime_error("PROS brake mode is not supported yet");}
double Imu::get_rotation() const {check_imu(port_);std::lock_guard guard(shared.lock);return shared.frame.sensors.imu_rotation_deg;}
double Imu::get_heading() const {check_imu(port_);std::lock_guard guard(shared.lock);return shared.frame.sensors.imu_heading_deg;}
std::int32_t Controller::get_analog(controller_analog_e_t) const {
  if(id_!=E_CONTROLLER_MASTER)throw std::runtime_error("partner Controller is not mapped yet");return 0;
}
std::int32_t Controller::get_digital(controller_digital_e_t) const {
  if(id_!=E_CONTROLLER_MASTER)throw std::runtime_error("partner Controller is not mapped yet");return 0;
}
std::uint32_t millis(){std::lock_guard guard(shared.lock);return static_cast<std::uint32_t>(std::llround(shared.frame.sensors.time_s*1000));}
void delay(std::uint32_t milliseconds){
  std::unique_lock guard(shared.lock);
  shared.resume_at_s=shared.frame.sensors.time_s+std::max(1u,milliseconds)/1000.;
  shared.yielded=true;shared.cv.notify_all();
  shared.cv.wait(guard,[]{return shared.stopped||shared.frame.sensors.time_s+1e-9>=shared.resume_at_s;});
  if(shared.stopped)throw Stop{};
  shared.yielded=false;
}
}
#ifdef main
#undef main
#endif
int main(){
  // Team stdout may contain ordinary logging; keep the binary protocol separate.
  const int protocol_out=dup(STDOUT_FILENO);
  if(protocol_out<0)return 2;
  dup2(STDERR_FILENO,STDOUT_FILENO);
  std::thread worker;
  vexsim::pros_wire::Frame frame;
  while(read_exact(STDIN_FILENO,&frame,sizeof(frame))){
    if(frame.tag!=vexsim::pros_wire::magic||frame.protocol!=vexsim::pros_wire::version)return 2;
    vexsim::pros_wire::Reply reply;
    {
      std::unique_lock guard(shared.lock);
      shared.frame=frame;
      if(!worker.joinable())worker=std::thread(run_team_code);
      if(shared.yielded && shared.frame.sensors.time_s+1e-9>=shared.resume_at_s)shared.yielded=false;
      shared.cv.notify_all();
      if(!shared.yielded&&!shared.finished){
        if(!shared.cv.wait_for(guard,std::chrono::seconds(2),[]{return shared.yielded||shared.finished;})){
          std::fprintf(stderr,"PROS program did not yield with pros::delay within 2 s\n");
          reply.status=-1;
        }
      }
      if(reply.status!=-1){
        reply.status=shared.error.empty()?(shared.finished?0:1):-1;
        if(reply.status==1)fill_command(reply.command);
        else if(!shared.error.empty())std::fprintf(stderr,"PROS program failed: %s\n",shared.error.c_str());
      }
    }
    if(!write_exact(protocol_out,&reply,sizeof(reply)))break;
    if(reply.status!=1){
      if(worker.joinable()&&reply.status==0)worker.join();
      std::_Exit(reply.status==0?0:2);
    }
  }
  std::_Exit(0);
}
