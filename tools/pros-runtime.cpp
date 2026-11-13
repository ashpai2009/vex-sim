#include "vexsim/pros_wire.hpp"
#include "pros/api.hpp"
#include "pros_port_map.hpp"
#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <condition_variable>
#include <chrono>
#include <cstdarg>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <exception>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>

// A PROS project's main.h declares the competition functions extern "C"; a
// bare source file may define them as C++. Weak defaults under both linker
// names record that they ran, so the runtime calls whichever the team wrote.
namespace {
bool entry_missing=false;
}
#define VEXSIM_ENTRY(cname,cppname,c_symbol,cpp_symbol) \
  extern "C" void cname() __asm__(c_symbol) __attribute__((weak)); \
  extern "C" void cname() {entry_missing=true;} \
  void cppname() __asm__(cpp_symbol) __attribute__((weak)); \
  void cppname() {entry_missing=true;}
VEXSIM_ENTRY(vexsim_c_initialize,vexsim_cpp_initialize,"_initialize","__Z10initializev")
VEXSIM_ENTRY(vexsim_c_pre_auton,vexsim_cpp_pre_auton,"_pre_auton","__Z9pre_autonv")
VEXSIM_ENTRY(vexsim_c_autonomous,vexsim_cpp_autonomous,"_autonomous","__Z10autonomousv")
VEXSIM_ENTRY(vexsim_c_opcontrol,vexsim_cpp_opcontrol,"_opcontrol","__Z9opcontrolv")
// VEXcode names its driver function usercontrol() by convention.
VEXSIM_ENTRY(vexsim_c_usercontrol,vexsim_cpp_usercontrol,"_usercontrol","__Z11usercontrolv")
#undef VEXSIM_ENTRY
namespace {
// Returns false when the project defines the entry under neither name.
bool call_entry(void(*c_entry)(),void(*cpp_entry)()){
  entry_missing=false;c_entry();
  if(!entry_missing)return true;
  entry_missing=false;cpp_entry();
  return !entry_missing;
}
}

namespace pros::inline v5::rtos_detail {
enum class Run { Ready, Delayed, Blocked, Suspended, Finished, Deleted };
struct TaskRecord {
  std::uint32_t id{}, priority{TASK_PRIORITY_DEFAULT};
  std::string name;
  std::function<void()> body;
  bool started{};
  Run state{Run::Ready};
  double wake_s{-1};          // Delayed: when to run; Blocked: timeout, or -1 for none
  std::uint32_t notify_value{};
};
struct MutexRecord {
  bool held{};
  TaskRecord* owner{};
};
}

namespace {
using pros::rtos_detail::Run;
using pros::rtos_detail::TaskRecord;
using pros::rtos_detail::MutexRecord;
struct Shared {
  std::mutex lock;
  std::condition_variable cv;
  vexsim::pros_wire::Frame frame{};
  bool have_frame{};
  // Scheduler: tasks are never erased, so handles stay valid after removal.
  std::vector<std::unique_ptr<TaskRecord>> tasks;
  TaskRecord* running{};     // the one task allowed to execute, or none
  TaskRecord* competition{}; // initialize() then autonomous() or opcontrol()
  std::int32_t mode{-1};       // run mode fixed by the first frame
  // Buttons already reported by get_digital_new_press, per controller button.
  std::uint32_t reported_presses{};
  std::uint32_t next_id{};
  std::string error;
  std::array<std::string,8> lcd;
  // Per-port motor hardware state, shared by every Motor object on that port.
  std::array<double,22> efforts{};   // commanded, in the motor's own frame
  std::array<double,22> applied{};   // last output sent to the simulator
  std::array<double,22> tare_deg{};
  std::array<pros::motor_brake_mode_e_t,22> brake_mode{};
  std::array<pros::motor_encoder_units_e_t,22> units{};
  // A V5 motor powers on stopped, so a brake mode set in initialize() acts
  // before any command; a port commanded to zero is stopped again and acts in
  // its brake mode until it is driven. Velocity control runs its own loop.
  std::array<bool,22> motor_stopped=[]{std::array<bool,22> all;all.fill(true);return all;}();
  std::array<bool,22> velocity_mode{};
  std::array<double,22> hold_deg{},target_rpm{};
  double imu_offset_deg{},imu_calibrated_at_s{-1};
  // Rotation sensors on the profile's ideal tracking wheels: accumulated wheel
  // angle (degrees, positive rolling along the wheel's angle_deg), its rate, and the
  // team's zero, per port.
  std::array<double,22> rotation_deg{},rotation_rate{},rotation_zero{};
  std::array<std::int32_t,22> current_limit_ma=[]{std::array<std::int32_t,22> all;all.fill(2500);return all;}();
  double accel_x_g{},accel_y_g{};   // robot frame, from successive frames
  // 3-wire digital outputs (A..H at 1..8): -1 never set, else the last value.
  std::array<int,9> adi_out=[]{std::array<int,9> all;all.fill(-1);return all;}();
};
Shared& shared(){static Shared* state=new Shared;return *state;} // usable from global constructors
thread_local TaskRecord* self=nullptr;
// Ideal tracking wheels: the wheel's contact point moves with the chassis between
// two ground-truth poses, and the wheel turns by that motion along its rolling
// direction over its radius. No slip, backlash or encoder quantisation is modelled.
void advance_rotation_sensors(Shared& s,const vexsim::pros_wire::Frame& next){
  if(!s.have_frame)return;
  const auto& a=s.frame.sensors;const auto& b=next.sensors;
  const double pi=3.14159265358979323846,ha=a.heading_deg*pi/180,hb=b.heading_deg*pi/180;
  const double turn=std::remainder(hb-ha,2*pi),mid=ha+turn/2,dt=b.time_s-a.time_s;
  for(int port=1;port<=21;++port){
    const double diameter=vexsim_pros_config::rotation_diameter_m[port];
    if(diameter<=0)continue;
    const double px=vexsim_pros_config::rotation_x_m[port],py=vexsim_pros_config::rotation_y_m[port];
    const double ax=a.x_m+std::cos(ha)*px-std::sin(ha)*py,ay=a.y_m+std::sin(ha)*px+std::cos(ha)*py;
    const double bx=b.x_m+std::cos(hb)*px-std::sin(hb)*py,by=b.y_m+std::sin(hb)*px+std::cos(hb)*py;
    const double angle=mid+vexsim_pros_config::rotation_angle_deg[port]*pi/180;
    const double rolled=(bx-ax)*std::cos(angle)+(by-ay)*std::sin(angle);
    const double turned=rolled/(diameter/2)*180/pi;
    s.rotation_deg[port]+=turned;
    s.rotation_rate[port]=dt>0?turned/dt:0;
  }
  if(dt>0){
    const double ax=(b.vx_m_s-a.vx_m_s)/dt,ay=(b.vy_m_s-a.vy_m_s)/dt;
    // World to robot frame (x right, y forward) at the new heading, in g.
    s.accel_x_g=(std::cos(hb)*ax+std::sin(hb)*ay)/9.80665;
    s.accel_y_g=(-std::sin(hb)*ax+std::cos(hb)*ay)/9.80665;
  }
}

double now_s(){return shared().frame.sensors.time_s;}
int port_number(int port) {
  const int number=std::abs(port);
  if(number<1||number>21||!vexsim_pros_config::port_assignment[number][0])
    throw std::runtime_error("PROS motor port "+std::to_string(number)+" is not assigned in this robot profile");
  return number;
}
int wheel_for(int port){return vexsim_pros_config::port_wheel[port];}
// A negative port reverses a motor in team code. On a drive wheel that is the
// program compensating for a mirrored mounting, which the imported profile has
// already resolved: each wheel's drive angle is its forward rolling direction
// (docs/IMPORT_YOUR_ROBOT.md). Applying it again would spin that wheel
// backwards, so drive ports take the code's sign as the mounting. A mechanism
// profile records real wiring in `reversed`, so there the code's sign applies.
double code_sign(int port){return wheel_for(std::abs(port))>=0?1.:port<0?-1.:1.;}
std::string port_text(int number){
  return "port "+std::to_string(number)+" ("+vexsim_pros_config::port_assignment[number]+")";
}
void check_imu(int port){
  if(port!=vexsim_pros_config::imu_port)
    throw std::runtime_error("PROS IMU port "+std::to_string(port)+" does not match the robot profile");
}

// ---- Cooperative scheduler -------------------------------------------------
// Callers hold the lock. The calling task gives up the processor and returns
// only when the scheduler picks it again.
void block(std::unique_lock<std::mutex>& guard){
  auto& s=shared();TaskRecord* me=self;
  s.running=nullptr;s.cv.notify_all();
  s.cv.wait(guard,[&]{return s.running==me;});
}
TaskRecord* require_task(const char* what){
  if(!self)throw std::runtime_error(std::string(what)+" called outside a PROS task (for example from a global constructor)");
  return self;
}
void wake(TaskRecord* task){if(task->state==Run::Blocked){task->state=Run::Ready;task->wake_s=-1;}}
void wake_all_blocked(){for(auto& task:shared().tasks)wake(task.get());}
void task_entry(TaskRecord* task){
  auto& s=shared();self=task;
  {std::unique_lock guard(s.lock);s.cv.wait(guard,[&]{return s.running==task;});}
  try{task->body();}
  catch(const std::exception& error){std::lock_guard guard(s.lock);if(s.error.empty())s.error="task '"+task->name+"': "+error.what();}
  catch(...){std::lock_guard guard(s.lock);if(s.error.empty())s.error="task '"+task->name+"': unhandled exception";}
  std::lock_guard guard(s.lock);
  task->state=Run::Finished;wake_all_blocked(); // joiners and waiters re-check
  s.running=nullptr;s.cv.notify_all();
}
TaskRecord* create_task(std::function<void()> body,std::uint32_t priority,const char* name){
  auto& s=shared();
  std::lock_guard guard(s.lock);
  auto task=std::make_unique<TaskRecord>();
  task->id=s.next_id++;task->priority=std::clamp<std::uint32_t>(priority,TASK_PRIORITY_MIN,TASK_PRIORITY_MAX);
  task->name=name&&name[0]?name:"task "+std::to_string(task->id);
  task->body=std::move(body);
  s.tasks.push_back(std::move(task));
  return s.tasks.back().get();
}
bool runnable(const TaskRecord& task,double now){
  return task.state==Run::Ready||
    ((task.state==Run::Delayed||task.state==Run::Blocked)&&task.wake_s>=0&&now+1e-9>=task.wake_s);
}
// Run every task due at this frame, highest priority then oldest first, until
// all of them are waiting on time or another task. Returns false on a task
// that did not block within two seconds of wall time.
bool run_due(std::unique_lock<std::mutex>& guard){
  auto& s=shared();const double now=now_s();
  for(int slice=0;slice<100000;++slice){
    TaskRecord* next=nullptr;
    for(auto& task:s.tasks)
      if(runnable(*task,now)&&(!next||task->priority>next->priority))next=task.get();
    if(!next)return true;
    next->state=Run::Ready;
    s.running=next;
    if(!next->started){next->started=true;std::thread(task_entry,next).detach();}
    s.cv.notify_all();
    if(!s.cv.wait_for(guard,std::chrono::seconds(2),[&]{return s.running==nullptr;})){
      std::fprintf(stderr,"PROS task '%s' did not block (delay, mutex or wait) within 2 s\n",next->name.c_str());
      return false;
    }
    if(!s.error.empty())return true;
  }
  if(s.error.empty())s.error="PROS tasks kept waking each other without letting time advance";
  return true;
}
void delay_until_s(double resume_s){
  auto& s=shared();std::unique_lock guard(s.lock);
  TaskRecord* me=require_task("pros::delay");
  me->state=Run::Delayed;me->wake_s=resume_s;
  block(guard);
}

// ---- Motors ----------------------------------------------------------------
// Provisional, not measured from a V5 motor: hold gives full voltage at this
// many motor-shaft degrees of error plus damping in fractions of free speed;
// the velocity loop adds this gain on speed error; current scales the simulated
// motor law to the V5's 2.5 A limit. All run once per 10 ms control tick.
constexpr double hold_full_scale_deg=30,hold_damping=.5,velocity_gain=2,stall_current_ma=2500;
constexpr double ambient_temperature_c=25; // No thermal model: motors never heat or derate.
constexpr std::int32_t wheel_coast=1,wheel_brake=2; // vexsim_auton_command::wheel_stop
struct Sample { double deg, rpm; };
// The motor's own encoder frame: positive effort turns it positive. Callers
// hold the lock.
Sample motor_sample(int number){
  // Global constructors run before the first frame. Every run starts at time 0
  // with encoders tared and the IMU at zero, which is what that frame reports.
  if(!shared().have_frame)return {0,0};
  const auto& sensors=shared().frame.sensors;
  for(unsigned i=0;i<std::min(sensors.motor_count,unsigned(VEXSIM_AUTON_MAX_MOTORS));++i){
    const auto& motor=sensors.motors[i];
    if(motor.port!=number)continue;
    if(!motor.mapped)
      throw std::runtime_error("PROS motor encoder on "+port_text(number)+
                               " is not mapped: the robot profile does not say what that motor turns");
    const double sign=vexsim_pros_config::port_reversed[number]?-1.:1.;
    return {motor.encoder_deg*sign,motor.encoder_rpm*sign};
  }
  throw std::runtime_error("simulator sent no encoder for "+port_text(number));
}
double free_rpm(int number){return vexsim_pros_config::port_rpm[number];}
double unit_scale(int number){ // encoder units per degree
  switch(shared().units[number]){
    case pros::E_MOTOR_ENCODER_ROTATIONS:return 1./360;
    case pros::E_MOTOR_ENCODER_COUNTS:return (free_rpm(number)==100?1800.:free_rpm(number)==200?900.:300.)/360;
    default:return 1;
  }
}
// Enter, or re-validate, a port's stopped state. Callers hold the lock.
// Mechanism motors already brake through back-EMF at zero volts in the
// simulator, so coast and brake behave alike there; hold runs the loop below.
void apply_stop(int number,bool entering){
  auto& s=shared();
  if(s.brake_mode[number]==pros::E_MOTOR_BRAKE_HOLD&&entering)s.hold_deg[number]=motor_sample(number).deg;
}
void set_motor(int port,double effort){
  const int number=port_number(port);
  auto& s=shared();std::lock_guard guard(s.lock);
  s.efforts[number]=std::clamp(effort*code_sign(port),-1.,1.);
  s.velocity_mode[number]=false;
  const bool was_stopped=s.motor_stopped[number];
  s.motor_stopped[number]=effort==0;
  if(s.motor_stopped[number])apply_stop(number,!was_stopped);
}
// Per-port output for this control tick, closing hold and velocity loops on
// the simulated encoder. Callers hold the lock.
double port_output(int number){
  auto& s=shared();
  if(s.velocity_mode[number]){
    const double target=s.target_rpm[number]/free_rpm(number);
    return std::clamp(target+velocity_gain*(target-motor_sample(number).rpm/free_rpm(number)),-1.,1.);
  }
  if(!s.motor_stopped[number]||s.brake_mode[number]!=pros::E_MOTOR_BRAKE_HOLD)return s.efforts[number];
  const auto sample=motor_sample(number);
  return std::clamp((s.hold_deg[number]-sample.deg)/hold_full_scale_deg-hold_damping*sample.rpm/free_rpm(number),-1.,1.);
}

// ---- Process protocol ------------------------------------------------------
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
void fill_command(vexsim_auton_command& command){
  auto& s=shared();
  command.wheel_override_count=s.frame.sensors.wheel_count;
  std::array<int,VEXSIM_AUTON_MAX_WHEELS> wheel_count{};
  std::array<int,5> built_count{};
  std::array<int,VEXSIM_AUTON_MAX_ACTIONS> action_count{};
  for(unsigned i=0;i<command.wheel_override_count;++i)command.wheel_stop[i]=wheel_coast;
  for(int port=1;port<=21;++port){
    const char* assignment=vexsim_pros_config::port_assignment[port];
    if(!assignment[0])continue;
    const int wheel=wheel_for(port);
    const double effort=port_output(port);
    s.applied[port]=effort;
    if(wheel>=0&&static_cast<unsigned>(wheel)<command.wheel_override_count){
      command.wheel_effort[wheel]+=effort;++wheel_count[wheel];
      // Any motor on a shared wheel that is braking shorts its windings.
      if(s.motor_stopped[port]&&s.brake_mode[port]!=pros::E_MOTOR_BRAKE_COAST)
        command.wheel_stop[wheel]=wheel_brake;
      continue;
    }
    // A wheel's reversal is applied by the simulator; a mechanism's is applied
    // here, so a reversed lift motor helps its partner instead of cancelling it.
    const double output=effort*(vexsim_pros_config::port_reversed[port]?-1.:1.);
    const std::string name=assignment;
    auto built=[&](double& value,int index){value+=output;++built_count[index];};
    const bool builtin=vexsim_pros_config::port_builtin[port];
    if(builtin&&name=="lift")built(command.lift,0);
    else if(builtin&&name=="claw")built(command.claw,1);
    else if(builtin&&name=="intake")built(command.intake,2);
    else if(builtin&&name=="gripper")built(command.gripper,3);
    else if(builtin&&name=="toggle_roller")built(command.toggle_roller,4);
    else {
      unsigned index=0;
      for(;index<command.action_count;++index)
        if(name==command.actions[index].name)break;
      if(index==command.action_count){
        if(command.action_count>=VEXSIM_AUTON_MAX_ACTIONS)throw std::runtime_error("too many PROS mechanism outputs");
        std::strncpy(command.actions[index].name,assignment,VEXSIM_AUTON_NAME_BYTES-1);
        ++command.action_count;
      }
      command.actions[index].value+=output;++action_count[index];
    }
  }
  for(int index=1;index<=8;++index){
    const char* piston=vexsim_pros_config::adi_assignment[index];
    if(!piston[0]||s.adi_out[index]<0)continue;
    if(command.action_count>=VEXSIM_AUTON_MAX_ACTIONS)throw std::runtime_error("too many PROS mechanism outputs");
    auto& action=command.actions[command.action_count++];
    std::strncpy(action.name,piston,VEXSIM_AUTON_NAME_BYTES-1);
    action.value=s.adi_out[index]?1.:-1.;
    action_count[command.action_count-1]=1;
  }
  for(unsigned i=0;i<command.wheel_override_count;++i)
    if(wheel_count[i])command.wheel_effort[i]/=wheel_count[i];
  double* built[]{&command.lift,&command.claw,&command.intake,&command.gripper,&command.toggle_roller};
  for(int i=0;i<5;++i)if(built_count[i])*built[i]/=built_count[i];
  // Motors sharing a mechanism share its load: the simulator already counts
  // them, so it takes their mean command, not the sum.
  for(unsigned i=0;i<command.action_count;++i)
    command.actions[i].value=std::clamp(command.actions[i].value/std::max(1,action_count[i]),-1.,1.);
}
void print_lcd(){
  auto& s=shared();bool any=false;
  for(const auto& line:s.lcd)any=any||!line.empty();
  if(!any)return;
  std::fprintf(stderr,"Last Brain screen (pros::lcd):\n");
  for(size_t i=0;i<s.lcd.size();++i)if(!s.lcd[i].empty())std::fprintf(stderr,"  %zu: %s\n",i,s.lcd[i].c_str());
}
[[noreturn]] void unavailable(const std::string& device){
  throw std::runtime_error(device+" is not simulated yet; the simulator will not invent its reading");
}
}

namespace pros {
inline namespace v5 {
Motor::Motor(std::int8_t port,MotorGears gears,MotorEncoderUnits units):port_(port){
  const int number=port_number(port);
  if(gears!=MotorGears::invalid&&vexsim_pros_config::port_rpm[number]!=static_cast<int>(gears))
    throw std::runtime_error("PROS motor cartridge on "+port_text(number)+" is "+std::to_string(static_cast<int>(gears))+
                             " rpm in code but "+std::to_string(vexsim_pros_config::port_rpm[number])+" rpm in the robot profile");
  if(units!=MotorEncoderUnits::invalid)set_encoder_units(units);
}
std::int32_t Motor::move(std::int32_t power) const {set_motor(port_,double(std::clamp(power,-127,127))/127.);return 1;}
std::int32_t Motor::move_voltage(std::int32_t millivolts) const {set_motor(port_,double(std::clamp(millivolts,-12000,12000))/12000.);return 1;}
std::int32_t Motor::move_velocity(std::int32_t rpm) const {
  if(rpm==0)return brake();
  const int number=port_number(port_);
  auto& s=shared();std::lock_guard guard(s.lock);
  motor_sample(number); // velocity control needs this motor's encoder
  s.velocity_mode[number]=true;s.motor_stopped[number]=false;
  s.target_rpm[number]=std::clamp<double>(rpm*code_sign(port_),-free_rpm(number),free_rpm(number));
  return 1;
}
std::int32_t Motor::brake() const {set_motor(port_,0);return 1;}
double Motor::get_position() const {
  const int number=port_number(port_);
  auto& s=shared();std::lock_guard guard(s.lock);
  return (motor_sample(number).deg*code_sign(port_)-s.tare_deg[number])*unit_scale(number);
}
double Motor::get_actual_velocity() const {
  const int number=port_number(port_);
  std::lock_guard guard(shared().lock);
  return motor_sample(number).rpm*code_sign(port_);
}
std::int32_t Motor::get_voltage() const {
  const int number=port_number(port_);std::lock_guard guard(shared().lock);
  return static_cast<std::int32_t>(std::lround(shared().applied[number]*code_sign(port_)*12000));
}
std::int32_t Motor::get_current_draw() const {
  const int number=port_number(port_);
  auto& s=shared();std::lock_guard guard(s.lock);
  if(!s.motor_stopped[number]||s.brake_mode[number]!=E_MOTOR_BRAKE_COAST||s.applied[number]!=0){
    const double load=s.applied[number]-motor_sample(number).rpm/free_rpm(number);
    return static_cast<std::int32_t>(std::lround(stall_current_ma*std::min(1.,std::abs(load))));
  }
  return 0; // coasting with open windings draws nothing
}
double Motor::get_temperature() const {port_number(port_);return ambient_temperature_c;}
std::int32_t Motor::tare_position() const {
  const int number=port_number(port_);
  auto& s=shared();std::lock_guard guard(s.lock);
  s.tare_deg[number]=motor_sample(number).deg*code_sign(port_);return 1;
}
std::int32_t Motor::set_zero_position(double position) const {
  const int number=port_number(port_);
  auto& s=shared();std::lock_guard guard(s.lock);
  s.tare_deg[number]=position/unit_scale(number);return 1;
}
std::int32_t Motor::set_brake_mode(motor_brake_mode_e_t mode) const {
  const int number=port_number(port_);
  if(mode!=E_MOTOR_BRAKE_COAST&&mode!=E_MOTOR_BRAKE_BRAKE&&mode!=E_MOTOR_BRAKE_HOLD)
    throw std::runtime_error("invalid PROS brake mode on "+port_text(number));
  auto& s=shared();std::lock_guard guard(s.lock);
  const bool entering=mode!=s.brake_mode[number];
  s.brake_mode[number]=mode;
  if(s.motor_stopped[number])apply_stop(number,entering);
  return 1;
}
motor_brake_mode_e_t Motor::get_brake_mode() const {
  const int number=port_number(port_);std::lock_guard guard(shared().lock);return shared().brake_mode[number];
}
std::int32_t Motor::set_encoder_units(motor_encoder_units_e_t units) const {
  const int number=port_number(port_);
  if(units!=E_MOTOR_ENCODER_DEGREES&&units!=E_MOTOR_ENCODER_ROTATIONS&&units!=E_MOTOR_ENCODER_COUNTS)
    throw std::runtime_error("invalid PROS encoder units on "+port_text(number));
  std::lock_guard guard(shared().lock);shared().units[number]=units;return 1;
}
motor_encoder_units_e_t Motor::get_encoder_units() const {
  const int number=port_number(port_);std::lock_guard guard(shared().lock);return shared().units[number];
}
std::int32_t Motor::set_gearing(MotorGears gears) const {
  const int number=port_number(port_);
  if(static_cast<int>(gears)!=vexsim_pros_config::port_rpm[number])
    throw std::runtime_error("PROS set_gearing on "+port_text(number)+" disagrees with the robot profile cartridge");
  return 1;
}
MotorGears Motor::get_gearing() const {return static_cast<MotorGears>(vexsim_pros_config::port_rpm[port_number(port_)]);}

// The IMU is zeroed by calibration, like a real one, and reads PROS_ERR_F
// while calibrating for the profile's calibration time.
std::int32_t Imu::reset(bool blocking) const {
  check_imu(port_);
  {
    auto& s=shared();std::lock_guard guard(s.lock);
    s.imu_calibrated_at_s=now_s()+vexsim_pros_config::imu_calibrate_s;
    s.imu_offset_deg=-s.frame.sensors.imu_rotation_deg;
  }
  if(blocking)while(is_calibrating())pros::delay(10);
  return 1;
}
bool Imu::is_calibrating() const {
  check_imu(port_);std::lock_guard guard(shared().lock);return now_s()+1e-9<shared().imu_calibrated_at_s;
}
double Imu::get_rotation() const {
  check_imu(port_);auto& s=shared();std::lock_guard guard(s.lock);
  if(now_s()+1e-9<s.imu_calibrated_at_s){errno=EAGAIN;return PROS_ERR_F;}
  return s.frame.sensors.imu_rotation_deg+s.imu_offset_deg;
}
double Imu::get_heading() const {
  const double rotation=get_rotation();
  if(std::isinf(rotation))return rotation;
  return std::fmod(std::fmod(rotation,360.)+360.,360.);
}
std::int32_t Imu::set_rotation(double rotation) const {
  check_imu(port_);auto& s=shared();std::lock_guard guard(s.lock);
  s.imu_offset_deg=rotation-s.frame.sensors.imu_rotation_deg;return 1;
}
std::int32_t Imu::set_heading(double heading) const {
  check_imu(port_);auto& s=shared();std::lock_guard guard(s.lock);
  const double current=std::fmod(std::fmod(s.frame.sensors.imu_rotation_deg+s.imu_offset_deg,360.)+360.,360.);
  s.imu_offset_deg+=heading-current;return 1;
}

std::int32_t Distance::get_distance() const {unavailable("Distance sensor on port "+std::to_string(port_));}
std::int32_t Distance::get_confidence() const {unavailable("Distance sensor on port "+std::to_string(port_));}
std::int32_t Distance::get_object_size() const {unavailable("Distance sensor on port "+std::to_string(port_));}
double Distance::get_object_velocity() const {unavailable("Distance sensor on port "+std::to_string(port_));}
// A Rotation sensor reads only where the profile's sensors.rotation puts an ideal
// tracking wheel on its port (centidegrees, as PROS returns). A negative port or the
// reversed flag flips the sign, as on a V5.
namespace {
int rotation_port(std::int8_t port){
  const int number=std::abs(port);
  if(number<1||number>21||vexsim_pros_config::rotation_diameter_m[number]<=0)
    unavailable("Rotation sensor on port "+std::to_string(number)+" (not a sensors.rotation tracking wheel in this profile)");
  return number;
}
double rotation_sign(std::int8_t port,bool reversed){return (port<0)!=reversed?-1.:1.;}
}
std::int32_t Rotation::reset() const {return reset_position();}
std::int32_t Rotation::reset_position() const {
  const int n=rotation_port(port_);auto& s=shared();std::lock_guard guard(s.lock);s.rotation_zero[n]=s.rotation_deg[n];return 1;
}
std::int32_t Rotation::set_position(std::int32_t position) const {
  const int n=rotation_port(port_);auto& s=shared();std::lock_guard guard(s.lock);
  s.rotation_zero[n]=s.rotation_deg[n]-rotation_sign(port_,reversed_)*position/100.;return 1;
}
std::int32_t Rotation::get_position() const {
  const int n=rotation_port(port_);auto& s=shared();std::lock_guard guard(s.lock);
  return static_cast<std::int32_t>(std::lround(rotation_sign(port_,reversed_)*(s.rotation_deg[n]-s.rotation_zero[n])*100));
}
std::int32_t Rotation::get_angle() const {
  const int n=rotation_port(port_);auto& s=shared();std::lock_guard guard(s.lock);
  const double deg=rotation_sign(port_,reversed_)*s.rotation_deg[n];
  return static_cast<std::int32_t>(std::lround(std::fmod(std::fmod(deg,360.)+360.,360.)*100))%36000;
}
std::int32_t Rotation::get_velocity() const {
  const int n=rotation_port(port_);auto& s=shared();std::lock_guard guard(s.lock);
  return static_cast<std::int32_t>(std::lround(rotation_sign(port_,reversed_)*s.rotation_rate[n]*100));
}
imu_accel_s Imu::get_accel() const {
  check_imu(port_);auto& s=shared();std::lock_guard guard(s.lock);return {s.accel_x_g,s.accel_y_g,1.0};
}
std::int32_t Motor::set_current_limit(std::int32_t milliamps) const {
  const int number=port_number(port_);
  if(milliamps<2500)throw std::runtime_error("PROS set_current_limit("+std::to_string(milliamps)+" mA) on "+port_text(number)+
                                             ": current limits below 2.5 A are not modelled by the simulator");
  std::lock_guard guard(shared().lock);shared().current_limit_ma[number]=milliamps;return 1;
}
std::int32_t Motor::get_current_limit() const {
  const int number=port_number(port_);std::lock_guard guard(shared().lock);return shared().current_limit_ma[number];
}
std::int32_t Motor::is_over_current() const {return get_current_draw()>=get_current_limit();}
std::int32_t pros::adi::Encoder::get_value() const {unavailable("ADI encoder on port "+std::to_string(port_));}
std::int32_t pros::adi::Encoder::reset() const {unavailable("ADI encoder on port "+std::to_string(port_));}
std::int32_t AIVision::get_object_count() const {unavailable("AI Vision sensor on port "+std::to_string(port_));}
namespace adi {
namespace {
// PROS takes a 3-wire port as 1..8 or as the letter 'A'..'H' (either case).
int adi_index(std::uint8_t port){
  if(port>='a'&&port<='h')return port-'a'+1;
  if(port>='A'&&port<='H')return port-'A'+1;
  return port>=1&&port<=8?port:0;
}
std::string adi_name(std::uint8_t port){
  const int index=adi_index(port);
  return index?std::string(1,char('A'+index-1)):std::to_string(port);
}
}
// A solenoid on a port that a profile piston claims (bodies[].adi_port) drives that
// piston: set_value(true) extends it towards its maximum. A V5 solenoid holds its
// last state, so the value is resent every tick until it changes.
DigitalOut::DigitalOut(std::uint8_t port,bool init):smart_port_(0),port_(port){
  const int index=adi_index(port);
  if(index&&vexsim_pros_config::adi_assignment[index][0])shared().adi_out[index]=init?1:0;
}
DigitalOut::DigitalOut(ext_adi_port_pair_t pair,bool):smart_port_(pair.first),port_(pair.second){}
std::int32_t DigitalOut::set_value(std::int32_t value) const {
  const int index=smart_port_?0:adi_index(port_);
  if(!index||!vexsim_pros_config::adi_assignment[index][0])
    unavailable("ADI digital output on port "+adi_name(port_)+(smart_port_?" of a 3-wire expander":"")+
                ": no piston in the profile states this adi_port");
  shared().adi_out[index]=value?1:0;
  return 1;
}
std::int32_t DigitalIn::get_value() const {unavailable("ADI digital input on port "+std::to_string(port_));}
std::int32_t DigitalIn::get_new_press() const {unavailable("ADI digital input on port "+std::to_string(port_));}
}

// Autonomous runs with the controller disabled, as under competition control:
// the master reads as connected but neutral. In driver control the master is
// the simulator's controller input (V5 Controller, gamepad or keyboard), and a
// disconnected one reads neutral, as on a V5 Brain. No partner controller is
// simulated: it reports not connected and reads neutral.
namespace {
int controller_bit(controller_digital_e_t button){
  switch(button){ // vexsim_controller_input bit order
    case E_CONTROLLER_DIGITAL_L1:return 0;   case E_CONTROLLER_DIGITAL_L2:return 1;
    case E_CONTROLLER_DIGITAL_R1:return 2;   case E_CONTROLLER_DIGITAL_R2:return 3;
    case E_CONTROLLER_DIGITAL_Y:return 4;    case E_CONTROLLER_DIGITAL_B:return 5;
    case E_CONTROLLER_DIGITAL_X:return 6;    case E_CONTROLLER_DIGITAL_A:return 7;
    case E_CONTROLLER_DIGITAL_UP:return 8;   case E_CONTROLLER_DIGITAL_DOWN:return 9;
    case E_CONTROLLER_DIGITAL_LEFT:return 10;case E_CONTROLLER_DIGITAL_RIGHT:return 11;
  }
  throw std::runtime_error("invalid PROS controller button "+std::to_string(static_cast<int>(button)));
}
// The live master controller, or nullptr when it reads neutral. Callers hold the lock.
const vexsim_controller_input* live_master(controller_id_e_t id){
  if(id!=E_CONTROLLER_MASTER&&id!=E_CONTROLLER_PARTNER)throw std::runtime_error("invalid PROS controller id");
  const auto& frame=shared().frame;
  if(id!=E_CONTROLLER_MASTER||frame.mode!=VEXSIM_RUN_DRIVER||!frame.controller.connected)return nullptr;
  return &frame.controller;
}
}
std::int32_t Controller::is_connected() const {
  std::lock_guard guard(shared().lock);
  if(id_==E_CONTROLLER_PARTNER)return 0;
  if(id_!=E_CONTROLLER_MASTER)throw std::runtime_error("invalid PROS controller id");
  return shared().frame.mode!=VEXSIM_RUN_DRIVER||shared().frame.controller.connected?1:0;
}
std::int32_t Controller::get_analog(controller_analog_e_t axis) const {
  if(axis<E_CONTROLLER_ANALOG_LEFT_X||axis>E_CONTROLLER_ANALOG_RIGHT_Y)
    throw std::runtime_error("invalid PROS controller axis "+std::to_string(static_cast<int>(axis)));
  std::lock_guard guard(shared().lock);
  const auto* live=live_master(id_);
  return live?std::clamp(live->analog[axis],-127,127):0;
}
std::int32_t Controller::get_digital(controller_digital_e_t button) const {
  const int bit=controller_bit(button);
  std::lock_guard guard(shared().lock);
  const auto* live=live_master(id_);
  return live&&(live->buttons>>bit&1u)?1:0;
}
// True once per press: when the button is down and was not already reported
// down since it was last released (PROS semantics, tracked per button).
std::int32_t Controller::get_digital_new_press(controller_digital_e_t button) const {
  const int bit=controller_bit(button);
  auto& s=shared();std::lock_guard guard(s.lock);
  const auto* live=live_master(id_);
  const bool down=live&&(live->buttons>>bit&1u);
  if(id_!=E_CONTROLLER_MASTER)return 0;
  if(!down){s.reported_presses&=~(1u<<bit);return 0;}
  if(s.reported_presses>>bit&1u)return 0;
  s.reported_presses|=1u<<bit;return 1;
}
std::int32_t Controller::rumble(const char*) const {return 1;}

std::uint32_t millis(){std::lock_guard guard(shared().lock);return static_cast<std::uint32_t>(std::llround(now_s()*1000));}
std::uint64_t micros(){std::lock_guard guard(shared().lock);return static_cast<std::uint64_t>(std::llround(now_s()*1e6));}
void delay(std::uint32_t milliseconds){
  double resume;{std::lock_guard guard(shared().lock);resume=now_s()+std::max(1u,milliseconds)/1000.;}
  delay_until_s(resume);
}

Task::Task(task_fn_t function,void* parameters,std::uint32_t prio,std::uint16_t,const char* name)
  :task_(create_task([function,parameters]{function(parameters);},prio,name)){}
Task::Task(std::function<void()> body,std::uint32_t prio,const char* name,std::uint16_t)
  :task_(create_task(std::move(body),prio,name)){}
Task Task::current(){return Task(require_task("pros::Task::current"));}
void Task::remove(){
  auto& s=shared();std::unique_lock guard(s.lock);
  if(!task_||task_->state==Run::Finished||task_->state==Run::Deleted)return;
  // Like FreeRTOS, a removed task simply never runs again: no unwinding, and a
  // mutex it holds stays held.
  task_->state=Run::Deleted;wake_all_blocked();
  if(task_==self){s.running=nullptr;s.cv.notify_all();s.cv.wait(guard,[]{return false;});}
}
std::uint32_t Task::get_priority() const {std::lock_guard guard(shared().lock);return task_->priority;}
void Task::set_priority(std::uint32_t prio) const {
  std::lock_guard guard(shared().lock);task_->priority=std::clamp<std::uint32_t>(prio,TASK_PRIORITY_MIN,TASK_PRIORITY_MAX);
}
task_state_e_t Task::get_state() const {
  std::lock_guard guard(shared().lock);
  if(!task_)return E_TASK_STATE_INVALID;
  if(task_==self)return E_TASK_STATE_RUNNING;
  switch(task_->state){
    case Run::Ready:return E_TASK_STATE_READY;
    case Run::Delayed:case Run::Blocked:return E_TASK_STATE_BLOCKED;
    case Run::Suspended:return E_TASK_STATE_SUSPENDED;
    default:return E_TASK_STATE_DELETED; // PROS deletes a task whose function returns
  }
}
void Task::suspend() const {
  auto& s=shared();std::unique_lock guard(s.lock);
  if(task_->state==Run::Finished||task_->state==Run::Deleted)return;
  task_->state=Run::Suspended;
  if(task_==self)block(guard);
}
void Task::resume() const {
  std::lock_guard guard(shared().lock);
  if(task_->state==Run::Suspended)task_->state=Run::Ready;
}
const char* Task::get_name() const {std::lock_guard guard(shared().lock);return task_->name.c_str();}
std::uint32_t Task::notify() const {return notify_ext(0,E_NOTIFY_ACTION_INCR,nullptr);}
std::uint32_t Task::notify_ext(std::uint32_t value,notify_action_e_t action,std::uint32_t* prev_value) const {
  std::lock_guard guard(shared().lock);
  if(prev_value)*prev_value=task_->notify_value;
  switch(action){
    case E_NOTIFY_ACTION_BITS:task_->notify_value|=value;break;
    case E_NOTIFY_ACTION_INCR:++task_->notify_value;break;
    case E_NOTIFY_ACTION_OWRITE:task_->notify_value=value;break;
    case E_NOTIFY_ACTION_NO_OWRITE:if(!task_->notify_value)task_->notify_value=value;break;
    default:break;
  }
  wake(task_);return 1;
}
bool Task::notify_clear() const {
  std::lock_guard guard(shared().lock);const bool had=task_->notify_value!=0;task_->notify_value=0;return had;
}
std::uint32_t Task::notify_take(bool clear_on_exit,std::uint32_t timeout){
  auto& s=shared();std::unique_lock guard(s.lock);
  TaskRecord* me=require_task("pros::Task::notify_take");
  const double deadline=timeout==TIMEOUT_MAX?-1:now_s()+timeout/1000.;
  while(!me->notify_value&&timeout!=0){
    if(deadline>=0&&now_s()+1e-9>=deadline)break;
    me->state=Run::Blocked;me->wake_s=deadline;block(guard);
  }
  const std::uint32_t value=me->notify_value;
  if(value)me->notify_value=clear_on_exit?0:value-1;
  return value;
}
void Task::join(){
  auto& s=shared();std::unique_lock guard(s.lock);
  TaskRecord* me=require_task("pros::Task::join");
  if(task_==me)throw std::runtime_error("task '"+me->name+"' tried to join itself");
  while(task_->state!=Run::Finished&&task_->state!=Run::Deleted){me->state=Run::Blocked;me->wake_s=-1;block(guard);}
}
void Task::delay_until(std::uint32_t* prev_time,std::uint32_t delta){
  *prev_time+=delta;
  if(*prev_time>millis())delay_until_s(*prev_time/1000.);
}
std::uint32_t Task::get_count(){
  std::lock_guard guard(shared().lock);
  return static_cast<std::uint32_t>(std::count_if(shared().tasks.begin(),shared().tasks.end(),
    [](const auto& task){return task->state!=Run::Finished&&task->state!=Run::Deleted;}));
}

Mutex::Mutex():mutex_(std::make_shared<rtos_detail::MutexRecord>()){}
bool Mutex::take(){return take(TIMEOUT_MAX);}
bool Mutex::take(std::uint32_t timeout){
  auto& s=shared();std::unique_lock guard(s.lock);
  TaskRecord* me=self;
  if(mutex_->held&&mutex_->owner==me)
    throw std::runtime_error((me?"task '"+me->name+"'":std::string("global code"))+
                             " took a pros::Mutex it already holds; this deadlocks on a V5 Brain");
  const double deadline=timeout==TIMEOUT_MAX?-1:now_s()+timeout/1000.;
  while(mutex_->held){
    if(timeout==0||(deadline>=0&&now_s()+1e-9>=deadline))return false;
    require_task("blocking pros::Mutex::take");
    me->state=Run::Blocked;me->wake_s=deadline;block(guard);
  }
  mutex_->held=true;mutex_->owner=me;
  return true;
}
bool Mutex::give(){
  auto& s=shared();std::lock_guard guard(s.lock);
  if(!mutex_->held||mutex_->owner!=self)return false;
  mutex_->held=false;mutex_->owner=nullptr;
  wake_all_blocked(); // waiters re-check in priority order
  return true;
}

namespace lcd {
bool initialize(){return true;}
bool is_initialized(){return true;}
bool shutdown(){return true;}
bool print(std::int16_t line,const char* format,...){
  if(line<0||line>=8)return false;
  char text[128];va_list args;va_start(args,format);std::vsnprintf(text,sizeof text,format,args);va_end(args);
  std::lock_guard guard(shared().lock);shared().lcd[line]=text;return true;
}
bool set_text(std::int16_t line,std::string text){
  if(line<0||line>=8)return false;
  std::lock_guard guard(shared().lock);shared().lcd[line]=std::move(text);return true;
}
bool clear(){std::lock_guard guard(shared().lock);shared().lcd={};return true;}
bool clear_line(std::int16_t line){return set_text(line,"");}
}
namespace competition {
// PROS status bits: disabled 1, autonomous 2, connected 4 (field control 8 is never set).
std::uint8_t get_status(){
  std::lock_guard guard(shared().lock);
  return static_cast<std::uint8_t>(4|(shared().frame.mode==VEXSIM_RUN_DRIVER?0:2));
}
std::uint8_t is_autonomous(){return get_status()&2?1:0;}
std::uint8_t is_connected(){return 1;}
std::uint8_t is_disabled(){return 0;}
std::uint8_t is_field_control(){return 0;}
std::uint8_t is_competition_switch(){return 1;}
}
namespace c {
std::int32_t controller_rumble(controller_id_e_t id,const char* pattern){return Controller(id).rumble(pattern);}
}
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
  auto& s=shared();
  vexsim::pros_wire::Frame frame;
  while(read_exact(STDIN_FILENO,&frame,sizeof(frame))){
    if(frame.tag!=vexsim::pros_wire::magic||frame.protocol!=vexsim::pros_wire::version){
      std::fprintf(stderr,"team program and simulator disagree on the protocol; rebuild the program\n");return 2;
    }
    if(!s.competition){
      // Competition lifecycle without a field controller: initialize(), then
      // the selected period. competition_initialize() runs only while a field
      // controller holds the robot disabled, which a practice run never does.
      s.mode=frame.mode;
      const bool driver=frame.mode==VEXSIM_RUN_DRIVER;
      s.competition=create_task([driver]{
        call_entry(vexsim_c_initialize,vexsim_cpp_initialize);
        // VEXcode projects initialize sensors and odometry here before either
        // competition period. PROS projects normally have no such entry.
        call_entry(vexsim_c_pre_auton,vexsim_cpp_pre_auton);
        if(!driver){
          if(!call_entry(vexsim_c_autonomous,vexsim_cpp_autonomous))
            throw std::runtime_error("project has no autonomous() entry point");
        }else if(!call_entry(vexsim_c_opcontrol,vexsim_cpp_opcontrol)&&
                 !call_entry(vexsim_c_usercontrol,vexsim_cpp_usercontrol))
          throw std::runtime_error("project has no opcontrol() (PROS) or usercontrol() (VEXcode) entry point");
      },TASK_PRIORITY_DEFAULT,driver?"competition (initialize, opcontrol)":"competition (initialize, autonomous)");
    }else if(frame.mode!=s.mode){
      std::fprintf(stderr,"run mode changed mid-run; start the program again\n");return 2;
    }
    vexsim::pros_wire::Reply reply;
    {
      std::unique_lock guard(s.lock);
      advance_rotation_sensors(s,frame);
      s.frame=frame;s.have_frame=true;
      if(!run_due(guard))reply.status=-1;
      else if(!s.error.empty()){
        std::fprintf(stderr,"PROS program failed: %s\n",s.error.c_str());reply.status=-1;
      } else if(s.competition->state==Run::Finished){
        reply.status=0;
      } else {
        try{fill_command(reply.command);reply.status=1;}
        catch(const std::exception& error){std::fprintf(stderr,"PROS program failed: %s\n",error.what());reply.status=-1;}
      }
      if(reply.status!=1)print_lcd();
    }
    if(!write_exact(protocol_out,&reply,sizeof(reply)))break;
    if(reply.status!=1)std::_Exit(reply.status==0?0:2);
  }
  std::_Exit(0);
}
