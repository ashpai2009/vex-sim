#pragma once
// Host subset of PROS 4 for simulation builds, never for upload to a V5 Brain.
// Names follow the real SDK so team source compiles unchanged. A call the
// simulator cannot back with simulated state compiles but throws a runtime
// error naming the device, rather than returning an invented reading.
#include <cmath>
#include <concepts>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <stdexcept>
#include <limits>
#include <memory>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#define PROS_ERR (INT32_MAX)
#define PROS_ERR_F (INFINITY)
#define TIMEOUT_MAX ((std::uint32_t)0xffffffffUL)
#define TASK_PRIORITY_MAX 16
#define TASK_PRIORITY_MIN 1
#define TASK_PRIORITY_DEFAULT 8
#define TASK_STACK_DEPTH_DEFAULT 0x2000
#define TASK_STACK_DEPTH_MIN 0x200
#define TASK_NAME_MAX_LEN 32

namespace pros {
inline namespace v5 {
enum controller_id_e_t { E_CONTROLLER_MASTER=0, E_CONTROLLER_PARTNER=1 };
enum controller_analog_e_t { E_CONTROLLER_ANALOG_LEFT_X=0, E_CONTROLLER_ANALOG_LEFT_Y,
  E_CONTROLLER_ANALOG_RIGHT_X, E_CONTROLLER_ANALOG_RIGHT_Y };
enum controller_digital_e_t { E_CONTROLLER_DIGITAL_L1=6, E_CONTROLLER_DIGITAL_L2,
  E_CONTROLLER_DIGITAL_R1, E_CONTROLLER_DIGITAL_R2, E_CONTROLLER_DIGITAL_UP,
  E_CONTROLLER_DIGITAL_DOWN, E_CONTROLLER_DIGITAL_LEFT, E_CONTROLLER_DIGITAL_RIGHT,
  E_CONTROLLER_DIGITAL_X, E_CONTROLLER_DIGITAL_B, E_CONTROLLER_DIGITAL_Y,
  E_CONTROLLER_DIGITAL_A };
enum class MotorGears { red=100, rpm_100=100, green=200, rpm_200=200, blue=600, rpm_600=600, invalid=INT32_MAX };
using MotorGearset=MotorGears; // PROS 4 spells it both ways
using MotorGear=MotorGears;
using MotorCart=MotorGears;
using MotorCartridge=MotorGears;
// PROS 3 cartridge names, still accepted by PROS 4.
typedef enum motor_gearset_e { E_MOTOR_GEARSET_36=0, E_MOTOR_GEAR_RED=0, E_MOTOR_GEAR_100=0,
  E_MOTOR_GEARSET_18=1, E_MOTOR_GEAR_GREEN=1, E_MOTOR_GEAR_200=1,
  E_MOTOR_GEARSET_06=2, E_MOTOR_GEAR_BLUE=2, E_MOTOR_GEAR_600=2,
  E_MOTOR_GEARSET_INVALID=INT32_MAX } motor_gearset_e_t;
inline MotorGears to_gears(motor_gearset_e_t gearset) {
  return gearset==E_MOTOR_GEARSET_36?MotorGears::red:gearset==E_MOTOR_GEARSET_18?MotorGears::green:
         gearset==E_MOTOR_GEARSET_06?MotorGears::blue:MotorGears::invalid;
}
typedef enum motor_brake_mode_e { E_MOTOR_BRAKE_COAST=0, E_MOTOR_BRAKE_BRAKE=1,
  E_MOTOR_BRAKE_HOLD=2, E_MOTOR_BRAKE_INVALID=INT32_MAX } motor_brake_mode_e_t;
enum class MotorBrake { coast=0, brake=1, hold=2, invalid=INT32_MAX };
typedef enum motor_encoder_units_e { E_MOTOR_ENCODER_DEGREES=0, E_MOTOR_ENCODER_ROTATIONS=1,
  E_MOTOR_ENCODER_COUNTS=2, E_MOTOR_ENCODER_INVALID=INT32_MAX } motor_encoder_units_e_t;
enum class MotorEncoderUnits { degrees=0, deg=0, rotations=1, counts=2, invalid=INT32_MAX };
using MotorUnits=MotorEncoderUnits;
typedef enum task_state_e { E_TASK_STATE_RUNNING=0, E_TASK_STATE_READY, E_TASK_STATE_BLOCKED,
  E_TASK_STATE_SUSPENDED, E_TASK_STATE_DELETED, E_TASK_STATE_INVALID } task_state_e_t;
typedef enum notify_action_e { E_NOTIFY_ACTION_NONE, E_NOTIFY_ACTION_BITS, E_NOTIFY_ACTION_INCR,
  E_NOTIFY_ACTION_OWRITE, E_NOTIFY_ACTION_NO_OWRITE } notify_action_e_t;

class Motor {
 public:
  // invalid keeps the motor's existing cartridge and units, as in PROS 4.
  explicit Motor(std::int8_t port, MotorGears gears=MotorGears::invalid,
                 MotorEncoderUnits units=MotorEncoderUnits::invalid);
  Motor(std::int8_t port, motor_gearset_e_t gearset, bool reverse=false,
        motor_encoder_units_e_t units=E_MOTOR_ENCODER_INVALID)
    :Motor(static_cast<std::int8_t>(reverse?-port:port),to_gears(gearset),static_cast<MotorEncoderUnits>(units)){}
  std::int32_t move(std::int32_t power) const;
  std::int32_t move_voltage(std::int32_t millivolts) const;
  // The V5 motor's own velocity loop, in RPM of the cartridge output.
  std::int32_t move_velocity(std::int32_t rpm) const;
  std::int32_t brake() const;
  double get_position() const;
  double get_actual_velocity() const;
  std::int32_t get_voltage() const;        // commanded mV
  std::int32_t get_current_draw() const;   // mA, from the simulated motor law
  double get_temperature() const;          // no thermal model: ambient
  std::int32_t tare_position() const;
  std::int32_t set_zero_position(double position) const;
  std::int32_t set_brake_mode(motor_brake_mode_e_t mode) const;
  std::int32_t set_brake_mode(MotorBrake mode) const {return set_brake_mode(static_cast<motor_brake_mode_e_t>(mode));}
  motor_brake_mode_e_t get_brake_mode() const;
  std::int32_t set_encoder_units(motor_encoder_units_e_t units) const;
  std::int32_t set_encoder_units(MotorEncoderUnits units) const {return set_encoder_units(static_cast<motor_encoder_units_e_t>(units));}
  motor_encoder_units_e_t get_encoder_units() const;
  std::int32_t set_gearing(MotorGears gears) const;
  MotorGears get_gearing() const;
  std::int8_t get_port() const {return port_;}
  bool is_reversed() const {return port_<0;}
  // PROS 4 keeps reversal on the Motor object as its port's sign.
  std::int32_t set_reversed(bool reverse) const {port_=static_cast<std::int8_t>(reverse?-(port_<0?-port_:port_):(port_<0?-port_:port_));return 1;}
  // The motor law already limits an 11 W motor to its 2.5 A stall current; a lower
  // limit is not modelled, so asking for one stops the run instead of being ignored.
  std::int32_t set_current_limit(std::int32_t milliamps) const;
  std::int32_t get_current_limit() const;
  std::int32_t is_over_current() const;   // simulated draw at or above the limit
 private:
  mutable std::int8_t port_;
};

// Motors that act as one (PROS 4). Each member is a Motor on its own port, so a
// group drives and reads exactly what those simulated ports do; a negative port
// reverses that member as it does for a Motor. Per-motor reads take an index
// (default 0); the *_all forms cover every member in declaration order.
class MotorGroup {
  std::vector<Motor> motors_;
  template<class Read> auto all(Read read) const {
    std::vector<decltype(read(motors_.front()))> values;
    for(const auto& m:motors_)values.push_back(read(m));
    return values;
  }
 public:
  MotorGroup(std::initializer_list<std::int8_t> ports, MotorGears gears=MotorGears::invalid,
             MotorEncoderUnits units=MotorEncoderUnits::invalid)
    :MotorGroup(std::vector<std::int8_t>(ports),gears,units){}
  explicit MotorGroup(const std::vector<std::int8_t>& ports, MotorGears gears=MotorGears::invalid,
                      MotorEncoderUnits units=MotorEncoderUnits::invalid){
    for(const auto port:ports)motors_.emplace_back(port,gears,units);
  }
  std::int32_t move(std::int32_t power) const {for(const auto& m:motors_)m.move(power);return 1;}
  std::int32_t move_voltage(std::int32_t millivolts) const {for(const auto& m:motors_)m.move_voltage(millivolts);return 1;}
  std::int32_t move_velocity(std::int32_t rpm) const {for(const auto& m:motors_)m.move_velocity(rpm);return 1;}
  std::int32_t brake() const {for(const auto& m:motors_)m.brake();return 1;}
  double get_position(std::uint8_t index=0) const {return at(index).get_position();}
  double get_actual_velocity(std::uint8_t index=0) const {return at(index).get_actual_velocity();}
  std::int32_t get_voltage(std::uint8_t index=0) const {return at(index).get_voltage();}
  std::int32_t get_current_draw(std::uint8_t index=0) const {return at(index).get_current_draw();}
  double get_temperature(std::uint8_t index=0) const {return at(index).get_temperature();}
  std::int32_t tare_position(std::uint8_t index=0) const {return at(index).tare_position();}
  std::int32_t set_zero_position(double position, std::uint8_t index=0) const {return at(index).set_zero_position(position);}
  std::int32_t set_brake_mode(MotorBrake mode, std::uint8_t index=0) const {return at(index).set_brake_mode(mode);}
  std::int32_t set_brake_mode(motor_brake_mode_e_t mode, std::uint8_t index=0) const {return at(index).set_brake_mode(mode);}
  std::int32_t set_encoder_units(MotorEncoderUnits units, std::uint8_t index=0) const {return at(index).set_encoder_units(units);}
  std::int32_t set_gearing(MotorGears gears, std::uint8_t index=0) const {return at(index).set_gearing(gears);}
  MotorGears get_gearing(std::uint8_t index=0) const {return at(index).get_gearing();}
  MotorBrake get_brake_mode(std::uint8_t index=0) const {return static_cast<MotorBrake>(at(index).get_brake_mode());}
  MotorEncoderUnits get_encoder_units(std::uint8_t index=0) const {return static_cast<MotorEncoderUnits>(at(index).get_encoder_units());}
  std::int32_t set_encoder_units(motor_encoder_units_e_t units, std::uint8_t index=0) const {return at(index).set_encoder_units(units);}
  std::int8_t get_port(std::uint8_t index=0) const {return at(index).get_port();}
  std::vector<double> get_position_all() const {return all([](const Motor& m){return m.get_position();});}
  std::vector<double> get_actual_velocity_all() const {return all([](const Motor& m){return m.get_actual_velocity();});}
  std::vector<std::int32_t> get_voltage_all() const {return all([](const Motor& m){return m.get_voltage();});}
  std::vector<std::int32_t> get_current_draw_all() const {return all([](const Motor& m){return m.get_current_draw();});}
  std::vector<std::int8_t> get_port_all() const {return all([](const Motor& m){return m.get_port();});}
  std::vector<double> get_temperature_all() const {return all([](const Motor& m){return m.get_temperature();});}
  std::vector<MotorGears> get_gearing_all() const {return all([](const Motor& m){return m.get_gearing();});}
  // MotorGroup is PROS 4 only, so its getters return PROS 4's enum classes.
  std::vector<MotorBrake> get_brake_mode_all() const {return all([](const Motor& m){return static_cast<MotorBrake>(m.get_brake_mode());});}
  std::vector<MotorEncoderUnits> get_encoder_units_all() const {return all([](const Motor& m){return static_cast<MotorEncoderUnits>(m.get_encoder_units());});}
  std::int32_t set_encoder_units_all(motor_encoder_units_e_t units) const {for(const auto& m:motors_)m.set_encoder_units(units);return 1;}
  std::vector<std::int32_t> is_reversed_all() const {return all([](const Motor& m){return std::int32_t(m.is_reversed());});}
  std::int32_t tare_position_all() const {for(const auto& m:motors_)m.tare_position();return 1;}
  std::int32_t set_zero_position_all(double position) const {for(const auto& m:motors_)m.set_zero_position(position);return 1;}
  std::int32_t set_brake_mode_all(MotorBrake mode) const {for(const auto& m:motors_)m.set_brake_mode(mode);return 1;}
  std::int32_t set_brake_mode_all(motor_brake_mode_e_t mode) const {for(const auto& m:motors_)m.set_brake_mode(mode);return 1;}
  std::int32_t set_encoder_units_all(MotorEncoderUnits units) const {for(const auto& m:motors_)m.set_encoder_units(units);return 1;}
  std::int32_t set_gearing_all(MotorGears gears) const {for(const auto& m:motors_)m.set_gearing(gears);return 1;}
  std::int8_t size() const {return static_cast<std::int8_t>(motors_.size());}
 private:
  const Motor& at(std::uint8_t index) const {
    if(index>=motors_.size())throw std::out_of_range("pros::MotorGroup index "+std::to_string(index)+" is past its "+
                                                    std::to_string(motors_.size())+" motor(s)");
    return motors_[index];
  }
};

// Accelerometer reading in g (x right, y forward, z up, including gravity).
struct imu_accel_s { double x, y, z; };
typedef imu_accel_s imu_accel_s_t;
// PROS 4 IMU status; the simulated IMU is either calibrating or ready.
enum class ImuStatus { ready=0, calibrating=19, error=0xFF };
class Imu {
 public:
  explicit Imu(std::uint8_t port):port_(port){}
  std::int32_t reset(bool blocking=false) const;
  std::int32_t calibrate(bool blocking=false) const {return reset(blocking);}
  bool is_calibrating() const;
  ImuStatus get_status() const {return is_calibrating()?ImuStatus::calibrating:ImuStatus::ready;}
  // From the change of simulated chassis velocity between control frames; no noise.
  imu_accel_s get_accel() const;
  // The simulated IMU samples at the profile's update_hz; this request is accepted.
  std::int32_t set_data_rate(std::uint32_t) const {return 1;}
  double get_rotation() const;
  double get_heading() const;
  std::int32_t set_rotation(double rotation) const;
  std::int32_t set_heading(double heading) const;
  std::int32_t tare_rotation() const {return set_rotation(0);}
  std::int32_t tare_heading() const {return set_heading(0);}
  std::int32_t tare() const {tare_heading();return tare_rotation();}
  std::uint8_t get_port() const {return port_;}
 private:
  std::uint8_t port_;
};

// Declared so a project compiles; reads throw until the simulator models them.
// (Rotation sensors are simulated when the profile's sensors.rotation lists their
// port as an ideal tracking wheel; any other Rotation port throws on use.)
class Distance {
 public:
  explicit Distance(std::uint8_t port):port_(port){}
  std::int32_t get_distance() const;
  std::int32_t get() const {return get_distance();}
  std::int32_t get_confidence() const;
  std::int32_t get_object_size() const;
  double get_object_velocity() const;
  std::uint8_t get_port() const {return port_;}
 private:
  std::uint8_t port_;
};
class Rotation {
 public:
  explicit Rotation(std::int8_t port, bool reversed=false):port_(port),reversed_(reversed){}
  std::int32_t reset() const;
  std::int32_t reset_position() const;
  std::int32_t set_position(std::int32_t position) const;
  std::int32_t get_position() const;
  std::int32_t get_angle() const;
  std::int32_t get_velocity() const;
  std::int32_t set_reversed(bool value) {reversed_=value;return 1;}
  std::int32_t reverse() {reversed_=!reversed_;return 1;}
  std::int32_t get_reversed() const {return reversed_!=(port_<0);}
  std::int32_t set_data_rate(std::uint32_t) const {return 1;}
  std::uint8_t get_port() const {return static_cast<std::uint8_t>(port_<0?-port_:port_);}
 private:
  std::int8_t port_;
  bool reversed_;
};
class AIVision {
 public:
  explicit AIVision(std::int8_t port):port_(port){}
  std::int32_t get_object_count() const;
 private:
  std::int8_t port_;
};
namespace adi {
using ext_adi_port_pair_t=std::pair<std::uint8_t,std::uint8_t>;
using ext_adi_port_tuple_t=std::tuple<std::uint8_t,std::uint8_t,std::uint8_t>;
// Optical shaft encoder on two ADI ports: declared so a project compiles; reading
// one stops the run (not simulated).
class Encoder {
 public:
  Encoder(std::uint8_t adi_port_top, std::uint8_t adi_port_bottom, bool reversed=false):port_(adi_port_top){(void)adi_port_bottom;(void)reversed;}
  Encoder(ext_adi_port_tuple_t ports, bool reversed=false):port_(std::get<1>(ports)){(void)reversed;}
  std::int32_t get_value() const;
  std::int32_t reset() const;
 private:
  std::uint8_t port_;
};
using ADIEncoder=Encoder;
class DigitalOut {
 public:
  explicit DigitalOut(std::uint8_t port, bool init_state=false);
  DigitalOut(ext_adi_port_pair_t port_pair, bool init_state=false);
  std::int32_t set_value(std::int32_t value) const;
 private:
  std::uint8_t smart_port_, port_;
};
class DigitalIn {
 public:
  explicit DigitalIn(std::uint8_t port):port_(port){}
  std::int32_t get_value() const;
  std::int32_t get_new_press() const;
 private:
  std::uint8_t port_;
};
using Pneumatics=DigitalOut;
}

class Controller {
 public:
  explicit Controller(controller_id_e_t id):id_(id){}
  std::int32_t is_connected() const;
  std::int32_t get_analog(controller_analog_e_t axis) const;
  std::int32_t get_digital(controller_digital_e_t button) const;
  std::int32_t get_digital_new_press(controller_digital_e_t button) const;
  std::int32_t get_battery_level() const {return 100;}
  std::int32_t rumble(const char* pattern) const;
  std::int32_t print(std::uint8_t, std::uint8_t, const char*, ...) const {return 1;}
  std::int32_t set_text(std::uint8_t, std::uint8_t, const char*) const {return 1;}
  std::int32_t set_text(std::uint8_t, std::uint8_t, const std::string&) const {return 1;}
  std::int32_t clear_line(std::uint8_t) const {return 1;}
  std::int32_t clear() const {return 1;}
 private:
  controller_id_e_t id_;
};

std::uint32_t millis();
std::uint64_t micros();
void delay(std::uint32_t milliseconds);

// Tasks run cooperatively on the simulator clock: exactly one runs at a time,
// switching only where a task blocks (delay, delay_until, a held Mutex, join or
// a notification wait), in priority then creation order. This is deterministic
// and matches the V5 for code that yields; a task that never blocks is stopped.
namespace rtos_detail { struct TaskRecord; struct MutexRecord; }
using task_fn_t=void(*)(void*);
using task_t=rtos_detail::TaskRecord*;
class Task {
 public:
  Task(task_fn_t function, void* parameters=nullptr, std::uint32_t prio=TASK_PRIORITY_DEFAULT,
       std::uint16_t stack_depth=TASK_STACK_DEPTH_DEFAULT, const char* name="");
  Task(task_fn_t function, void* parameters, const char* name)
    :Task(function,parameters,TASK_PRIORITY_DEFAULT,TASK_STACK_DEPTH_DEFAULT,name){}
  template<class F> requires std::invocable<F&>
  explicit Task(F&& function, std::uint32_t prio=TASK_PRIORITY_DEFAULT,
                std::uint16_t stack_depth=TASK_STACK_DEPTH_DEFAULT, const char* name="")
    :Task(std::function<void()>(std::forward<F>(function)),prio,name,stack_depth){}
  template<class F> requires std::invocable<F&>
  Task(F&& function, const char* name)
    :Task(std::function<void()>(std::forward<F>(function)),TASK_PRIORITY_DEFAULT,name,TASK_STACK_DEPTH_DEFAULT){}
  Task(task_t task):task_(task){}
  static Task current();
  void remove();
  std::uint32_t get_priority() const;
  void set_priority(std::uint32_t prio) const;
  task_state_e_t get_state() const;
  void suspend() const;
  void resume() const;
  const char* get_name() const;
  std::uint32_t notify() const;
  std::uint32_t notify_ext(std::uint32_t value, notify_action_e_t action, std::uint32_t* prev_value) const;
  bool notify_clear() const;
  static std::uint32_t notify_take(bool clear_on_exit, std::uint32_t timeout);
  void join();
  static void delay(std::uint32_t milliseconds) {pros::delay(milliseconds);}
  static void delay_until(std::uint32_t* prev_time, std::uint32_t delta);
  static std::uint32_t get_count();
  operator task_t() const {return task_;}
 private:
  Task(std::function<void()> body, std::uint32_t prio, const char* name, std::uint16_t stack_depth);
  task_t task_{};
};
class Mutex {
 public:
  Mutex();
  Mutex(const Mutex&)=delete;
  Mutex(Mutex&&)=default;
  Mutex& operator=(const Mutex&)=delete;
  Mutex& operator=(Mutex&&)=default;
  bool take();
  bool take(std::uint32_t timeout);
  bool give();
  void lock() {take(TIMEOUT_MAX);}
  void unlock() {give();}
  bool try_lock() {return take(0);}
 private:
  std::shared_ptr<rtos_detail::MutexRecord> mutex_;
};
using RecursiveMutex=Mutex; // Recursive taking is rejected explicitly at runtime.

namespace lcd {
bool initialize();
bool is_initialized();
bool shutdown();
bool print(std::int16_t line, const char* format, ...);
bool set_text(std::int16_t line, std::string text);
bool clear();
bool clear_line(std::int16_t line);
inline void register_btn0(void(*)()) {}
inline void register_btn1(void(*)()) {}
inline void register_btn2(void(*)()) {}
inline std::uint8_t read_buttons() {return 0;}
// PROS 4 spellings of the button callbacks; the simulated Brain has no buttons to press.
inline void register_btn0_cb(void(*)()) {}
inline void register_btn1_cb(void(*)()) {}
inline void register_btn2_cb(void(*)()) {}
}
// The simulator acts as a competition switch that selects one period per run:
// autonomous() runs enabled in autonomous, opcontrol() enabled in driver control.
namespace competition {
std::uint8_t get_status();
std::uint8_t is_autonomous();
std::uint8_t is_connected();
std::uint8_t is_disabled();
std::uint8_t is_field_control();
std::uint8_t is_competition_switch();
}
// Brain screen drawing: accepted and not shown (the simulator has no Brain screen
// besides pros::lcd's text, which is printed when a run ends).
namespace screen {
template<class... A> std::uint32_t set_pen(A...) {return 1;}
template<class... A> std::uint32_t set_eraser(A...) {return 1;}
template<class... A> std::uint32_t erase(A...) {return 1;}
template<class... A> std::uint32_t draw_rect(A...) {return 1;}
template<class... A> std::uint32_t fill_rect(A...) {return 1;}
template<class... A> std::uint32_t draw_line(A...) {return 1;}
template<class... A> std::uint32_t draw_pixel(A...) {return 1;}
template<class... A> std::uint32_t draw_circle(A...) {return 1;}
template<class... A> std::uint32_t fill_circle(A...) {return 1;}
template<class... A> std::uint32_t erase_rect(A...) {return 1;}
template<class... A> std::uint32_t print(A...) {return 1;}
}
// No SD card is inserted in the simulated Brain.
namespace usd {
inline std::int32_t is_installed() {return 0;}
}
namespace c {
typedef enum { COLOR_BLACK=0x000000, COLOR_WHITE=0xFFFFFF, COLOR_RED=0xFF0000, COLOR_GREEN=0x008000,
  COLOR_BLUE=0x0000FF, COLOR_YELLOW=0xFFFF00, COLOR_ORANGE=0xFFA500, COLOR_PURPLE=0x800080,
  COLOR_PINK=0xFFC0CB, COLOR_GRAY=0x808080, COLOR_LIGHT_GRAY=0xD3D3D3, COLOR_DARK_GRAY=0xA9A9A9 } color_e_t;
inline std::int32_t usd_is_installed() {return 0;}
std::int32_t controller_rumble(controller_id_e_t id, const char* pattern);
inline std::uint32_t millis() {return pros::millis();}
inline void delay(std::uint32_t milliseconds) {pros::delay(milliseconds);}
}
}
}
#ifdef PROS_USE_SIMPLE_NAMES
#define ANALOG_LEFT_X pros::E_CONTROLLER_ANALOG_LEFT_X
#define ANALOG_LEFT_Y pros::E_CONTROLLER_ANALOG_LEFT_Y
#define ANALOG_RIGHT_X pros::E_CONTROLLER_ANALOG_RIGHT_X
#define ANALOG_RIGHT_Y pros::E_CONTROLLER_ANALOG_RIGHT_Y
#define DIGITAL_L1 pros::E_CONTROLLER_DIGITAL_L1
#define DIGITAL_L2 pros::E_CONTROLLER_DIGITAL_L2
#define DIGITAL_R1 pros::E_CONTROLLER_DIGITAL_R1
#define DIGITAL_R2 pros::E_CONTROLLER_DIGITAL_R2
#define DIGITAL_UP pros::E_CONTROLLER_DIGITAL_UP
#define DIGITAL_DOWN pros::E_CONTROLLER_DIGITAL_DOWN
#define DIGITAL_LEFT pros::E_CONTROLLER_DIGITAL_LEFT
#define DIGITAL_RIGHT pros::E_CONTROLLER_DIGITAL_RIGHT
#define DIGITAL_X pros::E_CONTROLLER_DIGITAL_X
#define DIGITAL_B pros::E_CONTROLLER_DIGITAL_B
#define DIGITAL_Y pros::E_CONTROLLER_DIGITAL_Y
#define DIGITAL_A pros::E_CONTROLLER_DIGITAL_A
#define CONTROLLER_MASTER pros::E_CONTROLLER_MASTER
#define CONTROLLER_PARTNER pros::E_CONTROLLER_PARTNER
#define MOTOR_BRAKE_COAST pros::E_MOTOR_BRAKE_COAST
#define MOTOR_BRAKE_BRAKE pros::E_MOTOR_BRAKE_BRAKE
#define MOTOR_BRAKE_HOLD pros::E_MOTOR_BRAKE_HOLD
#endif

// newlib <math.h> extras that ARM PROS projects get for free and macOS lacks
// (LemLib uses both). Host equivalents, not team source changes.
inline int isnanf(float value){return std::isnan(value);}
inline int isinff(float value){return std::isinf(value);}
inline double infinity(){return std::numeric_limits<double>::infinity();}
inline float infinityf(){return std::numeric_limits<float>::infinity();}
