#pragma once
// Desktop VEXcode subset backed by the simulator's virtual PROS device layer.
// Unsupported hardware APIs throw explicitly when called.
#include "pros/api.hpp"
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <functional>
#include <stdexcept>
#include <vector>

namespace vex {
enum class gearSetting { ratio36_1=100, ratio18_1=200, ratio6_1=600 };
inline constexpr auto ratio36_1=gearSetting::ratio36_1;
inline constexpr auto ratio18_1=gearSetting::ratio18_1;
inline constexpr auto ratio6_1=gearSetting::ratio6_1;
enum class directionType { fwd=1, rev=-1 };
inline constexpr auto fwd=directionType::fwd, forward=directionType::fwd;
inline constexpr auto reverse=directionType::rev;
enum class velocityUnits { pct, rpm, dps };
inline constexpr auto pct=velocityUnits::pct, percent=velocityUnits::pct;
enum class voltageUnits { volt };
inline constexpr auto volt=voltageUnits::volt;
enum class rotationUnits { deg, turns, rev=turns };
inline constexpr auto deg=rotationUnits::deg, degrees=rotationUnits::deg;
inline constexpr auto turns=rotationUnits::turns;
enum class timeUnits { msec, sec };
inline constexpr auto msec=timeUnits::msec, seconds=timeUnits::sec, sec=timeUnits::sec;
enum class brakeType { coast, brake, hold };
inline constexpr auto coast=brakeType::coast, brake=brakeType::brake, hold=brakeType::hold;
enum class distanceUnits { mm, cm, inches };
inline constexpr auto mm=distanceUnits::mm, inches=distanceUnits::inches;
enum class ledState { off, on };
enum class color { black, green, red };
inline constexpr auto black=color::black, green=color::green, red=color::red;
inline constexpr int PORT1=1,PORT2=2,PORT3=3,PORT4=4,PORT5=5,PORT6=6,PORT7=7,
  PORT8=8,PORT9=9,PORT10=10,PORT11=11,PORT12=12,PORT13=13,PORT14=14,
  PORT15=15,PORT16=16,PORT17=17,PORT18=18,PORT19=19,PORT20=20,PORT21=21,PORT22=22;
inline void wait(double duration,timeUnits units){
  if(!std::isfinite(duration)||duration<0)throw std::runtime_error("invalid VEXcode wait duration");
  pros::delay(static_cast<unsigned>(std::lround(duration*(units==timeUnits::sec?1000.:1.))));
}
class motor {
 public:
  motor(int port,bool reversed):motor(port,ratio18_1,reversed){}
  motor(int port,gearSetting gear=ratio18_1,bool reversed=false)
    :device_(static_cast<std::int8_t>(reversed?-port:port),static_cast<pros::MotorGears>(static_cast<int>(gear))),
     max_rpm_(static_cast<int>(gear)){}
  void spin(directionType dir,double speed,voltageUnits){
    device_.move_voltage(static_cast<int>(std::lround((dir==directionType::fwd?1.:-1.)*speed*1000)));
  }
  // A velocity is a target for the motor's own velocity controller, as VEXcode
  // documents, so it goes through PROS move_velocity (closed loop on the simulated
  // encoder); until 2026-11-11 it was sent as an open-loop voltage. A zero target
  // follows the runtime's move_velocity(0): the motor's stopping mode (coast unless
  // set). Whether a real V5 motor instead holds zero speed is unmeasured; see
  // docs/TEAM_PHYSICAL_MEASUREMENTS.md. Voltage units stay open loop.
  void spin(directionType dir,double speed,velocityUnits units){
    const double rpm=units==velocityUnits::pct?speed/100.*max_rpm_:
      units==velocityUnits::rpm?speed:speed/6.;
    device_.move_velocity(static_cast<std::int32_t>(std::lround((dir==directionType::fwd?1.:-1.)*rpm)));
  }
  void spin(directionType dir){spin(dir,velocity_percent_,velocityUnits::pct);}
  void setVelocity(double speed,velocityUnits units){
    velocity_percent_=units==velocityUnits::pct?speed:
      units==velocityUnits::rpm?100*speed/max_rpm_:100*speed/(max_rpm_*6.);
  }
  // Like VEXcode, stop(mode) also becomes the motor's stopping mode. A zero
  // command applies that mode in the simulated motor (see pros-runtime.cpp).
  void setStopping(brakeType mode){
    device_.set_brake_mode(mode==brakeType::hold?pros::E_MOTOR_BRAKE_HOLD:
                           mode==brakeType::brake?pros::E_MOTOR_BRAKE_BRAKE:pros::E_MOTOR_BRAKE_COAST);
  }
  void stop(){device_.brake();}
  void stop(brakeType mode){setStopping(mode);stop();}
  double position(rotationUnits units=degrees) const {
    const double degrees_value=device_.get_position()+offset_degrees_;
    return units==rotationUnits::deg?degrees_value:degrees_value/360.;
  }
  double velocity(velocityUnits units=velocityUnits::rpm) const {
    const double rpm=device_.get_actual_velocity();
    return units==velocityUnits::rpm?rpm:units==velocityUnits::pct?100*rpm/max_rpm_:6*rpm;
  }
  void setPosition(double position,rotationUnits units){
    offset_degrees_=(units==rotationUnits::deg?position:position*360.)-device_.get_position();
  }
  void resetRotation(){setPosition(0,degrees);}
 private:
  pros::Motor device_;
  double offset_degrees_{};
  double velocity_percent_{50};
  double max_rpm_{};
};
class motor_group {
 public:
  motor_group()=default;
  template<class... Motors> explicit motor_group(motor& first,Motors&... other):motors_{&first,&other...}{}
  void spin(directionType dir,double speed,voltageUnits units){for(auto* motor:motors_)motor->spin(dir,speed,units);}
  void spin(directionType dir,double speed,velocityUnits units){for(auto* motor:motors_)motor->spin(dir,speed,units);}
  void spin(directionType dir){for(auto* motor:motors_)motor->spin(dir);}
  void setStopping(brakeType mode){for(auto* motor:motors_)motor->setStopping(mode);}
  void stop(){for(auto* motor:motors_)motor->stop();}
  void stop(brakeType mode){for(auto* motor:motors_)motor->stop(mode);}
  double position(rotationUnits units=degrees) const {
    if(motors_.empty())throw std::runtime_error("VEXcode motor_group has no configured motors");
    double total=0;for(auto* motor:motors_)total+=motor->position(units);return total/motors_.size();
  }
  void setPosition(double position,rotationUnits units){for(auto* motor:motors_)motor->setPosition(position,units);}
  void setVelocity(double speed,velocityUnits units){for(auto* motor:motors_)motor->setVelocity(speed,units);}
 private:std::vector<motor*> motors_;
};
class inertial {
 public:
  explicit inertial(int port):device_(static_cast<std::uint8_t>(port)){}
  double rotation(rotationUnits units=degrees) const {
    const double value=device_.get_rotation()+offset_degrees_;return units==rotationUnits::deg?value:value/360.;
  }
  double heading(rotationUnits units=degrees) const {
    const double value=std::fmod(std::fmod(device_.get_heading()+offset_degrees_,360.)+360.,360.);
    return units==rotationUnits::deg?value:value/360.;
  }
  void setRotation(double rotation,rotationUnits units=degrees){
    offset_degrees_=(units==rotationUnits::deg?rotation:rotation*360.)-device_.get_rotation();
  }
  void calibrate(){throw std::runtime_error("VEXcode inertial calibration is not supported yet");}
  bool isCalibrating() const {return false;}
 private:pros::Imu device_;double offset_degrees_{};
};
class rotation {
 public:explicit rotation(int,bool=false){}
  double position(rotationUnits=degrees) const {throw std::runtime_error("VEXcode rotation sensor is not mapped yet");}
};
class triport {
 public:explicit triport(int port):port_(port){if(port!=PORT22)throw std::runtime_error("VEXcode triport expander must use PORT22");}
  struct ports {int operator[](int index) const {return index;}} Port;
 private:int port_;
};
class encoder {
 public:explicit encoder(int){}
  double position(rotationUnits=degrees) const {throw std::runtime_error("VEXcode encoder is not mapped yet");}
};
class distance {
 public:explicit distance(int){}
  double objectDistance(distanceUnits=mm) const {throw std::runtime_error("VEXcode distance sensor is not mapped yet");}
};
class optical {
 public:explicit optical(int){}
  bool isNearObject() const {throw std::runtime_error("VEXcode optical sensor is not mapped yet");}
  void setLight(ledState){}
  void setLightPower(double){}
};
// A 3-wire digital output (a solenoid). Brain.ThreeWirePort.A is port 1. It reaches a
// profile piston whose adi_port is that letter; any other port refuses on set().
class digital_out {
 public:explicit digital_out(int port):port_(static_cast<std::uint8_t>(port)),out_(port_){}
  void set(bool value){state_=value;out_.set_value(value);}
  bool value() const {return state_;}
 private:std::uint8_t port_;pros::adi::DigitalOut out_;bool state_{};
};
// VEXcode's pneumatics class: open() extends the cylinder (the solenoid's on state).
class pneumatics {
 public:explicit pneumatics(int port):out_(port){}
  void open(){out_.set(true);}
  void close(){out_.set(false);}
  bool value() const {return out_.value();}
 private:digital_out out_;
};
class vision {public:struct signature{};struct code{};};
class brain {
 public:
  struct screen {
    void clearScreen(color=color::black){}
    void setPenColor(color){}
    void drawLine(double,double,double,double){}
    bool pressing() const {return false;}
    template<class... Values> void printAt(int,int,const char* format,Values... values){
      if constexpr(sizeof...(values)==0)std::fputs(format,stderr);
      else std::fprintf(stderr,format,values...);
      std::fputc('\n',stderr);
    }
    template<class Value> void print(Value value){std::fprintf(stderr,"%g\n",double(value));}
  } Screen;
  struct battery {int capacity() const {return 100;}} Battery;
  double timer(timeUnits units=timeUnits::msec) const {
    const double ms=pros::millis();return units==timeUnits::msec?ms:ms/1000.;
  }
  struct triport {int A=1,B=2,C=3,D=4,E=5,F=6,G=7,H=8;} ThreeWirePort;
};
// Reads the simulator's controller through the PROS layer: live in driver
// control, neutral in autonomous; a partner controller is never connected.
class controller {
 public:enum controllerType {primary,partner};
  explicit controller(controllerType type=primary)
    :Axis1{type,pros::E_CONTROLLER_ANALOG_RIGHT_X},Axis2{type,pros::E_CONTROLLER_ANALOG_RIGHT_Y},
     Axis3{type,pros::E_CONTROLLER_ANALOG_LEFT_Y},Axis4{type,pros::E_CONTROLLER_ANALOG_LEFT_X},
     ButtonL1{type,pros::E_CONTROLLER_DIGITAL_L1},ButtonL2{type,pros::E_CONTROLLER_DIGITAL_L2},
     ButtonR1{type,pros::E_CONTROLLER_DIGITAL_R1},ButtonR2{type,pros::E_CONTROLLER_DIGITAL_R2},
     ButtonA{type,pros::E_CONTROLLER_DIGITAL_A},ButtonB{type,pros::E_CONTROLLER_DIGITAL_B},
     ButtonX{type,pros::E_CONTROLLER_DIGITAL_X},ButtonY{type,pros::E_CONTROLLER_DIGITAL_Y},
     ButtonUp{type,pros::E_CONTROLLER_DIGITAL_UP},ButtonDown{type,pros::E_CONTROLLER_DIGITAL_DOWN},
     ButtonLeft{type,pros::E_CONTROLLER_DIGITAL_LEFT},ButtonRight{type,pros::E_CONTROLLER_DIGITAL_RIGHT},
     type_(type){}
  struct axis {
    controllerType type; pros::controller_analog_e_t channel;
    int value() const {return pros::Controller(id(type)).get_analog(channel);}
    double position(velocityUnits=velocityUnits::pct) const {return value()*100./127.;}
  } Axis1,Axis2,Axis3,Axis4;
  struct button {
    controllerType type; pros::controller_digital_e_t channel;
    bool pressing() const {return pros::Controller(id(type)).get_digital(channel)!=0;}
  } ButtonL1,ButtonL2,ButtonR1,ButtonR2,ButtonA,ButtonB,ButtonX,ButtonY,ButtonUp,ButtonDown,ButtonLeft,ButtonRight;
  bool installed() const {return pros::Controller(id(type_)).is_connected()!=0;}
 private:
  static pros::controller_id_e_t id(controllerType type){
    return type==primary?pros::E_CONTROLLER_MASTER:pros::E_CONTROLLER_PARTNER;
  }
  controllerType type_;
};
inline constexpr auto primary=controller::primary;
class competition {
 public:
  void autonomous(void(*callback)()){autonomous_=callback;}
  void drivercontrol(void(*callback)()){driver_=callback;}
 private:void(*autonomous_)(){};void(*driver_)(){};
};
class task {
 public:task()=default;
  template<class Function> explicit task(Function){throw std::runtime_error("VEXcode tasks are not supported yet");}
  static void sleep(unsigned ms){pros::delay(ms);}
};
class thread {
 public:template<class Function> explicit thread(Function){throw std::runtime_error("VEXcode threads are not supported yet");}
  void interrupt(){throw std::runtime_error("VEXcode threads are not supported yet");}
};
}
