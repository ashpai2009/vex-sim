#pragma once
// Deliberately small host subset of PROS. Unsupported APIs fail at compile time.
// This is for native simulation builds, never for upload to a V5 Brain.
#include <cstdint>

namespace pros {
enum controller_id_e_t { E_CONTROLLER_MASTER=0, E_CONTROLLER_PARTNER=1 };
enum controller_analog_e_t { E_CONTROLLER_ANALOG_LEFT_X=0, E_CONTROLLER_ANALOG_LEFT_Y,
  E_CONTROLLER_ANALOG_RIGHT_X, E_CONTROLLER_ANALOG_RIGHT_Y };
enum controller_digital_e_t { E_CONTROLLER_DIGITAL_L1=6, E_CONTROLLER_DIGITAL_L2,
  E_CONTROLLER_DIGITAL_R1, E_CONTROLLER_DIGITAL_R2, E_CONTROLLER_DIGITAL_UP,
  E_CONTROLLER_DIGITAL_DOWN, E_CONTROLLER_DIGITAL_LEFT, E_CONTROLLER_DIGITAL_RIGHT,
  E_CONTROLLER_DIGITAL_X, E_CONTROLLER_DIGITAL_B, E_CONTROLLER_DIGITAL_Y,
  E_CONTROLLER_DIGITAL_A };
enum class MotorGears { red=100, green=200, blue=600 };
using MotorGear=MotorGears;
enum motor_brake_mode_e_t { E_MOTOR_BRAKE_COAST=0, E_MOTOR_BRAKE_BRAKE=1,
  E_MOTOR_BRAKE_HOLD=2 };
class Motor {
 public:
  explicit Motor(std::int8_t port, MotorGears gears=MotorGears::green);
  std::int32_t move(std::int32_t power) const;
  std::int32_t move_voltage(std::int32_t millivolts) const;
  double get_position() const;
  double get_actual_velocity() const;
  std::int32_t tare_position() const;
  std::int32_t set_brake_mode(motor_brake_mode_e_t mode) const;
 private:
  std::int8_t port_;
};
class Imu {
 public:
  explicit Imu(std::uint8_t port):port_(port){}
  double get_rotation() const;
  double get_heading() const;
 private:
  std::uint8_t port_;
};
class Controller {
 public:
  explicit Controller(controller_id_e_t id):id_(id){}
  std::int32_t get_analog(controller_analog_e_t axis) const;
  std::int32_t get_digital(controller_digital_e_t button) const;
 private:
  controller_id_e_t id_;
};
std::uint32_t millis();
void delay(std::uint32_t milliseconds);
}
