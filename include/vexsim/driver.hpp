#pragma once
#include "vexsim/config.hpp"
#include "vexsim/simulation.hpp"

namespace vexsim {
// Joystick shaping, field-centric rotation and heading hold, kept in the core so
// the desktop app, replays and future autonomous runners share one driver model.
std::array<double,3> select_driver_axes(const std::array<double,3>& keyboard, const std::array<double,3>& gamepad);
double apply_curve(const DriveCurve& curve, double axis);
// Field-frame command to robot-frame, given the robot's heading.
Command to_robot_frame(double field_x, double field_y, double turn, double heading_rad);
class DriverInput {
 public:
  explicit DriverInput(const Config& config) : config_(config) {}
  // Raw axes are normalised joystick travel in [-1,1]; dt is control period.
  Command shape(double forward_axis, double strafe_axis, double turn_axis, const State& state, double dt);
  void reset(const State& state);
  bool holding() const { return holding_; }
  double target_heading_rad() const { return target_heading_; }
 private:
  const Config& config_;
  double target_heading_{}, integral_{}, previous_error_{}, settle_timer_{};
  bool holding_{}, initialised_{}, had_turn_input_{};
};
}
