#pragma once
#include "vexsim/config.hpp"
#include <array>
#include <cstddef>
#include "vexsim/simulation.hpp"

namespace vexsim {
struct MechanismButtons {
  bool lift_up{}, lift_down{}, claw_up{}, claw_down{}, intake{}, eject{}, grip{}, release{};
};
Command mechanism_command(const Controls& controls, const MechanismButtons& buttons);
// Joystick shaping, field-centric rotation and heading hold, kept in the core so
// the desktop app, replays and future autonomous runners share one driver model.
// A connected controller must never swallow an intentional keyboard command.
template <size_t N>
std::array<double,N> select_driver_axes(const std::array<double,N>& keyboard, const std::array<double,N>& gamepad) {
  for (double axis : keyboard) if (axis != 0) return keyboard;
  return gamepad;
}
double apply_curve(const DriveCurve& curve, double axis);
// Treat the opposite end of the chassis as the driver's front. Translation is
// rotated 180 degrees; turn remains clockwise/counterclockwise as commanded.
std::array<double,3> orient_drive_axes(std::array<double,3> axes, bool intake_forward);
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
