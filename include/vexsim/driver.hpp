#pragma once
#include "vexsim/config.hpp"
#include <array>
#include <string>
#include <utility>
#include <vector>
#include <cstddef>
#include "vexsim/simulation.hpp"

namespace vexsim {
struct MechanismButtons {
  bool lift_up{}, lift_down{}, claw_up{}, claw_down{}, intake{}, eject{}, grip{}, release{};
};
Command mechanism_command(const Controls& controls, const MechanismButtons& buttons);
// Resolve held gamepad buttons and keyboard keys into one request per named
// action. A binding fires when every button in its chord is held; a binding whose
// buttons are a strict subset of another matching binding's is shadowed and does
// not fire, so L1+L2 runs the chord alone and never the two single-button
// bindings as well. Unrelated actions held at the same time are unaffected,
// because shadowing compares button sets rather than counting buttons.
// `axes` is whatever analog axes are currently readable, as name/value pairs in
// [-1,1]; an axis a binding names and this list does not carry reads as zero.
std::vector<ActionCommand> resolve_actions(const Controls& controls,
                                           const std::vector<std::string>& held_buttons,
                                           const std::vector<int>& held_keys,
                                           const std::vector<std::pair<std::string,double>>& axes = {});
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
  bool holding_{}, initialised_{}, had_turn_input_{}, awaiting_rest_{};
};
}
