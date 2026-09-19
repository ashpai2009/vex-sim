#include "vexsim/driver.hpp"
#include <algorithm>
#include <cmath>

namespace vexsim {
std::array<double,3> orient_drive_axes(std::array<double,3> axes,bool intake_forward) {
  if(intake_forward){axes[0]=-axes[0];axes[1]=-axes[1];}
  return axes;
}
Command mechanism_command(const Controls& controls, const MechanismButtons& b) {
  Command c;
  c.lift = double(b.lift_up)-double(b.lift_down);
  if (controls.wrist_presets) {
    if (b.claw_up && b.claw_down) c.wrist_pose=WristPose::MatchLoading;
    else if (b.claw_up) c.wrist_pose=WristPose::Parallel;
    else if (b.claw_down) c.wrist_pose=WristPose::Perpendicular;
  } else c.claw=double(b.claw_up)-double(b.claw_down);
  c.intake=double(b.intake)-double(b.eject);
  c.gripper=controls.coupled_intakes?c.intake:double(b.grip)-double(b.release);
  c.toggle_roller=controls.coupled_intakes?c.intake:0;
  return c;
}

double apply_curve(const DriveCurve& curve, double axis) {
  if (!std::isfinite(axis)) return 0;
  axis = std::clamp(axis, -1.0, 1.0);
  const double magnitude = std::abs(axis);
  if (magnitude < curve.deadband) return 0;
  double output = std::pow((magnitude - curve.deadband) / (1 - curve.deadband), curve.exponent);
  output = std::max(output, curve.minimum_output);
  return std::copysign(std::min(output, 1.0), axis);
}
Command to_robot_frame(double field_x, double field_y, double turn, double heading_rad) {
  const double c = std::cos(heading_rad), s = std::sin(heading_rad);
  // Robot forward is (-sin, cos) and robot right is (cos, sin) in field axes.
  return {-field_x * s + field_y * c, field_x * c + field_y * s, turn};
}
void DriverInput::reset(const State& state) {
  target_heading_ = state.heading_rad;
  integral_ = previous_error_ = settle_timer_ = 0;
  holding_ = false; initialised_ = true; had_turn_input_ = false;
}
Command DriverInput::shape(double forward_axis, double strafe_axis, double turn_axis,
                           const State& state, double dt) {
  const auto& controls = config_.controls;
  if (!initialised_) reset(state);
  double forward = apply_curve(controls.movement, forward_axis);
  double strafe = apply_curve(controls.movement, strafe_axis);
  double turn = apply_curve(controls.rotation, turn_axis);
  holding_ = false;
  const auto& hold = controls.heading_hold;
  if (turn != 0) {
    had_turn_input_ = true;
    settle_timer_ = 0;
  } else if (hold.enabled) {
    // After a turn the heading target is re-armed, then held once the robot settles.
    if (had_turn_input_) {
      had_turn_input_ = false;
      target_heading_ = state.heading_rad;
      integral_ = previous_error_ = 0;
      settle_timer_ = hold.settle_s;
    }
    if (settle_timer_ > 0) {
      settle_timer_ = std::max(0.0, settle_timer_ - dt);
    } else {
      double error = target_heading_ - state.heading_rad;
      while (error > pi) error -= 2 * pi;
      while (error < -pi) error += 2 * pi;
      const double degrees = error * 180 / pi;
      if (std::abs(degrees) >= hold.tolerance_deg && dt > 0) {
        integral_ += degrees * dt;
        const double derivative = (degrees - previous_error_) / dt;
        const double counts = std::clamp(hold.kp * degrees + hold.ki * integral_ + hold.kd * derivative,
                                         -hold.max_output_counts, hold.max_output_counts);
        turn = counts / 127;
        holding_ = true;
      } else {
        integral_ = 0;
      }
      previous_error_ = degrees;
    }
  } else {
    target_heading_ = state.heading_rad;
  }
  const double scale = config_.input_scale;
  if (!controls.field_centric) return {forward * scale, strafe * scale, turn * scale};
  // Field-centric: the stick points where the driver looks, not where the robot faces.
  auto command = to_robot_frame(strafe, forward, turn, state.heading_rad);
  return {command.forward * scale, command.strafe * scale, command.turn * scale};
}
}
