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

std::vector<ActionCommand> resolve_actions(const Controls& controls,
                                           const std::vector<std::string>& held_buttons,
                                           const std::vector<int>& held_keys,
                                           const std::vector<std::pair<std::string,double>>& axes) {
  const auto held=[&](const std::string& button){
    return std::find(held_buttons.begin(),held_buttons.end(),button)!=held_buttons.end();
  };
  const auto reading=[&](const std::string& name){
    for(const auto& entry:axes)if(entry.first==name)return entry.second;
    return 0.;
  };
  // A binding fires from whichever of its three inputs is active. The key is an
  // alternative to the buttons and not a condition on them: the same binding is how
  // a profile says "R1 on the controller, or I on the keyboard", and requiring both
  // would leave keyboard practice unable to reach any mechanism.
  const auto by_buttons=[&](const ActionBinding& binding){
    if(binding.buttons.empty()||!binding.axis.empty())return false;
    for(const auto& button:binding.buttons)if(!held(button))return false;
    return true;
  };
  const auto by_key=[&](const ActionBinding& binding){
    return binding.key!=0 && std::find(held_keys.begin(),held_keys.end(),binding.key)!=held_keys.end();
  };
  const auto by_axis=[&](const ActionBinding& binding){
    return !binding.axis.empty() && std::abs(reading(binding.axis))>=binding.deadband;
  };
  const auto matches=[&](const ActionBinding& binding){
    return by_axis(binding)||by_buttons(binding)||by_key(binding);
  };
  std::vector<bool> firing(controls.actions.size(),false);
  for(size_t i=0;i<controls.actions.size();++i)firing[i]=matches(controls.actions[i]);
  // Shadowing is about buttons only. A binding reached by its key or its axis is not
  // part of any chord, so it neither shadows nor is shadowed.
  for(size_t i=0;i<controls.actions.size();++i){
    if(!firing[i]||!by_buttons(controls.actions[i]))continue;
    const auto& mine=controls.actions[i].buttons;
    for(size_t k=0;k<controls.actions.size();++k){
      if(k==i||!by_buttons(controls.actions[k]))continue;
      const auto& theirs=controls.actions[k].buttons;
      if(theirs.size()<=mine.size())continue;
      const bool superset=std::all_of(mine.begin(),mine.end(),[&](const std::string& button){
        return std::find(theirs.begin(),theirs.end(),button)!=theirs.end();});
      if(superset){firing[i]=false;break;}
    }
  }
  std::vector<ActionCommand> requests;
  for(size_t i=0;i<controls.actions.size();++i){
    if(!firing[i])continue;
    const auto& binding=controls.actions[i];
    auto existing=std::find_if(requests.begin(),requests.end(),
                               [&](const ActionCommand& r){return r.name==binding.action;});
    if(existing==requests.end()){requests.push_back({binding.action,0,false,0});existing=requests.end()-1;}
    if(binding.toggle)existing->toggle=true;
    else if(binding.latch){existing->latch=true;existing->target=binding.target;}
    else if(!binding.axis.empty()){
      // An axis is proportional: how far the stick is pushed is how hard the joint
      // runs. The deadband is already past, so the travel beyond it is rescaled to
      // the full range rather than starting at a step.
      const double raw=std::clamp(reading(binding.axis),-1.0,1.0);
      const double span=std::max(1e-6,1-binding.deadband);
      const double shaped=std::copysign(std::min(1.,(std::abs(raw)-binding.deadband)/span),raw);
      existing->value=std::clamp(existing->value+shaped*binding.value,-1.0,1.0);
    }
    // Opposed jogs on one action cancel, the way holding both lift buttons does.
    else existing->value=std::clamp(existing->value+binding.value,-1.0,1.0);
  }
  return requests;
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
  return {.forward=-field_x * s + field_y * c,
          .strafe=field_x * c + field_y * s,.turn=turn};
}
void DriverInput::reset(const State& state) {
  target_heading_ = state.heading_rad;
  integral_ = previous_error_ = settle_timer_ = 0;
  holding_ = false; initialised_ = true; had_turn_input_ = false; awaiting_rest_ = false;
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
    // After a turn the heading target is re-armed, and taken where the robot comes
    // to rest, not where the stick was let go. A robot keeps turning after release
    // (a coasting drive can carry on for half a turn); a target fixed at the release
    // heading made the hold drive it back through the whole overshoot, which showed
    // as a robot yawing back tens of degrees at rest with every command at zero.
    // At rest means turning slower than tolerance_deg per settle_s -- slow enough to
    // stay inside the tolerance for the settle time -- continuously for settle_s.
    if (had_turn_input_) {
      had_turn_input_ = false;
      awaiting_rest_ = true;
      integral_ = previous_error_ = 0;
      settle_timer_ = hold.settle_s;
    }
    if (awaiting_rest_) {
      const double rest_rate = hold.tolerance_deg * pi / 180 / std::max(hold.settle_s, dt);
      if (std::abs(state.yaw_rate_rad_s) > rest_rate) settle_timer_ = hold.settle_s;
      else settle_timer_ = std::max(0.0, settle_timer_ - dt);
      target_heading_ = state.heading_rad;
      if (settle_timer_ <= 0) awaiting_rest_ = false;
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
  if (!controls.field_centric) return {.forward=forward * scale,
                                       .strafe=strafe * scale,.turn=turn * scale};
  // Field-centric: the stick points where the driver looks, not where the robot faces.
  auto command = to_robot_frame(strafe, forward, turn, state.heading_rad);
  return {.forward=command.forward * scale,.strafe=command.strafe * scale,
          .turn=command.turn * scale};
}
}
