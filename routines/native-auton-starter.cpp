// Copy this into your robot package and edit the control law. Build/run with:
// ./sim code-run --headless robots/example/robot.json routines/native-auton-starter.cpp
#include "vexsim/auton_plugin.h"

namespace { double start_s{}; }
extern "C" int vexsim_auton_abi(void) { return VEXSIM_AUTON_ABI_VERSION; }
extern "C" int vexsim_auton_reset(const vexsim_auton_state* state) {
  start_s = state->time_s;
  return 0;
}
extern "C" int vexsim_auton_step(const vexsim_auton_state* state, double,
                                vexsim_auton_command* command) {
  const double elapsed = state->time_s - start_s;
  if (elapsed < 1.0) command->forward = 0.35;
  else if (elapsed < 1.6) command->turn = 0.3;
  else return 0;
  return 1;
}
