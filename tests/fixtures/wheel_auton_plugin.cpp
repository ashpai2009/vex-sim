#include "vexsim/auton_plugin.h"

namespace {double start_y;}
extern "C" int vexsim_auton_abi(void){return VEXSIM_AUTON_ABI_VERSION;}
extern "C" int vexsim_auton_reset(const vexsim_auton_state* state){
  start_y=state->y_m;return 0;
}
extern "C" int vexsim_auton_step(const vexsim_auton_state* state,double,
                                vexsim_auton_command* command){
  if(state->wheel_count!=4)return -1;
  if(state->y_m-start_y>.20)return 0;
  command->wheel_override_count=4;
  for(unsigned i=0;i<4;++i)command->wheel_effort[i]=.38;
  // forward is deliberately zero: this run only moves if direct wheel commands
  // reach the physical motor model rather than being remixed or ignored.
  return 1;
}
