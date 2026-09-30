#include "vexsim/auton_plugin.h"
#include <cmath>
#include <cstring>

extern "C" int vexsim_auton_abi(void){return VEXSIM_AUTON_ABI_VERSION;}
extern "C" int vexsim_auton_reset(const vexsim_auton_state*){return 0;}
extern "C" int vexsim_auton_step(const vexsim_auton_state* state,double,
                                vexsim_auton_command* command){
  for(uint32_t i=0;i<state->joint_count;++i)if(std::strcmp(state->joints[i].name,"arm")==0){
    if(std::abs(state->joints[i].position-30)<2)return 0;
    command->action_count=1;
    std::strcpy(command->actions[0].name,"arm");
    command->actions[0].latch=1;
    command->actions[0].target=30;
    return 1;
  }
  return -1; // A wrong robot profile must not look like a successful run.
}
