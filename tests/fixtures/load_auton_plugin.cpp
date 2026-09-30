#include "vexsim/auton_plugin.h"

namespace {bool sent;}
extern "C" int vexsim_auton_abi(void){return VEXSIM_AUTON_ABI_VERSION;}
extern "C" int vexsim_auton_reset(const vexsim_auton_state*){sent=false;return 0;}
extern "C" int vexsim_auton_step(const vexsim_auton_state*,double,
                                vexsim_auton_command* command){
  if(sent)return 0;
  sent=true;command->load_kind=3;command->load_loader=0;
  return 1;
}
