#include "vexsim/auton_plugin.h"

extern "C" int vexsim_auton_abi(void){
#ifdef VEXSIM_TEST_OLD_ABI
  return VEXSIM_AUTON_ABI_VERSION-1;
#else
  return VEXSIM_AUTON_ABI_VERSION;
#endif
}
extern "C" int vexsim_auton_reset(const vexsim_auton_state*){return 0;}
extern "C" int vexsim_auton_step(const vexsim_auton_state*,double,
                                vexsim_auton_command* command){
  command->forward=1.5; // Deliberately outside the motor command's safe range.
  return 1;
}
