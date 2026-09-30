#include "vexsim/auton_plugin.h"
#include "sample_drive_library.hpp"

namespace { SampleDriveLibrary drive; }
extern "C" int vexsim_auton_abi(void) { return VEXSIM_AUTON_ABI_VERSION; }
extern "C" int vexsim_auton_reset(const vexsim_auton_state* state) {
  drive.reset(state->y_m);return 0;
}
extern "C" int vexsim_auton_step(const vexsim_auton_state* state,double,
                                vexsim_auton_command* command) {
  command->forward=drive.command(state->y_m);
  return command->forward>0?1:0;
}
