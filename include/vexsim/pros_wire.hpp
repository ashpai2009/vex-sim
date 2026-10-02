#pragma once
#include "vexsim/auton_plugin.h"
#include <cstdint>

namespace vexsim::pros_wire {
constexpr std::uint32_t magic=0x50524f53; // PROS
constexpr std::uint32_t version=2; // 2: wheel stop modes in the command
struct Frame {
  std::uint32_t tag{magic},protocol{version};
  vexsim_auton_state sensors{};
  double dt_s{};
};
struct Reply {
  std::uint32_t tag{magic};
  std::int32_t status{}; // 1 running, 0 finished, -1 failed
  vexsim_auton_command command{};
};
}
