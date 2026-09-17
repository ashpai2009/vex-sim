#pragma once
#include "vexsim/config.hpp"
#include <string>
namespace vexsim {
std::string visual_materials();
std::string robot_visuals(const Config& config);
std::string wheel_visuals(const Config& config, const WheelConfig& wheel);
}
