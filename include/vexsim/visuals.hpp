#pragma once
#include "vexsim/config.hpp"
#include <string>
#include <mujoco/mujoco.h>
namespace vexsim {
std::string visual_materials();
std::string robot_visuals(const Config& config);
std::string wheel_visuals(const Config& config, const WheelConfig& wheel);
std::string field_visuals(const Config& config);
std::string practice_room_visuals();
void apply_surface_textures(mjModel* model);
}
