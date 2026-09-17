#pragma once
#include "vexsim/config.hpp"
#include <string>
#include <mujoco/mujoco.h>
namespace vexsim {
struct VisualParts {std::string assets, geoms;};
std::string visual_materials();
VisualParts robot_visuals(const Config& config);
std::string wheel_visuals(const Config& config, const WheelConfig& wheel);
std::string field_visuals(const Config& config);
std::string practice_room_visuals();
void apply_surface_textures(mjModel* model);
}
