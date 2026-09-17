#pragma once
#include "vexsim/config.hpp"
#include <string>
namespace vexsim {
// MJCF assembly is separate from stepping/contact forces so visual detail can
// evolve without changing rigid-body state integration.
std::string make_model(const Config& config);
std::string mesh_vfs_name(const VisualMesh& mesh, size_t index);
}
