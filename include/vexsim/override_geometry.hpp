#pragma once
#include "vexsim/field.hpp"
namespace vexsim {
std::string override_assets();
std::string override_piece(const PieceType& type, const PieceInstance& piece);
std::string override_structure(const Structure& structure);
std::string override_loader_mount();
std::string override_toggle(const Toggle& toggle);
std::string override_tape(double side);
}
