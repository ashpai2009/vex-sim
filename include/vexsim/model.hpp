#pragma once
#include "vexsim/config.hpp"
#include <string>
namespace vexsim {
// MJCF assembly is separate from stepping/contact forces so visual detail can
// evolve without changing rigid-body state integration.
std::string make_model(const Config& config);
std::string mesh_vfs_name(const VisualMesh& mesh, size_t index);
// Reflected rotor inertia at an imported joint: kg m^2 for a hinge, kg for a
// slide. Exposed so a profile can be checked against it without compiling a model.
double body_armature(const BodySpec& body);
// The motors' rotor inertia referred to the joint, kg m^2 or kg: what a series-
// elastic joint's simulated rotor carries.
double rotor_inertia(const BodySpec& body);
// A spool body's string geometry at `travel` metres above the bottom of its range:
// spool turns wound, motor radians turned, and motor radians per metre there.
double spool_turns(const SpoolSpec& spool, double travel);
double spool_motor_angle(const SpoolSpec& spool, double travel);
double spool_leverage(const SpoolSpec& spool, double travel);
}
