#include "vexsim/model.hpp"
#include "vexsim/simulation.hpp"
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>

namespace vexsim {
std::string make_model(const Config& c) {
  std::ostringstream x;
  x.imbue(std::locale::classic()); x << std::setprecision(17);
  x << "<mujoco model='vexsim'><compiler angle='radian'/>"
    << "<option timestep='" << c.timestep_s << "' gravity='0 0 " << -c.gravity_m_s2
    << "' integrator='implicitfast' cone='elliptic' iterations='100' tolerance='1e-10'/>"
    << "<default><geom solref='" << c.contact_time_s << " 1' friction='" << c.collision_friction
    << " 0.005 0.0001'/></default><asset>"
    << "<texture name='floor_tex' type='2d' builtin='checker' rgb1='.23 .24 .25' rgb2='.28 .29 .30' width='256' height='256'/>"
    << "<material name='floor_mat' texture='floor_tex' texrepeat='6 6' texuniform='true'/></asset><worldbody>"
    << "<light pos='0 0 4' dir='0 0 -1' diffuse='.8 .8 .8'/>"
    << "<geom name='floor' type='box' pos='0 0 -.05' size='" << c.field_side_m / 2 << ' ' << c.field_side_m / 2
    << " .05' material='floor_mat' contype='1' conaffinity='6'/>";
  const double side = c.field_side_m / 2, thick = c.wall_thickness_m / 2;
  for (int i = 0; i < 4; ++i) {
    const bool along_x = i < 2;
    const double position = (i % 2 ? -1 : 1) * (side + thick);
    x << "<geom name='wall" << i << "' type='box' pos='" << (along_x ? position : 0) << ' '
      << (along_x ? 0 : position) << ' ' << c.wall_height_m / 2 << "' size='"
      << (along_x ? thick : side + c.wall_thickness_m) << ' ' << (along_x ? side : thick) << ' '
      << c.wall_height_m / 2 << "' rgba='.65 .68 .72 1' contype='4' conaffinity='6'/>";
  }
  const double yaw = radians(c.start_heading_deg);
  const double mass = c.mass_kg - 4 * c.wheel_mass_kg;
  x << "<body name='chassis' pos='" << c.start_x_m << ' ' << c.start_y_m << ' ' << c.start_z_m
    << "' quat='" << std::cos(yaw / 2) << " 0 0 " << std::sin(yaw / 2) << "'><freejoint/>"
    << "<inertial pos='0 0 0' mass='" << mass << "' diaginertia='"
    << mass * (c.length_m*c.length_m + c.height_m*c.height_m) / 12 << ' '
    << mass * (c.width_m*c.width_m + c.height_m*c.height_m) / 12 << ' '
    << mass * (c.width_m*c.width_m + c.length_m*c.length_m) / 12 << "'/>"
    << "<geom name='chassis_box' type='box' size='" << c.width_m/2 << ' ' << c.length_m/2 << ' ' << c.height_m/2
    << "' rgba='.16 .38 .65 1' contype='4' conaffinity='5'/>"
    << "<geom type='box' pos='0 " << c.length_m*.35 << ' ' << c.height_m*.51
    << "' size='.035 .015 .002' rgba='1 .75 .2 1' contype='0' conaffinity='0'/>";
  for (size_t i = 0; i < 4; ++i) {
    const auto& w = c.wheels[i];
    const double dx = std::cos(radians(w.drive_angle_deg)), dy = std::sin(radians(w.drive_angle_deg));
    const double ax = -dy, ay = dx;
    const double q = std::sqrt(.5);
    x << "<body name='wheel" << i << "' pos='" << w.x_m << ' ' << w.y_m << ' ' << c.wheel_offset_z_m << "'>"
      << "<joint name='hinge" << i << "' type='hinge' axis='" << ax << ' ' << ay << " 0' armature='"
      << c.reflected_inertia_kg_m2 << "'/>"
      << "<inertial pos='0 0 0' quat='" << q << ' ' << -ay*q << ' ' << ax*q << " 0' mass='"
      << c.wheel_mass_kg << "' diaginertia='" << c.wheel_radial_inertia_kg_m2 << ' ' << c.wheel_radial_inertia_kg_m2
      << ' ' << c.wheel_axial_inertia_kg_m2 << "'/>"
      << "<geom type='cylinder' size='" << c.wheel_radius_m << ' ' << c.wheel_width_m/2 << "' zaxis='"
      << ax << ' ' << ay << " 0' rgba='.12 .12 .13 1' contype='0' conaffinity='0'/>"
      << "<geom type='sphere' size='" << c.wheel_radius_m * .15 << "' pos='" << dx*c.wheel_radius_m*.75
      << ' ' << dy*c.wheel_radius_m*.75 << " 0' rgba='1 .6 .15 1' contype='0' conaffinity='0'/>"
      << "<geom name='support" << i << "' group='3' type='sphere' size='" << c.wheel_radius_m
      << "' rgba='.3 .9 .3 .3' condim='1' contype='2' conaffinity='5'/></body>";
  }
  x << "</body></worldbody><contact>";
  for (size_t i = 0; i < 4; ++i)
    x << "<pair geom1='floor' geom2='support" << i << "' condim='1' solref='" << c.contact_time_s << " 1'/>";
  x << "</contact></mujoco>";
  return x.str();
}
}
