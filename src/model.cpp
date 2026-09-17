#include "vexsim/model.hpp"
#include "vexsim/simulation.hpp"
#include "vexsim/visuals.hpp"
#include <cmath>
#include <algorithm>
#include <cctype>
#include <iomanip>
#include <locale>
#include <sstream>

namespace vexsim {
std::string mesh_vfs_name(const VisualMesh& mesh,size_t index){
  auto extension=mesh.file.extension().string();
  std::transform(extension.begin(),extension.end(),extension.begin(),[](unsigned char v){return static_cast<char>(std::tolower(v));});
  return "visual_"+std::to_string(index)+extension;
}
static bool has_mesh(const Config& c,const std::string& body){
  return std::any_of(c.visual_meshes.begin(),c.visual_meshes.end(),[&](const auto& mesh){return mesh.body==body;});
}
static std::string mesh_assets(const Config& c){
  std::ostringstream out;out.imbue(std::locale::classic());out<<std::setprecision(17);
  for(size_t i=0;i<c.visual_meshes.size();++i){const auto& mesh=c.visual_meshes[i];
    out<<"<mesh name='imported"<<i<<"' file='"<<mesh_vfs_name(mesh,i)<<"' scale='"<<mesh.scale[0]<<' '<<mesh.scale[1]<<' '<<mesh.scale[2]<<"'/>";
  }
  return out.str();
}
static std::string mesh_geoms(const Config& c,const std::string& body){
  std::ostringstream out;out.imbue(std::locale::classic());out<<std::setprecision(17);
  for(size_t i=0;i<c.visual_meshes.size();++i){const auto& m=c.visual_meshes[i];if(m.body!=body)continue;
    out<<"<geom name='imported_geom"<<i<<"' type='mesh' mesh='imported"<<i<<"' pos='"<<m.position_m[0]<<' '<<m.position_m[1]<<' '<<m.position_m[2]
      <<"' euler='"<<radians(m.rotation_deg[0])<<' '<<radians(m.rotation_deg[1])<<' '<<radians(m.rotation_deg[2])<<"' rgba='"
      <<m.rgba[0]<<' '<<m.rgba[1]<<' '<<m.rgba[2]<<' '<<m.rgba[3]<<"' material='aluminum' contype='0' conaffinity='0' mass='0' group='2'/>";
  }
  return out.str();
}
std::string make_model(const Config& c) {
  const auto robot=has_mesh(c,"chassis")?VisualParts{}:robot_visuals(c);
  std::ostringstream x;
  x.imbue(std::locale::classic()); x << std::setprecision(17);
  x << "<mujoco model='vexsim'><compiler angle='radian'/>"
    << "<statistic extent='4' center='0 0 0'/>"
    << "<visual><global fovy='50'/><quality shadowsize='2048' numslices='40' numstacks='12' numquads='8'/>"
    << "<headlight ambient='.25 .25 .28' diffuse='.22 .22 .24' specular='.25 .25 .25'/></visual>"
    << "<option timestep='" << c.timestep_s << "' gravity='0 0 " << -c.gravity_m_s2
    << "' integrator='implicitfast' cone='elliptic' iterations='100' tolerance='1e-10'/>"
    << "<default><geom solref='" << c.contact_time_s << " 1' friction='" << c.collision_friction
    << " 0.005 0.0001'/></default><asset>"
    << "<texture name='floor_tex' type='2d' builtin='flat' rgb1='.4 .4 .4' width='512' height='512'/>"
    << "<material name='floor_mat' texture='floor_tex' texrepeat='1 1' texuniform='true' specular='.08' shininess='.1'/>" << visual_materials() << robot.assets << mesh_assets(c) << "</asset><worldbody>"
    << "<light pos='-2 -2 3.7' dir='.25 .25 -1' directional='true' diffuse='.65 .63 .6' specular='.55 .55 .55' castshadow='true'/>"
    << "<light pos='2 1.5 3.5' dir='-.3 -.2 -1' directional='true' diffuse='.3 .34 .4' specular='.2 .2 .25' castshadow='false'/>"
    << (has_mesh(c,"field")?mesh_geoms(c,"field"):field_visuals(c)) << practice_room_visuals()
    << "<geom name='floor' type='box' pos='0 0 -.05' size='" << c.field_side_m / 2 << ' ' << c.field_side_m / 2
    << " .05' group='3' rgba='.3 .9 .3 .2' contype='1' conaffinity='6'/>";
  const double side = c.field_side_m / 2, thick = c.wall_thickness_m / 2;
  for (int i = 0; i < 4; ++i) {
    const bool along_x = i < 2;
    const double position = (i % 2 ? -1 : 1) * (side + thick);
    x << "<geom name='wall" << i << "' type='box' pos='" << (along_x ? position : 0) << ' '
      << (along_x ? 0 : position) << ' ' << c.wall_height_m / 2 << "' size='"
      << (along_x ? thick : side + c.wall_thickness_m) << ' ' << (along_x ? side : thick) << ' '
      << c.wall_height_m / 2 << "' group='3' rgba='.65 .68 .72 .2' contype='4' conaffinity='6'/>";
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
    << "' group='3' rgba='.16 .38 .65 .2' contype='4' conaffinity='5'/>" << (has_mesh(c,"chassis")?mesh_geoms(c,"chassis"):robot.geoms);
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
      << (has_mesh(c,"wheel"+std::to_string(i))?mesh_geoms(c,"wheel"+std::to_string(i)):(c.cad_preview?std::string{}:wheel_visuals(c,w)))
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
