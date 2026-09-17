#include "vexsim/model.hpp"
#include "vexsim/simulation.hpp"
#include "vexsim/field.hpp"
#include "vexsim/visuals.hpp"
#include <cmath>
#include <algorithm>
#include <cctype>
#include <iomanip>
#include <locale>
#include <sstream>
#include <vector>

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
    << "<material name='floor_mat' texture='floor_tex' texrepeat='1 1' texuniform='true' specular='.08' shininess='.1'/>" << visual_materials() << robot.assets << (c.has_field?field_assets(c.field):std::string{}) << mesh_assets(c) << "</asset><worldbody>"
    << "<light pos='-2 -2 3.7' dir='.25 .25 -1' directional='true' diffuse='.65 .63 .6' specular='.55 .55 .55' castshadow='true'/>"
    << "<light pos='2 1.5 3.5' dir='-.3 -.2 -1' directional='true' diffuse='.3 .34 .4' specular='.2 .2 .25' castshadow='false'/>"
    << (has_mesh(c,"field")?mesh_geoms(c,"field"):field_visuals(c)) << practice_room_visuals()
    << (c.has_field?field_mjcf(c.field):std::string{})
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
    << "' quat='" << std::cos(yaw / 2) << " 0 0 " << std::sin(yaw / 2) << "'><freejoint name='chassis_free'/>"
    << "<inertial pos='" << c.com_offset_m[0] << ' ' << c.com_offset_m[1] << ' ' << c.com_offset_m[2]
    << "' mass='" << mass << "' diaginertia='"
    << (c.has_chassis_inertia ? c.chassis_inertia_kg_m2[0] : mass * (c.length_m*c.length_m + c.height_m*c.height_m) / 12) << ' '
    << (c.has_chassis_inertia ? c.chassis_inertia_kg_m2[1] : mass * (c.width_m*c.width_m + c.height_m*c.height_m) / 12) << ' '
    << (c.has_chassis_inertia ? c.chassis_inertia_kg_m2[2] : mass * (c.width_m*c.width_m + c.length_m*c.length_m) / 12) << "'/>";
  {
    std::vector<CollisionBox> boxes=c.collision_boxes;
    if(boxes.empty())boxes.push_back({{c.width_m,c.length_m,c.height_m},{0,0,0}});
    for(size_t i=0;i<boxes.size();++i)
      x << "<geom name='chassis_box" << i << "' type='box' pos='" << boxes[i].position_m[0] << ' '
        << boxes[i].position_m[1] << ' ' << boxes[i].position_m[2] << "' size='" << boxes[i].size_m[0]/2
        << ' ' << boxes[i].size_m[1]/2 << ' ' << boxes[i].size_m[2]/2
        << "' group='3' rgba='.16 .38 .65 .2' contype='4' conaffinity='5'/>";
  }
  x << (has_mesh(c,"chassis")?mesh_geoms(c,"chassis"):robot.geoms);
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
  // Cascade lift and claw hang off the chassis. Visual rails are render-only;
  // only the carriage and claw mouth carry mass and collide.
  if(c.lift.enabled){
    const auto& l=c.lift;
    // A cascade's inner sections rise proportionally with the carriage. Each is a
    // real sliding body tied to the carriage joint, so the mechanism telescopes
    // instead of the whole assembly sliding as one block.
    const int stages=std::max(0,l.channels-1);
    // Stage bodies exist to be seen; the equality already transfers their load to
    // the carriage joint, so they stay light enough not to disturb its feedforward.
    const double stage_mass=.002;
    for(int i=1;i<=stages;++i){
      const double height=l.size_m[2]*(1.6-.12*i);
      x << "<body name='lift_stage" << i << "' pos='" << l.position_m[0] << ' ' << l.position_m[1] << ' '
        << l.position_m[2]-l.size_m[2]/2 << "'>"
        << "<joint name='lift_stage" << i << "_slide' type='slide' axis='0 0 1' range='-0.001 " << l.travel_m
        << "' limited='true'/>"
        << "<inertial pos='0 0 0' mass='" << stage_mass << "' diaginertia='"
        << stage_mass*height*height/12 << ' ' << stage_mass*height*height/12 << ' ' << stage_mass*.001 << "'/>";
      for(int side=-1;side<=1;side+=2)
        x << "<geom name='lift_stage" << i << "_rail" << (side>0?1:0) << "' type='box' pos='"
          << side*(l.size_m[0]/2+.006+.008*i) << " 0 " << height/2 << "' size='.007 .018 " << height/2
          << "' rgba='" << (.74-.04*i) << ' ' << (.76-.04*i) << ' ' << (.79-.04*i)
          << " 1' material='aluminum' contype='0' conaffinity='0' mass='0' group='1'/>";
      x << "</body>";
    }
    const double mass=l.carriage_mass_kg-(c.claw.enabled?c.claw.mass_kg:0)-stage_mass*stages;
    x << "<body name='lift' pos='" << l.position_m[0] << ' ' << l.position_m[1] << ' ' << l.position_m[2] << "'>"
      << "<joint name='lift_slide' type='slide' axis='0 0 1' range='0 " << l.travel_m
      << "' damping='" << l.damping_n_s_m << "' limited='true'/>"
      << "<inertial pos='0 0 0' mass='" << std::max(.05,mass) << "' diaginertia='"
      << mass*(l.size_m[1]*l.size_m[1]+l.size_m[2]*l.size_m[2])/12 << ' '
      << mass*(l.size_m[0]*l.size_m[0]+l.size_m[2]*l.size_m[2])/12 << ' '
      << mass*(l.size_m[0]*l.size_m[0]+l.size_m[1]*l.size_m[1])/12 << "'/>"
      << "<geom name='lift_carriage' type='box' size='" << l.size_m[0]/2 << ' ' << l.size_m[1]/2 << ' ' << l.size_m[2]/2
      << "' rgba='.62 .64 .68 1' material='aluminum' contype='4' conaffinity='5' mass='0' group='1'/>";
    if(c.claw.enabled){
      const auto& w=c.claw;
      const double claw_thickness=.03;
      x << "<body name='claw' pos='" << w.position_m[0] << ' ' << w.position_m[1] << ' ' << w.position_m[2] << "'>"
        << "<joint name='claw_hinge' type='hinge' axis='1 0 0' range='" << radians(w.min_angle_deg) << ' '
        << radians(w.max_angle_deg) << "' damping='" << w.damping_nm_s << "' limited='true'/>"
        // Inertia of a plate of real thickness, so the triangle inequality holds strictly.
        << "<inertial pos='0 " << w.length_m/2 << " 0' mass='" << w.mass_kg << "' diaginertia='"
        << w.mass_kg*(w.length_m*w.length_m+claw_thickness*claw_thickness)/12 << ' '
        << w.mass_kg*(w.width_m*w.width_m+claw_thickness*claw_thickness)/12 << ' '
        << w.mass_kg*(w.length_m*w.length_m+w.width_m*w.width_m)/12 << "'/>"
        // Mouth opens along +Y at 0 degrees, and points at the floor at -90.
        << "<geom name='claw_mouth' type='box' pos='0 " << w.length_m/2 << " 0' size='" << w.width_m/2 << ' '
        << w.length_m/2 << " .012' rgba='.85 .35 .12 1' contype='4' conaffinity='5' mass='0' group='1'/>"
        << "<geom name='claw_finger0' type='box' pos='" << w.width_m/2 << ' ' << w.length_m*.8 << " .03' size='.006 "
        << w.length_m*.2 << " .03' rgba='.85 .35 .12 1' contype='0' conaffinity='0' mass='0' group='1'/>"
        << "<geom name='claw_finger1' type='box' pos='" << -w.width_m/2 << ' ' << w.length_m*.8 << " .03' size='.006 "
        << w.length_m*.2 << " .03' rgba='.85 .35 .12 1' contype='0' conaffinity='0' mass='0' group='1'/>"
        << "<site name='claw_grip' pos='0 " << w.length_m*.85 << " 0' size='.01' rgba='.2 .9 .3 .35' group='3'/>"
        << "</body>";
    }
    x << "</body>";
  }
  x << "</body></worldbody><contact>";
  // Mechanism bodies are not the chassis' direct children, so MuJoCo's parent
  // filter does not cover them; without this the claw fights the chassis proxy.
  if(c.lift.enabled){
    x << "<exclude body1='chassis' body2='lift'/>";
    if(c.claw.enabled)x << "<exclude body1='chassis' body2='claw'/>";
    for(int i=0;i<4;++i){
      x << "<exclude body1='wheel" << i << "' body2='lift'/>";
      if(c.claw.enabled)x << "<exclude body1='wheel" << i << "' body2='claw'/>";
    }
  }
  for (size_t i = 0; i < 4; ++i)
    x << "<pair geom1='floor' geom2='support" << i << "' condim='1' solref='" << c.contact_time_s << " 1'/>";
  x << "</contact>";
  if(c.lift.enabled&&c.lift.channels>1){
    x << "<equality>";
    const int stages=c.lift.channels-1;
    for(int i=1;i<=stages;++i)
      x << "<joint name='lift_stage" << i << "_link' joint1='lift_stage" << i << "_slide' joint2='lift_slide'"
        << " polycoef='0 " << static_cast<double>(i)/(stages+1) << " 0 0 0'/>";
    x << "</equality>";
  }
  x << "</mujoco>";
  return x.str();
}
}
