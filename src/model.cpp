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
static std::string format(double value){
  std::ostringstream out;out.imbue(std::locale::classic());out<<std::setprecision(17)<<value;return out.str();
}
static std::string mesh_assets(const Config& c){
  std::ostringstream out;out.imbue(std::locale::classic());out<<std::setprecision(17);
  for(size_t i=0;i<c.visual_meshes.size();++i){const auto& mesh=c.visual_meshes[i];
    out<<"<mesh inertia='shell' name='imported"<<i<<"' file='"<<mesh_vfs_name(mesh,i)<<"' scale='"<<mesh.scale[0]<<' '<<mesh.scale[1]<<' '<<mesh.scale[2]<<"'/>";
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
// Bit 8 belongs to the claw and whatever it grips with, and nothing else uses
// it. A Pin the claw is holding drops that bit so it stops colliding with the
// jaws it is being squeezed by, without becoming transparent to the field, the
// chassis or the other pieces. The real gripper is a pair of flexwheels that
// deform around a Pin; rigid cylinders cannot, and a captured Pin held at the
// grip point otherwise sits 1-3 cm inside them, which the solver cannot resolve.
static constexpr const char* claw_contype = "8";
static constexpr const char* claw_conaffinity = "5";
static std::string claw_aperture_assets(const Config& c){
  const auto& w=c.claw;if(w.aperture_radius_m<=0)return {};
  std::ostringstream out;out.imbue(std::locale::classic());out<<std::setprecision(17);
  constexpr int sectors=16;const double inner=w.aperture_radius_m/std::cos(pi/sectors);
  for(int i=0;i<sectors;++i){
    out<<"<mesh name='claw_aperture"<<i<<"' vertex='";
    for(int end:{-1,1})for(int edge=0;edge<2;++edge)for(int outer=0;outer<2;++outer){
      const double a=2*pi*(i+edge)/sectors+pi/sectors,x=std::cos(a),y=std::sin(a);
      const double r=outer?std::min(w.aperture_frame.size_m[0]/(2*std::abs(x)),w.aperture_frame.size_m[1]/(2*std::abs(y))):inner;
      out<<r*x<<' '<<r*y<<' '<<end*w.aperture_frame.size_m[2]/2<<' ';
    }
    out<<"'/>";
  }
  return out.str();
}
static std::string lift_proxies(const std::vector<CollisionBox>& boxes,const std::string& name){
  std::ostringstream out;out.imbue(std::locale::classic());out<<std::setprecision(17);
  for(size_t i=0;i<boxes.size();++i){const auto& b=boxes[i];
    out<<"<geom name='"<<name<<i<<"' type='box' pos='"<<b.position_m[0]<<' '<<b.position_m[1]<<' '<<b.position_m[2]
      <<"' euler='0 0 "<<radians(b.heading_deg)<<"' size='"<<b.size_m[0]/2<<' '<<b.size_m[1]/2<<' '<<b.size_m[2]/2
      <<"' contype='4' conaffinity='17' mass='0' group='3'/>";
  }
  return out.str();
}
static std::string claw_proxies(const Config& c){
  std::ostringstream out;out.imbue(std::locale::classic());out<<std::setprecision(17);
  if(c.claw.aperture_radius_m>0){const auto& p=c.claw.aperture_frame.position_m;
    for(int i=0;i<16;++i)out<<"<geom name='claw_frame"<<i<<"' type='mesh' mesh='claw_aperture"<<i
      // The rigid rim keeps physical contact while flexible roller contacts
      // alone are represented by the scoped grip compliance filter.
      <<"' pos='"<<p[0]<<' '<<p[1]<<' '<<p[2]<<"' contype='4' conaffinity='17' mass='0' group='3'/>";
    return out.str();
  }
  for(size_t i=0;i<c.claw.collision_boxes.size();++i){const auto& b=c.claw.collision_boxes[i];
    out<<"<geom name='claw_frame"<<i<<"' type='box' pos='"<<b.position_m[0]<<' '<<b.position_m[1]<<' '<<b.position_m[2]
      <<"' euler='0 0 "<<radians(b.heading_deg)<<"' size='"<<b.size_m[0]/2<<' '<<b.size_m[1]/2<<' '<<b.size_m[2]/2<<"' contype='8' conaffinity='5' mass='0' group='3'/>";
  }
  if(c.claw.collision_boxes.empty()&&has_mesh(c,"claw"))out<<"<geom name='claw_collision' type='box' pos='0 "<<c.claw.length_m/2
    <<" 0' size='"<<c.claw.width_m/2<<' '<<c.claw.length_m/2<<" .012' contype='8' conaffinity='5' mass='0' group='3'/>";
  return out.str();
}
static std::string flex_rollers(const Config& c,const std::string& parent){
  std::ostringstream x;x.imbue(std::locale::classic());x<<std::setprecision(17);
  for(const auto& r:c.rollers)if(r.parent==parent){
    x<<"<body name='"<<r.name<<"' pos='"<<r.position_m[0]<<' '<<r.position_m[1]<<' '<<r.position_m[2]<<"'>"
     <<"<joint name='"<<r.name<<"_hinge' type='hinge' axis='1 0 0' damping='.0001' armature='.00002'/>"
     <<"<inertial pos='0 0 0' mass='"<<r.mass_kg<<"' diaginertia='"<<r.mass_kg*r.radius_m*r.radius_m/2<<' '
     <<r.mass_kg*(3*r.radius_m*r.radius_m+r.width_m*r.width_m)/12<<' '<<r.mass_kg*(3*r.radius_m*r.radius_m+r.width_m*r.width_m)/12<<"'/>"
     <<"<geom name='"<<r.name<<"_contact' type='cylinder' size='"<<r.radius_m<<' '<<r.width_m/2
     <<"' quat='.70710678118 0 .70710678118 0' rgba='.82 .85 .80 1' friction='1.4 .005 .0001' contype='"
     <<(parent=="claw"?claw_contype:"4")<<"' conaffinity='"<<(parent=="claw"?claw_conaffinity:"17")<<"' mass='0' group='3'/>";
    if(has_mesh(c,r.name))x<<mesh_geoms(c,r.name);
    else{
      x<<"<geom type='cylinder' size='"<<r.radius_m<<' '<<r.width_m/2<<"' quat='.70710678118 0 .70710678118 0' rgba='.86 .88 .79 1' contype='0' conaffinity='0' mass='0' group='2'/>";
      for(int i=0;i<12;++i){const double a=2*pi*i/12;
        x<<"<geom type='capsule' fromto='"<<-r.width_m/2<<' '<<r.radius_m*.92*std::cos(a)<<' '<<r.radius_m*.92*std::sin(a)<<' '
         <<r.width_m/2<<' '<<r.radius_m*.92*std::cos(a)<<' '<<r.radius_m*.92*std::sin(a)<<"' size='.002' rgba='.67 .71 .64 1' contype='0' conaffinity='0' mass='0' group='2'/>";}
    }
    x<<"</body>";
  }
  return x.str();
}
std::string make_model(const Config& c) {
  const bool cad_robot=has_mesh(c,"chassis");
  const auto robot=cad_robot?VisualParts{}:robot_visuals(c);
  std::ostringstream x;
  x.imbue(std::locale::classic()); x << std::setprecision(17);
  x << "<mujoco model='vexsim'><compiler angle='radian'/><size nuserdata='3'/>"
    << "<statistic extent='4' center='0 0 0'/>"
    << "<visual><global fovy='50'/><quality offsamples='0' shadowsize='2048' numslices='40' numstacks='12' numquads='8'/>"
    << "<headlight ambient='.22 .24 .30' diffuse='.27 .28 .31' specular='.24 .25 .28'/></visual>"
    << "<option timestep='" << c.timestep_s << "' gravity='0 0 " << -c.gravity_m_s2
    << (c.has_field&&c.field.game=="Override"?"' sleep_tolerance='"+format(c.sleep_tolerance):"") << "' integrator='implicitfast' cone='elliptic' iterations='"<<(c.has_field&&c.field.game=="Override"?40:100)<<"' tolerance='"<<(c.has_field&&c.field.game=="Override"?"1e-6":"1e-10")<<"'>"<<(c.has_field&&c.field.game=="Override"?"<flag sleep='enable'/>":"")<<"</option>"
    << "<default><geom solref='" << c.contact_time_s << " 1' friction='" << c.collision_friction
    << " 0.005 0.0001'/></default><asset>"
    << "<texture type='skybox' builtin='gradient' rgb1='.025 .035 .07' rgb2='.13 .16 .23' width='512' height='3072'/>"
    << "<texture name='floor_tex' type='2d' builtin='flat' rgb1='.4 .4 .4' width='512' height='512'/>"
    << "<material name='floor_mat' texture='floor_tex' texrepeat='1 1' texuniform='true' specular='.08' shininess='.1'/>" << visual_materials() << robot.assets << (c.has_field?field_assets(c.field):std::string{}) << mesh_assets(c) << claw_aperture_assets(c) << "</asset><worldbody>"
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
  double chassis_rollers=0;for(const auto& r:c.rollers)if(r.parent=="chassis")chassis_rollers+=r.mass_kg;
  const double mass = c.mass_kg - 4 * c.wheel_mass_kg - (c.lift.enabled?c.lift.carriage_mass_kg:0) - chassis_rollers;
  x << "<body name='chassis' sleep='never' pos='" << c.start_x_m << ' ' << c.start_y_m << ' ' << c.start_z_m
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
        << boxes[i].position_m[1] << ' ' << boxes[i].position_m[2] << "' euler='0 0 " << radians(boxes[i].heading_deg) << "' size='" << boxes[i].size_m[0]/2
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
  x<<flex_rollers(c,"chassis");
  // Cascade lift and claw hang off the chassis. Visual rails are render-only;
  // Explicit paired-rail proxies can replace the generic carriage contact box.
  if(c.lift.enabled){
    const auto& l=c.lift;
    // A cascade's inner sections rise proportionally with the carriage. Each is a
    // real sliding body tied to the carriage joint, so the mechanism telescopes
    // instead of the whole assembly sliding as one block.
    const int stages=std::max(0,l.channels-1);
    // Stage equality transfers the actual intermediate mass and gravity load.
    const double stage_mass=l.stage_mass_kg;
    for(int i=1;i<=stages;++i){
      const double height=l.size_m[2]*(1.6-.12*i);
      const auto size=l.stage_size_m==std::array<double,3>{}?std::array<double,3>{.09,.036,height}:l.stage_size_m;
      const auto center=l.stage_com_offset_m;
      x << "<body name='lift_stage" << i << "' pos='" << l.position_m[0] << ' ' << l.position_m[1] << ' '
        << l.position_m[2]-l.size_m[2]/2 << "'>"
        << "<joint name='lift_stage" << i << "_slide' type='slide' axis='0 0 1' range='-0.001 " << l.travel_m
        << "' limited='true'/>"
        << "<inertial pos='"<<center[0]<<' '<<center[1]<<' '<<center[2]<<"' mass='" << stage_mass << "' diaginertia='"
        << stage_mass*(size[1]*size[1]+size[2]*size[2])/12 << ' ' << stage_mass*(size[0]*size[0]+size[2]*size[2])/12
        << ' ' << stage_mass*(size[0]*size[0]+size[1]*size[1])/12 << "'/>";
      x << mesh_geoms(c,"lift_stage"+std::to_string(i));
      x << lift_proxies(l.stage_collision_boxes,"lift_stage"+std::to_string(i)+"_collision");
      for(int side=-1;side<=1;side+=2)
        if(!cad_robot && !has_mesh(c,"lift_stage"+std::to_string(i)))
        x << "<geom name='lift_stage" << i << "_rail" << (side>0?1:0) << "' type='box' pos='"
          << side*(l.size_m[0]/2+.006+.008*i) << " 0 " << height/2 << "' size='.007 .018 " << height/2
          << "' rgba='" << (.74-.04*i) << ' ' << (.76-.04*i) << ' ' << (.79-.04*i)
          << " 1' material='aluminum' contype='0' conaffinity='0' mass='0' group='1'/>";
      x << "</body>";
    }
    const double mass=l.carriage_mass_kg-(c.claw.enabled?c.claw.mass_kg:0)-stage_mass*stages;
    const auto inertia_size=l.inertia_size_m==std::array<double,3>{}?l.size_m:l.inertia_size_m;
    x << "<body name='lift' pos='" << l.position_m[0] << ' ' << l.position_m[1] << ' ' << l.position_m[2] << "'>"
      << "<joint name='lift_slide' type='slide' axis='0 0 1' range='0 " << l.travel_m
      << "' damping='" << l.damping_n_s_m << "' limited='true'/>"
      << "<inertial pos='"<<l.com_offset_m[0]<<' '<<l.com_offset_m[1]<<' '<<l.com_offset_m[2]<<"' mass='" << mass << "' diaginertia='"
      << mass*(inertia_size[1]*inertia_size[1]+inertia_size[2]*inertia_size[2])/12 << ' '
      << mass*(inertia_size[0]*inertia_size[0]+inertia_size[2]*inertia_size[2])/12 << ' '
      << mass*(inertia_size[0]*inertia_size[0]+inertia_size[1]*inertia_size[1])/12 << "'/>"
      << (has_mesh(c,"lift")?mesh_geoms(c,"lift")
          :"<geom name='lift_carriage' type='box' size='"+format(l.size_m[0]/2)+" "+format(l.size_m[1]/2)+" "
           +format(l.size_m[2]/2)+"' rgba='.62 .64 .68 1' material='aluminum' contype='"+(l.collision_boxes.empty()?"4":"0")+"' conaffinity='"+(l.collision_boxes.empty()?"5":"0")+"' mass='0' group='"+(cad_robot?"3":"1")+"'/>");
    x << lift_proxies(l.collision_boxes,"lift_collision");
    if(l.collision_boxes.empty()&&has_mesh(c,"lift"))x<<"<geom name='lift_collision' type='box' size='"<<l.size_m[0]/2<<' '<<l.size_m[1]/2<<' '<<l.size_m[2]/2<<"' contype='4' conaffinity='17' mass='0' group='3'/>";
    if(c.claw.enabled){
      const auto& w=c.claw;
      // Visible structural supports bridge the source carriage mount and the
      // optional extended hinge. The entire wrist/rollers move together;
      // there is no detached visual or invisible grip-site reach adjustment.
      if(w.reach_extension_m>0)for(int side:{-1,1}){
        x<<"<geom name='wrist_mount_extension"<<side<<"' type='box' pos='"
          <<w.position_m[0]+side*.112<<' '<<w.position_m[1]-.03+w.reach_extension_m/2<<' '<<w.position_m[2]-.0127
          <<"' size='.006 "<<w.reach_extension_m/2+ .006<<" .006' rgba='.62 .64 .68 1' material='aluminum' mass='0' contype='4' conaffinity='17' group='1'/>";
        for(int end:{0,1})x<<"<geom type='sphere' pos='"<<w.position_m[0]+side*.112<<' '
          <<w.position_m[1]-.03+end*w.reach_extension_m<<' '<<w.position_m[2]-.0057
          <<"' size='.0035' rgba='.17 .18 .19 1' mass='0' contype='0' conaffinity='0' group='1'/>";
      }
      // Fixed motor/pinion/hinge hardware shares the wrist mount translation
      // while the claw alone rotates. Keep the supplied gear mesh alignment.
      x<<"<body name='wrist_mount' pos='0 "<<w.reach_extension_m<<" 0'>"
        <<mesh_geoms(c,"wrist_mount")<<"</body>";
      const double claw_thickness=.03;
      double roller_mass=0;for(const auto& r:c.rollers)if(r.parent=="claw")roller_mass+=r.mass_kg;
      const double claw_mass=w.mass_kg-roller_mass;
      x << "<body name='claw' pos='" << w.position_m[0] << ' ' << w.position_m[1]+w.reach_extension_m << ' ' << w.position_m[2] << "'>"
        << "<joint name='claw_hinge' type='hinge' axis='1 0 0' range='" << radians(w.min_angle_deg) << ' '
        << radians(w.max_angle_deg) << "' damping='" << w.damping_nm_s << "' limited='true'/>"
        // Inertia of a plate of real thickness, so the triangle inequality holds strictly.
        << "<inertial pos='0 " << w.length_m/2 << " 0' mass='" << claw_mass << "' diaginertia='"
        << claw_mass*(w.length_m*w.length_m+claw_thickness*claw_thickness)/12 << ' '
        << claw_mass*(w.width_m*w.width_m+claw_thickness*claw_thickness)/12 << ' '
        << claw_mass*(w.length_m*w.length_m+w.width_m*w.width_m)/12 << "'/>"
        // Mouth opens along +Y at 0 degrees, and points at the floor at -90.
        << (has_mesh(c,"claw")?mesh_geoms(c,"claw")
            :"<geom name='claw_mouth' type='box' pos='0 "+format(w.length_m/2)+" 0' size='"+format(w.width_m/2)+" "
             +format(w.length_m/2)+" .012' rgba='.85 .35 .12 1' contype='"+(w.collision_boxes.empty()&&w.aperture_radius_m==0?claw_contype:"0")+"' conaffinity='"+(w.collision_boxes.empty()&&w.aperture_radius_m==0?claw_conaffinity:"0")+"' mass='0' group='"+(cad_robot?"3":"1")+"'/>")
        << (has_mesh(c,"claw")||cad_robot?std::string{}:
            "<geom name='claw_finger0' type='box' pos='"+format(w.width_m/2)+" "+format(w.length_m*.8)+" .03' size='.006 "
            +format(w.length_m*.2)+" .03' rgba='.85 .35 .12 1' contype='0' conaffinity='0' mass='0' group='1'/>"
            "<geom name='claw_finger1' type='box' pos='"+format(-w.width_m/2)+" "+format(w.length_m*.8)+" .03' size='.006 "
            +format(w.length_m*.2)+" .03' rgba='.85 .35 .12 1' contype='0' conaffinity='0' mass='0' group='1'/>")
        << claw_proxies(c)
        << flex_rollers(c,"claw")
        << "<site name='claw_grip' pos='" << w.grip_position_m[0] << ' ' << (w.grip_position_m==std::array<double,3>{}?w.length_m*.85:w.grip_position_m[1]) << ' ' << w.grip_position_m[2] << "' size='.01' rgba='.2 .9 .3 .35' group='3'/>"
        << "</body>";
    }
    x << "</body>";
  }
  x << "</body></worldbody><contact>";
  for(const auto& r:c.rollers){
    for(const auto& body:{std::string("chassis"),std::string("lift"),std::string("claw"),std::string("wheel0"),std::string("wheel1"),std::string("wheel2"),std::string("wheel3")}){
      if((body=="lift"&&!c.lift.enabled)||(body=="claw"&&!c.claw.enabled))continue;
      x<<"<exclude body1='"<<r.name<<"' body2='"<<body<<"'/>";
    }
  }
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
  const bool chain=std::any_of(c.rollers.begin(),c.rollers.end(),[](const auto& r){return !r.linked_to.empty();});
  if((c.lift.enabled&&c.lift.channels>1)||chain||c.has_field){
    x << "<equality>";
    const int stages=c.lift.enabled?c.lift.channels-1:0;
    for(int i=1;i<=stages;++i)
      x << "<joint name='lift_stage" << i << "_link' joint1='lift_stage" << i << "_slide' joint2='lift_slide'"
        << " polycoef='0 " << static_cast<double>(i)/(stages+1) << " 0 0 0'/>";
    for(const auto& r:c.rollers)if(!r.linked_to.empty())
      x << "<joint name='" << r.name << "_chain' joint1='" << r.name << "_hinge' joint2='" << r.linked_to
        << "_hinge' polycoef='0 " << r.chain_ratio << " 0 0 0' solref='.004 1'/>";
    if(c.has_field)for(size_t cup=0;cup<c.field.pieces.size();++cup){
      const auto* cup_type=c.field.find_type(c.field.pieces[cup].type);
      if(cup_type->shape!="override_cup")continue;
      for(size_t pin=0;pin<c.field.pieces.size();++pin){
        const auto* pin_type=c.field.find_type(c.field.pieces[pin].type);
        if(pin_type->shape!="override_pin")continue;
        const auto& cp=c.field.pieces[cup];const auto& pp=c.field.pieces[pin];
        const double cup_z=cp.position_m[2]==0?cup_type->height_m/2:cp.position_m[2];
        const double pin_z=pp.position_m[2]==0?pin_type->height_m/2:pp.position_m[2];
        const double dx=cp.position_m[0]-pp.position_m[0],dy=cp.position_m[1]-pp.position_m[1],dz=cup_z-pin_z;
        // Only nearby source pairs can ever be a compound object. This includes
        // official nested clusters and staged claw payloads without creating
        // thousands of inactive solver constraints between unrelated pieces.
        if(dx*dx+dy*dy+dz*dz<.0225)x<<"<weld name='assembly_"<<cup<<'_'<<pin
          <<"' body1='piece"<<cup<<"' body2='piece"<<pin
          <<"' active='false' solref='.006 1' solimp='.9 .95 .002' torquescale='.06'/>";
      }
    }
    x << "</equality>";
  }
  x << "</mujoco>";
  return x.str();
}
}
