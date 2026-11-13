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
      <<m.rgba[0]<<' '<<m.rgba[1]<<' '<<m.rgba[2]<<' '<<m.rgba[3]<<"' material='"<<m.material<<"' contype='0' conaffinity='0' mass='0' group='2'/>";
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
    const bool toggle=r.command=="toggle";
    x<<"<body name='"<<r.name<<"' pos='"<<r.position_m[0]<<' '<<r.position_m[1]<<' '<<r.position_m[2]<<"'>"
     <<"<joint name='"<<r.name<<"_hinge' type='hinge' axis='1 0 0' damping='.0001' armature='.00002'/>"
     <<"<inertial pos='0 0 0' mass='"<<r.mass_kg<<"' diaginertia='"<<r.mass_kg*r.radius_m*r.radius_m/2<<' '
     <<r.mass_kg*(3*r.radius_m*r.radius_m+r.width_m*r.width_m)/12<<' '<<r.mass_kg*(3*r.radius_m*r.radius_m+r.width_m*r.width_m)/12<<"'/>"
     <<"<geom name='"<<r.name<<"_contact' type='cylinder' size='"<<r.radius_m<<' '<<r.width_m/2
     <<"' quat='.70710678118 0 .70710678118 0' rgba='.82 .85 .80 1' friction='"<<(toggle?".03 .0001 .0001":"1.4 .005 .0001")
     <<"' "<<(toggle?"priority='1' solref='.02 1' solimp='.65 .92 .01' ":"")<<"contype='"
     <<(parent=="claw"?claw_contype:toggle?"32":"4")<<"' conaffinity='"<<(parent=="claw"?claw_conaffinity:"17")<<"' mass='0' group='3'/>";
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
// Euler XYZ, matching MuJoCo's default eulerseq, as a 3x3 row-major rotation.
static std::array<double,9> euler_matrix(const std::array<double,3>& degrees){
  const double a=radians(degrees[0]),b=radians(degrees[1]),g=radians(degrees[2]);
  const double ca=std::cos(a),sa=std::sin(a),cb=std::cos(b),sb=std::sin(b),cg=std::cos(g),sg=std::sin(g);
  return {cb*cg, -cb*sg, sb,
          sa*sb*cg+ca*sg, -sa*sb*sg+ca*cg, -sa*cb,
          -ca*sb*cg+sa*sg, ca*sb*sg+sa*cg, ca*cb};
}
// A joint axis is stated in the parent frame, because that is the frame CAD
// reports a pivot in. MJCF wants it in the body's own frame, which at rest is the
// parent rotated by rest_rotation_deg, so the axis is carried across rather than
// copied: a body given a rest rotation and a parent-frame axis would otherwise
// turn about a different line than the one measured off the assembly.
static std::array<double,3> axis_in_body(const BodySpec& body){
  const auto R=euler_matrix(body.rest_rotation_deg);
  const auto& a=body.axis;
  return {R[0]*a[0]+R[3]*a[1]+R[6]*a[2], R[1]*a[0]+R[4]*a[1]+R[7]*a[2], R[2]*a[0]+R[5]*a[1]+R[8]*a[2]};
}
// Rotor inertia of one V5 Smart Motor referred to its own output shaft. The
// drivetrain's measured reflected_inertia_kg_m2 of 0.002 sits behind a 2:1
// external reduction, and inertia reflects as the square of the ratio, so the
// motor-side figure the profiles already imply is 0.002 / 4.
constexpr double v5_rotor_inertia_kg_m2 = 5e-4;
// Reflected rotor inertia at the joint: kg m^2 for a hinge, kg for a slide. The
// leverage is motor radians per unit of joint travel, and inertia reflects as its
// square, which is why a fine-pitch slide carries tens of kilograms of apparent
// mass that no part of the robot weighs.
double spool_turns(const SpoolSpec& spool, double travel){
  // Length wound after n turns: 2 pi (r0 n + g n^2 / 2). Solved for n.
  const double r0=spool.radius_m,g=spool.growth_m_per_turn;
  if(g<=0)return travel/(2*pi*r0);
  const double disc=r0*r0+g*travel/pi;
  return (-r0+std::sqrt(std::max(0.,disc)))/g;
}
double spool_motor_angle(const SpoolSpec& spool, double travel){return 2*pi*spool.gear_ratio*spool_turns(spool,travel);}
double spool_leverage(const SpoolSpec& spool, double travel){
  const double radius=spool.radius_m+spool.growth_m_per_turn*std::max(0.,spool_turns(spool,travel));
  return spool.gear_ratio/radius;
}
double rotor_inertia(const BodySpec& body){
  const double leverage=body.joint=="slide"?2*pi/body.output_per_motor_rev:1/body.output_per_motor_rev;
  return body.motors*v5_rotor_inertia_kg_m2*leverage*leverage;
}
double body_armature(const BodySpec& body){
  if(body.reflected_inertia>0)return body.reflected_inertia;
  // A piston has no rotor behind it; the cylinder's own rod and piston are in the body.
  if(body.joint=="fixed"||body.actuator=="pneumatic")return 0;
  const double leverage=body.joint=="slide"?2*pi/body.output_per_motor_rev:1/body.output_per_motor_rev;
  // A ratchet joint is geared to its source's motor train even while the clutch
  // slips: the gear train it rides on still turns with it. One rotor's worth keeps
  // the motor law stable on a light flex-wheel shaft.
  if(!body.ratchet_from.empty())return v5_rotor_inertia_kg_m2*leverage*leverage;
  if(body.command.empty())return 0;
  // Behind a series spring the rotor is simulated on the motor side, not added here.
  if(body.series_stiffness>0)return 0;
  return body.motors*v5_rotor_inertia_kg_m2*leverage*leverage;
}
static std::string body_proxies(const std::vector<CollisionBox>& boxes,const std::string& name){
  std::ostringstream out;out.imbue(std::locale::classic());out<<std::setprecision(17);
  for(size_t i=0;i<boxes.size();++i){const auto& b=boxes[i];
    out<<"<geom name='"<<name<<"_collision"<<i<<"' type='box' pos='"<<b.position_m[0]<<' '<<b.position_m[1]<<' '<<b.position_m[2]
      <<"' euler='"<<radians(b.rotation_deg[0])<<' '<<radians(b.rotation_deg[1])<<' '<<radians(b.rotation_deg[2]+b.heading_deg)
      <<"' size='"<<b.size_m[0]/2<<' '<<b.size_m[1]/2<<' '<<b.size_m[2]/2
      <<"' contype='4' conaffinity='17' mass='0' group='3'/>";
  }
  return out.str();
}
// Emits every imported body whose parent is `parent`, and recurses. Depth is
// bounded by the body count, and the parent chain has already been checked for
// cycles, so this cannot run away.
static std::string imported_bodies(const Config& c,const std::string& parent){
  std::ostringstream x;x.imbue(std::locale::classic());x<<std::setprecision(17);
  for(const auto& b:c.bodies){
    if(b.parent!=parent)continue;
    const bool slide=b.joint=="slide";
    const double scale=slide?1:pi/180;  // Limits are metres for a slide and degrees for a hinge.
    x<<"<body name='"<<b.name<<"' pos='"<<b.pivot_m[0]<<' '<<b.pivot_m[1]<<' '<<b.pivot_m[2]<<"' euler='"
     <<radians(b.rest_rotation_deg[0])<<' '<<radians(b.rest_rotation_deg[1])<<' '<<radians(b.rest_rotation_deg[2])<<"'>";
    if(b.joint!="fixed"){
      const auto axis=axis_in_body(b);
      // solreflimit matches the lift and wrist stops: a real end stop deflects, so
      // the limit stays compliant, an order of magnitude stiffer than the default.
      x<<"<joint name='"<<b.name<<"_joint' type='"<<(slide?"slide":"hinge")<<"' axis='"
       <<axis[0]<<' '<<axis[1]<<' '<<axis[2]<<"' range='"<<b.min*scale<<' '<<b.max*scale
       // A continuous shaft has no end stop; its range only bounds the display.
       <<"' limited='"<<(b.continuous?"false":"true")<<"' damping='"<<b.damping<<"' armature='"<<body_armature(b)
       <<"' solreflimit='.002 1'/>";
    }
    const auto& size=b.inertia_size_m;
    x<<"<inertial pos='"<<b.com_offset_m[0]<<' '<<b.com_offset_m[1]<<' '<<b.com_offset_m[2]
     <<"' mass='"<<b.mass_kg<<"' diaginertia='"
     <<b.mass_kg*(size[1]*size[1]+size[2]*size[2])/12<<' '
     <<b.mass_kg*(size[0]*size[0]+size[2]*size[2])/12<<' '
     <<b.mass_kg*(size[0]*size[0]+size[1]*size[1])/12<<"'/>";
    if(has_mesh(c,b.name))x<<mesh_geoms(c,b.name);
    else x<<"<geom name='"<<b.name<<"_visual' type='box' pos='"<<b.com_offset_m[0]<<' '<<b.com_offset_m[1]<<' '
      <<b.com_offset_m[2]<<"' size='"<<size[0]/2<<' '<<size[1]/2<<' '<<size[2]/2
      <<"' rgba='.62 .64 .68 1' material='aluminum' contype='0' conaffinity='0' mass='0' group='1'/>";
    x<<body_proxies(b.collision_boxes,b.name);
    for(size_t i=0;i<b.collision_cylinders.size();++i){const auto& r=b.collision_cylinders[i];
      x<<"<geom name='"<<b.name<<"_cylinder"<<i<<"' type='cylinder' fromto='"<<r.from_m[0]<<' '<<r.from_m[1]<<' '<<r.from_m[2]<<' '
       <<r.to_m[0]<<' '<<r.to_m[1]<<' '<<r.to_m[2]<<"' size='"<<r.radius_m<<"' contype='4' conaffinity='17' mass='0' group='3'/>";}
    x<<imported_bodies(c,b.name);
    x<<"</body>";
  }
  return x.str();
}
std::string make_model(const Config& c) {
  const bool cad_robot=has_mesh(c,"chassis");
  const auto robot=cad_robot?VisualParts{}:robot_visuals(c);
  std::ostringstream x;
  x.imbue(std::locale::classic()); x << std::setprecision(17);
  // Besides held-piece contact state, userdata carries the body ids of any
  // Pins, Cups or Toggles touched by the selected start pose. The contact
  // filter ignores only those exact robot/object pairs until they separate.
  const size_t start_contacts=c.has_field?c.field.pieces.size()+c.field.toggles.size():0;
  x << "<mujoco model='vexsim'><compiler angle='radian'/><size nuserdata='"<<5+start_contacts<<"'/>"
    << "<statistic extent='4' center='0 0 0'/>"
    << "<visual><global fovy='50'/><quality offsamples='0' shadowsize='" << c.shadow_map_size
    << "' numslices='40' numstacks='12' numquads='8'/>"
    << "<headlight ambient='.27 .27 .28' diffuse='.30 .30 .30' specular='.20 .20 .20'/></visual>"
    << "<option timestep='" << c.timestep_s << "' gravity='0 0 " << -c.gravity_m_s2
    << (c.has_field&&c.field.game=="Override"?"' sleep_tolerance='"+format(c.sleep_tolerance):"") << "' integrator='implicitfast' cone='elliptic' iterations='"<<(c.has_field&&c.field.game=="Override"?40:100)<<"' tolerance='"<<(c.has_field&&c.field.game=="Override"?"1e-6":"1e-10")<<"'>"<<(c.has_field&&c.field.game=="Override"?"<flag sleep='enable'/>":"")<<"</option>"
    << "<default><geom solref='" << c.contact_time_s << " 1' friction='" << c.collision_friction
    << " 0.005 0.0001'/></default><asset>"
    << "<texture type='skybox' builtin='gradient' rgb1='.16 .17 .19' rgb2='.39 .40 .42' width='512' height='3072'/>"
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
  double imported_mass=0;for(const auto& b:c.bodies)imported_mass+=b.mass_kg;
  const double mass = c.mass_kg - double(c.wheels.size()) * c.wheel_mass_kg - (c.lift.enabled?c.lift.carriage_mass_kg:0) - chassis_rollers - imported_mass;
  x << "<body name='chassis' sleep='never' pos='" << c.start_x_m << ' ' << c.start_y_m << ' ' << c.start_z_m
    << "' quat='" << std::cos(yaw / 2) << " 0 0 " << std::sin(yaw / 2) << "'>";
  if(c.keep_upright){
    // Solver-native upright chassis: X/Y/yaw remain dynamic, with 8 mm of
    // vertical compliance. No post-step pose snapping or energy injection.
    const double floor_z=c.wheel_radius_m-c.wheel_offset_z_m;
    x<<"<joint name='chassis_free' type='slide' axis='"<<std::cos(yaw)<<' '<<-std::sin(yaw)<<" 0'/>"
     <<"<joint name='chassis_y' type='slide' axis='"<<std::sin(yaw)<<' '<<std::cos(yaw)<<" 0'/>"
     <<"<joint name='chassis_z' type='slide' axis='0 0 1' limited='true' range='"
     <<floor_z-c.start_z_m-.003<<' '<<std::max(0.,floor_z-c.start_z_m+.008)<<"' solreflimit='.01 1'/>"
     <<"<joint name='chassis_yaw' type='hinge' axis='0 0 1'/>";
  }else x<<"<freejoint name='chassis_free'/>";
  x << "<inertial pos='" << c.com_offset_m[0] << ' ' << c.com_offset_m[1] << ' ' << c.com_offset_m[2]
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
  for (size_t i = 0; i < c.wheels.size(); ++i) {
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
      // The support sphere carries the wheel on the tile only: one smooth floor
      // contact (the explicit pair below) under the custom slip law. It is a full
      // wheel diameter across, far wider than the tread, so it no longer meets
      // anything else. Until Step 5 it did, and walls, Goals and game pieces were
      // struck by wheel surface that does not exist: a side hit on a bumpered tank
      // landed entirely on spheres 38 mm outside the tread, and a spinning sphere
      // flicked a lying Pin to 2.6 times the robot's speed.
      << "<geom name='support" << i << "' group='3' type='sphere' size='" << c.wheel_radius_m
      << "' rgba='.3 .9 .3 .3' condim='1' contype='0' conaffinity='0'/>"
      // The tread: what a wheel presents to walls, field elements and game pieces,
      // at the wheel's own radius and width. Bits 4, 16, 64 and 128 are the
      // perimeter, field and pieces, the Toggle bars and their bearing blocks;
      // never the floor (bit 1), which belongs to the support sphere alone.
      << "<geom name='tread" << i << "' group='3' type='cylinder' size='" << c.wheel_radius_m << "' fromto='"
      << -ax*c.wheel_width_m/2 << ' ' << -ay*c.wheel_width_m/2 << " 0 " << ax*c.wheel_width_m/2 << ' ' << ay*c.wheel_width_m/2
      << " 0' rgba='.3 .9 .3 .3' contype='0' conaffinity='212'/></body>";
  }
  x<<flex_rollers(c,"chassis");
  x<<imported_bodies(c,"chassis");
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
      // solreflimit: MuJoCo's default 20 ms limit constraint is soft enough that a
      // motor held against an end stop pushes measurably past it. Measured before
      // this was tightened: the lift reached 642.7 mm against a configured 640 mm
      // travel and -2.0 mm below zero. A real stop does deflect, so the stop stays
      // compliant rather than rigid, just an order of magnitude stiffer.
      << "<joint name='lift_slide' type='slide' axis='0 0 1' range='0 " << l.travel_m
      << "' damping='" << l.damping_n_s_m << "' limited='true' solreflimit='.002 1'/>"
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
        // Same reason as lift_slide: the claw reached 11.55 deg against a configured
        // 10 deg maximum and -91.43 deg against a -90 deg minimum before this.
        // Downstream logic reads claw_angle_deg against those limits.
        << "<joint name='claw_hinge' type='hinge' axis='1 0 0' range='" << radians(w.min_angle_deg) << ' '
        << radians(w.max_angle_deg) << "' damping='" << w.damping_nm_s << "' limited='true' solreflimit='.002 1'/>"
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
    std::vector<std::string> neighbours{"chassis","lift","claw"};
    for(size_t i=0;i<c.wheels.size();++i)neighbours.push_back("wheel"+std::to_string(i));
    for(const auto& body:neighbours){
      if((body=="lift"&&!c.lift.enabled)||(body=="claw"&&!c.claw.enabled))continue;
      x<<"<exclude body1='"<<r.name<<"' body2='"<<body<<"'/>";
    }
  }
  // An imported body's own proxies are meant to catch the field and the game
  // pieces, not the robot it is bolted to. MuJoCo's parent filter covers a body
  // against its direct parent only, so a second-level arm segment would otherwise
  // grind against the chassis box and the wheels it is sitting above.
  for(const auto& b:c.bodies){
    if(b.parent!="chassis")x<<"<exclude body1='chassis' body2='"<<b.name<<"'/>";
    for(size_t i=0;i<c.wheels.size();++i)x<<"<exclude body1='wheel"<<i<<"' body2='"<<b.name<<"'/>";
    if(c.lift.enabled)x<<"<exclude body1='lift' body2='"<<b.name<<"'/>";
    if(c.claw.enabled)x<<"<exclude body1='claw' body2='"<<b.name<<"'/>";
    // Sibling and grandparent segments of one mechanism overlap at their joints by
    // construction; only the chain's own limits should stop it, never its proxies.
    for(const auto& other:c.bodies)if(other.name<b.name)
      x<<"<exclude body1='"<<other.name<<"' body2='"<<b.name<<"'/>";
  }
  // Mechanism bodies are not the chassis' direct children, so MuJoCo's parent
  // filter does not cover them; without this the claw fights the chassis proxy.
  if(c.lift.enabled){
    x << "<exclude body1='chassis' body2='lift'/>";
    if(c.claw.enabled)x << "<exclude body1='chassis' body2='claw'/>";
    // Cascade stages are the chassis' children too, so they are wheel siblings:
    // a support sphere is wider than its wheel and would rub a stage beside it.
    for(size_t i=0;i<c.wheels.size();++i){
      x << "<exclude body1='wheel" << i << "' body2='lift'/>";
      for(int s=1;s<c.lift.channels;++s)x << "<exclude body1='wheel" << i << "' body2='lift_stage" << s << "'/>";
      if(c.claw.enabled)x << "<exclude body1='wheel" << i << "' body2='claw'/>";
    }
  }
  for (size_t i = 0; i < c.wheels.size(); ++i)
    x << "<pair geom1='floor' geom2='support" << i << "' condim='1' solref='" << c.contact_time_s << " 1'/>";
  x << "</contact>";
  const bool chain=std::any_of(c.rollers.begin(),c.rollers.end(),[](const auto& r){return !r.linked_to.empty();});
  const auto nested=c.has_field?upright_cup_pin_pairs(c.field):std::vector<std::array<int,2>>{};
  const auto reserved=c.has_field?match_load_cup_pin_pairs(c.field):std::vector<std::array<int,2>>{};
  const bool linked=std::any_of(c.bodies.begin(),c.bodies.end(),[](const auto& b){return !b.linked_to.empty();});
  const bool coupled=std::any_of(c.wheels.begin(),c.wheels.end(),[](const auto& w){return w.coupled_to>=0;});
  if((c.lift.enabled&&c.lift.channels>1)||chain||linked||coupled||!nested.empty()||!reserved.empty()){
    x << "<equality>";
    for(const auto& pair:nested)
      x << "<weld name='nested_" << pair[0] << "_" << pair[1]
        << "' body1='piece" << pair[0] << "' body2='piece" << pair[1] << "' solref='.005 1'/>";
    // Reserve stock for a Loader's nested Cup+Pin load. These two bodies park off the
    // field metres apart, so the relative pose is stated rather than inferred from
    // where they start: activating a weld whose baked pose is metres out asks the
    // solver to close that gap in one step and throws both bodies off the field.
    for(const auto& pair:reserved)
      x << "<weld name='nested_" << pair[0] << "_" << pair[1]
        << "' body1='piece" << pair[0] << "' body2='piece" << pair[1]
        << "' relpose='0 0 " << nested_pin_seat_m << " 1 0 0 0' active='false' solref='.005 1'/>";
    const int stages=c.lift.enabled?c.lift.channels-1:0;
    for(int i=1;i<=stages;++i)
      x << "<joint name='lift_stage" << i << "_link' joint1='lift_stage" << i << "_slide' joint2='lift_slide'"
        << " polycoef='0 " << static_cast<double>(i)/(stages+1) << " 0 0 0'/>";
    for(const auto& b:c.bodies)if(!b.linked_to.empty()){
      x << "<joint name='" << b.name << "_link' joint1='" << b.name << "_joint' joint2='" << b.linked_to << "_joint' polycoef='";
      if(b.link_polynomial.empty())x << "0 " << b.link_ratio << " 0 0 0";
      else for(size_t k=0;k<5;++k)x << (k?" ":"") << (k<b.link_polynomial.size()?b.link_polynomial[k]:0.);
      x << "'/>";
    }
    for(const auto& r:c.rollers)if(!r.linked_to.empty())
      x << "<joint name='" << r.name << "_chain' joint1='" << r.name << "_hinge' joint2='" << r.linked_to
        << "_hinge' polycoef='0 " << r.chain_ratio << " 0 0 0' solref='.004 1'/>";
    // Wheels on one chain or gear train turn together 1:1.
    for(size_t i=0;i<c.wheels.size();++i)if(c.wheels[i].coupled_to>=0)
      x << "<joint name='wheel" << i << "_coupling' joint1='hinge" << i << "' joint2='hinge" << c.wheels[i].coupled_to
        << "' polycoef='0 1 0 0 0' solref='.004 1'/>";
    x << "</equality>";
  }
  x << "</mujoco>";
  return x.str();
}
}
