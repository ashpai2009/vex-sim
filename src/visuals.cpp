#include "vexsim/visuals.hpp"
#include <cmath>
#include <algorithm>
#include <cstdint>
#include <iomanip>
#include <locale>
#include <sstream>
#include <map>
#include <vector>

namespace vexsim {
namespace {
struct BoxMesh {
  std::vector<std::array<double,3>> vertices,normals;
  std::vector<std::array<int,3>> faces;
  void add(double x,double y,double z,double sx,double sy,double sz){
    const double v[8][3]{{-sx,-sy,-sz},{sx,-sy,-sz},{sx,sy,-sz},{-sx,sy,-sz},
      {-sx,-sy,sz},{sx,-sy,sz},{sx,sy,sz},{-sx,sy,sz}};
    const int quads[6][4]{{0,3,2,1},{4,5,6,7},{0,1,5,4},{1,2,6,5},{2,3,7,6},{3,0,4,7}};
    const std::array<double,3> n[6]{{0,0,-1},{0,0,1},{0,-1,0},{1,0,0},{0,1,0},{-1,0,0}};
    for(int face=0;face<6;++face){const int base=static_cast<int>(vertices.size());
      for(int i:quads[face]){vertices.push_back({x+v[i][0],y+v[i][1],z+v[i][2]});normals.push_back(n[face]);}
      faces.push_back({base,base+1,base+2});faces.push_back({base,base+2,base+3});
    }
  }
};
struct Builder {
  std::ostringstream out;
  bool batch_boxes{};
  std::map<std::string,BoxMesh> boxes;
  explicit Builder(bool batch=false):batch_boxes(batch){out.imbue(std::locale::classic());out<<std::setprecision(12);}
  void box(double x,double y,double z,double sx,double sy,double sz,const char* material){
    if(batch_boxes){boxes[material].add(x,y,z,sx,sy,sz);return;}
    out<<"<geom type='box' pos='"<<x<<' '<<y<<' '<<z<<"' size='"<<sx<<' '<<sy<<' '<<sz
      <<"' material='"<<material<<"' contype='0' conaffinity='0' mass='0' group='1'/>";
  }
  void cylinder(double x,double y,double z,double radius,double half_length,double ax,double ay,double az,const char* material){
    out<<"<geom type='cylinder' pos='"<<x<<' '<<y<<' '<<z<<"' size='"<<radius<<' '<<half_length
      <<"' zaxis='"<<ax<<' '<<ay<<' '<<az<<"' material='"<<material<<"' contype='0' conaffinity='0' mass='0' group='1'/>";
  }
  void capsule(double x1,double y1,double z1,double x2,double y2,double z2,double radius,const char* material){
    out<<"<geom type='capsule' fromto='"<<x1<<' '<<y1<<' '<<z1<<' '<<x2<<' '<<y2<<' '<<z2<<"' size='"
      <<radius<<"' material='"<<material<<"' contype='0' conaffinity='0' mass='0' group='1'/>";
  }
  // Open U-channel with real rectangular openings, rather than painted dots.
  void channel(double x,double y,double z,double length,bool horizontal){
    constexpr double half_width=.009,thickness=.0012,flange=.008;
    auto part=[&](double along,double cross,double sz,double half_along,double half_cross){
      box(x+(horizontal?along:cross),y+(horizontal?cross:along),z+sz,
        horizontal?half_along:half_cross,horizontal?half_cross:half_along,thickness,"aluminum");
    };
    part(0,-half_width+thickness,0,length/2,thickness);
    part(0,half_width-thickness,0,length/2,thickness);
    const int cells=std::max(2,static_cast<int>(length/.0127));
    const double cell=length/cells;
    for(int i=0;i<=cells;++i){
      const double along=-length/2+i*cell;
      part(along,0,0,cell*.18,half_width);
      if(i%4==1)cylinder(x+(horizontal?along:0),y+(horizontal?0:along),z+.002,.0022,.001,0,0,1,"fastener");
    }
    box(x+(horizontal?0:-half_width),y+(horizontal?-half_width:0),z+flange/2,
      horizontal?length/2:thickness,horizontal?thickness:length/2,flange/2,"aluminum");
    box(x+(horizontal?0:half_width),y+(horizontal?half_width:0),z+flange/2,
      horizontal?length/2:thickness,horizontal?thickness:length/2,flange/2,"aluminum");
  }
  VisualParts finish(const std::string& prefix){
    std::ostringstream assets;assets.imbue(std::locale::classic());assets<<std::setprecision(12);
    for(const auto& [material,mesh]:boxes){const auto name=prefix+"_"+material;
      assets<<"<mesh name='"<<name<<"' inertia='shell' vertex='";
      for(const auto& v:mesh.vertices)assets<<v[0]<<' '<<v[1]<<' '<<v[2]<<' ';
      assets<<"' normal='";for(const auto& v:mesh.normals)assets<<v[0]<<' '<<v[1]<<' '<<v[2]<<' ';
      assets<<"' face='";for(const auto& v:mesh.faces)assets<<v[0]<<' '<<v[1]<<' '<<v[2]<<' ';
      assets<<"'/>";
      out<<"<geom type='mesh' mesh='"<<name<<"' material='"<<material<<"' contype='0' conaffinity='0' mass='0' group='1'/>";
    }
    return {assets.str(),out.str()};
  }
};
constexpr double pi=3.14159265358979323846;
}
std::string visual_materials(){
  return "<material name='aluminum' rgba='.64 .67 .71 1' specular='.8' shininess='.65'/>"
    "<material name='fastener' rgba='.12 .13 .15 1' specular='.65' shininess='.5'/>"
    "<material name='rubber' rgba='.045 .05 .055 1' specular='.15' shininess='.1'/>"
    "<material name='polymer' rgba='.10 .12 .15 1' specular='.35' shininess='.22'/>"
    "<material name='blue_polymer' rgba='.045 .19 .44 1' specular='.45' shininess='.25'/>"
    "<material name='circuit' rgba='.025 .10 .075 1' specular='.3' shininess='.25'/>"
    "<material name='display' rgba='.10 .40 .52 1' emission='.35' specular='.7' shininess='.6'/>"
    "<material name='status_led' rgba='.2 1 .45 1' emission='.8'/>"
    "<material name='direction_marker' rgba='.94 .62 .12 1' specular='.1'/>"
    "<material name='acrylic' rgba='.65 .78 .83 .22' specular='.85' shininess='.85'/>"
    "<material name='room_wall' rgba='.10 .125 .18 1' specular='.12' shininess='.08'/>"
    "<material name='room_trim' rgba='.24 .28 .36 1' specular='.3' shininess='.2'/>"
    "<material name='room_red' rgba='.72 .055 .10 1' emission='.08' specular='.25'/>"
    "<material name='room_blue' rgba='.025 .29 .68 1' emission='.08' specular='.25'/>"
    "<material name='concrete' rgba='.15 .17 .21 1' specular='.06'/>"
    "<material name='light_panel' rgba='.87 .94 1 1' emission='.62' specular='.4'/>"
    "<material name='scoreboard' rgba='.025 .055 .085 1' emission='.32' specular='.5'/>";
}
VisualParts robot_visuals(const Config& c){
  Builder b(true);
  const double x=c.width_m*.44,y=c.length_m*.44,z=-c.height_m*.38;
  for(double side:{-1.0,1.0}){b.channel(side*x,0,z,c.length_m*.91,false);b.channel(0,side*y,z,c.width_m*.91,true);}
  b.channel(0,-c.length_m*.19,z,c.width_m*.85,true);b.channel(0,c.length_m*.19,z,c.width_m*.85,true);
  // Electronics mounting tray, battery, control unit/display and four motors.
  b.box(0,0,z+.011,c.width_m*.25,c.length_m*.24,.002,"circuit");
  b.box(0,-c.length_m*.19,z+.032,c.width_m*.14,c.length_m*.08,.018,"blue_polymer");
  for(int i=0;i<6;++i)b.box(-c.width_m*.13+i*c.width_m*.052,-c.length_m*.19,z+.051,.001,c.length_m*.064,.001,"polymer");
  b.box(0,c.length_m*.10,z+.050,c.width_m*.16,c.length_m*.10,.023,"polymer");
  b.box(0,c.length_m*.10,z+.074,c.width_m*.12,c.length_m*.066,.001,"display");
  for(int i=0;i<5;++i)b.box(-c.width_m*.09,c.length_m*(.062+i*.018),z+.076,c.width_m*.007,c.length_m*.004,.0005,"direction_marker");
  b.box(c.width_m*.105,c.length_m*.17,z+.075,.002,.002,.001,"status_led");
  for(double side:{-1.0,1.0})b.channel(side*c.width_m*.22,0,z+.080,c.length_m*.63,false);
  for(const auto& w:c.wheels){
    const double mx=w.x_m*.65,my=w.y_m*.58;
    b.box(mx,my,z+.024,c.width_m*.065,c.length_m*.08,.021,"polymer");
    b.box(mx,my,z+.046,c.width_m*.056,c.length_m*.071,.001,"aluminum");
    for(int i=0;i<4;++i)b.box(mx-c.width_m*.04+i*c.width_m*.026,my,z+.048,.001,c.length_m*.05,.001,"fastener");
    b.capsule(mx,my,c.wheel_offset_z_m,w.x_m,w.y_m,c.wheel_offset_z_m,.0025,"aluminum");
    // Smart-wire-like routed cable; cosmetic, not simulated electronics.
    const double ex=mx*.45,ey=my*.4;
    b.capsule(mx,my,z+.047,mx*.85,my*.6,z+.075,.0015,"rubber");
    b.capsule(mx*.85,my*.6,z+.075,ex,ey,z+.083,.0015,"rubber");
    b.capsule(ex,ey,z+.083,0,c.length_m*.07,z+.072,.0015,"rubber");
  }
  // Front direction strip and corner mounting screws.
  b.box(0,y,z+.011,c.width_m*.12,.006,.001,"direction_marker");
  for(double sx:{-1.0,1.0})for(double sy:{-1.0,1.0}){
    b.cylinder(sx*x,sy*y,z+.010,.003,.0015,0,0,1,"fastener");
    b.cylinder(sx*x,sy*y,z+.012,.001,.0005,0,0,1,"aluminum");
  }
  return b.finish("example_robot");
}
std::string wheel_visuals(const Config& c,const WheelConfig& w){
  Builder b;const double angle=w.drive_angle_deg*pi/180,dx=std::cos(angle),dy=std::sin(angle),ax=-dy,ay=dx;
  const double r=c.wheel_radius_m,width=c.wheel_width_m;
  b.cylinder(0,0,0,r*.69,width*.35,ax,ay,0,"polymer");
  b.cylinder(0,0,0,r*.27,width*.57,ax,ay,0,"aluminum");
  for(double side:{-1.0,1.0}){
    b.cylinder(ax*width*.4*side,ay*width*.4*side,0,r*.58,width*.035,ax,ay,0,"aluminum");
    for(int i=0;i<12;++i){
      const double t=(i+(side>0?.5:0))*2*pi/12;
      const double radial=r*.81,tx=-dx*std::sin(t),ty=-dy*std::sin(t),tz=std::cos(t);
      const double x=dx*std::cos(t)*radial+ax*width*.35*side,y=dy*std::cos(t)*radial+ay*width*.35*side,z=std::sin(t)*radial;
      const double half=r*.17;
      b.capsule(x-tx*half,y-ty*half,z-tz*half,x+tx*half,y+ty*half,z+tz*half,r*.16,"rubber");
      b.cylinder(x,y,z,r*.065,r*.24,tx,ty,tz,"fastener");
    }
    for(int i=0;i<6;++i){const double t=i*2*pi/6;
      b.cylinder(dx*std::cos(t)*r*.38+ax*width*.47*side,dy*std::cos(t)*r*.38+ay*width*.47*side,std::sin(t)*r*.38,
        r*.035,width*.03,ax,ay,0,"fastener");}
  }
  return b.out.str();
}
std::string field_visuals(const Config& c){
  Builder b;const double side=c.field_side_m/2,tile=c.field_side_m/6;
  b.box(0,0,-.065,8,8,.012,"concrete");
  // Same gray foam across all 36 tiles; small gaps reveal actual seams.
  for(int x=0;x<6;++x)for(int y=0;y<6;++y)
    b.box(-side+(x+.5)*tile,-side+(y+.5)*tile,-.001,tile/2-.0007,tile/2-.0007,.001,"floor_mat");
  for(int axis=0;axis<2;++axis)for(double sign:{-1.0,1.0}){
    const double at=sign*(side+c.wall_thickness_m/2);
    auto part=[&](double along,double height,double half_along,double half_width,double half_height,const char* mat){
      b.box(axis==0?at:along,axis==0?along:at,height,axis==0?half_width:half_along,
        axis==0?half_along:half_width,half_height,mat);
    };
    part(0,.012,side+.03,.016,.012,"aluminum");
    part(0,c.wall_height_m-.009,side+.03,.014,.009,"aluminum");
    for(int i=0;i<6;++i){
      const double along=-side+(i+.5)*tile;
      part(along,c.wall_height_m/2,tile/2-.012,.003,c.wall_height_m/2-.024,"acrylic");
    }
    for(int i=0;i<=6;++i){
      const double along=-side+i*tile;
      part(along,c.wall_height_m/2,.012,.018,c.wall_height_m/2,"aluminum");
      for(double height:{.033,c.wall_height_m-.035})
        b.cylinder(axis==0?at:along,axis==0?along:at,height,.003,.019,axis==0?1:0,axis==0?0:1,0,"fastener");
    }
  }
  return b.out.str();
}
std::string practice_room_visuals(){
  Builder b;
  // A compact competition-practice room establishes depth at low camera angles.
  // Everything here is cosmetic and non-colliding.
  b.box(0,0,-.065,7.9,7.9,.015,"concrete");
  for(double sign:{-1.0,1.0}){
    b.box(sign*8,0,2,.05,8,2,"room_wall");b.box(0,sign*8,2,8,.05,2,"room_wall");
    b.box(sign*7.94,0,.13,.008,8,.08,"room_trim");b.box(0,sign*7.94,.13,8,.008,.08,"room_trim");
    const char* alliance=sign<0?"room_red":"room_blue";
    b.box(sign*7.935,0,1.12,.009,7.75,.045,alliance);
    b.box(0,sign*7.935,1.12,7.75,.009,.045,alliance);
  }
  for(double along:{-5.5,-2.75,0.,2.75,5.5}){
    b.box(along,7.925,2,.055,.018,2,"room_trim");
    b.box(7.925,along,2,.018,.055,2,"room_trim");
  }
  for(double x:{-2.0,2.0})for(double y:{-2.0,2.0}){
    b.box(x,y,3.75,.7,.22,.025,"polymer");b.box(x,y,3.72,.65,.19,.007,"light_panel");
  }
  // Far-wall scoreboard and alliance banners are room dressing, not game state.
  b.box(0,7.91,2.65,1.2,.025,.48,"room_trim");
  b.box(0,7.875,2.65,1.08,.008,.37,"scoreboard");
  b.box(-1.65,7.88,2.65,.36,.009,.55,"room_red");
  b.box(1.65,7.88,2.65,.36,.009,.55,"room_blue");
  // Generic workbench outside the field; no invented Override structures.
  b.box(0,4.3,.72,1.2,.4,.025,"aluminum");
  for(double x:{-1.05,1.05})for(double y:{3.98,4.62})b.box(x,y,.35,.02,.02,.35,"polymer");
  return b.out.str();
}
void apply_surface_textures(mjModel* model){
  const int texture=mj_name2id(model,mjOBJ_TEXTURE,"floor_tex");
  if(texture<0)return;
  const int width=model->tex_width[texture],height=model->tex_height[texture],channels=model->tex_nchannel[texture];
  auto* pixels=model->tex_data+model->tex_adr[texture];
  // Deterministic fine pore/grain albedo. Cosmetic only; this is not a friction map.
  for(int y=0;y<height;++y)for(int x=0;x<width;++x){
    std::uint32_t hash=static_cast<std::uint32_t>(x)*0x9e3779b9u ^ static_cast<std::uint32_t>(y)*0x85ebca6bu ^ 0x46564d31u;
    hash^=hash>>16;hash*=0x7feb352du;hash^=hash>>15;
    const int fine=static_cast<int>(hash%13)-6;
    const int pore=(hash%53==0)?-10:0;
    const int mottled=static_cast<int>(3*std::sin(x*.039)*std::sin(y*.028));
    const int value=std::clamp(99+fine+pore+mottled,0,255);
    for(int channel=0;channel<channels;++channel)
      pixels[(static_cast<size_t>(y)*width+x)*channels+channel]=static_cast<unsigned char>(channel==3?255:value);
  }
}
}
