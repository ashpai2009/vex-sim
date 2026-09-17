#include "vexsim/visuals.hpp"
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>

namespace vexsim {
namespace {
struct Builder {
  std::ostringstream out;
  Builder(){out.imbue(std::locale::classic());out<<std::setprecision(12);}
  void box(double x,double y,double z,double sx,double sy,double sz,const char* material){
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
    "<material name='direction_marker' rgba='.94 .62 .12 1' specular='.1'/>";
}
std::string robot_visuals(const Config& c){
  Builder b;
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
  return b.out.str();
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
}
