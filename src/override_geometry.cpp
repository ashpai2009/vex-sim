#include "vexsim/override_geometry.hpp"
#include <cmath>
#include <algorithm>
#include <array>
#include <vector>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace vexsim {
namespace {
constexpr double pi=3.14159265358979323846;
std::ostringstream stream(){std::ostringstream s;s.imbue(std::locale::classic());s<<std::setprecision(17);return s;}
std::string color(const std::string& name){
  if(name=="red")return ".82 .055 .09 1";
  if(name=="blue")return ".025 .46 .75 1";
  if(name=="yellow")return ".96 .83 .045 1";
  if(name=="gray")return ".30 .32 .34 1";
  if(name=="clear")return ".72 .83 .89 .27";
  return ".16 .17 .19 1";
}
// Closed convex frustum or wall sector. Separate sectors preserve actual openings.
std::string mesh(const std::string& name,double bottom,double top,double z0,double z1,int sides,int sector=-1,double inner0=0,double inner1=0){
  auto s=stream();s<<"<mesh name='"<<name<<"' vertex='";
  if(sector<0){
    for(int end=0;end<2;++end)for(int i=0;i<sides;++i){const double a=2*pi*i/sides+pi/sides;
      s<<(end?top:bottom)*std::cos(a)<<' '<<(end?top:bottom)*std::sin(a)<<' '<<(end?z1:z0)<<' ';}
  }else{
    for(int end=0;end<2;++end)for(int edge=0;edge<2;++edge)for(int in=0;in<2;++in){
      const double a=2*pi*(sector+edge)/sides+pi/sides;
      const double r=in?(end?inner1:inner0):(end?top:bottom);
      s<<r*std::cos(a)<<' '<<r*std::sin(a)<<' '<<(end?z1:z0)<<' ';}
  }
  s<<"'/>";return s.str();
}
std::string pin_visual_mesh(const std::string& name,bool upper){
  using Vertex=std::array<double,3>;using Face=std::array<int,3>;
  std::vector<Vertex> vertices;std::vector<Face> faces;
  auto vertex=[&](Vertex p){vertices.push_back(p);return static_cast<int>(vertices.size()-1);};
  auto face=[&](int a,int b,int c){faces.push_back({a,b,c});};
  // The rendered contour is independent of the twelve-sided contact hull.
  // More circumferential segments remove the conspicuous flat silhouette in
  // close chase views without adding contacts or draw calls.
  constexpr int sides=24;const double z[4]={0,.008,.066313,.0825},r[4]={.04015,.0298,.0178,.0178};
  for(int level=0;level<4;++level){const int source=upper?level:3-level;
    for(int i=0;i<sides;++i){const double a=2*pi*i/sides+pi/sides;vertex({r[source]*std::cos(a),r[source]*std::sin(a),(upper?1:-1)*z[source]});}}
  for(int level=0;level<3;++level)for(int i=0;i<sides;++i){const int a=level*sides+i,b=level*sides+(i+1)%sides;
    face(a,b,b+sides);face(a,b+sides,a+sides);}
  const int bottom=vertex({0,0,upper?0:-.0825}),top=vertex({0,0,upper?.0825:0});
  for(int i=0;i<sides;++i){const int j=(i+1)%sides;face(bottom,j,i);face(top,3*sides+i,3*sides+j);}
  // Six smooth capped ribs, batched with the tapered shaft in the same colored half.
  constexpr int rib_sides=16;constexpr double radius=.0012;
  for(int rib=0;rib<6;++rib){const double a=2*pi*rib/6,sign=upper?1:-1;
    Vertex p0{.0188*std::cos(a),.0188*std::sin(a),sign*.066},p1{.031*std::cos(a),.031*std::sin(a),sign*.010};
    Vertex u{},v{-std::sin(a),std::cos(a),0};double length=0;
    for(int k=0;k<3;++k){u[k]=p1[k]-p0[k];length+=u[k]*u[k];}length=std::sqrt(length);for(auto& q:u)q/=length;
    Vertex w{u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0]};
    auto point=[&](const Vertex& center,double axial,double radial,double theta){Vertex p{};for(int k=0;k<3;++k)p[k]=center[k]+axial*u[k]+radial*(v[k]*std::cos(theta)+w[k]*std::sin(theta));return p;};
    const int pole0=vertex(point(p0,-radius,0,0)),first=static_cast<int>(vertices.size());
    for(int ring=0;ring<8;++ring){const double phi=(ring<4?ring-3:ring-4)*pi/8;
      for(int i=0;i<rib_sides;++i)vertex(point(ring<4?p0:p1,radius*std::sin(phi),radius*std::cos(phi),2*pi*i/rib_sides));}
    const int pole1=vertex(point(p1,radius,0,0));
    for(int i=0;i<rib_sides;++i){const int j=(i+1)%rib_sides;
      face(pole0,first+j,first+i);face(first+7*rib_sides+i,first+7*rib_sides+j,pole1);
      for(int ring=0;ring<7;++ring){const int b=first+ring*rib_sides;face(b+i,b+j,b+rib_sides+j);face(b+i,b+rib_sides+j,b+rib_sides+i);}}
  }
  auto s=stream();s<<"<mesh name='"<<name<<"' vertex='";
  for(const auto& p:vertices)s<<p[0]<<' '<<p[1]<<' '<<p[2]<<' ';
  s<<"' face='";for(const auto& f:faces)s<<f[0]<<' '<<f[1]<<' '<<f[2]<<' ';s<<"'/>";return s.str();
}
// Explicit faces preserve the hole in a single render mesh; a convex hull would fill it.
std::string cup_visual_mesh(const std::string& name,bool upper){
  // The cup's open rim is especially visible at floor level. Its separate
  // eight-sector collision approximation is intentionally left unchanged.
  constexpr int n=32;auto s=stream();s<<"<mesh name='"<<name<<"' vertex='";
  const double radii[4]={upper?.0295:.0401,upper?.0401:.0295,upper?.028:.0386,upper?.0386:.028};
  for(int ring=0;ring<4;++ring)for(int i=0;i<n;++i){const double a=2*pi*i/n+pi/n;
    s<<radii[ring]*std::cos(a)<<' '<<radii[ring]*std::sin(a)<<' '<<((ring%2)?(upper?.08225:0):(upper?0:-.08225))<<' ';}
  s<<"' face='";
  for(int i=0;i<n;++i){const int j=(i+1)%n;
    s<<i<<' '<<j<<' '<<n+j<<' '<<i<<' '<<n+j<<' '<<n+i<<' '
     <<2*n+i<<' '<<3*n+j<<' '<<2*n+j<<' '<<2*n+i<<' '<<3*n+i<<' '<<3*n+j<<' '
     <<i<<' '<<2*n+i<<' '<<2*n+j<<' '<<i<<' '<<2*n+j<<' '<<j<<' '
     <<n+i<<' '<<n+j<<' '<<3*n+j<<' '<<n+i<<' '<<3*n+j<<' '<<3*n+i<<' ';}
  s<<"'/>";return s.str();
}
// Batched visual inlays on the full pedestal casing. Approximate molded
// hexagonal/circular accents from GoalSpecs, rather than separate draw calls.
std::string pedestal_inlays(const std::string& name,double height){
  using V=std::array<double,3>;std::vector<V> vertices;std::vector<std::array<int,3>> faces;
  auto strip=[&](double x0,double z0,double x1,double z1,int side){
    const double length=std::hypot(x1-x0,z1-z0),dx=-(z1-z0)*.00045/length,dz=(x1-x0)*.00045/length;
    const double a=side*pi/2;const int base=static_cast<int>(vertices.size());
    for(auto p:std::array<V,4>{{{x0+dx,-.0714,z0+dz},{x0-dx,-.0714,z0-dz},
      {x1-dx,-.0714,z1-dz},{x1+dx,-.0714,z1+dz}}})
      vertices.push_back({p[0]*std::cos(a)-p[1]*std::sin(a),p[0]*std::sin(a)+p[1]*std::cos(a),p[2]});
    faces.push_back({base,base+1,base+2});faces.push_back({base,base+2,base+3});
  };
  for(int side=0;side<4;++side)for(int motif=0;motif<(height>.1?3:1);++motif){
    const double x=motif==1?-.046:motif==2?.046:0,z=motif==0?.027:height-.043;
    for(int n:{6,28}){const double radius=n==6?.013:.024;
      for(int i=0;i<n;++i){const double a=2*pi*i/n,b=2*pi*(i+1)/n;
        strip(x+radius*std::cos(a),z+radius*std::sin(a),x+radius*std::cos(b),z+radius*std::sin(b),side);}}
  }
  auto out=stream();out<<"<mesh name='"<<name<<"' inertia='shell' vertex='";
  for(const auto& v:vertices)out<<v[0]<<' '<<v[1]<<' '<<v[2]<<' ';
  out<<"' face='";for(const auto& f:faces)out<<f[0]<<' '<<f[1]<<' '<<f[2]<<' ';out<<"'/>";return out.str();
}
std::string geom(const std::string& mesh_name,const std::string& rgba,const std::string& extra=""){
  return "<geom type='mesh' mesh='"+mesh_name+"' rgba='"+rgba+"' contype='16' conaffinity='31' mass='0' group='1' "+extra+"/>";
}
std::string box(double x,double y,double z,double sx,double sy,double sz,const std::string& rgba,bool collides=true){
  auto s=stream();s<<"<geom type='box' pos='"<<x<<' '<<y<<' '<<z<<"' size='"<<sx<<' '<<sy<<' '<<sz
    <<"' rgba='"<<rgba<<"' mass='0' contype='"<<(collides?16:0)<<"' conaffinity='"<<(collides?31:0)<<"' group='1'/>";return s.str();
}
}
std::array<double,3> override_pin_inertia(double mass_kg){
  // Integrate the double-ended profile, not its oversized bounding cylinder.
  // Thin disk: Ix=dM*(z*z+r*r/4), Iz=dM*r*r/2. Both halves are symmetric.
  const double z[4]={0,.008,.066313,.0825},r[4]={.04015,.0298,.0178,.0178};
  double volume=0,transverse=0,axial=0;
  for(int segment=0;segment<3;++segment){const double dz=(z[segment+1]-z[segment])/512;
    for(int slice=0;slice<512;++slice){const double t=(slice+.5)/512;
      const double h=z[segment]+t*(z[segment+1]-z[segment]),radius=r[segment]+t*(r[segment+1]-r[segment]);
      const double dv=2*pi*radius*radius*dz;
      volume+=dv;transverse+=dv*(h*h+radius*radius/4);axial+=dv*radius*radius/2;
    }
  }
  return {mass_kg*transverse/volume,mass_kg*transverse/volume,mass_kg*axial/volume};
}
std::array<double,3> override_cup_inertia(double mass_kg){
  // Symmetric tapered hollow shell plus the middle web. The drawn external
  // dimensions are fixed; 1.5 mm wall/2 mm web thickness remain estimates.
  constexpr double web_radius=.028,web_thickness=.002;
  double volume=pi*web_radius*web_radius*web_thickness;
  double transverse=volume*(3*web_radius*web_radius+web_thickness*web_thickness)/12;
  double axial=volume*web_radius*web_radius/2;
  constexpr int slices=4096;const double dz=(.08225-.001)/slices;
  for(int i=0;i<slices;++i){
    const double z=.001+(i+.5)*dz,outer=.0295+.0106*z/.08225,inner=outer-.0015;
    const double dv=2*pi*(outer*outer-inner*inner)*dz;
    volume+=dv;transverse+=dv*(z*z+(outer*outer+inner*inner)/4);
    axial+=dv*(outer*outer+inner*inner)/2;
  }
  return {mass_kg*transverse/volume,mass_kg*transverse/volume,mass_kg*axial/volume};
}
std::string override_assets(){
  auto s=stream();
  for(int half=0;half<2;++half){
    const double sign=half?1:-1;
    const double z[4]={0,.008,.066313,.0825},r[4]={.04015,.0298,.0178,.0178};
    // Three stacked frustums, deliberately not merged into one convex hull: see
    // the rejected optimisations in docs/OVERRIDE_IMPLEMENTATION.md.
    for(int i=0;i<3;++i){const double lo=half?z[i]:-z[i+1],hi=half?z[i+1]:-z[i];
      s<<mesh("ov_pin"+std::to_string(half)+"_"+std::to_string(i),half?r[i]:r[i+1],half?r[i+1]:r[i],lo,hi,12);}
    s<<pin_visual_mesh("ov_pin_visual"+std::to_string(half),half!=0);
    s<<cup_visual_mesh("ov_cup_visual"+std::to_string(half),half!=0);
    (void)sign;
  }
  s<<pedestal_inlays("ov_goal_inlays_low",.064)<<pedestal_inlays("ov_goal_inlays_high",.1402);
  for(int i=0;i<8;++i)s<<mesh("ov_goal_"+std::to_string(i),.07712,.04806,0,.0825,8,i,.03005/std::cos(pi/8),.03005/std::cos(pi/8));
  for(int i=0;i<3;++i){
    // Thin sides of a 660.2 mm long triangular rotary bar, axis along X.
    const double a=2*pi*i/3+pi/2,b=2*pi*(i+1)/3+pi/2;
    s<<"<mesh name='ov_toggle_"<<i<<"' vertex='";
    for(int end=0;end<2;++end)for(int edge=0;edge<2;++edge)for(int in=0;in<2;++in){
      const double angle=edge?b:a,r=in?.024:.0302;
      s<<(end?.3301:-.3301)<<' '<<r*std::cos(angle)<<' '<<r*std::sin(angle)<<' ';}
    s<<"'/>";
  }
  return s.str();
}
std::string override_piece(const PieceType& type,const PieceInstance& piece){
  auto s=stream();
  if(type.shape=="override_pin"){
    for(int half=0;half<2;++half){const auto rgba=color(half?piece.top_color:piece.bottom_color);
      // The tip stays a faceted mesh. An analytic cylinder resting on its flat
      // circular face produced a five-point contact manifold that cycled instead
      // of settling, so a Pin that used to sleep jittered indefinitely.
      for(int i=0;i<3;++i){
        auto parameters=stream();
        parameters<<"friction='"<<type.friction<<' '<<type.torsional_friction<<' '
          <<(i==2?std::min(type.rolling_friction,type.tip_rolling_friction):type.rolling_friction)<<"' condim='6'";
        auto contact=geom("ov_pin"+std::to_string(half)+"_"+std::to_string(i),rgba,parameters.str());
        const auto group=contact.find("group='1'");contact.replace(group,9,"group='3'");s<<contact;}
      s<<"<geom type='mesh' mesh='ov_pin_visual"<<half<<"' rgba='"<<rgba<<"' contype='0' conaffinity='0' mass='0' group='1'/>";
    }
  }else{
    for(int half=0;half<2;++half){
      const auto rgba=color(half?"gray":"clear");
      s<<"<geom type='mesh' mesh='ov_cup_visual"<<half<<"' rgba='"<<rgba
       <<"' contype='0' conaffinity='0' mass='0' group='1'/>";
      // Eight thin tapered wall boxes are much cheaper than 32 mesh contacts.
      // Their inner aperture stays open; render sectors retain the smooth rim.
      for(int i=0;i<8;++i){const double a=2*pi*i/8,tilt=(half?1:-1)*std::atan(.0106/.08225);
        s<<"<geom type='box' pos='"<<.0348*std::cos(a)<<' '<<.0348*std::sin(a)<<' '<<(half?1:-1)*.041125
         <<"' size='.001 .0138 .04147' quat='"<<std::cos(a/2)*std::cos(tilt/2)<<' '<<-std::sin(a/2)*std::sin(tilt/2)<<' '
         <<std::cos(a/2)*std::sin(tilt/2)<<' '<<std::sin(a/2)*std::cos(tilt/2)<<"' rgba='"<<rgba
         <<"' contype='16' conaffinity='31' mass='0' group='3'/>";
      }
    }
    s<<"<geom type='cylinder' size='.028 .001' rgba='.18 .19 .2 1' contype='16' conaffinity='31' mass='0' group='1'/>";
  }
  auto result=s.str();
  // condim 6 is what makes the torsional and rolling terms active at all; with
  // condim 3 they are written and ignored, and a tapered piece rolls forever.
  auto friction=stream();friction<<"friction='"<<type.friction<<' '<<type.torsional_friction
    <<' '<<type.rolling_friction<<"' condim='6' ";
  size_t at=0;while((at=result.find("mass='0'",at))!=std::string::npos){
    const auto start=result.rfind("<geom",at);
    const auto end=result.find("/>",at);
    if(result.substr(start,end-start).find("friction=")==std::string::npos){result.insert(at,friction.str());at+=friction.str().size();}
    at+=8;
  }
  return result;
}
std::string override_structure(const Structure& structure){
  auto s=stream();
  std::ostringstream c;c<<structure.rgba[0]<<' '<<structure.rgba[1]<<' '<<structure.rgba[2]<<' '<<structure.rgba[3];
  const auto rgba=c.str();
  if(structure.shape=="override_goal"){
    const double raised=structure.size_m[2]-.0825;
    if(raised>0){
      // GoalSpecs shows a full 142.5 mm casing, not four narrow open posts.
      s<<box(0,0,raised/2,.07125,.07125,raised/2,".095 .10 .11 1");
      if(std::abs(raised-.064)<1e-6 || std::abs(raised-.1402)<1e-6)
        s<<"<geom type='mesh' mesh='ov_goal_inlays_"<<(raised>.1?"high":"low")
         <<"' rgba='.51 .45 .12 1' contype='0' conaffinity='0' mass='0' group='2'/>";
    }
    auto offset=stream();offset<<"pos='0 0 "<<raised<<"'";
    for(int i=0;i<8;++i)s<<geom("ov_goal_"+std::to_string(i),rgba,offset.str());
    // Molded base lip, corner fasteners and high-contrast marker plates.
    for(int i=0;i<4;++i){const double a=pi*i/2;
      s<<box(.061*std::cos(a),.061*std::sin(a),raised+.009,.010,.010,.003,".10 .11 .12 1",false);
      s<<"<geom type='sphere' pos='"<<.063*std::cos(a)<<' '<<.063*std::sin(a)<<' '<<raised+.012
        <<"' size='.002' rgba='.7 .72 .74 1' contype='0' conaffinity='0' mass='0' group='2'/>";
    }
    // Mount the visual marker flush with the sloped face, outside the shell.
    // It is a placeholder pattern, not a valid machine-readable AprilTag.
    const double slope=(.07125-.0444)/.0825,marker_y=-.07125+slope*.0378-.0014;
    s<<"<body pos='0 "<<marker_y<<' '<<raised+.0378<<"' euler='"<<-std::atan(slope)<<" 0 0'>"
     <<box(0,0,0,.016,.001,.016,".85 .86 .88 1",false)
     <<box(0,-.0012,0,.010,.0003,.010,".015 .015 .015 1",false)
     <<box(.003,-.0016,.003,.003,.0002,.003,".85 .86 .88 1",false)<<"</body>";
  }else{
    // Open acrylic chute: walls leave an 86 mm throat and a bottom exit.
    for(int side:{-1,1})s<<box(side*.0455,0,.22375,.0025,.0475,.14125,".70 .82 .88 .25");
    for(int side:{-1,1})s<<box(0,side*.0455,.22375,.043,.0025,.14125,".70 .82 .88 .25");
    for(double height:{.0875,.360})for(int side:{-1,1})s<<box(side*.0455,0,height,.003,.0475,.005,rgba);
  }
  return s.str();
}
std::string override_loader_mount(){
  auto s=stream();
  // The 301 mm perimeter bracket stays fixed while the acrylic chute slides.
  s<<box(0,-.053,.1505,.05105,.004,.1505,".07 .08 .09 1");
  for(int side:{-1,1})s<<box(side*.050,0,.1505,.00105,.0475,.1505,".07 .08 .09 1");
  for(double height:{.032,.285})for(int side:{-1,1})
    s<<"<geom type='sphere' pos='"<<side*.043<<" -.058 "<<height<<"' size='.003' rgba='.62 .65 .68 1' contype='0' conaffinity='0' mass='0' group='2'/>";
  return s.str();
}
std::string override_toggle(const Toggle& toggle){
  auto s=stream();
  for(int i=0;i<3;++i)s<<geom("ov_toggle_"+std::to_string(i),color(i==0?"yellow":i==1?"red":"blue"));
  s<<"<geom type='cylinder' size='.008 .338' quat='.70710678118 0 .70710678118 0' rgba='.07 .075 .08 1' mass='0' contype='0' conaffinity='0' group='2'/>";
  (void)toggle;auto result=s.str();
  // Bit 64 isolates the deformable Toggle-wheel pair (wheel bit 32). Other
  // robot/field contacts remain rigid; wheel/bar pressure is modeled in core.
  size_t at=0;while((at=result.find("contype='16'",at))!=std::string::npos){result.replace(at,12,"contype='64'");at+=12;}
  return result;
}
std::string override_tape(double side){
  auto s=stream();
  auto line=[&](double x,double y,double a,double length,const std::string& rgba){
    s<<"<geom type='box' pos='"<<x<<' '<<y<<" .001' size='"<<length/2<<" .0095 .0005' euler='0 0 "<<a<<"' rgba='"<<rgba<<"' contype='0' conaffinity='0' mass='0' group='2'/>";};
  const double tile=side/6,diamond=tile;
  for(int i=0;i<4;++i){const double a=pi/4+pi*i/2;
    line(diamond/2*std::cos(pi*i/2+pi/4)*std::sqrt(2.),diamond/2*std::sin(pi*i/2+pi/4)*std::sqrt(2.),a+pi/2,diamond*std::sqrt(2.),".93 .94 .92 1");
    const double start=tile/std::sqrt(2.),end=(side/2-tile/2)*std::sqrt(2.);
    for(int parallel:{-1,1})line((start+end)/2*std::cos(a)+parallel*.022*std::cos(a+pi/2),(start+end)/2*std::sin(a)+parallel*.022*std::sin(a+pi/2),a,(end-start),".93 .94 .92 1");
  }
  for(int x:{-1,1})for(int y:{-1,1}){
    const auto rgba=color(x<0?"red":"blue");
    line(x*(side/2-tile/2),y*(side/2-tile/2),pi/2,tile,rgba);
    line(x*(side/2-tile/4),y*(side/2-tile),0,tile/2,rgba);
  }
  return s.str();
}
}
