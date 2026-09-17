#include "vexsim/override_geometry.hpp"
#include <cmath>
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
std::string geom(const std::string& mesh_name,const std::string& rgba,const std::string& extra=""){
  return "<geom type='mesh' mesh='"+mesh_name+"' rgba='"+rgba+"' contype='16' conaffinity='31' condim='3' mass='0' group='1' "+extra+"/>";
}
std::string box(double x,double y,double z,double sx,double sy,double sz,const std::string& rgba,bool collides=true){
  auto s=stream();s<<"<geom type='box' pos='"<<x<<' '<<y<<' '<<z<<"' size='"<<sx<<' '<<sy<<' '<<sz
    <<"' rgba='"<<rgba<<"' mass='0' contype='"<<(collides?16:0)<<"' conaffinity='"<<(collides?31:0)<<"' group='1'/>";return s.str();
}
}
std::string override_assets(){
  auto s=stream();
  for(int half=0;half<2;++half){
    const double sign=half?1:-1;
    const double z[4]={0,.008,.066313,.0825},r[4]={.04015,.0298,.0178,.0178};
    for(int i=0;i<3;++i){const double lo=half?z[i]:-z[i+1],hi=half?z[i+1]:-z[i];
      s<<mesh("ov_pin"+std::to_string(half)+"_"+std::to_string(i),half?r[i]:r[i+1],half?r[i+1]:r[i],lo,hi,12);}
    for(int i=0;i<16;++i){s<<mesh("ov_cup"+std::to_string(half)+"_"+std::to_string(i),half?.0295:.0401,half?.0401:.0295,
      half?0:-.08225,half?.08225:0,16,i,half?.028:.0386,half?.0386:.028);}
    (void)sign;
  }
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
      for(int i=0;i<3;++i)s<<geom("ov_pin"+std::to_string(half)+"_"+std::to_string(i),rgba);
      for(int i=0;i<6;++i){const double a=2*pi*i/6,sign=half?1:-1;
        s<<"<geom type='capsule' fromto='"<<.0188*std::cos(a)<<' '<<.0188*std::sin(a)<<' '<<sign*.066<<' '
          <<.031*std::cos(a)<<' '<<.031*std::sin(a)<<' '<<sign*.010<<"' size='.0012' rgba='"<<rgba
          <<"' contype='0' conaffinity='0' mass='0' group='2'/>";}
    }
  }else{
    for(int half=0;half<2;++half){
      const auto rgba=color(half?"gray":"clear");
      for(int i=0;i<16;++i){
        auto visual=geom("ov_cup"+std::to_string(half)+"_"+std::to_string(i),rgba);
        const auto begin=visual.find("contype='16' conaffinity='31'");
        visual.replace(begin,std::string("contype=\'16\' conaffinity=\'31\'").size(),"contype='0' conaffinity='0'");
        s<<visual;
      }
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
  auto friction=stream();friction<<"friction='"<<type.friction<<" .01 .001' ";
  size_t at=0;while((at=result.find("mass='0'",at))!=std::string::npos){result.insert(at,friction.str());at+=friction.str().size()+8;}
  return result;
}
std::string override_structure(const Structure& structure){
  auto s=stream();
  std::ostringstream c;c<<structure.rgba[0]<<' '<<structure.rgba[1]<<' '<<structure.rgba[2]<<' '<<structure.rgba[3];
  const auto rgba=c.str();
  if(structure.shape=="override_goal"){
    const double raised=structure.size_m[2]-.0825;
    if(raised>0){
      for(int i=0;i<4;++i){const double a=pi/4+pi*i/2;
        s<<box(.05*std::cos(a),.05*std::sin(a),raised/2,.018,.018,raised/2,".095 .10 .11 1");}
      s<<box(0,0,.003,.07125,.07125,.003,".095 .10 .11 1");
    }
    auto offset=stream();offset<<"pos='0 0 "<<raised<<"'";
    for(int i=0;i<8;++i)s<<geom("ov_goal_"+std::to_string(i),rgba,offset.str());
    // Molded base lip, corner fasteners and high-contrast marker plates.
    for(int i=0;i<4;++i){const double a=pi*i/2;
      s<<box(.061*std::cos(a),.061*std::sin(a),raised+.009,.010,.010,.003,".10 .11 .12 1",false);
      s<<"<geom type='sphere' pos='"<<.063*std::cos(a)<<' '<<.063*std::sin(a)<<' '<<raised+.012
        <<"' size='.002' rgba='.7 .72 .74 1' contype='0' conaffinity='0' mass='0' group='2'/>";
    }
    s<<box(0,-.055,raised+.0378,.014,.001,.014,".85 .86 .88 1",false);
    s<<box(0,-.057,raised+.0378,.009,.001,.009,".015 .015 .015 1",false);
    s<<box(.003,-.059,raised+.0408,.003,.001,.003,".85 .86 .88 1",false);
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
  (void)toggle;return s.str();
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
