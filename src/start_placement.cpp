#include "vexsim/start_placement.hpp"
#include <algorithm>
#include <array>
#include <utility>
#include <vector>
#include <cmath>
#include <stdexcept>

namespace vexsim {
namespace {
constexpr double pi = 3.14159265358979323846;
StartWall quadrant_wall(StartQuadrant q) {
  switch(q){
    case StartQuadrant::R1:return StartWall::West;
    case StartQuadrant::R2:return StartWall::South;
    case StartQuadrant::B1:return StartWall::East;
    case StartQuadrant::B2:return StartWall::North;
  }
  throw std::runtime_error("unknown start quadrant");
}
using Mat=std::array<double,9>;using Vec=std::array<double,3>;
Mat multiply(const Mat& a,const Mat& b){Mat r{};
  for(int i=0;i<3;++i)for(int j=0;j<3;++j)for(int k=0;k<3;++k)r[3*i+j]+=a[3*i+k]*b[3*k+j];return r;}
Vec rotate_vec(const Mat& m,const Vec& v){return {m[0]*v[0]+m[1]*v[1]+m[2]*v[2],m[3]*v[0]+m[4]*v[1]+m[5]*v[2],m[6]*v[0]+m[7]*v[1]+m[8]*v[2]};}
// Euler XYZ in degrees, MuJoCo's default sequence, as src/model.cpp emits it.
Mat euler(const std::array<double,3>& d){
  const double a=d[0]*pi/180,b=d[1]*pi/180,g=d[2]*pi/180;
  const double ca=std::cos(a),sa=std::sin(a),cb=std::cos(b),sb=std::sin(b),cg=std::cos(g),sg=std::sin(g);
  return {cb*cg,-cb*sg,sb, sa*sb*cg+ca*sg,-sa*sb*sg+ca*cg,-sa*cb, -ca*sb*cg+sa*sg,ca*sb*sg+sa*cg,ca*cb};
}
Mat about(Vec axis,double angle){
  const double n=std::sqrt(axis[0]*axis[0]+axis[1]*axis[1]+axis[2]*axis[2]);for(auto& v:axis)v/=n;
  const double c=std::cos(angle),s=std::sin(angle),t=1-c,x=axis[0],y=axis[1],z=axis[2];
  return {t*x*x+c,t*x*y-s*z,t*x*z+s*y, t*x*y+s*z,t*y*y+c,t*y*z-s*x, t*x*z-s*y,t*y*z+s*x,t*z*z+c};
}
}
StartFootprint start_footprint(const Config& c, double heading_deg) {
  if(!std::isfinite(heading_deg))throw std::runtime_error("start heading must be finite");
  const double yaw=heading_deg*pi/180,co=std::cos(yaw),si=std::sin(yaw);
  StartFootprint result{1e9,-1e9,1e9,-1e9};
  const auto include=[&](double x,double y,double half_x,double half_y){
    result.min_x=std::min(result.min_x,x-half_x);result.max_x=std::max(result.max_x,x+half_x);
    result.min_y=std::min(result.min_y,y-half_y);result.max_y=std::max(result.max_y,y+half_y);
  };
  const auto box=[&](double x,double y,double sx,double sy,double local_heading){
    const double centre_x=x*co-y*si,centre_y=x*si+y*co;
    const double angle=yaw+local_heading*pi/180;
    const double hx=(std::abs(std::cos(angle))*sx+std::abs(std::sin(angle))*sy)/2;
    const double hy=(std::abs(std::sin(angle))*sx+std::abs(std::cos(angle))*sy)/2;
    include(centre_x,centre_y,hx,hy);
  };
  box(0,0,c.width_m,c.length_m,0);
  for(const auto& b:c.collision_boxes)
    box(b.position_m[0],b.position_m[1],b.size_m[0],b.size_m[1],b.heading_deg);
  // A circular horizontal bound contains the entire wheel even when its axle is
  // diagonal. This is conservative by only the wheel's half-width.
  const double wheel_reach=std::hypot(c.wheel_radius_m,c.wheel_width_m/2);
  for(const auto& w:c.wheels){
    const double x=w.x_m*co-w.y_m*si,y=w.x_m*si+w.y_m*co;
    include(x,y,wheel_reach,wheel_reach);
  }
  // Imported mechanisms at their start pose. Their proxies can reach past the
  // chassis (the 1516X tank's rear Toggle arm stands 4.4 mm past its frame), and
  // a start inside the wall is pushed out on the first step: an unasked launch.
  // Each body's frame follows MJCF: parent * pivot * rest rotation * joint start.
  {
    std::vector<std::pair<Mat,Vec>> frame(c.bodies.size());std::vector<char> done(c.bodies.size(),0);
    const auto solve=[&](auto& self,size_t i)->std::pair<Mat,Vec>{
      if(done[i])return frame[i];
      const auto& b=c.bodies[i];
      std::pair<Mat,Vec> parent{{1,0,0,0,1,0,0,0,1},{0,0,0}};
      for(size_t j=0;j<c.bodies.size();++j)if(c.bodies[j].name==b.parent){parent=self(self,j);break;}
      Mat rotation=multiply(parent.first,euler(b.rest_rotation_deg));
      Vec origin=rotate_vec(parent.first,b.pivot_m);for(int k=0;k<3;++k)origin[k]+=parent.second[k];
      // The joint axis is stated in the parent frame (src/model.cpp axis_in_body).
      const Vec axis=rotate_vec(parent.first,b.axis);
      if(b.joint=="hinge")rotation=multiply(about(axis,b.start*pi/180),rotation);
      else if(b.joint=="slide"){const double n=std::sqrt(axis[0]*axis[0]+axis[1]*axis[1]+axis[2]*axis[2]);
        if(n>0)for(int k=0;k<3;++k)origin[k]+=axis[k]/n*b.start;}
      frame[i]={rotation,origin};done[i]=1;return frame[i];
    };
    for(size_t i=0;i<c.bodies.size();++i){
      const auto [rotation,origin]=solve(solve,i);
      for(const auto& box:c.bodies[i].collision_boxes){
        const Mat local=multiply(rotation,euler({box.rotation_deg[0],box.rotation_deg[1],box.rotation_deg[2]+box.heading_deg}));
        for(int corner=0;corner<8;++corner){
          const Vec offset{(corner&1?.5:-.5)*box.size_m[0],(corner&2?.5:-.5)*box.size_m[1],(corner&4?.5:-.5)*box.size_m[2]};
          const Vec centre=rotate_vec(rotation,box.position_m),turned=rotate_vec(local,offset);
          const double x=origin[0]+centre[0]+turned[0],y=origin[1]+centre[1]+turned[1];
          include(x*co-y*si,x*si+y*co,0,0);
        }
      }
      // A cylinder lies inside the sphere of its radius around each end.
      for(const auto& cylinder:c.bodies[i].collision_cylinders)for(const auto& end:{cylinder.from_m,cylinder.to_m}){
        const Vec centre=rotate_vec(rotation,end);
        const double x=origin[0]+centre[0],y=origin[1]+centre[1];
        include(x*co-y*si,x*si+y*co,cylinder.radius_m,cylinder.radius_m);
      }
    }
  }
  for(const auto& r:c.rollers)if(r.parent=="chassis"){
    const double x=r.position_m[0]*co-r.position_m[1]*si;
    const double y=r.position_m[0]*si+r.position_m[1]*co;
    const double reach=std::hypot(r.radius_m,r.width_m/2);
    include(x,y,reach,reach);
  }
  return result;
}
WallStartPose place_on_start_wall(const Config& c, StartQuadrant q, StartWall wall,
                                  double fraction, double heading_deg) {
  if(!std::isfinite(fraction)||fraction<0||fraction>1)
    throw std::runtime_error("wall start position must be between 0 and 1");
  if(wall!=quadrant_wall(q))
    throw std::runtime_error("selected wall is outside the chosen quadrant");
  const auto f=start_footprint(c,heading_deg);
  const double half=c.field_side_m/2;
  WallStartPose p;
  p.quadrant=q;p.wall=wall;p.heading_deg=heading_deg;
  double low,high;
  if(wall==StartWall::West||wall==StartWall::East){
    p.x_m=wall==StartWall::West?-half-f.min_x:half-f.max_x;
    // West is x <= -|y|, east is x >= |y|. Check the entire projected
    // footprint, not just its centre, against both diagonal borders.
    const double reach=wall==StartWall::West?-(p.x_m+f.max_x):p.x_m+f.min_x;
    low=-reach-f.min_y;high=reach-f.max_y;
  }else{
    p.y_m=wall==StartWall::South?-half-f.min_y:half-f.max_y;
    // South is y <= -|x|, north is y >= |x|.
    const double reach=wall==StartWall::South?-(p.y_m+f.max_y):p.y_m+f.min_y;
    low=-reach-f.min_x;high=reach-f.max_x;
  }
  if(low>high+1e-9)
    throw std::runtime_error("robot footprint does not fit inside this quadrant");
  if(wall==StartWall::West||wall==StartWall::East)p.y_m=low+(high-low)*fraction;
  else p.x_m=low+(high-low)*fraction;
  return p;
}
bool allowed_skills_quadrant(const Config& c, StartQuadrant q) {
  if(!c.has_field||c.field.game!="Override")return true;
  // Override RSC2 starts beside the selected Alliance Station: red on the
  // physical west wall, blue on the physical east wall.
  return q==(c.field.skills_alliance=="blue"?StartQuadrant::B1:StartQuadrant::R1);
}
}
