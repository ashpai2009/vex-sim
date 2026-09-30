#include "vexsim/start_placement.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace vexsim {
namespace {
constexpr double pi = 3.14159265358979323846;
bool west(StartQuadrant q) { return q==StartQuadrant::Northwest||q==StartQuadrant::Southwest; }
bool north(StartQuadrant q) { return q==StartQuadrant::Northwest||q==StartQuadrant::Northeast; }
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
  if((wall==StartWall::West&&!west(q))||(wall==StartWall::East&&west(q))||
     (wall==StartWall::North&&!north(q))||(wall==StartWall::South&&north(q)))
    throw std::runtime_error("selected wall is outside the chosen quadrant");
  const auto f=start_footprint(c,heading_deg);
  const double half=c.field_side_m/2;
  const double x_low=(west(q)?-half:0)-f.min_x,x_high=(west(q)?0:half)-f.max_x;
  const double y_low=(north(q)?0:-half)-f.min_y,y_high=(north(q)?half:0)-f.max_y;
  if(x_low>x_high+1e-9||y_low>y_high+1e-9)
    throw std::runtime_error("robot footprint does not fit inside this quadrant");
  WallStartPose p;
  p.quadrant=q;p.wall=wall;p.heading_deg=heading_deg;
  p.x_m=x_low+(x_high-x_low)*fraction;
  p.y_m=y_low+(y_high-y_low)*fraction;
  if(wall==StartWall::West)p.x_m=x_low;
  if(wall==StartWall::East)p.x_m=x_high;
  if(wall==StartWall::South)p.y_m=y_low;
  if(wall==StartWall::North)p.y_m=y_high;
  return p;
}
bool allowed_skills_quadrant(const Config& c, StartQuadrant q) {
  if(!c.has_field||c.field.game!="Override")return true;
  // Override RSC2 starts beside the selected Alliance Station. The tracked
  // Override layout places the red station southwest and blue northeast.
  return q==(c.field.skills_alliance=="blue"?StartQuadrant::Northeast:StartQuadrant::Southwest);
}
}
