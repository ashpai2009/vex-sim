#pragma once
#include "vexsim/simulation.hpp"
#include <algorithm>
#include <cmath>

namespace vexsim {
// Where a standing driver's eyes are: centred outside the near perimeter, at
// 1.35 m. This never moves, because the driver does not.
inline void driver_station_eye(double field_side_m, double eye[3]) {
  eye[0]=0; eye[1]=-field_side_m/2-.55; eye[2]=1.35;
}
// The driver's point of view, aimed at a point on the field. The eye is fixed and
// only the aim changes, which is what a driver actually does: they stand still at
// the station and turn their head to follow their robot. Passing no target aims at
// the middle of the field, which is where a view starts before anything moves.
inline mjvCamera driver_station_camera(double field_side_m,
                                      double target_x=0, double target_y=0, double target_z=.25) {
  mjvCamera view{};mjv_defaultCamera(&view);view.type=mjCAMERA_FREE;
  double eye[3];driver_station_eye(field_side_m,eye);
  view.lookat[0]=target_x; view.lookat[1]=target_y; view.lookat[2]=target_z;
  const double dx=eye[0]-target_x,dy=eye[1]-target_y,dz=eye[2]-target_z;
  const double horizontal=std::hypot(dx,dy);
  // MuJoCo puts the eye at lookat minus distance times the forward direction, so
  // the angles describe the direction the camera looks, not where it sits: they
  // point from the eye toward the target, which is the negative of (dx,dy,dz).
  view.azimuth=std::atan2(-dy,-dx)*180/pi;
  view.elevation=-std::atan2(dz,horizontal)*180/pi;
  view.distance=std::hypot(horizontal,dz);
  return view;
}
// A driver's head does not snap. The aim eases toward the robot with the same kind
// of time-based smoothing the chase camera uses, so the view is frame-rate
// independent, and the eye stays exactly where the driver is standing.
class DriverStationCamera {
 public:
  explicit DriverStationCamera(double field_side_m, double smoothing_s=.25)
    : side_(field_side_m), smoothing_s_(smoothing_s) {}
  void aim(const State& robot, double elapsed_s) {
    const double target[3]{robot.x_m,robot.y_m,robot.z_m+.20};
    const double alpha=aimed_ ? -std::expm1(-std::max(0.0,elapsed_s)/std::max(smoothing_s_,1e-6)) : 1;
    for(int i=0;i<3;++i)at_[i]+=(target[i]-at_[i])*alpha;
    aimed_=true;
  }
  void recentre() { aimed_=false; at_[0]=at_[1]=0; at_[2]=.25; }
  mjvCamera view() const { return driver_station_camera(side_,at_[0],at_[1],at_[2]); }
  const double* target() const { return at_; }
 private:
  double side_, smoothing_s_;
  double at_[3]{0,0,.25};
  bool aimed_{};
};
// Camera motion only affects rendering, never the simulation clock or physics.
class ChaseCamera {
 public:
  explicit ChaseCamera(CameraConfig settings) : defaults_(settings), settings_(settings) {}
  void recenter(const State& robot) {
    yaw_offset_deg_=0; initialized_=false; update(robot,0);
  }
  // A new practice session starts from the profile framing even if the driver
  // zoomed or orbited in a previous session.
  void reset_framing(const State& robot) {
    settings_=defaults_;distance_=settings_.distance_m;obstructed_=false;
    recenter(robot);
  }
  void orbit(double dx, double dy) {
    yaw_offset_deg_=std::remainder(yaw_offset_deg_-dx*.3,360.0);
    settings_.elevation_deg=std::clamp(settings_.elevation_deg-dy*.3,-65.0,-5.0);
  }
  void zoom(double amount) { settings_.distance_m=std::clamp(settings_.distance_m*std::exp(amount),.4,8.0); }
  void update(const State& robot, double elapsed_s) {
    const double heading=robot.heading_rad;
    const double target[3]{robot.x_m-std::sin(heading)*settings_.lookahead_m,
      robot.y_m+std::cos(heading)*settings_.lookahead_m,robot.z_m+settings_.target_height_m};
    const double desired_yaw=heading*180/pi+90+yaw_offset_deg_;
    const double alpha=initialized_ ? -std::expm1(-std::max(0.0,elapsed_s)/settings_.smoothing_s) : 1;
    for(int i=0;i<3;++i)camera_.lookat[i]+=(target[i]-camera_.lookat[i])*alpha;
    camera_.azimuth+=std::remainder(desired_yaw-camera_.azimuth,360.0)*alpha;
    camera_.type=mjCAMERA_FREE; camera_.distance=settings_.distance_m; camera_.elevation=settings_.elevation_deg;
    initialized_=true;
  }
  const mjvCamera& view() const { return camera_; }
  // Keep the eye on the robot's side of whatever is between them. MuJoCo's free
  // camera is defined by lookat plus azimuth/elevation/distance, so the only
  // thing to solve for is the distance: cast from the target out along the eye
  // direction and stop short of the first thing the ray hits. Static field
  // geometry and the robot's own bodies both count, because a camera inside a
  // lift tower is as useless as one inside a wall.
  // elapsed_s eases the eye back out once the obstruction clears. Moving in is
  // immediate, because a late pull-in shows the inside of a wall; moving out is
  // smoothed, because an instant snap back is what makes a chase camera jumpy.
  void avoid_obstructions(const mjModel* model, mjData* data, double elapsed_s=0) {
    if(!settings_.avoid_obstructions||!model||!data)return;
    const double azimuth=camera_.azimuth*pi/180,elevation=camera_.elevation*pi/180;
    // Direction from the target towards the eye, matching MuJoCo's convention.
    const mjtNum towards_eye[3]{-std::cos(elevation)*std::cos(azimuth),
                                -std::cos(elevation)*std::sin(azimuth),
                                -std::sin(elevation)};
    const mjtNum from[3]{camera_.lookat[0],camera_.lookat[1],camera_.lookat[2]};
    int hit=-1;
    const double range=mj_ray(model,data,from,towards_eye,nullptr,1,-1,&hit);
    double wanted=settings_.distance_m;
    if(hit>=0&&range>0&&range<wanted+settings_.clearance_m)
      wanted=std::max(settings_.min_distance_m,range-settings_.clearance_m);
    if(elapsed_s>0&&wanted>distance_){
      const double alpha=-std::expm1(-elapsed_s/std::max(settings_.smoothing_s,1e-6));
      wanted=distance_+(wanted-distance_)*alpha;
    }
    distance_=wanted;
    camera_.distance=wanted;
    obstructed_=hit>=0&&wanted<settings_.distance_m-1e-9;
  }
  bool obstructed() const { return obstructed_; }
 private:
  bool obstructed_{};
  const CameraConfig defaults_;
  CameraConfig settings_;
  double distance_{settings_.distance_m};
  mjvCamera camera_{};
  double yaw_offset_deg_{};
  bool initialized_{};
};
}
