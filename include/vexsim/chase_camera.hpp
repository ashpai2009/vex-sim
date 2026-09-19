#pragma once
#include "vexsim/simulation.hpp"
#include <algorithm>
#include <cmath>

namespace vexsim {
// A standing driver at the right side of the near field perimeter.
inline mjvCamera driver_station_camera(double field_side_m) {
  mjvCamera view{};mjv_defaultCamera(&view);view.type=mjCAMERA_FREE;
  const double eye_x=field_side_m*.38,eye_y=-field_side_m/2-.55,eye_z=1.35;
  view.lookat[2]=.25;
  const double horizontal=std::hypot(eye_x,eye_y);
  view.azimuth=std::atan2(-eye_y,-eye_x)*180/pi;
  view.elevation=-std::atan2(eye_z-view.lookat[2],horizontal)*180/pi;
  view.distance=std::hypot(horizontal,eye_z-view.lookat[2]);
  return view;
}
// Camera motion only affects rendering, never the simulation clock or physics.
class ChaseCamera {
 public:
  explicit ChaseCamera(CameraConfig settings) : settings_(settings) {}
  void recenter(const State& robot) {
    yaw_offset_deg_=0; initialized_=false; update(robot,0);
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
 private:
  CameraConfig settings_;
  mjvCamera camera_{};
  double yaw_offset_deg_{};
  bool initialized_{};
};
}
