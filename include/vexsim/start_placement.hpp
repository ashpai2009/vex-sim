#pragma once
#include "vexsim/config.hpp"

namespace vexsim {
enum class StartQuadrant { Northwest, Northeast, Southwest, Southeast };
enum class StartWall { North, East, South, West };

struct StartFootprint {
  // Robot-relative world-axis bounds after rotating to the requested heading.
  double min_x{}, max_x{}, min_y{}, max_y{};
};
struct WallStartPose {
  double x_m{}, y_m{}, heading_deg{};
  StartQuadrant quadrant{StartQuadrant::Southwest};
  StartWall wall{StartWall::South};
};

// Includes the chassis, fixed collision proxies, drive wheels and chassis rollers.
// Mobile attachments remain at their configured starting pose and are checked by
// the physics after placement, rather than assumed to have an arbitrary reach.
StartFootprint start_footprint(const Config& config, double heading_deg);
// fraction=0..1 slides the robot along the selected half-wall while keeping its
// footprint entirely inside the chosen quadrant and exactly against the wall.
WallStartPose place_on_start_wall(const Config& config, StartQuadrant quadrant,
                                  StartWall wall, double fraction, double heading_deg);
bool allowed_skills_quadrant(const Config& config, StartQuadrant quadrant);
}
