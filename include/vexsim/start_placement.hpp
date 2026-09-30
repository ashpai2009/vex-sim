#pragma once
#include "vexsim/config.hpp"

namespace vexsim {
// Override quadrants are triangles bounded by the field's diagonals. In the
// driver's map R1 is bottom, R2 right, B1 top and B2 left.
enum class StartQuadrant { R1, R2, B1, B2 };
enum class StartWall { North, East, South, West };

struct StartFootprint {
  // Robot-relative world-axis bounds after rotating to the requested heading.
  double min_x{}, max_x{}, min_y{}, max_y{};
};
struct WallStartPose {
  double x_m{}, y_m{}, heading_deg{};
  StartQuadrant quadrant{StartQuadrant::R1};
  StartWall wall{StartWall::South};
};

// Includes the chassis, fixed collision proxies, drive wheels and chassis rollers.
// Mobile attachments remain at their configured starting pose and are checked by
// the physics after placement, rather than assumed to have an arbitrary reach.
StartFootprint start_footprint(const Config& config, double heading_deg);
// fraction=0..1 slides the robot along its quadrant's outer wall while keeping
// the footprint within both diagonal borders and exactly against the wall.
WallStartPose place_on_start_wall(const Config& config, StartQuadrant quadrant,
                                  StartWall wall, double fraction, double heading_deg);
bool allowed_skills_quadrant(const Config& config, StartQuadrant quadrant);
}
