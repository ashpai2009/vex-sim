#pragma once
// V5RC Override scoring per Game Manual v2.1 (October 8, 2026), rules SC2-SC6:
// https://manuals.vex.com/v5/override/v2.1/game/ (docs/RULES_CHECK.md).
//
//   SC2 Placed: a Pin is Placed if one of its halves is nested in a Goal, or in a Cup
//       that is nested with another Placed Pin; a Cup nested with a Placed Pin is Placed.
//   SC3 Scored: each visible half of a Placed Pin is Scored. A half nested in a Goal or
//       in the opaque half of a Cup is not visible. Yellow halves must also be Owned.
//   SC4 Toggle set: fully seated (a face flat on its mounts, at rest) and not touched by
//       a Robot; otherwise neutral (yellow).
//   SC5 Owned: yellow halves in a Quadrant Goal belong to that Quadrant's Toggle colour;
//       in the Midfield Goal, to the Alliance with more Robots in the Midfield.
//   SC6 Midfield: each Robot partly in the Midfield at the end scores 8.
//   Points: alliance-coloured half 5, Owned yellow half 10, Robot in Midfield 8,
//   Autonomous Bonus 12 (evaluated by MatchClock, include/vexsim/match_clock.hpp, from
//   autonomous_red/blue below).
//
// Robot Skills (RSC3, manual v2.1 Section 3) changes SC3/SC5 for one Robot: a red or
// blue half is Scored only in a Goal of a Quadrant of its own colour or in the Midfield
// Goal; a yellow half only when Owned, which in a Quadrant means that Quadrant's Toggle
// is set to the Quadrant's colour and in the Midfield Goal means the Robot ends in the
// Midfield. Red/blue halves score 5, yellow 10, the Robot in the Midfield 8, all to the
// one team (reported in `skills`). A Quadrant's colour is that of the Alliance-coloured
// Goal inside it (definition "Quadrant").
//
// This is pure geometry so it can be tested without physics. Nesting is judged from
// end points and axes with tolerances stated below; the manual's "nested" ("one half of
// a Pin is partially or completely contained within the inner volume of a Cup or
// Goal") has no numeric threshold, so these are interpretations, not official values.
#include <array>
#include <string>
#include <vector>

namespace vexsim {
using Vec3 = std::array<double, 3>;
struct ScoringPin { Vec3 centre{}, axis{0, 0, 1}; std::string top{"yellow"}, bottom{"yellow"}; };  // axis: bottom -> top half
struct ScoringCup { Vec3 centre{}, axis{0, 0, 1}; bool top_opaque{true}; };                        // the gray half is opaque
struct ScoringGoal { Vec3 base{}; double top_z{}; bool midfield{}; char colour{'n'}; };  // colour 'r', 'b' (Alliance Goal) or 'n'
struct ScoringRobot { std::string alliance; std::array<std::array<double, 2>, 4> footprint{}; };    // chassis corners (x, y)

struct OverrideScore {
  double red{}, blue{};
  int placed_pins{}, placed_cups{};
  int red_halves{}, blue_halves{};               // Scored alliance-coloured halves
  int yellow_red{}, yellow_blue{}, yellow_unowned{};
  int midfield_red{}, midfield_blue{};
  std::array<char, 4> toggles{{'n', 'n', 'n', 'n'}};  // per Quadrant: set 'r', 'b' or 'Y' (yellow), else 'n' (not set: neutral)
  char midfield_owner{'n'};
  // SC7.1 (manual 2.1): the Autonomous Period's score leaves out Robots in the Midfield
  // and Midfield Goal yellow Ownership, both end-of-Match conditions (Q&A 3188 agrees).
  int yellow_midfield_red{}, yellow_midfield_blue{};
  double autonomous_red{}, autonomous_blue{};
  // Robot Skills only (RSC3): the single team's total, and each Quadrant's colour.
  bool skills_rules{};
  double skills{};
  std::array<char, 4> quadrant_colour{{'n', 'n', 'n', 'n'}};
};

// Quadrants are the four triangles between the diagonals, numbered by their wall:
// 0 is -y, 1 is +x, 2 is +y, 3 is -x (the Toggle on that wall decides Ownership).
int override_quadrant(double x, double y);
// Midfield: the central square tape region (half-side 0.297 m on the 1516X field,
// one tile across); a Robot counts when any part of its footprint is inside.
bool in_midfield(const ScoringRobot& robot, double half_side_m);
OverrideScore score_override(const std::vector<ScoringPin>& pins, const std::vector<ScoringCup>& cups,
                             const std::vector<ScoringGoal>& goals, const std::array<char, 4>& toggles,
                             const std::vector<ScoringRobot>& robots, double midfield_half_m,
                             bool skills_rules = false);

// Geometry constants (m) from the official drawings (docs/OVERRIDE_IMPLEMENTATION.md).
inline constexpr double pin_half_length_m = .0825, cup_half_length_m = .08225;
inline constexpr double goal_socket_radius_m = .03005, cup_rim_radius_m = .0401;
}
