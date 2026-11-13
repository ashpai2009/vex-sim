#include "vexsim/override_scoring.hpp"
#include <algorithm>
#include <cmath>

namespace vexsim {
namespace {
double dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
Vec3 end_of(const ScoringPin& pin, int side) {  // side +1 top half's tip, -1 bottom half's tip
  return {pin.centre[0] + side * pin_half_length_m * pin.axis[0], pin.centre[1] + side * pin_half_length_m * pin.axis[1],
          pin.centre[2] + side * pin_half_length_m * pin.axis[2]};
}
// A Pin half is nested in a Goal when its tip is inside the socket: within the socket
// radius plus 6 mm of the Goal axis (a seated Pin's flange rests on the rim), below the
// rim by no more than 12 mm above it (an end resting in the funnel) and above 0.12 m
// below it. Interpretation of "partially or completely contained" (see header).
bool in_goal(const Vec3& tip, const ScoringGoal& goal) {
  const double radial = std::hypot(tip[0] - goal.base[0], tip[1] - goal.base[1]);
  return radial < goal_socket_radius_m + .006 && tip[2] < goal.top_z + .012 && tip[2] > goal.top_z - .12;
}
// Which half (+1/-1) of the Cup holds this tip, or 0: inside the rim radius and
// between 5 mm and a full half-length from the Cup's centre along its axis.
int in_cup(const Vec3& tip, const ScoringCup& cup) {
  const Vec3 v{tip[0] - cup.centre[0], tip[1] - cup.centre[1], tip[2] - cup.centre[2]};
  const double along = dot(v, cup.axis);
  const Vec3 radial{v[0] - along * cup.axis[0], v[1] - along * cup.axis[1], v[2] - along * cup.axis[2]};
  if (std::sqrt(dot(radial, radial)) > cup_rim_radius_m) return 0;
  if (std::abs(along) < .005 || std::abs(along) > cup_half_length_m + .004) return 0;
  return along > 0 ? 1 : -1;
}
}  // namespace

int override_quadrant(double x, double y) {
  if (std::abs(x) > std::abs(y)) return x > 0 ? 1 : 3;
  return y > 0 ? 2 : 0;
}

bool in_midfield(const ScoringRobot& robot, double h) {
  // Separating axes of an axis-aligned square and a convex quadrilateral.
  const auto& p = robot.footprint;
  double lo[2]{1e9, 1e9}, hi[2]{-1e9, -1e9};
  for (const auto& c : p) for (int k = 0; k < 2; ++k) { lo[k] = std::min(lo[k], c[k]); hi[k] = std::max(hi[k], c[k]); }
  if (lo[0] > h || hi[0] < -h || lo[1] > h || hi[1] < -h) return false;
  for (int e = 0; e < 4; ++e) {
    const auto& a = p[e]; const auto& b = p[(e + 1) % 4];
    const double nx = -(b[1] - a[1]), ny = b[0] - a[0];
    double plo = 1e9, phi = -1e9, slo = 1e9, shi = -1e9;
    for (const auto& c : p) { const double t = nx * c[0] + ny * c[1]; plo = std::min(plo, t); phi = std::max(phi, t); }
    for (double sx : {-h, h}) for (double sy : {-h, h}) { const double t = nx * sx + ny * sy; slo = std::min(slo, t); shi = std::max(shi, t); }
    if (phi < slo || shi < plo) return false;
  }
  return true;
}

OverrideScore score_override(const std::vector<ScoringPin>& pins, const std::vector<ScoringCup>& cups,
                             const std::vector<ScoringGoal>& goals, const std::array<char, 4>& toggles,
                             const std::vector<ScoringRobot>& robots, double midfield_half_m,
                             bool skills_rules) {
  OverrideScore out;
  out.toggles = toggles;
  out.skills_rules = skills_rules;
  for (const auto& goal : goals)
    if (!goal.midfield && goal.colour != 'n') out.quadrant_colour[size_t(override_quadrant(goal.base[0], goal.base[1]))] = goal.colour;
  const size_t n = pins.size(), m = cups.size();
  // Per Pin half (index 0 bottom, 1 top): the Goal it is nested in, and the Cup/half.
  std::vector<std::array<int, 2>> goal_of(n, {-1, -1}), cup_of(n, {-1, -1}), cup_half(n, {0, 0});
  for (size_t i = 0; i < n; ++i)
    for (int s = 0; s < 2; ++s) {
      const Vec3 tip = end_of(pins[i], s ? 1 : -1);
      for (size_t g = 0; g < goals.size() && goal_of[i][s] < 0; ++g) if (in_goal(tip, goals[g])) goal_of[i][s] = int(g);
      if (goal_of[i][s] >= 0) continue;
      for (size_t c = 0; c < m; ++c) if (const int h = in_cup(tip, cups[c])) { cup_of[i][s] = int(c); cup_half[i][s] = h; break; }
    }
  // Placed, and the Goal each Placed object stands on (for Ownership).
  std::vector<int> pin_root(n, -1), cup_root(m, -1), cup_by(m, -1);
  for (size_t i = 0; i < n; ++i) for (int s = 0; s < 2; ++s) if (goal_of[i][s] >= 0) pin_root[i] = goal_of[i][s];
  for (bool changed = true; changed;) {
    changed = false;
    for (size_t i = 0; i < n; ++i) for (int s = 0; s < 2; ++s) {
      const int c = cup_of[i][s];
      if (c < 0) continue;
      if (pin_root[i] >= 0 && cup_root[size_t(c)] < 0) { cup_root[size_t(c)] = pin_root[i]; cup_by[size_t(c)] = int(i); changed = true; }
      // "in a Cup that is nested in another Placed Pin"
      if (pin_root[i] < 0 && cup_root[size_t(c)] >= 0 && cup_by[size_t(c)] != int(i)) { pin_root[i] = cup_root[size_t(c)]; changed = true; }
    }
  }
  // Midfield Robots and the Midfield Goal's owner.
  for (const auto& robot : robots)
    if (in_midfield(robot, midfield_half_m)) (robot.alliance == "blue" ? out.midfield_blue : out.midfield_red)++;
  out.midfield_owner = out.midfield_red > out.midfield_blue ? 'r' : out.midfield_blue > out.midfield_red ? 'b' : 'n';
  out.red += 8 * out.midfield_red;
  out.blue += 8 * out.midfield_blue;
  for (size_t c = 0; c < m; ++c) out.placed_cups += cup_root[c] >= 0;
  for (size_t i = 0; i < n; ++i) {
    if (pin_root[i] < 0) continue;
    ++out.placed_pins;
    const auto& goal = goals[size_t(pin_root[i])];
    const size_t q = size_t(override_quadrant(goal.base[0], goal.base[1]));
    const char owner = goal.midfield ? out.midfield_owner : toggles[q];
    if (skills_rules) {  // RSC3
      const char qc = out.quadrant_colour[q];
      const bool owned = goal.midfield ? out.midfield_red + out.midfield_blue > 0 : qc != 'n' && toggles[q] == qc;
      for (int s = 0; s < 2; ++s) {
        if (goal_of[i][s] >= 0) continue;
        const int c = cup_of[i][s];
        if (c >= 0 && (cup_half[i][s] > 0) == cups[size_t(c)].top_opaque) continue;
        const std::string& colour = s ? pins[i].top : pins[i].bottom;
        if (colour == "red" || colour == "blue") {
          if (!goal.midfield && qc != colour[0]) continue;  // wrong-coloured Quadrant: not Scored
          out.skills += 5;
          ++(colour == "red" ? out.red_halves : out.blue_halves);
        } else if (owned) { out.skills += 10; ++(qc == 'b' ? out.yellow_blue : out.yellow_red); }
        else ++out.yellow_unowned;
      }
      continue;
    }
    for (int s = 0; s < 2; ++s) {
      if (goal_of[i][s] >= 0) continue;                        // hidden in a Goal
      const int c = cup_of[i][s];
      if (c >= 0 && (cup_half[i][s] > 0) == cups[size_t(c)].top_opaque) continue;  // hidden in an opaque Cup half
      const std::string& colour = s ? pins[i].top : pins[i].bottom;
      if (colour == "red") { out.red += 5; ++out.red_halves; }
      else if (colour == "blue") { out.blue += 5; ++out.blue_halves; }
      else if (owner == 'r') { out.red += 10; ++out.yellow_red; out.yellow_midfield_red += goal.midfield; }
      else if (owner == 'b') { out.blue += 10; ++out.yellow_blue; out.yellow_midfield_blue += goal.midfield; }
      else ++out.yellow_unowned;
    }
  }
  if (skills_rules) { out.skills += 8 * (out.midfield_red + out.midfield_blue); out.red = out.blue = 0; }
  out.autonomous_red = out.red - 8 * out.midfield_red - 10 * out.yellow_midfield_red;
  out.autonomous_blue = out.blue - 8 * out.midfield_blue - 10 * out.yellow_midfield_blue;
  return out;
}
}  // namespace vexsim
