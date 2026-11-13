// Step 7 lift and pivot trials (docs/LIFT_TRIALS.md, tools/lift-trials.py).
//
// `vex-sim-headless PROFILE lift-trial [key=value,...]` drives an imported lift and
// claw pivot through the profile's own commands and prints one JSON object:
//
//   poses     at fractions of travel (and at given motor turns): every slide stage's
//             displacement, motor turns, retained overlap with the part it rides
//             on, the height above the tile of each named claw point, clearance
//             between the claw/carriage and the chassis, wheels and floor, and (with
//             visual=1) the gap between each moving body's CAD and its parent's
//   timing    full-power rise and lower times, travel after the button is released,
//             and hold sag over two seconds at bottom, halfway and full
//   piston    which end extend selects, both stop angles, switching time, and how
//             far the rod end strays from the point on the claw it should be pinned to
//
// Nothing here changes the model except an optional payload mass on the claw and the
// `extend=BODY:MAX` what-if, which lengthens one linked stage's travel (and its link)
// to show what a proposed coupling would reach. Neither is hardware.
#include "vexsim/simulation.hpp"
#include "vexsim/model.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <iomanip>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
constexpr double pi = 3.14159265358979323846;
constexpr double inch = .0254;
struct Options {
  std::map<std::string, std::string> values;
  double number(const std::string& key, double fallback) const {
    const auto found = values.find(key);
    if (found == values.end()) return fallback;
    size_t used = 0; const double value = std::stod(found->second, &used);
    if (used != found->second.size() || !std::isfinite(value)) throw std::runtime_error("lift-trial option " + key + " must be a finite number");
    return value;
  }
  std::string text(const std::string& key, const std::string& fallback) const {
    const auto found = values.find(key); return found == values.end() ? fallback : found->second;
  }
};
std::vector<std::string> split(const std::string& text, char by) {
  std::vector<std::string> out; std::stringstream s(text);
  for (std::string item; std::getline(s, item, by);) if (!item.empty()) out.push_back(item);
  return out;
}
std::string q(const std::string& s) {
  std::string out = "\"";
  for (char c : s) { if (c == '"' || c == '\\') out += '\\'; out += c; }
  return out + "\"";
}
bool descends(const mjModel* m, int body, int ancestor) {
  for (; body > 0; body = m->body_parentid[body]) if (body == ancestor) return true;
  return false;
}
}  // namespace

std::string run_lift_trial(vexsim::Config config, const std::string& option_list) {
  using vexsim::Command;
  Options opt;
  {
    static const std::set<std::string> keys{"payload_kg", "piece", "fractions", "turns", "lift_cmd", "pivot_cmd", "point",
                                            "extend", "visual", "settle_s", "timing", "piston", "rod_tip"};
    for (const auto& item : split(option_list, ',')) {
      const auto eq = item.find('=');
      if (eq == std::string::npos || !keys.count(item.substr(0, eq))) throw std::runtime_error("unknown lift-trial option: " + item);
      opt.values[item.substr(0, eq)] = item.substr(eq + 1);
    }
  }
  const std::string lift_cmd = opt.text("lift_cmd", "lift");
  vexsim::BodySpec* driver = nullptr;
  for (auto& b : config.bodies) if (b.command == lift_cmd && b.joint == "slide") driver = &b;
  if (!driver) throw std::runtime_error("lift-trial needs a slide body driven by '" + lift_cmd + "'");
  const std::string driver_name = driver->name;
  vexsim::BodySpec* pivot = nullptr;
  const std::string pivot_cmd = opt.text("pivot_cmd", "");
  for (auto& b : config.bodies) if (b.actuator == "pneumatic" && !b.command.empty() && (pivot_cmd.empty() || b.command == pivot_cmd)) { pivot = &b; break; }
  const std::string pivot_name = pivot ? pivot->name : "";
  // What-if: lengthen one linked stage's travel and scale its link to match.
  std::string extended;
  if (opt.values.count("extend")) {
    const auto parts = split(opt.text("extend", ""), ':');
    if (parts.size() != 2) throw std::runtime_error("extend must be BODY:MAX_M");
    for (auto& b : config.bodies) if (b.name == parts[0]) {
      const double travel = std::stod(parts[1]);
      if (b.joint != "slide" || b.linked_to.empty() || b.link_polynomial.size()) throw std::runtime_error("extend names a linearly linked slide");
      const auto* leader = &*std::find_if(config.bodies.begin(), config.bodies.end(), [&](const auto& l) { return l.name == b.linked_to; });
      b.link_ratio = (travel - b.min) / (leader->max - leader->min);
      b.max = travel;
      extended = b.name;
    }
    if (extended.empty()) throw std::runtime_error("extend names no body: " + parts[0]);
  }
  config.validate();
  const double payload = opt.number("payload_kg", opt.text("piece", "") == "pin" ? .06 : opt.text("piece", "") == "cup" ? .045
                                                   : opt.text("piece", "") == "pair" ? .105 : 0);
  const bool visual = opt.number("visual", 0) != 0;

  vexsim::Simulation sim(config);
  if (payload > 0) sim.add_body_mass(pivot ? pivot_name : driver_name, payload);
  const auto* m = sim.model(); auto* d = sim.render_data();
  const double dt = config.timestep_s;
  const int chassis = mj_name2id(m, mjOBJ_BODY, "chassis"), floor = mj_name2id(m, mjOBJ_GEOM, "floor");
  auto id = [&](const std::string& n) { return mj_name2id(m, mjOBJ_BODY, n.c_str()); };
  auto joint_of = [&](const std::string& n) { return mj_name2id(m, mjOBJ_JOINT, (n + "_joint").c_str()); };
  auto qpos = [&](const std::string& n) { return d->qpos[m->jnt_qposadr[joint_of(n)]]; };
  auto collidable = [&](int g) { return m->geom_contype[g] || m->geom_conaffinity[g]; };
  const int driver_body = id(driver_name);
  const int pivot_body = pivot ? id(pivot_name) : -1;
  // The stages: every slide in the driver's chain (itself, its descendants, and what links to it).
  std::vector<const vexsim::BodySpec*> stages;
  // A stage is the driver or a slide that follows it through a link.
  for (const auto& b : config.bodies) if (b.joint == "slide" && (b.name == driver_name || b.linked_to == driver_name)) stages.push_back(&b);
  // Named claw points.
  struct Point { std::string name; int body; std::array<double, 3> local; };
  std::vector<Point> points;
  const int claw_root = pivot_body >= 0 ? pivot_body : driver_body;
  if (pivot_body >= 0) points.push_back({"claw pivot axis", pivot_body, {0, 0, 0}});
  {
    std::vector<int> grips;
    for (const auto& b : config.bodies) if (!b.ratchet_from.empty()) grips.push_back(id(b.name));
    for (const auto& b : config.bodies) for (int g : std::vector<int>(grips)) if (b.linked_to == mj_id2name(m, mjOBJ_BODY, g)) grips.push_back(id(b.name));
    for (int g : grips) points.push_back({std::string("flex wheel centre (") + mj_id2name(m, mjOBJ_BODY, g) + ")", g, {0, 0, 0}});
  }
  for (const auto& spec : split(opt.text("point", ""), ';')) {
    const auto at = spec.find('@');
    if (at == std::string::npos) throw std::runtime_error("point must be NAME=BODY@x:y:z");
    const auto eq = spec.find('=');
    const std::string name = eq == std::string::npos ? spec.substr(0, at) : spec.substr(0, eq);
    const std::string body = spec.substr(eq == std::string::npos ? 0 : eq + 1, at - (eq == std::string::npos ? 0 : eq + 1));
    const auto xyz = split(spec.substr(at + 1), ':');
    if (xyz.size() != 3 || id(body) < 0) throw std::runtime_error("point must be NAME=BODY@x:y:z on a known body: " + spec);
    points.push_back({name, id(body), {std::stod(xyz[0]), std::stod(xyz[1]), std::stod(xyz[2])}});
  }
  auto world = [&](const Point& p) {
    const auto* R = d->xmat + 9 * p.body; const auto* o = d->xpos + 3 * p.body;
    return std::array<double, 3>{o[0] + R[0] * p.local[0] + R[1] * p.local[1] + R[2] * p.local[2],
                                 o[1] + R[3] * p.local[0] + R[4] * p.local[1] + R[5] * p.local[2],
                                 o[2] + R[6] * p.local[0] + R[7] * p.local[1] + R[8] * p.local[2]};
  };
  // Vertical extent of a geom's collision shape.
  auto z_extent = [&](int g) {
    const auto* r = d->geom_xmat + 9 * g; double half = 0;
    if (m->geom_type[g] == mjGEOM_BOX) for (int k = 0; k < 3; ++k) half += std::abs(r[6 + k]) * m->geom_size[3 * g + k];
    else if (m->geom_type[g] == mjGEOM_CYLINDER) half = std::abs(r[8]) * m->geom_size[3 * g + 1] + std::sqrt(std::max(0., 1 - r[8] * r[8])) * m->geom_size[3 * g];
    else half = m->geom_rbound[g];
    return std::array<double, 2>{d->geom_xpos[3 * g + 2] - half, d->geom_xpos[3 * g + 2] + half};
  };
  auto body_z = [&](int body, bool subtree) {
    std::array<double, 2> span{1e9, -1e9};
    for (int g = 0; g < m->ngeom; ++g) if (collidable(g) && (m->geom_bodyid[g] == body || (subtree && descends(m, m->geom_bodyid[g], body)))) {
      const auto e = z_extent(g); span[0] = std::min(span[0], e[0]); span[1] = std::max(span[1], e[1]);
    }
    return span;
  };
  // Signed distance between two geom sets; negative is overlap. The robot's own
  // parts never collide in the engine, so this is the only place an overlap shows.
  auto gap = [&](const std::function<bool(int)>& a, const std::function<bool(int)>& b, std::string* which, double cap = .05) {
    double best = cap;
    for (int i = 0; i < m->ngeom; ++i) if (collidable(i) && a(i)) for (int k = 0; k < m->ngeom; ++k) if (collidable(k) && b(k)) {
      const double centres = std::sqrt(std::pow(d->geom_xpos[3 * i] - d->geom_xpos[3 * k], 2) + std::pow(d->geom_xpos[3 * i + 1] - d->geom_xpos[3 * k + 1], 2) +
                                       std::pow(d->geom_xpos[3 * i + 2] - d->geom_xpos[3 * k + 2], 2));
      if (centres - m->geom_rbound[i] - m->geom_rbound[k] > best) continue;
      mjtNum fromto[6]{};
      double g = mj_geomDistance(m, d, i, k, best, fromto);
      const double w = std::sqrt(std::pow(fromto[3] - fromto[0], 2) + std::pow(fromto[4] - fromto[1], 2) + std::pow(fromto[5] - fromto[2], 2));
      if (g >= 0 && w > 1e-9) g = std::min(w, best);
      if (g < best) {
        best = g;
        if (which) { const char* x = mj_id2name(m, mjOBJ_GEOM, i); const char* y = mj_id2name(m, mjOBJ_GEOM, k);
                     *which = std::string(x ? x : "?") + " / " + (y ? y : "?"); }
      }
    }
    return best;
  };
  auto in_claw = [&](int g) { return descends(m, m->geom_bodyid[g], claw_root) || m->geom_bodyid[g] == claw_root; };
  auto in_lift = [&](int g) { const int b = m->geom_bodyid[g]; return b == driver_body || descends(m, b, driver_body); };
  auto fixed_robot = [&](int g) {
    const int b = m->geom_bodyid[g];
    if (b == chassis) return true;
    for (size_t w = 0; w < config.wheels.size(); ++w) if (b == id("wheel" + std::to_string(w))) return true;
    return b > 0 && descends(m, b, chassis) && !in_lift(g);   // e.g. the Toggle arm
  };
  // Visual attachment: the gap between each moving body's CAD and its parent's.
  auto mesh_gap = [&](int body, int parent) {
    double best = .05;
    for (int a = 0; a < m->ngeom; ++a) if (m->geom_bodyid[a] == body && m->geom_type[a] == mjGEOM_MESH && !collidable(a))
      for (int b = 0; b < m->ngeom; ++b) if (m->geom_bodyid[b] == parent && m->geom_type[b] == mjGEOM_MESH && !collidable(b)) {
        mjtNum fromto[6]{};
        best = std::min<double>(best, mj_geomDistance(m, d, a, b, best, fromto));
      }
    return best;
  };

  Command base;
  auto latch = [&](Command& c, const std::string& name, double target) {
    for (auto& a : c.actions) if (a.name == name) { a = {name, 0, true, target, false}; return; }
    c.actions.push_back({name, 0, true, target, false});
  };
  auto press = [&](Command& c, const std::string& name, double value) {
    for (auto& a : c.actions) if (a.name == name) { a = {name, value, false, 0, false}; return; }
    c.actions.push_back({name, value, false, 0, false});
  };
  auto release = [&](Command& c, const std::string& name) {
    c.actions.erase(std::remove_if(c.actions.begin(), c.actions.end(), [&](const auto& a) { return a.name == name; }), c.actions.end());
  };
  auto run = [&](const Command& c, double seconds, const std::function<void()>& each = {}) {
    for (int i = 0; i < static_cast<int>(std::lround(seconds / dt)); ++i) { sim.step(c); if (each) each(); }
  };
  auto motor_turns = [&]() {
    const double x = qpos(driver_name) - driver->min;
    return driver->has_spool ? vexsim::spool_motor_angle(driver->spool, x) / (2 * pi) : x / driver->output_per_motor_rev;
  };
  const double settle = opt.number("settle_s", 1.5);

  std::ostringstream out; out << std::setprecision(6);
  out << "{\"format\":\"vexsim-lift-trial/1\",\"profile\":" << q(config.name) << ",\"options\":" << q(option_list)
      << ",\"driver\":" << q(driver_name) << ",\"payload_kg\":" << payload;
  if (driver->has_spool)
    out << ",\"spool\":{\"radius_m\":" << driver->spool.radius_m << ",\"gear_ratio\":" << driver->spool.gear_ratio
        << ",\"growth_m_per_turn\":" << driver->spool.growth_m_per_turn << ",\"backlash_deg\":" << driver->spool.backlash_deg << "}";
  else out << ",\"output_per_motor_rev_m\":" << driver->output_per_motor_rev;
  if (!extended.empty()) out << ",\"what_if\":" << q("extended " + extended + " travel and link; not hardware");

  // ---- Poses.
  std::vector<std::pair<std::string, double>> targets;
  for (const auto& f : split(opt.text("fractions", "0:0.25:0.5:0.75:1"), ':'))
    targets.push_back({"fraction " + f, driver->min + std::stod(f) * (driver->max - driver->min)});
  for (const auto& t : split(opt.text("turns", ""), ':')) {
    // Invert the spool (or fixed ratio) for the travel at this many motor turns.
    const double turns = std::stod(t);
    double lo = 0, hi = driver->max - driver->min;
    for (int k = 0; k < 60; ++k) {
      const double mid = (lo + hi) / 2;
      const double at = driver->has_spool ? vexsim::spool_motor_angle(driver->spool, mid) / (2 * pi) : mid / driver->output_per_motor_rev;
      (at < turns ? lo : hi) = mid;
    }
    targets.push_back({"motor turns " + t, driver->min + lo});
  }
  out << ",\"poses\":[";
  for (size_t p = 0; p < targets.size(); ++p) {
    Command pose = base; latch(pose, driver->command, targets[p].second);
    if (pivot) latch(pose, pivot->command, pivot->start);
    run(pose, settle);
    out << (p ? "," : "") << "{\"pose\":" << q(targets[p].first) << ",\"target_m\":" << targets[p].second - driver->min
        << ",\"motor_turns\":" << motor_turns() << ",\"stages\":{";
    for (size_t s = 0; s < stages.size(); ++s) {
      const auto& b = *stages[s];
      const int body = id(b.name), parent = m->body_parentid[body];
      // Retained overlap: how much of this stage's height still shares height with
      // the part it rides on (the parent's proxies; the chassis's within its footprint).
      const auto mine = body_z(body, false);
      std::array<double, 2> theirs{1e9, -1e9};
      for (int g = 0; g < m->ngeom; ++g) if (collidable(g) && m->geom_bodyid[g] == parent) {
        if (parent == chassis) {
          bool near = false;   // chassis proxies beside this stage only
          for (int h = 0; h < m->ngeom && !near; ++h) if (collidable(h) && m->geom_bodyid[h] == body)
            near = std::abs(d->geom_xpos[3 * g] - d->geom_xpos[3 * h]) < m->geom_rbound[g] + m->geom_rbound[h] &&
                   std::abs(d->geom_xpos[3 * g + 1] - d->geom_xpos[3 * h + 1]) < .05;
          if (!near) continue;
        }
        const auto e = z_extent(g); theirs[0] = std::min(theirs[0], e[0]); theirs[1] = std::max(theirs[1], e[1]);
      }
      const double overlap = theirs[0] < 1e8 && mine[0] < 1e8 ? std::min(mine[1], theirs[1]) - std::max(mine[0], theirs[0]) : -1;
      out << (s ? "," : "") << q(b.name) << ":{\"displacement_m\":" << qpos(b.name) - b.min << ",\"travel_m\":" << b.max - b.min
          << ",\"retained_overlap_m\":";
      if (overlap > -1) out << overlap; else out << "null";
      if (visual) out << ",\"cad_gap_to_parent_m\":" << mesh_gap(body, parent);
      out << "}";
    }
    out << "},\"heights_m\":{";
    for (size_t i = 0; i < points.size(); ++i) out << (i ? "," : "") << q(points[i].name) << ":" << world(points[i])[2];
    const auto claw_span = body_z(claw_root, true);
    out << (points.empty() ? "" : ",") << "\"claw top (highest collision proxy)\":" << claw_span[1]
        << ",\"claw bottom (lowest collision proxy)\":" << claw_span[0] << "}";
    std::string which;
    const double to_frame = gap(in_claw, fixed_robot, &which);
    out << ",\"claw_clearance_to_chassis_m\":" << to_frame << ",\"claw_closest_chassis_pair\":" << q(which);
    const double to_floor = gap(in_lift, [&](int g) { return g == floor; }, &which, .5);
    out << ",\"lift_clearance_to_floor_m\":" << to_floor;
    if (visual && pivot_body >= 0) out << ",\"claw_cad_gap_to_carriage_m\":" << mesh_gap(pivot_body, m->body_parentid[pivot_body]);
    out << "}";
  }
  out << "]";

  // ---- Timing: full power up and down, the stop after release, hold sag.
  if (opt.number("timing", 1) != 0) {
    const double travel = driver->max - driver->min;
    auto x = [&] { return qpos(driver_name) - driver->min; };
    Command bottom = base; latch(bottom, driver->command, driver->min); if (pivot) latch(bottom, pivot->command, pivot->start);
    run(bottom, settle);
    Command up = bottom; press(up, driver->command, 1);
    double t50 = -1, t95 = -1, t = 0;
    for (int i = 0; i < static_cast<int>(6 / dt) && t95 < 0; ++i) { sim.step(up); t += dt; if (t50 < 0 && x() >= .5 * travel) t50 = t; if (x() >= .95 * travel) t95 = t; }
    Command held = bottom; release(held, driver->command);
    const double at_release = x(); double peak = at_release;
    run(held, .3, [&] { peak = std::max(peak, x()); });
    const double after_03 = x();
    run(held, 2);
    const double after_2 = x();
    Command down = held; press(down, driver->command, -1);
    double l50 = -1, l05 = -1; t = 0;
    for (int i = 0; i < static_cast<int>(6 / dt) && l05 < 0; ++i) { sim.step(down); t += dt; if (l50 < 0 && x() <= .5 * travel) l50 = t; if (x() <= .05 * travel) l05 = t; }
    // A short tap from the bottom: does the lift stop when the button is let go?
    run(bottom, settle);
    run(up, .25);
    const double tap_release = x(); double tap_peak = tap_release;
    run(held, .3, [&] { tap_peak = std::max(tap_peak, x()); });
    run(held, 2);
    out << ",\"timing\":{\"rise_to_50pct_s\":" << t50 << ",\"rise_to_95pct_s\":" << t95
        << ",\"overrun_after_release_at_top_m\":" << peak - at_release << ",\"sag_0p3_to_2p3_s_at_top_m\":" << after_03 - after_2
        << ",\"lower_to_50pct_s\":" << l50 << ",\"lower_to_5pct_s\":" << l05
        << ",\"tap_overrun_after_release_m\":" << tap_peak - tap_release << ",\"tap_drift_2s_m\":" << x() - tap_peak << "}";
    // Hold sag at three latched positions.
    out << ",\"hold\":[";
    int n = 0;
    for (double f : {0., .5, 1.}) {
      Command h = base; latch(h, driver->command, driver->min + f * travel); if (pivot) latch(h, pivot->command, pivot->start);
      run(h, settle);
      const double before = x();
      run(h, 2);
      out << (n++ ? "," : "") << "{\"fraction\":" << f << ",\"error_m\":" << x() - f * travel << ",\"drift_2s_m\":" << x() - before << "}";
    }
    out << "]";
  }

  // ---- Piston: polarity, stops, switching time, rod-to-claw pin.
  if (pivot && opt.number("piston", 1) != 0) {
    const double scale = pi / 180;
    Command mid = base; latch(mid, driver->command, (driver->min + driver->max) / 2); latch(mid, pivot->command, pivot->min);
    run(mid, settle);
    // The rod: a slide linked to the pivot (or to a linked cylinder) whose far end
    // should stay pinned to the claw. Its tip is the end of its inertia box.
    const vexsim::BodySpec* rod = nullptr;
    for (const auto& b : config.bodies) if (b.joint == "slide" && !b.linked_to.empty()) {
      for (const vexsim::BodySpec* c = &b; c && !c->linked_to.empty();) {
        if (c->linked_to == pivot_name) { rod = &b; break; }
        const auto next = std::find_if(config.bodies.begin(), config.bodies.end(), [&](const auto& x) { return x.name == c->linked_to; });
        c = next == config.bodies.end() ? nullptr : &*next;
      }
      if (rod) break;
    }
    std::array<double, 3> tip_local{};
    if (rod) {
      double n = std::sqrt(rod->axis[0] * rod->axis[0] + rod->axis[1] * rod->axis[1] + rod->axis[2] * rod->axis[2]);
      double half = 0; for (int k = 0; k < 3; ++k) half += std::abs(rod->axis[k] / n) * rod->inertia_size_m[k] / 2;
      for (int k = 0; k < 3; ++k) tip_local[k] = rod->com_offset_m[k] + rod->axis[k] / n * half;
    }
    if (opt.values.count("rod_tip")) {   // the rod-body point that should stay pinned
      const auto xyz = split(opt.text("rod_tip", ""), ':');
      if (xyz.size() != 3) throw std::runtime_error("rod_tip must be x:y:z in the rod body's frame");
      for (int k = 0; k < 3; ++k) tip_local[k] = std::stod(xyz[k]);
    }
    Point tip{"rod tip", rod ? id(rod->name) : -1, tip_local};
    // The pin on the claw: where the tip is at the retracted stop, carried by the claw.
    std::array<double, 3> pin_local{};
    if (rod) {
      const auto w = world(tip); const auto* R = d->xmat + 9 * pivot_body; const auto* o = d->xpos + 3 * pivot_body;
      const double delta[3]{w[0] - o[0], w[1] - o[1], w[2] - o[2]};
      for (int a = 0; a < 3; ++a) pin_local[a] = R[a] * delta[0] + R[3 + a] * delta[1] + R[6 + a] * delta[2];
    }
    Point pin{"pin", pivot_body, pin_local};
    auto heights = [&] { std::ostringstream h; h << std::setprecision(6) << "{";
      for (size_t i = 0; i < points.size(); ++i) h << (i ? "," : "") << q(points[i].name) << ":" << world(points[i])[2];
      h << "}"; return h.str(); };
    const double low_angle = qpos(pivot_name) / scale;
    const std::string low_heights = heights();
    Command extend = mid; release(extend, pivot->command); press(extend, pivot->command, 1);
    double t90 = -1, t = 0, worst_pin = 0;
    const double span = (pivot->max - pivot->min) * scale;
    for (int i = 0; i < static_cast<int>(1.5 / dt); ++i) {
      sim.step(extend); t += dt;
      if (t90 < 0 && std::abs(qpos(pivot_name) - pivot->min * scale) >= .9 * span) t90 = t;
      if (rod) { const auto a = world(tip), b = world(pin); worst_pin = std::max(worst_pin, std::sqrt(std::pow(a[0] - b[0], 2) + std::pow(a[1] - b[1], 2) + std::pow(a[2] - b[2], 2))); }
    }
    auto pin_offset = [&] { if (!rod) return -1.; const auto a = world(tip), b = world(pin);
      return std::sqrt(std::pow(a[0] - b[0], 2) + std::pow(a[1] - b[1], 2) + std::pow(a[2] - b[2], 2)); };
    const double pin_extended = pin_offset();
    const double high_angle = qpos(pivot_name) / scale;
    const std::string high_heights = heights();
    std::string which; const double clear_extended = gap(in_claw, fixed_robot, &which);
    const double floor_extended = gap(in_lift, [&](int g) { return g == floor; }, nullptr, .5);
    Command retract = mid; release(retract, pivot->command); press(retract, pivot->command, -1);
    double r90 = -1; t = 0;
    for (int i = 0; i < static_cast<int>(1.5 / dt); ++i) {
      sim.step(retract); t += dt;
      if (r90 < 0 && std::abs(qpos(pivot_name) - pivot->max * scale) >= .9 * span) r90 = t;
      if (rod) { const auto a = world(tip), b = world(pin); worst_pin = std::max(worst_pin, std::sqrt(std::pow(a[0] - b[0], 2) + std::pow(a[1] - b[1], 2) + std::pow(a[2] - b[2], 2))); }
    }
    out << ",\"piston\":{\"body\":" << q(pivot_name) << ",\"extend_selects\":" << q(high_angle > low_angle ? "max" : "min")
        << ",\"retracted_deg\":" << low_angle << ",\"extended_deg\":" << high_angle
        << ",\"extend_90pct_s\":" << t90 << ",\"retract_90pct_s\":" << r90
        << ",\"heights_retracted_m\":" << low_heights << ",\"heights_extended_m\":" << high_heights
        << ",\"claw_clearance_to_chassis_extended_m\":" << clear_extended << ",\"lift_clearance_to_floor_extended_m\":" << floor_extended
        << ",\"rod\":" << (rod ? q(rod->name) : "null") << ",\"rod_tip_to_claw_pin_max_m\":";
    if (rod) out << worst_pin << ",\"rod_tip_to_claw_pin_at_rest_extended_m\":" << pin_extended
                 << ",\"rod_tip_to_claw_pin_at_rest_retracted_m\":" << pin_offset(); else out << "null";
    out << ",\"force\":" << (pivot->pneumatic_force > 0 ? pivot->pneumatic_force : 3.) << ",\"force_note\":\"provisional\"}";
  }
  out << ",\"inch\":" << inch << "}";
  return out.str();
}
