// Step 5 impact scenarios (docs/IMPACT_VALIDATION.md, tools/impact-eval.py).
//
// Each scenario drives or rolls the robot into one thing at a stated speed,
// heading, lift height and payload, and prints one JSON line describing the
// impact: speed just before first contact, rebound, chassis rise and tilt, wheel
// lift, contact force and impulse, any force felt before the proxies actually
// touch, and an energy account that separates work paid for by motors and the
// test pull from energy the contact handling itself added or removed. Nothing
// here changes the model; it only places the robot, commands it and measures.
#include "vexsim/simulation.hpp"
#include "vexsim/field.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
constexpr double pi = 3.14159265358979323846;
double rad(double degrees) { return degrees * pi / 180; }

struct Options {
  std::map<std::string, std::string> values;
  double number(const std::string& key, double fallback) const {
    const auto found = values.find(key);
    if (found == values.end()) return fallback;
    size_t used = 0; const double value = std::stod(found->second, &used);
    if (used != found->second.size() || !std::isfinite(value)) throw std::runtime_error("impact option " + key + " must be a finite number");
    return value;
  }
  std::string text(const std::string& key, const std::string& fallback) const {
    const auto found = values.find(key); return found == values.end() ? fallback : found->second;
  }
};
Options parse(const std::string& list) {
  static const std::set<std::string> keys{"speed", "approach_deg", "angle_deg", "offset", "lift", "payload_kg", "payload_body",
                                          "power", "after", "runup", "presses", "press_s", "press_effort", "spin", "goal",
                                          "piece", "count", "lying_deg", "standing", "spacing", "trace", "trace_file", "visual"};
  Options o; std::stringstream stream(list);
  for (std::string item; std::getline(stream, item, ',');) {
    if (item.empty()) continue;
    const auto eq = item.find('=');
    if (eq == std::string::npos || !keys.count(item.substr(0, eq)))
      throw std::runtime_error("unknown impact option (expected key=value): " + item);
    o.values[item.substr(0, eq)] = item.substr(eq + 1);
  }
  return o;
}
bool descends(const mjModel* m, int body, int ancestor) {
  for (; body > 0; body = m->body_parentid[body]) if (body == ancestor) return true;
  return ancestor == 0 && body == 0;
}
std::uint64_t fold(std::uint64_t hash, const void* bytes, size_t count) {
  const auto* p = static_cast<const unsigned char*>(bytes);
  for (size_t i = 0; i < count; ++i) { hash ^= p[i]; hash *= 0x100000001b3ull; }
  return hash;
}
}  // namespace

std::string run_impact_test(vexsim::Config config, const std::string& scenario, const std::string& option_list) {
  using vexsim::Command;
  const auto opt = parse(option_list);
  static const std::set<std::string> scenarios{"wall", "goal", "toggle", "pieces", "spawn"};
  if (!scenarios.count(scenario)) throw std::runtime_error("impact scenario must be wall, goal, toggle, pieces or spawn");
  const double speed = opt.number("speed", .5), approach = opt.number("approach_deg", scenario == "toggle" ? 0 : 0);
  const double angle = opt.number("angle_deg", 0), offset = opt.number("offset", 0);
  const double lift_fraction = opt.number("lift", 0), payload = opt.number("payload_kg", 0);
  const std::string power = opt.text("power", scenario == "toggle" || scenario == "pieces" ? "hold" : "coast");
  const double after = opt.number("after", scenario == "toggle" ? 1.5 : 2);
  const int presses = static_cast<int>(opt.number("presses", 1));
  const double press_s = opt.number("press_s", 1), spin = opt.number("spin", 0);
  if (!(speed > 0 && speed <= 3)) throw std::runtime_error("impact speed must be in (0, 3] m/s");
  if (lift_fraction < 0 || lift_fraction > 1) throw std::runtime_error("lift must be a fraction of travel, 0..1");
  if (power != "coast" && power != "hold") throw std::runtime_error("power must be coast or hold");
  if (presses < 1 || presses > 20 || press_s <= 0 || press_s > 5) throw std::runtime_error("presses must be 1..20 and press_s in (0, 5]");
  if (std::abs(spin) > 1 || after <= 0 || after > 10) throw std::runtime_error("spin must be in [-1, 1] and after in (0, 10] s");
  if (std::abs(angle) > 80) throw std::runtime_error("angle_deg must be within +-80 of the target normal");

  // ---- Scene: the profile's own solver settings, with only the target left on the field.
  const bool field = config.has_field;
  if (scenario != "wall" && scenario != "spawn" && !field) throw std::runtime_error(scenario + " impacts need a profile with a field_file");
  config.keep_upright = config.keep_upright;  // A profile's own choice; reported, never forced here.
  std::vector<vexsim::PieceType> types = config.field.piece_types;
  vexsim::Structure goal{};
  vexsim::Toggle toggle{};
  if (field) {
    const auto goals = config.field.structures;
    const auto toggles = config.field.toggles;
    config.field.pieces.clear(); config.field.structures.clear(); config.field.toggles.clear(); config.field.zones.clear();
    if (scenario == "goal") {
      // Goal heights by kind: the low corner Goals, the tall ones, the centre Goal.
      const std::string kind = opt.text("goal", "low");
      const double want = kind == "low" ? .0825 : kind == "high" ? .1465 : kind == "centre" ? .2227 : -1;
      if (want < 0) throw std::runtime_error("goal must be low, high or centre");
      bool found = false;
      for (const auto& s : goals) if (s.shape == "override_goal" && std::abs(s.size_m[2] - want) < 1e-4) { goal = s; found = true; break; }
      if (!found) throw std::runtime_error("the profile's field has no " + kind + " Goal");
      goal.position_m = {0, .5, 0}; goal.heading_deg = 0;
      config.field.structures.push_back(goal);
    } else if (scenario == "toggle") {
      bool found = false;   // The Toggle on the +Y wall, wherever the field puts it.
      for (const auto& t : toggles) if (t.rotary && t.position_m[1] > config.field_side_m / 2 - .2) { toggle = t; found = true; break; }
      if (!found) throw std::runtime_error("the profile's field has no rotary Toggle on the +Y wall");
      config.field.toggles.push_back(toggle);
    } else if (scenario == "pieces") {
      const std::string kind = opt.text("piece", "pin");
      const int count = static_cast<int>(opt.number("count", 3));
      const double lying = opt.number("lying_deg", 90);
      const bool standing = opt.number("standing", 0) != 0;
      if (count < 1 || count > 12) throw std::runtime_error("count must be 1..12");
      const auto type = std::find_if(types.begin(), types.end(), [&](const auto& t) { return t.name == kind; });
      if (type == types.end()) throw std::runtime_error("the profile's field has no piece type " + kind);
      // Default spacing leaves 3 cm between neighbours: a lying piece's axis is
      // across the path (lying_deg 90) or along it (0); standing, its diameter.
      const double across = standing ? 2 * type->radius_m
                          : std::abs(std::sin(rad(lying))) * type->height_m + std::abs(std::cos(rad(lying))) * 2 * type->radius_m;
      const double spacing = opt.number("spacing", across + .03);
      for (int i = 0; i < count; ++i) {
        vexsim::PieceInstance p; p.type = kind; p.top_color = "yellow"; p.bottom_color = "yellow";
        // A row across the path, 0.5 m ahead of where the robot will start rolling.
        p.position_m = {(i - (count - 1) / 2.0) * spacing, .2, 0};
        p.roll_deg = standing ? 0 : 90; p.heading_deg = lying;
        config.field.pieces.push_back(p);
      }
    }
  }
  vexsim::Simulation sim(config);
  auto* m = sim.model(); auto* d = sim.render_data();
  const double dt = config.timestep_s;
  const int chassis = mj_name2id(m, mjOBJ_BODY, "chassis");
  std::vector<char> robot(m->nbody, 0);
  for (int b = 1; b < m->nbody; ++b) robot[b] = descends(m, b, chassis);
  double robot_mass = 0; for (int b = 1; b < m->nbody; ++b) if (robot[b]) robot_mass += m->body_mass[b];

  // Target bodies (and, for the wall, the perimeter geoms of world body 0).
  std::vector<int> target_geoms, other_geoms;
  std::vector<int> target_bodies;
  auto collidable = [&](int g) { return m->geom_contype[g] || m->geom_conaffinity[g]; };
  int wall_geom = -1;
  for (int w = 0; w < 4; ++w) {
    const int g = mj_name2id(m, mjOBJ_GEOM, ("wall" + std::to_string(w)).c_str());
    if (g >= 0 && m->geom_pos[3 * g + 1] > 1) wall_geom = g;  // the +Y wall
  }
  if (scenario == "wall" || scenario == "spawn") target_geoms.push_back(wall_geom);
  else if (scenario == "goal") target_bodies.push_back(mj_name2id(m, mjOBJ_BODY, goal.name.c_str()));
  else if (scenario == "toggle") {
    target_bodies.push_back(mj_name2id(m, mjOBJ_BODY, (toggle.name + "_mount").c_str()));
  } else for (size_t i = 0; i < config.field.pieces.size(); ++i)
    target_bodies.push_back(mj_name2id(m, mjOBJ_BODY, ("piece" + std::to_string(i)).c_str()));
  for (int g = 0; g < m->ngeom; ++g) {
    if (!collidable(g)) continue;
    const int b = m->geom_bodyid[g];
    if (std::any_of(target_bodies.begin(), target_bodies.end(), [&](int t) { return t >= 0 && descends(m, b, t); })) target_geoms.push_back(g);
  }
  for (int w = 0; w < 4; ++w) {
    const int g = mj_name2id(m, mjOBJ_GEOM, ("wall" + std::to_string(w)).c_str());
    if (g >= 0 && std::find(target_geoms.begin(), target_geoms.end(), g) == target_geoms.end()) other_geoms.push_back(g);
  }
  if (target_geoms.empty()) throw std::runtime_error("impact target has no collision geometry");
  std::vector<int> robot_geoms;
  for (int g = 0; g < m->ngeom; ++g) if (robot[m->geom_bodyid[g]] && collidable(g)) robot_geoms.push_back(g);
  std::vector<int> visual_geoms;
  for (int g = 0; g < m->ngeom; ++g)
    if (robot[m->geom_bodyid[g]] && !collidable(g) && m->geom_type[g] == mjGEOM_MESH) visual_geoms.push_back(g);
  auto is_target_geom = [&](int g) { return std::find(target_geoms.begin(), target_geoms.end(), g) != target_geoms.end(); };

  // Smallest signed distance between any robot proxy and the target, by GJK/EPA
  // on the actual collision shapes, collidable pair or not (the Toggle flexwheels
  // meet the bar through the simulator's own law, not a MuJoCo contact).
  auto clearance = [&](const std::vector<int>& from, double cap, std::string* which = nullptr, std::string* against = nullptr) {
    double best = cap;
    // The collision pipeline's own contacts are authoritative where they exist.
    for (int k = 0; k < d->ncon; ++k) {
      const auto& con = d->contact[k];
      const int g1 = con.geom[0], g2 = con.geom[1];
      const bool forward = std::find(from.begin(), from.end(), g1) != from.end() && is_target_geom(g2);
      const bool backward = std::find(from.begin(), from.end(), g2) != from.end() && is_target_geom(g1);
      if ((forward || backward) && con.dist < best) {
        best = con.dist;
        const int a = forward ? g1 : g2, b = forward ? g2 : g1;
        if (which) { const char* gn = mj_id2name(m, mjOBJ_GEOM, a); const char* bn = mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[a]);
                     *which = std::string(gn ? gn : "geom" + std::to_string(a)) + "@" + (bn ? bn : "?"); }
        if (against) { const char* gn = mj_id2name(m, mjOBJ_GEOM, b); const char* bn = mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[b]);
                       *against = std::string(gn ? gn : "geom" + std::to_string(b)) + "@" + (bn ? bn : "world"); }
      }
    }
    for (int a : from) for (int b : target_geoms) {
      const double centres = std::sqrt(std::pow(d->geom_xpos[3 * a] - d->geom_xpos[3 * b], 2) + std::pow(d->geom_xpos[3 * a + 1] - d->geom_xpos[3 * b + 1], 2) +
                                       std::pow(d->geom_xpos[3 * a + 2] - d->geom_xpos[3 * b + 2], 2));
      if (centres - m->geom_rbound[a] - m->geom_rbound[b] > best) continue;
      // MuJoCo's box-box distance can report 0 (or distmax) with a witness segment
      // that says otherwise; for a separated pair the segment length is the
      // distance. Penetration (a negative result) is taken as reported.
      mjtNum fromto[6]{};
      double gap = mj_geomDistance(m, d, a, b, best, fromto);
      const double witness = std::sqrt(std::pow(fromto[3] - fromto[0], 2) + std::pow(fromto[4] - fromto[1], 2) + std::pow(fromto[5] - fromto[2], 2));
      if (gap >= 0 && witness > 1e-9) gap = std::min<double>(witness, cap);
      if (gap < best) {
        best = gap;
        if (which) {
          const char* gn = mj_id2name(m, mjOBJ_GEOM, a); const char* bn = mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[a]);
          *which = std::string(gn ? gn : "geom" + std::to_string(a)) + "@" + (bn ? bn : "?");
        }
        if (against) {
          const char* gn = mj_id2name(m, mjOBJ_GEOM, b); const char* bn = mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[b]);
          *against = std::string(gn ? gn : "geom" + std::to_string(b)) + "@" + (bn ? bn : "world");
        }
      }
    }
    return best;
  };

  // ---- spawn: the closest start pose the placement check accepts against the +Y
  // wall, at heading approach_deg + angle_deg. Anything the robot's proxies overlap
  // there is pushed out by the solver at the first step, which is a launch the
  // driver never caused, so it is measured, not assumed away.
  if (scenario == "spawn") {
    const double h = approach + angle;
    double lo = 0, hi = config.field_side_m / 2;
    for (int i = 0; i < 40; ++i) {
      const double mid = (lo + hi) / 2;
      try { sim.place_robot(0, mid, h); lo = mid; } catch (const std::exception&) { hi = mid; }
    }
    sim.place_robot(0, lo, h);
    double overlap = 0; std::string deepest_geom;
    for (int k = 0; k < d->ncon; ++k) {
      const auto& con = d->contact[k];
      const bool r1 = robot[m->geom_bodyid[con.geom[0]]], r2 = robot[m->geom_bodyid[con.geom[1]]];
      if (r1 == r2 || con.dist >= overlap) continue;
      const int mine = r1 ? con.geom[0] : con.geom[1], theirs = r1 ? con.geom[1] : con.geom[0];
      if (theirs == mj_name2id(m, mjOBJ_GEOM, "floor")) continue;
      overlap = con.dist;
      const char* gn = mj_id2name(m, mjOBJ_GEOM, mine); const char* bn = mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[mine]);
      deepest_geom = std::string(gn ? gn : "geom" + std::to_string(mine)) + "@" + (bn ? bn : "?");
    }
    sim.set_energy_ledger(true);
    const double z0 = sim.state().z_m;
    double peak_speed = 0, peak_rise = 0, peak_tilt = 0, peak_ke = 0;
    for (int i = 0; i < static_cast<int>(1 / dt); ++i) {
      sim.step({});
      const auto s = sim.state();
      peak_speed = std::max(peak_speed, std::hypot(s.vx_m_s, s.vy_m_s)); peak_rise = std::max(peak_rise, s.z_m - z0);
      peak_tilt = std::max(peak_tilt, s.tilt_deg); peak_ke = std::max(peak_ke, sim.energy_ledger().robot_kinetic_j);
    }
    std::ostringstream out; out << std::setprecision(8);
    out << "{\"format\":\"vexsim-impact/1\",\"scenario\":\"spawn\",\"profile\":\"" << config.name << "\",\"heading_deg\":" << h
        << ",\"wall_clearance_m\":" << config.field_side_m / 2 - lo << ",\"spawn_overlap_m\":" << -overlap
        << ",\"deepest_geom\":\"" << deepest_geom << "\",\"peak_speed_m_s\":" << peak_speed << ",\"peak_rise_m\":" << peak_rise
        << ",\"peak_tilt_deg\":" << peak_tilt << ",\"peak_robot_kinetic_j\":" << peak_ke << "}";
    return out.str();
  }
  // ---- Geometry of the approach. The robot travels along unit d (world), aimed
  // at the target; approach_deg is that direction in robot axes (0 front, 90 its
  // right side, 180 rear), angle_deg tilts d away from the target's normal.
  const double travel = rad(90 + angle);
  const std::array<double, 2> dir{std::cos(travel), std::sin(travel)};
  const double heading = angle + approach;
  std::array<double, 2> aim{offset * std::cos(travel - pi / 2), offset * std::sin(travel - pi / 2)};
  if (scenario == "goal") aim = {aim[0] + goal.position_m[0], aim[1] + goal.position_m[1]};
  else if (scenario == "toggle" || scenario == "wall") aim = {aim[0], aim[1] + config.field_side_m / 2};
  else aim = {aim[0], aim[1] + .2};
  // Position s along the line: the robot origin at aim + d * s. Find the s where
  // the proxies first touch, s_touch, by bisection on the exact distance.
  auto place = [&](double s) {
    try { sim.place_robot(aim[0] + dir[0] * s, aim[1] + dir[1] * s, heading); return true; }
    catch (const std::exception&) { return false; }
  };
  double clear_s = -3, touch_s = 0;
  for (double s = -.2;; s -= .2) {
    if (s < -3.2) throw std::runtime_error("no clear start pose on the approach line");
    if (place(s) && clearance(robot_geoms, .02) > 1e-4) { clear_s = s; break; }
  }
  for (int i = 0; i < 40; ++i) {
    const double mid = (clear_s + touch_s) / 2;
    if (place(mid) && clearance(robot_geoms, .02) > 0) clear_s = mid; else touch_s = mid;
  }
  const double contact_s = clear_s;
  // Run-up: enough to reach speed with room to spare, inside the field.
  const double runup = opt.number("runup", std::max(.35, .25 + .45 * speed * speed));
  double start_s = contact_s - runup;
  while (!place(start_s)) { start_s += .05; if (start_s > contact_s - .1) throw std::runtime_error("no room for the run-up"); }
  if (!sim.start_contact_violation().empty()) throw std::runtime_error("start pose touches " + sim.start_contact_violation());
  // A scene that starts interpenetrating is a launch before the test begins.
  for (int k = 0; k < d->ncon; ++k) if (d->contact[k].dist < -.001) {
    const char* a = mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[d->contact[k].geom[0]]);
    const char* b = mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[d->contact[k].geom[1]]);
    throw std::runtime_error(std::string("the scene starts with ") + (a ? a : "world") + " inside " + (b ? b : "world") +
                             "; increase spacing");
  }

  // ---- Mechanisms: raise the lift to its fraction of travel and add the payload.
  std::string payload_body = opt.text("payload_body", "");
  int imported_lift = -1;
  for (size_t i = 0; i < config.bodies.size(); ++i) if (config.bodies[i].command == "lift" && config.bodies[i].joint == "slide") imported_lift = int(i);
  if (payload_body.empty()) {
    if (config.claw.enabled) payload_body = "claw";
    else for (const auto& b : config.bodies) if (b.name == "claw" || b.command == "claw") { payload_body = b.name; break; }
    if (payload_body.empty()) payload_body = "chassis";
  }
  if (payload > 0) sim.add_body_mass(payload_body, payload);
  const double total_mass = robot_mass + payload;
  Command base;
  double lift_target = 0;
  if (imported_lift >= 0) {
    const auto& b = config.bodies[imported_lift];
    lift_target = b.min + lift_fraction * (b.max - b.min);
    base.actions.push_back({b.command, 0, true, lift_target, false});
  }
  const size_t n = config.wheels.size();
  auto drive = [&](double effort) {
    Command c = base;
    const double a = rad(approach);
    c.wheel_effort = vexsim::mix_drive(config, {effort * std::cos(a), effort * std::sin(a), 0});
    return c;
  };
  if (power == "hold" && config.drivetrain_type == "tank" && std::abs(std::sin(rad(approach))) > 1e-6)
    throw std::runtime_error("a tank cannot drive sideways; use power=coast for side impacts");
  Command coast = base; coast.wheel_effort.assign(n, 0.); coast.wheel_stop.assign(n, Command::Stop::Coast);
  // Raise first, standing well back, then let everything settle.
  for (int i = 0; i < static_cast<int>(3 / dt); ++i) {
    Command c = coast;
    if (config.lift.enabled && imported_lift < 0) {
      const double h = sim.state().mechanisms.lift_height_m, want = lift_fraction * config.lift.travel_m;
      c.lift = h < want - .005 ? 1 : 0;
    }
    sim.step(c);
    if (i * dt > .5 && std::abs(sim.state().mechanisms.lift_height_m - (imported_lift >= 0 ? lift_target : lift_fraction * config.lift.travel_m)) < .006 &&
        std::hypot(sim.state().vx_m_s, sim.state().vy_m_s) < .002) break;
  }
  place(start_s);
  for (int i = 0; i < static_cast<int>(.4 / dt); ++i) sim.step(coast);
  const auto rest = sim.state();
  const double z_rest = rest.z_m;
  std::vector<double> wheel_rest(n);
  std::vector<int> wheel_body(n);
  for (size_t i = 0; i < n; ++i) {
    wheel_body[i] = mj_name2id(m, mjOBJ_BODY, ("wheel" + std::to_string(i)).c_str());
    wheel_rest[i] = d->xpos[3 * wheel_body[i] + 2];
  }
  std::vector<double> piece_rest;
  for (int b : target_bodies) piece_rest.push_back(d->xipos[3 * b + 2]);

  // ---- Run.
  sim.set_energy_ledger(true);
  const double weight = total_mass * config.gravity_m_s2;
  const double free_speed = config.free_speed_rpm * config.drive_response.free_speed_scale * 2 * pi / 60 / config.external_ratio * config.wheel_radius_m;
  const double kp = 40 * total_mass, ki = 600 * total_mass;
  const auto& com = config.com_offset_m;
  double integral = 0, effort = 0, frozen_effort = 0;
  bool released = false, touched = false, loaded = false, separated = false;
  double t_contact = -1, pre_speed = 0, pre_normal_speed = 0, rebound = 0, peak_rise = 0, peak_tilt = 0, peak_pitch = 0, peak_roll = 0;
  double peak_wheel_lift = 0, peak_force = 0, impulse = 0, other_impulse = 0, pre_contact_impulse = 0, deepest = 0, peak_law_force = 0;
  double airborne_s = 0, any_wheel_off_s = 0, max_off_wheels = 0, peak_piece_rise = 0, peak_piece_speed = 0;
  double unexplained = -std::numeric_limits<double>::infinity(), ke_robot_before = 0, ke_robot_after_max = 0;
  // Every robot proxy that met the target: impulse (N s) and highest contact point (m).
  std::map<std::string, std::array<double, 2>> touching;
  double law_gain = 0, sphere_impulse = 0, sphere_outside_impulse = 0;
  double pre_contact_peak = 0, pre_contact_gap = 0;  // largest force, and widest gap it acted across, before touching
  int peak_wheel = -1; std::string first_geom, first_target, visual_gap_text = "null";
  vexsim::Simulation::EnergyLedger at_contact{};
  double paid_at_contact = 0, energy_at_contact = 0, gap = 1, toggle_start = 0, toggle_peak = 0, toggle_peak_speed = 0;
  int toggle_dof = -1, toggle_qpos = -1;
  if (scenario == "toggle") {
    const int j = mj_name2id(m, mjOBJ_JOINT, (toggle.name + "_hinge").c_str());
    toggle_dof = m->jnt_dofadr[j]; toggle_qpos = m->jnt_qposadr[j]; toggle_start = d->qpos[toggle_qpos];
  }
  std::vector<double> press_rise(presses, 0);
  double settle_speed = 0, settle_vz = 0, settle_yaw = 0, tilt_end = 0, tilt_late_min = 1e9, tilt_late_max = -1e9;
  std::ofstream trace_file;
  if (!opt.text("trace_file", "").empty()) {
    trace_file.open(opt.text("trace_file", ""));
    if (!trace_file) throw std::runtime_error("cannot write trace_file");
    trace_file << "time_s,since_contact_s,x_m,y_m,along_m,along_speed_m_s,rise_m,pitch_deg,roll_deg,tilt_deg,max_wheel_lift_m,"
                  "contact_force_n,law_force_n,penetration_m,clearance_m,energy_j,unexplained_j,robot_kinetic_j\n";
    trace_file << std::setprecision(9);
  }
  const int trace_every = static_cast<int>(opt.number("trace", 0));
  const double limit = runup / std::max(speed, .1) + 3 + after + (scenario == "toggle" ? presses * (press_s + .6) : 0);
  int press = 0; double phase_start = -1; bool backing = false;
  const double press_effort = opt.number("press_effort", .5);
  const int steps = static_cast<int>(limit / dt);
  double end_time = -1;
  for (int i = 0; i < steps; ++i) {
    auto s = sim.state();
    const double t = i * dt;
    const double v = s.vx_m_s * dir[0] + s.vy_m_s * dir[1];
    const double along = (s.x_m - aim[0]) * dir[0] + (s.y_m - aim[1]) * dir[1];
    if (!released && along >= contact_s - .03) { released = true; frozen_effort = effort; sim.clear_external_force(); }
    Command c = coast;
    if (power == "coast") {
      if (!released) {
        integral += (speed - v) * dt;
        const double f = std::clamp(kp * (speed - v) + ki * integral, -3 * weight, 3 * weight);
        sim.set_external_force({f * dir[0], f * dir[1], 0}, com);
      }
    } else {
      if (!released) effort = std::clamp(speed / free_speed + 2 * (speed - v), -1., 1.);
      c = drive(released ? frozen_effort : effort);
      if (scenario == "toggle" && touched) {
        // Repeated pressure: press at a fixed effort, back off, press again.
        if (phase_start < 0) phase_start = t;
        if (!backing && t - phase_start >= press_s) { backing = true; phase_start = t; }
        else if (backing && t - phase_start >= .4) { backing = false; phase_start = t; ++press; }
        c = drive(press >= presses ? 0 : backing ? -.3 : press_effort);
        // After the last press the driver lets go with the motors braked, and the
        // robot is left to settle where it stands.
        if (press >= presses) { c.wheel_stop.assign(n, Command::Stop::Brake); if (end_time < 0) end_time = t + after; }
      }
    }
    if (spin != 0) {
      c.toggle_roller = spin; c.intake = config.controls.coupled_intakes ? spin : c.intake;
      for (const auto& b : config.bodies) if (b.command == "toggle") { c.actions.push_back({"toggle", spin, false, 0, false}); break; }
    }
    sim.step(c);
    s = sim.state();
    const auto& L = sim.energy_ledger();
    // Contacts between the robot and the target (and anything else it hits).
    double force = 0, other = 0, law = scenario == "toggle" ? L.toggle_law_force_n : 0, deepest_now = 0;
    std::string geom_now, target_now;
    for (int k = 0; k < d->ncon; ++k) {
      const auto& con = d->contact[k];
      if (con.efc_address < 0) continue;
      const int g1 = con.geom[0], g2 = con.geom[1];
      const bool r1 = robot[m->geom_bodyid[g1]], r2 = robot[m->geom_bodyid[g2]];
      if (r1 == r2) continue;
      const int mine = r1 ? g1 : g2, theirs = r1 ? g2 : g1;
      if (theirs == mj_name2id(m, mjOBJ_GEOM, "floor")) continue;
      mjtNum f[6]{}; mj_contactForce(m, d, k, f);
      // A wheel's support sphere is a full wheel diameter wide; the real tread is
      // wheel_width_m. Contact outside the tread is contact a real wheel cannot make.
      if (m->geom_type[mine] == mjGEOM_SPHERE && std::strncmp(mj_id2name(m, mjOBJ_GEOM, mine) ? mj_id2name(m, mjOBJ_GEOM, mine) : "", "support", 7) == 0) {
        const int wb = m->geom_bodyid[mine]; const auto* wr = d->xmat + 9 * wb; const auto* wp = d->xpos + 3 * wb;
        const int dof = m->body_dofadr[wb]; const int jnt = m->dof_jntid[dof];
        const auto* ax = m->jnt_axis + 3 * jnt;  // hinge axis in the wheel frame
        double world_axis[3]; for (int k = 0; k < 3; ++k) world_axis[k] = wr[3 * k] * ax[0] + wr[3 * k + 1] * ax[1] + wr[3 * k + 2] * ax[2];
        const double lateral = (con.pos[0] - wp[0]) * world_axis[0] + (con.pos[1] - wp[1]) * world_axis[1] + (con.pos[2] - wp[2]) * world_axis[2];
        const double impulse_now = std::max<mjtNum>(0, f[0]) * dt;
        sphere_impulse += impulse_now;
        if (std::abs(lateral) > config.wheel_width_m / 2 + .002) sphere_outside_impulse += impulse_now;
      }
      if (is_target_geom(theirs)) {
        force += std::max<mjtNum>(0, f[0]); deepest = std::min(deepest, con.dist); deepest_now = std::min(deepest_now, con.dist);
        {
          const char* gn = mj_id2name(m, mjOBJ_GEOM, mine); const char* bn = mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[mine]);
          auto& entry = touching[std::string(gn ? gn : "geom" + std::to_string(mine)) + "@" + (bn ? bn : "?")];
          entry[0] += std::max<mjtNum>(0, f[0]) * dt; entry[1] = std::max(entry[1], con.pos[2]);
        }
        if (geom_now.empty()) {
          const char* gn = mj_id2name(m, mjOBJ_GEOM, mine); const char* bn = mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[mine]);
          geom_now = std::string(gn ? gn : "geom" + std::to_string(mine)) + "@" + (bn ? bn : "?");
          const char* tn = mj_id2name(m, mjOBJ_GEOM, theirs); const char* tb = mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[theirs]);
          target_now = std::string(tn ? tn : "geom" + std::to_string(theirs)) + "@" + (tb ? tb : "?");
        }
      } else other += std::max<mjtNum>(0, f[0]);
    }
    force += law;
    // Exact proxy clearance, every step once within 5 cm.
    std::string nearest, nearest_target;
    // Also on any step with force: a contact can begin between the every-tenth-step
    // checks (a Toggle blade edge reaching a tall chassis), and a stale gap would count it
    // as force before touching.
    if (gap < .05 || i % 10 == 0 || force > 0) gap = clearance(robot_geoms, .1, &nearest, &nearest_target);
    if (gap > .001) {
      pre_contact_impulse += force * dt; pre_contact_peak = std::max(pre_contact_peak, force);
      if (force > 0) pre_contact_gap = std::max(pre_contact_gap, gap);
    }
    const bool contact_now = force > 0 || gap <= 0;
    if (!touched && contact_now) {
      touched = true; t_contact = t;
      first_geom = geom_now.empty() ? nearest : geom_now; first_target = geom_now.empty() ? nearest_target : target_now;
      at_contact = L; paid_at_contact = L.drive_j + L.mechanism_j + L.external_j;
      energy_at_contact = L.kinetic_j + L.potential_j; ke_robot_before = L.robot_kinetic_j;
      if (!visual_gap_text.empty() && opt.number("visual", 0) != 0 && !visual_geoms.empty()) {
        std::ostringstream g; g << std::setprecision(6) << clearance(visual_geoms, .2); visual_gap_text = g.str();
      }
      if (end_time < 0 && scenario != "toggle") end_time = t + after;
    }
    if (!touched) { pre_speed = v; pre_normal_speed = s.vx_m_s * 0 + s.vy_m_s; }
    // Chassis attitude, wheel lift, rise.
    const auto* R = d->xmat + 9 * chassis;
    const double pitch = std::asin(std::clamp(R[7], -1., 1.)) * 180 / pi;   // robot +Y (forward) axis' z component
    const double roll = std::asin(std::clamp(R[6], -1., 1.)) * 180 / pi;    // robot +X (right) axis' z component
    double lift_now = 0; int off = 0;
    for (size_t w = 0; w < n; ++w) {
      const double up = d->xpos[3 * wheel_body[w] + 2] - wheel_rest[w];
      if (up > lift_now) { lift_now = up; if (up > peak_wheel_lift) peak_wheel = int(w); }
      if (s.wheels[w].load_n <= 0) ++off;
    }
    if (touched && (end_time < 0 || t <= end_time)) {
      peak_rise = std::max(peak_rise, s.z_m - z_rest); peak_tilt = std::max(peak_tilt, s.tilt_deg);
      peak_pitch = std::max(peak_pitch, std::abs(pitch)); peak_roll = std::max(peak_roll, std::abs(roll));
      peak_wheel_lift = std::max(peak_wheel_lift, lift_now);
      peak_force = std::max(peak_force, force); peak_law_force = std::max(peak_law_force, law);
      impulse += force * dt; other_impulse += other * dt;
      // Rebound is the bounce off the first contact, before any deliberate back-off.
      if (!(scenario == "toggle" && (backing || press > 0))) rebound = std::max(rebound, -v);
      if (off == static_cast<int>(n)) airborne_s += dt;
      if (off > 0) any_wheel_off_s += dt;
      max_off_wheels = std::max<double>(max_off_wheels, off);
      // Unexplained energy: total mechanical energy above its contact value, less
      // what the motors and the pull paid for since then.
      const double paid = L.drive_j + L.mechanism_j + L.external_j - paid_at_contact;
      unexplained = std::max(unexplained, L.kinetic_j + L.potential_j - energy_at_contact - paid);
      // Kinetic energy the robot leaves with: only once the contact has carried
      // force and let go again, so the approach itself is never counted.
      if (force > 0) loaded = true;
      if (loaded && force == 0 && other == 0) { separated = true; ke_robot_after_max = std::max(ke_robot_after_max, L.robot_kinetic_j); }
      if (scenario == "toggle" && press < presses) press_rise[press] = std::max(press_rise[press], s.z_m - z_rest);
      // The Toggle law's work plus the spring energy it now holds, since contact.
      law_gain = std::max(law_gain, L.toggle_law_j - at_contact.toggle_law_j + L.toggle_law_stored_j - at_contact.toggle_law_stored_j);
      for (size_t p = 0; p < target_bodies.size() && scenario == "pieces"; ++p) {
        const int b = target_bodies[p];
        peak_piece_rise = std::max(peak_piece_rise, d->xipos[3 * b + 2] - piece_rest[p]);
        const int dof = m->jnt_dofadr[m->body_jntadr[b]];
        peak_piece_speed = std::max(peak_piece_speed, std::sqrt(d->qvel[dof] * d->qvel[dof] + d->qvel[dof + 1] * d->qvel[dof + 1] + d->qvel[dof + 2] * d->qvel[dof + 2]));
      }
      if (toggle_qpos >= 0) {
        toggle_peak = std::max(toggle_peak, std::abs(d->qpos[toggle_qpos] - toggle_start) * 180 / pi);
        toggle_peak_speed = std::max(toggle_peak_speed, std::abs(d->qvel[toggle_dof]));
      }
      if (end_time >= 0 && t > end_time - .5) {
        settle_speed = std::max(settle_speed, std::hypot(s.vx_m_s, s.vy_m_s));
        settle_vz = std::max(settle_vz, std::abs(d->qvel[m->jnt_dofadr[m->body_jntadr[chassis]] + 2]));
        settle_yaw = std::max(settle_yaw, std::abs(s.yaw_rate_rad_s));
        tilt_late_min = std::min(tilt_late_min, s.tilt_deg); tilt_late_max = std::max(tilt_late_max, s.tilt_deg);
      }
      tilt_end = s.tilt_deg;
    }
    const bool write = trace_file.is_open() || (trace_every > 0 && i % trace_every == 0);
    if (write) {
      std::ostringstream row; row << std::setprecision(9);
      const double paid = L.drive_j + L.mechanism_j + L.external_j - paid_at_contact;
      row << s.time_s << ',' << (touched ? t - t_contact : -1) << ',' << s.x_m << ',' << s.y_m << ',' << along << ',' << v << ','
          << s.z_m - z_rest << ',' << pitch << ',' << roll << ',' << s.tilt_deg << ',' << lift_now << ',' << force << ',' << law << ',' << -deepest_now << ',' << gap << ','
          << L.kinetic_j + L.potential_j << ',' << (touched ? L.kinetic_j + L.potential_j - energy_at_contact - paid : 0) << ','
          << L.robot_kinetic_j << '\n';
      if (trace_file.is_open()) trace_file << row.str();
      if (trace_every > 0 && i % trace_every == 0) std::cerr << row.str();
    }
    if (end_time >= 0 && t >= end_time) break;
  }
  if (!touched) throw std::runtime_error("the robot never reached the " + scenario + " target");
  const auto& L = sim.energy_ledger();
  std::uint64_t hash = 0xcbf29ce484222325ull;
  hash = fold(hash, d->qpos, sizeof(mjtNum) * m->nq); hash = fold(hash, d->qvel, sizeof(mjtNum) * m->nv);
  std::ostringstream out; out << std::setprecision(8);
  auto window = [&](double now, double then) { return now - then; };
  const double energy_end = L.kinetic_j + L.potential_j;
  const double paid = L.drive_j + L.mechanism_j + L.external_j - paid_at_contact;
  const double booked = window(L.tile_friction_j, at_contact.tile_friction_j) + window(L.toggle_law_j, at_contact.toggle_law_j) +
                        window(L.field_assist_j, at_contact.field_assist_j) + window(L.passive_j, at_contact.passive_j) +
                        window(L.constraint_j, at_contact.constraint_j);
  out << "{\"format\":\"vexsim-impact/1\",\"scenario\":\"" << scenario << "\",\"profile\":\"" << config.name << "\""
      << ",\"speed_m_s\":" << speed << ",\"approach_deg\":" << approach << ",\"angle_deg\":" << angle << ",\"offset_m\":" << offset
      << ",\"lift_fraction\":" << lift_fraction << ",\"payload_kg\":" << payload << ",\"payload_body\":\"" << payload_body << "\""
      << ",\"power\":\"" << power << "\",\"robot_mass_kg\":" << total_mass << ",\"keep_upright\":" << (config.keep_upright ? "true" : "false")
      << ",\"solver_iterations\":" << m->opt.iterations << ",\"timestep_s\":" << m->opt.timestep
      << ",\"first_contact\":{\"time_s\":" << t_contact << ",\"robot_geom\":\"" << first_geom << "\",\"target_geom\":\"" << first_target << "\"}"
      << ",\"visible_gap_at_contact_m\":" << visual_gap_text
      << ",\"pre_impact_speed_m_s\":" << pre_speed << ",\"rebound_speed_m_s\":" << rebound
      << ",\"restitution\":" << (pre_speed > 1e-6 ? rebound / pre_speed : 0)
      << ",\"peak_rise_m\":" << peak_rise << ",\"peak_tilt_deg\":" << peak_tilt << ",\"peak_pitch_deg\":" << peak_pitch << ",\"peak_roll_deg\":" << peak_roll
      << ",\"peak_wheel_lift_m\":" << peak_wheel_lift << ",\"peak_wheel\":" << peak_wheel
      << ",\"max_wheels_unloaded\":" << max_off_wheels << ",\"any_wheel_unloaded_s\":" << any_wheel_off_s << ",\"airborne_s\":" << airborne_s
      << ",\"peak_contact_force_n\":" << peak_force << ",\"contact_impulse_n_s\":" << impulse << ",\"other_contact_impulse_n_s\":" << other_impulse
      << ",\"wheel_sphere_impulse_n_s\":" << sphere_impulse << ",\"wheel_sphere_outside_tread_impulse_n_s\":" << sphere_outside_impulse
      << ",\"peak_law_force_n\":" << peak_law_force << ",\"deepest_penetration_m\":" << -deepest
      << ",\"pre_contact_impulse_n_s\":" << pre_contact_impulse << ",\"pre_contact_peak_force_n\":" << pre_contact_peak
      << ",\"pre_contact_widest_gap_m\":" << pre_contact_gap
      << ",\"energy\":{\"at_contact_j\":" << energy_at_contact << ",\"end_j\":" << energy_end << ",\"paid_since_contact_j\":" << paid
      << ",\"unexplained_peak_j\":" << (std::isfinite(unexplained) ? unexplained : 0)
      << ",\"constraint_j\":" << window(L.constraint_j, at_contact.constraint_j)
      << ",\"tile_friction_j\":" << window(L.tile_friction_j, at_contact.tile_friction_j)
      << ",\"toggle_law_j\":" << window(L.toggle_law_j, at_contact.toggle_law_j)
      << ",\"field_assist_j\":" << window(L.field_assist_j, at_contact.field_assist_j)
      << ",\"passive_j\":" << window(L.passive_j, at_contact.passive_j)
      << ",\"tile_friction_positive_j\":" << window(L.tile_friction_positive_j, at_contact.tile_friction_positive_j)
      << ",\"toggle_law_positive_j\":" << window(L.toggle_law_positive_j, at_contact.toggle_law_positive_j)
      << ",\"toggle_law_gain_peak_j\":" << law_gain
      << ",\"field_assist_positive_j\":" << window(L.field_assist_positive_j, at_contact.field_assist_positive_j)
      << ",\"constraint_positive_j\":" << window(L.constraint_positive_j, at_contact.constraint_positive_j)
      << ",\"residual_j\":" << energy_end - energy_at_contact - paid - booked
      << ",\"robot_kinetic_before_j\":" << ke_robot_before << ",\"robot_kinetic_after_separation_j\":";
  if (separated) out << ke_robot_after_max; else out << "null";
  out << "}";
  if (scenario == "toggle") {
    out << ",\"toggle_peak_deg\":" << toggle_peak << ",\"toggle_peak_speed_rad_s\":" << toggle_peak_speed << ",\"press_rise_m\":[";
    for (int p = 0; p < presses; ++p) out << (p ? "," : "") << press_rise[p];
    out << "]";
  }
  out << ",\"touching\":[";
  {
    std::vector<std::pair<std::string, std::array<double, 2>>> rows(touching.begin(), touching.end());
    std::sort(rows.begin(), rows.end(), [](const auto& a, const auto& b) { return a.second[0] > b.second[0]; });
    for (size_t k = 0; k < rows.size() && k < 8; ++k)
      out << (k ? "," : "") << "{\"geom\":\"" << rows[k].first << "\",\"impulse_n_s\":" << rows[k].second[0]
          << ",\"highest_point_m\":" << rows[k].second[1] << "}";
  }
  out << "]";
  if (scenario == "pieces") out << ",\"peak_piece_rise_m\":" << peak_piece_rise << ",\"peak_piece_speed_m_s\":" << peak_piece_speed;
  out << ",\"settle\":{\"speed_m_s\":" << settle_speed << ",\"vertical_speed_m_s\":" << settle_vz << ",\"yaw_rate_rad_s\":" << settle_yaw
      << ",\"tilt_end_deg\":" << tilt_end << ",\"tilt_late_spread_deg\":" << (tilt_late_max >= tilt_late_min ? tilt_late_max - tilt_late_min : 0) << "}"
      << ",\"state_hash\":\"" << std::hex << hash << std::dec << "\"}";
  (void)pre_normal_speed;
  return out.str();
}
