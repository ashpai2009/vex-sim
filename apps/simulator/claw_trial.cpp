// Step 6 claw trials (docs/CLAW_TRIALS.md, tools/claw-trials.py).
//
// One trial places a Pin, a Cup or a nested Pin-in-Cup pair in front of an
// imported claw, poses the lift, pivot and jaws, drives in and runs one task:
//
//   pickup    approach, close, raise and hold
//   carry     pickup, drive, turn and stop hard, lower and release on the floor
//   score     pickup, raise above a Goal, drive over it, lower, release, back off
//   retrieve  the piece starts seated on a Goal; approach, close and raise
//   capacity  two pieces side by side in the mouth; close and raise
//
// and prints one JSON line: success, the reason for a failure, and what the
// contact did (which part touched first, how far the piece moved before any
// robot part touched it, how far the visible CAD was from it, where the piece sat
// in the claw, how far it shifted, tipped or sped). Nothing here changes the
// model or helps the claw: the "driver" only commands the robot's own buttons
// and sticks, and every outcome is the contact physics. Success rates from these
// trials describe the simulator, never the real robot.
#include "vexsim/simulation.hpp"
#include "vexsim/field.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
constexpr double pi = 3.14159265358979323846;
double rad(double degrees) { return degrees * pi / 180; }
double deg(double radians) { return radians * 180 / pi; }

struct Options {
  std::map<std::string, std::string> values;
  double number(const std::string& key, double fallback) const {
    const auto found = values.find(key);
    if (found == values.end()) return fallback;
    size_t used = 0; const double value = std::stod(found->second, &used);
    if (used != found->second.size() || !std::isfinite(value)) throw std::runtime_error("claw-trial option " + key + " must be a finite number");
    return value;
  }
  std::string text(const std::string& key, const std::string& fallback) const {
    const auto found = values.find(key); return found == values.end() ? fallback : found->second;
  }
};
Options parse(const std::string& list) {
  static const std::set<std::string> keys{
      "task", "offset", "depth", "speed", "turn", "runup", "lift", "pivot", "jaws", "standing", "heading",
      "close_s", "squeeze", "raise", "carry_m", "carry_turn_deg", "goal", "goal_offset", "second", "second_gap",
      "grip", "close", "open", "pivot_cmd", "lift_cmd", "trace", "trace_file", "visual", "field", "grip_z", "score_pivot"};
  Options o; std::stringstream stream(list);
  for (std::string item; std::getline(stream, item, ',');) {
    if (item.empty()) continue;
    const auto eq = item.find('=');
    if (eq == std::string::npos || !keys.count(item.substr(0, eq)))
      throw std::runtime_error("unknown claw-trial option (expected key=value): " + item);
    o.values[item.substr(0, eq)] = item.substr(eq + 1);
  }
  return o;
}
bool descends(const mjModel* m, int body, int ancestor) {
  for (; body > 0; body = m->body_parentid[body]) if (body == ancestor) return true;
  return ancestor == 0;
}
std::vector<std::string> split(const std::string& text, char by) {
  std::vector<std::string> out; std::stringstream s(text);
  for (std::string item; std::getline(s, item, by);) if (!item.empty()) out.push_back(item);
  return out;
}
std::string json_text(const std::string& s) {
  std::string out = "\"";
  for (char c : s) { if (c == '"' || c == '\\') out += '\\'; out += c; }
  return out + "\"";
}
// "name:value" -> action name and value.
std::pair<std::string, double> action_spec(const std::string& text) {
  const auto colon = text.find(':');
  if (colon == std::string::npos) return {text, 1};
  return {text.substr(0, colon), std::stod(text.substr(colon + 1))};
}
}  // namespace

std::string run_claw_trial(vexsim::Config config, const std::string& kind, const std::string& option_list) {
  using vexsim::Command;
  const auto opt = parse(option_list);
  if (kind != "pin" && kind != "cup" && kind != "pair")
    throw std::runtime_error("claw-trial piece must be pin, cup or pair");
  const std::string task = opt.text("task", "carry");
  static const std::set<std::string> tasks{"pickup", "carry", "score", "retrieve", "capacity"};
  if (!tasks.count(task)) throw std::runtime_error("claw-trial task must be pickup, carry, score, retrieve or capacity");
  if (opt.values.count("field")) {
    // A field file of piece types and Goals for a profile that has none of its own.
    config.field = vexsim::load_field(opt.text("field", ""));
    config.has_field = true;
    config.field_side_m = config.field.field_side_m;
  }
  if (!config.has_field) throw std::runtime_error("claw trials need piece types and Goals: a profile field_file, or field=PATH");
  const double offset = opt.number("offset", 0), depth = opt.number("depth", 0), speed = opt.number("speed", .35);
  const double approach_turn = opt.number("turn", 0), runup = opt.number("runup", .25);
  const double lift_fraction = opt.number("lift", 0), close_s = opt.number("close_s", .8);
  const double raise = opt.number("raise", .05), carry_m = opt.number("carry_m", .6);
  const double carry_turn = opt.number("carry_turn_deg", 90), goal_offset = opt.number("goal_offset", 0);
  const double piece_heading = opt.number("heading", 0);
  const bool standing = opt.number("standing", 1) != 0;
  const std::string squeeze = opt.text("squeeze", "release"), jaws = opt.text("jaws", "open");
  const std::string pivot_end = opt.text("pivot", "max"), goal_kind = opt.text("goal", "low");
  if (std::abs(offset) > .15 || depth < -.1 || depth > .1) throw std::runtime_error("offset must be within +-0.15 m and depth within +-0.1 m");
  if (!(speed > 0 && speed <= 1) || std::abs(approach_turn) > .5) throw std::runtime_error("speed must be in (0, 1] and turn within +-0.5");
  if (runup < .12 || runup > 1) throw std::runtime_error("runup must be 0.12..1 m");
  if (lift_fraction < 0 || lift_fraction > 1) throw std::runtime_error("lift must be a fraction of travel, 0..1");
  if (close_s <= 0 || close_s > 5 || raise < 0 || raise > 1 || carry_m < 0 || carry_m > 1.5) throw std::runtime_error("close_s, raise or carry_m out of range");
  if (squeeze != "release" && squeeze != "hold") throw std::runtime_error("squeeze must be release (button let go) or hold (kept pressed)");
  if (jaws != "open" && jaws != "closed") throw std::runtime_error("jaws must be open or closed");
  if (pivot_end != "min" && pivot_end != "max" && pivot_end != "start") throw std::runtime_error("pivot must be min, max or start");
  if (task == "capacity" && kind == "pair") throw std::runtime_error("capacity trials use a pin or cup plus second=pin|cup");

  std::map<std::string, double> metric;
  // ---- The claw, read from the profile: grip bodies, the actions that drive it.
  auto find_body = [&](const std::string& name) -> const vexsim::BodySpec* {
    for (const auto& b : config.bodies) if (b.name == name) return &b;
    return nullptr;
  };
  std::vector<std::string> grip_names = split(opt.text("grip", ""), '+');
  if (grip_names.empty()) {
    for (const auto& b : config.bodies) if (!b.ratchet_from.empty()) grip_names.push_back(b.name);
    for (const auto& b : config.bodies)
      if (std::find(grip_names.begin(), grip_names.end(), b.linked_to) != grip_names.end()) grip_names.push_back(b.name);
  }
  if (grip_names.size() < 2) throw std::runtime_error("claw-trial needs two gripping bodies: name them with grip=a+b");
  for (const auto& g : grip_names) if (!find_body(g)) throw std::runtime_error("no body named " + g + " to grip with");
  std::string close_name, open_name, ratchet_source;
  for (const auto& b : config.bodies) if (!b.ratchet_from.empty()) { ratchet_source = b.ratchet_from; break; }
  double close_value = 1, open_value = -1;
  if (opt.values.count("close")) std::tie(close_name, close_value) = action_spec(opt.text("close", ""));
  else for (const auto& b : config.bodies) if (!b.ratchet_from.empty()) {
    close_name = find_body(b.ratchet_from)->command; close_value = b.ratchet_direction; break;
  }
  if (close_name.empty()) throw std::runtime_error("claw-trial cannot tell how to close the claw: give close=action:value");
  if (opt.values.count("open")) std::tie(open_name, open_value) = action_spec(opt.text("open", ""));
  else { open_name = close_name; open_value = -close_value; }
  const vexsim::BodySpec* pivot_body = nullptr;
  const std::string pivot_cmd = opt.text("pivot_cmd", "");
  for (const auto& b : config.bodies)
    if (b.actuator == "pneumatic" && !b.command.empty() && (pivot_cmd.empty() || b.command == pivot_cmd)) { pivot_body = &b; break; }
  const vexsim::BodySpec* lift_body = nullptr;
  const std::string lift_cmd = opt.text("lift_cmd", "lift");
  for (const auto& b : config.bodies) if (b.command == lift_cmd && b.joint == "slide") { lift_body = &b; break; }
  if (!lift_body && (raise > 0 || task == "score" || task == "retrieve"))
    throw std::runtime_error("claw-trial needs a slide body driven by '" + lift_cmd + "' to raise the piece");

  // ---- Scene: only the trial's pieces and, when needed, one Goal.
  const auto types = config.field.piece_types;
  auto type_of = [&](const std::string& name) -> const vexsim::PieceType& {
    for (const auto& t : types) if (t.name == name) return t;
    throw std::runtime_error("the profile's field has no piece type " + name);
  };
  const auto& pin_type = type_of("pin"); const auto& cup_type = type_of("cup");
  (void)pin_type; (void)cup_type;
  vexsim::Structure goal{};
  const bool wants_goal = task == "score" || task == "retrieve";
  if (wants_goal) {
    const double want = goal_kind == "low" ? .0825 : goal_kind == "high" ? .1465 : goal_kind == "centre" ? .2227 : -1;
    if (want < 0) throw std::runtime_error("goal must be low, high or centre");
    bool found = false;
    for (const auto& s : config.field.structures)
      if (s.shape == "override_goal" && std::abs(s.size_m[2] - want) < 1e-4) { goal = s; found = true; break; }
    if (!found) throw std::runtime_error("the profile's field has no " + goal_kind + " Goal");
  }
  config.field.pieces.clear(); config.field.structures.clear(); config.field.toggles.clear(); config.field.zones.clear();
  config.start_x_m = 0; config.start_y_m = -.6; config.start_heading_deg = 0;
  // MuJoCo skips the collisions of a sleeping body, so a piece at rest would read as
  // touching nothing. Sleep is a speed optimisation; a trial keeps every body awake.
  config.sleep_tolerance = 1e-9;

  // ---- Commands.
  Command base;
  auto set_action = [](Command& c, const std::string& name, double value, bool latch, double target) {
    for (auto& a : c.actions) if (a.name == name) { a.value = value; a.latch = latch; a.target = target; return; }
    c.actions.push_back({name, value, latch, target, false});
  };
  auto clear_action = [](Command& c, const std::string& name) {
    c.actions.erase(std::remove_if(c.actions.begin(), c.actions.end(), [&](const auto& a) { return a.name == name; }), c.actions.end());
  };
  double lift_target = 0;
  if (lift_body) { lift_target = lift_body->min + lift_fraction * (lift_body->max - lift_body->min); set_action(base, lift_body->command, 0, true, lift_target); }
  if (pivot_body && pivot_end != "start")
    set_action(base, pivot_body->command, 0, true, pivot_end == "max" ? pivot_body->max : pivot_body->min);
  const size_t wheels = config.wheels.size();
  auto drive = [&](const Command& with, double forward, double turn) {
    Command c = with;
    c.wheel_effort = vexsim::mix_drive(config, {forward, 0, turn});
    for (auto& e : c.wheel_effort) e = std::clamp(e, -1., 1.);
    c.wheel_stop.assign(wheels, Command::Stop::Brake);
    return c;
  };

  // ---- Pass 1: pose the claw with nothing on the field and read the mouth.
  struct Mouth { std::array<double, 3> centre{}; double width = 0, z_low = 0, z_high = 0; };
  auto grip_ids = [&](const mjModel* m) {
    std::vector<int> ids;
    for (const auto& g : grip_names) { const int b = mj_name2id(m, mjOBJ_BODY, g.c_str()); if (b < 0) throw std::runtime_error("grip body missing: " + g); ids.push_back(b); }
    return ids;
  };
  auto collidable = [](const mjModel* m, int g) { return m->geom_contype[g] || m->geom_conaffinity[g]; };
  auto run = [&](vexsim::Simulation& sim, const Command& c, double seconds, const std::function<bool()>& each = {}) {
    const int n = static_cast<int>(std::lround(seconds / config.timestep_s));
    for (int i = 0; i < n; ++i) { sim.step(c); if (each && each()) return true; }
    return false;
  };
  auto read_mouth = [&](vexsim::Simulation& sim) {
    const auto* m = sim.model(); const auto* d = sim.data();
    const int chassis = mj_name2id(m, mjOBJ_BODY, "chassis");
    const auto* R = d->xmat + 9 * chassis; const auto* o = d->xpos + 3 * chassis;
    Mouth mouth; mouth.z_low = 1e9; mouth.z_high = -1e9;
    std::vector<std::array<double, 3>> centres;
    for (int b : grip_ids(m)) {
      std::array<double, 3> c{}; int count = 0;
      for (int g = 0; g < m->ngeom; ++g) if (m->geom_bodyid[g] == b && collidable(m, g)) {
        for (int a = 0; a < 3; ++a) c[a] += d->geom_xpos[3 * g + a];
        ++count;
        const double reach = m->geom_type[g] == mjGEOM_CYLINDER ? m->geom_size[3 * g + 1] : m->geom_rbound[g];
        // Vertical extent of the proxy: its axis projected on world z plus its radius.
        double half = 0;
        if (m->geom_type[g] == mjGEOM_BOX) for (int k = 0; k < 3; ++k) half += std::abs(d->geom_xmat[9 * g + 6 + k]) * m->geom_size[3 * g + k];
        else if (m->geom_type[g] == mjGEOM_CYLINDER)
          half = std::abs(d->geom_xmat[9 * g + 8]) * reach + std::sqrt(std::max(0., 1 - std::pow(d->geom_xmat[9 * g + 8], 2))) * m->geom_size[3 * g];
        else half = reach;
        mouth.z_low = std::min(mouth.z_low, d->geom_xpos[3 * g + 2] - half);
        mouth.z_high = std::max(mouth.z_high, d->geom_xpos[3 * g + 2] + half);
      }
      if (!count) throw std::runtime_error("grip body " + std::string(mj_id2name(m, mjOBJ_BODY, b)) + " has no collision proxy");
      for (auto& v : c) v /= count;
      centres.push_back(c);
    }
    std::array<double, 3> mean{};
    for (const auto& c : centres) for (int a = 0; a < 3; ++a) mean[a] += c[a] / centres.size();
    double delta[3]{mean[0] - o[0], mean[1] - o[1], mean[2] - o[2]};
    for (int a = 0; a < 3; ++a) mouth.centre[a] = R[a] * delta[0] + R[3 + a] * delta[1] + R[6 + a] * delta[2];
    mouth.centre[2] = mean[2];   // height above the floor, which is how grip_z is stated
    mouth.width = std::hypot(centres[0][0] - centres[1][0], centres[0][1] - centres[1][1]);
    return mouth;
  };
  Mouth mouth;
  double ccw_per_turn = 1;
  double grip_per_lift = 0;   // grip-centre rise per unit of lift joint travel
  {
    auto bare = config;
    vexsim::Simulation sim(bare);
    Command pose = base;
    if (jaws == "closed") set_action(pose, close_name, close_value, false, 0);
    run(sim, drive(pose, 0, 0), 1.0);
    mouth = read_mouth(sim);
    // Which way a positive turn command turns this robot, for the steering below.
    const double h0 = sim.state().heading_rad;
    run(sim, drive(pose, 0, .3), .3);
    ccw_per_turn = std::remainder(sim.state().heading_rad - h0, 2 * pi) >= 0 ? 1 : -1;
    run(sim, drive(pose, 0, 0), .5);
    sim.place_robot(config.start_x_m, config.start_y_m, config.start_heading_deg);
    run(sim, drive(pose, 0, 0), .3);
    if (lift_body) {
      Command up = pose; set_action(up, lift_body->command, 0, true, std::min(lift_body->max, lift_target + .05));
      run(sim, drive(up, 0, 0), 1.0);
      const double target = std::min(lift_body->max, lift_target + .05) - lift_target;
      if (target > 1e-6) grip_per_lift = (read_mouth(sim).centre[2] - mouth.centre[2]) / target;
    }
  }

  // grip_z: the grip centre's height above the piece's base, the way a driver
  // judges claw height, converted to the lift joint through the measured linkage.
  const bool by_height = opt.values.count("grip_z") > 0;
  const double grip_z = opt.number("grip_z", 0);
  auto lift_for = [&](double base_z) {
    if (!lift_body || grip_per_lift <= 0) throw std::runtime_error("grip_z needs a lift that raises the grip");
    const double target = lift_target + (base_z + grip_z - mouth.centre[2]) / grip_per_lift;
    if (target < lift_body->min - 1e-6 || target > lift_body->max + 1e-6)
      throw std::runtime_error("grip_z is outside what the lift can reach from this pose");
    return std::clamp(target, lift_body->min, lift_body->max);
  };
  if (by_height && task != "retrieve") {
    lift_target = lift_for(0);
    set_action(base, lift_body->command, 0, true, lift_target);
  }
  metric["grip_z_at_start_m"] = mouth.centre[2];

  // ---- Pieces, in the robot's frame at the start pose (forward is +Y at heading 0).
  const double x0 = config.start_x_m, y0 = config.start_y_m;
  const double ahead = mouth.centre[1] + runup, beside = mouth.centre[0] + offset;
  auto add_piece = [&](const std::string& type, double x, double y, double z) {
    vexsim::PieceInstance p; p.type = type; p.top_color = "yellow"; p.bottom_color = "yellow";
    p.position_m = {x, y, z}; p.heading_deg = piece_heading; p.roll_deg = standing ? 0 : 90;
    config.field.pieces.push_back(p);
  };
  double seat_z = 0;
  std::array<double, 2> goal_xy{};
  if (task == "retrieve") {
    goal.position_m = {x0 + beside, y0 + ahead, 0}; goal.heading_deg = 0; goal_xy = {goal.position_m[0], goal.position_m[1]};
    config.field.structures.push_back(goal);
    // Dropped a few millimetres above where it rests and allowed to settle.
    seat_z = goal.size_m[2] + (kind == "pin" ? -.070 : .004);
  }
  if (kind == "pair") {
    add_piece("cup", x0 + beside, y0 + ahead, seat_z);
    add_piece("pin", x0 + beside, y0 + ahead, seat_z + vexsim::nested_pin_seat_m);
  } else if (task == "capacity") {
    const std::string second = opt.text("second", kind);
    if (second != "pin" && second != "cup") throw std::runtime_error("second must be pin or cup");
    const double gap = opt.number("second_gap", .005);
    const double spacing = type_of(kind).radius_m + type_of(second).radius_m + gap;
    add_piece(kind, x0 + beside - spacing / 2, y0 + ahead, 0);
    add_piece(second, x0 + beside + spacing / 2, y0 + ahead, 0);
  } else add_piece(kind, x0 + beside, y0 + ahead, seat_z);
  if (task == "score") {
    // Ahead of the pick-up point by enough that the raised claw clears it first.
    goal.position_m = {x0 + beside + goal_offset, y0 + ahead + .75, 0}; goal.heading_deg = 0;
    goal_xy = {goal.position_m[0], goal.position_m[1]};
    config.field.structures.push_back(goal);
  }

  const bool visual = opt.number("visual", 0) != 0;
  vexsim::Simulation sim(config);
  auto* m = sim.model(); auto* d = sim.render_data();
  // A piece set down at rest (on a Goal, or a Pin above its Cup) can be put to
  // sleep before gravity moves it, and a sleeping body skips collision. Sleep is a
  // speed optimisation only; this trial's own model runs with it off.
  const_cast<mjModel*>(m)->opt.enableflags &= ~mjENBL_SLEEP;
  const int chassis = mj_name2id(m, mjOBJ_BODY, "chassis");
  const int floor = mj_name2id(m, mjOBJ_GEOM, "floor");
  const int claw_root = [&] {
    // The nearest common ancestor of the grip bodies below the chassis.
    const auto ids = grip_ids(m);
    for (int b = ids[0]; b > 0; b = m->body_parentid[b]) {
      bool all = true; for (int other : ids) all = all && descends(m, other, b);
      if (all && b != chassis) return b;
    }
    return ids[0];
  }();
  std::vector<int> pieces;
  for (size_t i = 0; i < config.field.pieces.size(); ++i) pieces.push_back(mj_name2id(m, mjOBJ_BODY, ("piece" + std::to_string(i)).c_str()));
  const int goal_body = wants_goal ? mj_name2id(m, mjOBJ_BODY, goal.name.c_str()) : -1;
  auto robot = [&](int body) { return body > 0 && descends(m, body, chassis); };
  auto body_name = [&](int b) { const char* n = mj_id2name(m, mjOBJ_BODY, b); return std::string(n ? n : "world"); };
  auto piece_of = [&](int body) { for (size_t i = 0; i < pieces.size(); ++i) if (pieces[i] == body) return int(i); return -1; };

  // Contact summary for piece i: robot parts touching it (by body), floor, Goal.
  struct Touch { std::set<std::string> parts; bool floor = false, goal = false, grip = false, other_piece = false; double robot_force = 0; };
  auto touches = [&](int i) {
    Touch t;
    for (int k = 0; k < d->ncon; ++k) {
      const auto& con = d->contact[k];
      // A sleeping piece keeps its contacts without solver rows; geometry decides.
      if (con.efc_address < 0 && con.dist > .0005) continue;
      const int b1 = m->geom_bodyid[con.geom[0]], b2 = m->geom_bodyid[con.geom[1]];
      int other = -1, mine = -1;
      if (b1 == pieces[i]) { other = b2; mine = con.geom[1]; } else if (b2 == pieces[i]) { other = b1; mine = con.geom[0]; } else continue;
      if (mine == floor) { t.floor = true; continue; }
      if (goal_body >= 0 && other == goal_body) { t.goal = true; continue; }
      if (piece_of(other) >= 0) { t.other_piece = true; continue; }
      if (robot(other)) {
        t.parts.insert(body_name(other));
        if (descends(m, other, claw_root)) t.grip = true;
        if (con.efc_address >= 0) { mjtNum f[6]{}; mj_contactForce(m, d, k, f); t.robot_force += std::max<mjtNum>(0, f[0]); }
      }
    }
    return t;
  };
  auto position = [&](int i) { return std::array<double, 3>{d->xpos[3 * pieces[i]], d->xpos[3 * pieces[i] + 1], d->xpos[3 * pieces[i] + 2]}; };
  auto axis = [&](int i) { const auto* r = d->xmat + 9 * pieces[i]; return std::array<double, 3>{r[2], r[5], r[8]}; };
  auto tilt = [&](int i) { return deg(std::acos(std::clamp(std::abs(axis(i)[2]), 0., 1.))); };
  auto lowest = [&](int i) {
    double low = 1e9;
    for (int g = 0; g < m->ngeom; ++g) if (m->geom_bodyid[g] == pieces[i] && collidable(m, g)) {
      double half = 0; const auto* r = d->geom_xmat + 9 * g;
      if (m->geom_type[g] == mjGEOM_BOX) for (int k = 0; k < 3; ++k) half += std::abs(r[6 + k]) * m->geom_size[3 * g + k];
      else half = m->geom_rbound[g];
      if (m->geom_type[g] == mjGEOM_MESH) {
        const int id = m->geom_dataid[g]; const float* v = m->mesh_vert + 3 * m->mesh_vertadr[id];
        for (int k = 0; k < m->mesh_vertnum[id]; ++k) {
          const double z = d->geom_xpos[3 * g + 2] + r[6] * v[3 * k] + r[7] * v[3 * k + 1] + r[8] * v[3 * k + 2];
          low = std::min(low, z);
        }
        continue;
      }
      low = std::min(low, d->geom_xpos[3 * g + 2] - half);
    }
    return low;
  };
  // Piece position in the claw frame, and its axis there.
  auto in_claw = [&](int i) {
    const auto* R = d->xmat + 9 * claw_root; const auto* o = d->xpos + 3 * claw_root; const auto p = position(i);
    double delta[3]{p[0] - o[0], p[1] - o[1], p[2] - o[2]};
    return std::array<double, 3>{R[0] * delta[0] + R[3] * delta[1] + R[6] * delta[2], R[1] * delta[0] + R[4] * delta[1] + R[7] * delta[2],
                                 R[2] * delta[0] + R[5] * delta[1] + R[8] * delta[2]};
  };
  auto axis_in_claw = [&](int i) {
    const auto* R = d->xmat + 9 * claw_root; const auto a = axis(i);
    return std::array<double, 3>{R[0] * a[0] + R[3] * a[1] + R[6] * a[2], R[1] * a[0] + R[4] * a[1] + R[7] * a[2], R[2] * a[0] + R[5] * a[1] + R[8] * a[2]};
  };
  auto speed_of = [&](int i) { mjtNum v[6]{}; mj_objectVelocity(m, d, mjOBJ_BODY, pieces[i], v, 0); return std::hypot(v[3], std::hypot(v[4], v[5])); };
  auto chassis_speed = [&] { mjtNum v[6]{}; mj_objectVelocity(m, d, mjOBJ_BODY, chassis, v, 0); return std::hypot(v[3], v[4]); };
  auto forward_travel = [&] { return d->xpos[3 * chassis + 1] - y0; };   // heading 0 at the start

  // Visible-CAD clearance at first contact: the robot's render meshes against the piece.
  std::vector<int> visual_geoms;
  for (int g = 0; g < m->ngeom; ++g)
    if (robot(m->geom_bodyid[g]) && !collidable(m, g) && m->geom_type[g] == mjGEOM_MESH) visual_geoms.push_back(g);
  auto visible_gap = [&](int i, int robot_body) {
    double best = .05;
    for (int a : visual_geoms) {
      if (m->geom_bodyid[a] != robot_body) continue;
      for (int b = 0; b < m->ngeom; ++b) {
        if (m->geom_bodyid[b] != pieces[i] || !collidable(m, b)) continue;
        mjtNum fromto[6]{};
        double gap = mj_geomDistance(m, d, a, b, best, fromto);
        const double witness = std::sqrt(std::pow(fromto[3] - fromto[0], 2) + std::pow(fromto[4] - fromto[1], 2) + std::pow(fromto[5] - fromto[2], 2));
        if (gap >= 0 && witness > 1e-9) gap = std::min(witness, best);
        best = std::min(best, gap);
      }
    }
    return best;
  };

  // ---- Running record.
  std::ofstream trace;
  const bool tracing = opt.number("trace", 0) != 0;
  if (tracing) {
    trace.open(opt.text("trace_file", "claw-trial-trace.csv"));
    trace << "t,phase,piece,x,y,z,claw_x,claw_y,claw_z,tilt_deg,speed_m_s,robot_force_n,parts,floor,goal,jaw_deg,jaw_target_deg,jaw_v,flex_deg_s\n";
  }
  std::string phase = "settle";
  const auto start = [&] { std::vector<std::array<double, 3>> p; for (size_t i = 0; i < pieces.size(); ++i) p.push_back({0, 0, 0}); return p; }();
  std::vector<std::array<double, 3>> origin(pieces.size());
  std::vector<std::string> first_part(pieces.size()), first_detail(pieces.size());
  std::map<std::string, double> phase_touch;   // phase:geom -> visible gap when first touched (-1 unknown)
  std::vector<double> moved_before_contact(pieces.size(), 0), first_contact_gap(pieces.size(), -1), first_contact_t(pieces.size(), -1);
  std::vector<double> peak_speed(pieces.size(), 0), peak_height(pieces.size(), 0);
  std::vector<char> moved_free(pieces.size(), 1);
  double peak_robot_speed = 0, peak_tilt_robot = 0, peak_rise_robot = 0;
  const double robot_z0 = sim.state().z_m;
  bool recording = false;
  auto observe = [&] {
    const auto s = sim.state();
    peak_robot_speed = std::max(peak_robot_speed, chassis_speed());
    peak_tilt_robot = std::max(peak_tilt_robot, s.tilt_deg);
    peak_rise_robot = std::max(peak_rise_robot, s.z_m - robot_z0);
    for (size_t i = 0; i < pieces.size(); ++i) {
      const auto t = touches(int(i));
      const auto p = position(int(i));
      if (recording) {
        peak_speed[i] = std::max(peak_speed[i], speed_of(int(i)));
        peak_height[i] = std::max(peak_height[i], lowest(int(i)));
        // A piece pushed by another piece, or riding a welded nested partner,
        // is moved by contact too: it stops counting once anything has touched it.
        if (!first_part[i].empty() || t.other_piece) moved_free[i] = 0;
        if (first_part[i].empty() && moved_free[i]) {
          bool partner_touched = false;
          if (kind == "pair") for (size_t j = 0; j < pieces.size(); ++j) partner_touched = partner_touched || !first_part[j].empty();
          if (partner_touched) moved_free[i] = 0;
          else moved_before_contact[i] = std::max(moved_before_contact[i], std::hypot(p[0] - origin[i][0], p[1] - origin[i][1]));
        }
        if (first_part[i].empty()) {
          if (!t.parts.empty()) {
            first_part[i] = *t.parts.begin(); first_contact_t[i] = s.time_s;
            // Which proxy, and where on the robot and on the piece.
            for (int k = 0; k < d->ncon; ++k) {
              const auto& con = d->contact[k];
              const int b1 = m->geom_bodyid[con.geom[0]], b2 = m->geom_bodyid[con.geom[1]];
              if (b1 != pieces[i] && b2 != pieces[i]) continue;
              const int mine = b1 == pieces[i] ? con.geom[1] : con.geom[0];
              if (!robot(m->geom_bodyid[mine])) continue;
              const char* gn = mj_id2name(m, mjOBJ_GEOM, mine);
              const auto* R = d->xmat + 9 * chassis; const auto* o = d->xpos + 3 * chassis;
              const double delta[3]{con.pos[0] - o[0], con.pos[1] - o[1], con.pos[2] - o[2]};
              std::ostringstream where; where << std::setprecision(3) << (gn ? gn : "geom") << " at robot ["
                << R[0] * delta[0] + R[3] * delta[1] + R[6] * delta[2] << ',' << R[1] * delta[0] + R[4] * delta[1] + R[7] * delta[2]
                << ',' << con.pos[2] << "] piece height " << con.pos[2] - lowest(int(i));
              first_detail[i] = where.str();
              break;
            }
            if (visual) first_contact_gap[i] = visible_gap(int(i), mj_name2id(m, mjOBJ_BODY, first_part[i].c_str()));
          }
        }
      }
      if (recording && i == 0) for (int k = 0; k < d->ncon; ++k) {
        const auto& con = d->contact[k];
        if (con.efc_address < 0) continue;
        const int b1 = m->geom_bodyid[con.geom[0]], b2 = m->geom_bodyid[con.geom[1]];
        if (b1 != pieces[0] && b2 != pieces[0]) continue;
        const int mine = b1 == pieces[0] ? con.geom[1] : con.geom[0];
        if (!robot(m->geom_bodyid[mine])) continue;
        const char* gn = mj_id2name(m, mjOBJ_GEOM, mine);
        const std::string key = phase + ":" + (gn ? gn : "geom" + std::to_string(mine));
        if (!phase_touch.count(key)) phase_touch[key] = visual ? visible_gap(0, m->geom_bodyid[mine]) : -1;
      }
      if (tracing && sim.state().time_s * 100 - std::floor(sim.state().time_s * 100) < config.timestep_s * 100 * .5) {
        const auto c = in_claw(int(i));
        std::string parts; for (const auto& n : t.parts) parts += (parts.empty() ? "" : "+") + n;
        trace << s.time_s << ',' << phase << ',' << i << ',' << p[0] << ',' << p[1] << ',' << p[2] << ',' << c[0] << ',' << c[1] << ',' << c[2]
              << ',' << tilt(int(i)) << ',' << speed_of(int(i)) << ',' << t.robot_force << ',' << parts << ',' << t.floor << ',' << t.goal;
        double jaw = 0, target = 0, volts = 0, flex = 0;
        for (const auto& j : s.joints) {
          if (j.name == ratchet_source) { jaw = j.position; target = j.target; volts = j.voltage; }
          if (j.name == grip_names[0]) flex = j.speed;
        }
        trace << ',' << jaw << ',' << target << ',' << volts << ',' << flex << '\n';
      }
    }
    return false;
  };

  // ---- Settle: pose the claw at the start, let the pieces come to rest.
  Command pose = base;
  if (jaws == "closed") set_action(pose, close_name, close_value, false, 0);
  run(sim, drive(pose, 0, 0), task == "retrieve" ? 1.5 : 1.0, observe);
  for (size_t i = 0; i < pieces.size(); ++i) origin[i] = position(int(i));
  std::string failure, note, blocked_detail;
  std::vector<std::string> notes;
  for (size_t i = 0; i < pieces.size(); ++i) if (task != "retrieve" && tilt(int(i)) > 20 && standing)
    throw std::runtime_error("the trial's piece did not stand up on its own; check the piece placement");
  if (task == "retrieve") {
    const auto t = touches(0);
    if (!t.goal) {
      std::string with;
      for (int k = 0; k < d->ncon; ++k) {
        const int b1 = m->geom_bodyid[d->contact[k].geom[0]], b2 = m->geom_bodyid[d->contact[k].geom[1]];
        if (b1 == pieces[0] || b2 == pieces[0]) with += " " + body_name(b1 == pieces[0] ? b2 : b1) + "(" + std::to_string(d->contact[k].dist) + ")";
      }
      throw std::runtime_error("the retrieve trial's piece did not come to rest on the Goal; it touches:" + with +
                               " (goal body " + std::to_string(goal_body) + ")");
    }
    metric["seated_tilt_deg"] = tilt(0);
  }

  // ---- Approach: drive in until the piece axis is `depth` past the grip line.
  recording = true;
  phase = "approach";
  if (task == "retrieve" && lift_body) {
    // Raise the claw so its grip height over the seated piece matches a floor pick-up.
    if (grip_per_lift <= 0) throw std::runtime_error("the lift does not raise the grip; cannot pose for a retrieve");
    lift_target = by_height ? lift_for(lowest(0)) : std::clamp(lift_target + lowest(0) / grip_per_lift, lift_body->min, lift_body->max);
    set_action(pose, lift_body->command, 0, true, lift_target);
    run(sim, drive(pose, 0, 0), 1.0, observe);
  }
  const double travel = runup + depth;
  double stop_travel = 0;
  // Full trial speed, easing off over the last ~10 cm as a driver does when lining
  // up a piece: effort proportional to the distance left, never below a creep.
  bool reached = false;
  double contact_speed = -1;
  for (int tick = 0; tick < static_cast<int>(6 / config.timestep_s); ++tick) {
    const double left = travel - forward_travel();
    const double v = d->qvel[0] * 0 + (d->xpos[3 * chassis + 1] - y0 - forward_travel()) + [&] {
      mjtNum vel[6]{}; mj_objectVelocity(m, d, mjOBJ_BODY, chassis, vel, 0); return vel[4]; }();
    if (left <= .002 && v < .05) { reached = true; break; }
    // Position and speed feedback: cruise at the trial speed, then brake to stop on
    // the mark instead of coasting past it.
    sim.step(drive(pose, std::clamp(5 * left - 1.5 * v + .04, -.6, speed), approach_turn));
    observe();
    if (contact_speed < 0 && !first_part[0].empty()) contact_speed = chassis_speed();
  }
  stop_travel = forward_travel();
  metric["robot_speed_at_contact_m_s"] = contact_speed;
  run(sim, drive(pose, 0, 0), .25, observe);
  metric["approach_travel_m"] = forward_travel();
  if (!reached) notes.push_back("approach stalled before reaching the piece");
  // Where the piece is relative to the mouth when the claw starts to close.
  auto mouth_offset = [&](int i) {
    const auto p = position(i);
    const auto* R = d->xmat + 9 * chassis; const auto* o = d->xpos + 3 * chassis;
    const double delta[3]{p[0] - o[0], p[1] - o[1], p[2] - o[2]};
    return std::array<double, 2>{R[0] * delta[0] + R[3] * delta[1] + R[6] * delta[2] - mouth.centre[0],
                                 R[1] * delta[0] + R[4] * delta[1] + R[7] * delta[2] - mouth.centre[1]};
  };
  for (size_t i = 0; i < pieces.size(); ++i) {
    const auto mo = mouth_offset(int(i));
    metric["mouth_lateral_m_" + std::to_string(i)] = mo[0]; metric["mouth_depth_m_" + std::to_string(i)] = -mo[1];
    metric["pushed_m_" + std::to_string(i)] = std::hypot(position(int(i))[0] - origin[i][0], position(int(i))[1] - origin[i][1]);
    metric["tilt_before_close_deg_" + std::to_string(i)] = tilt(int(i));
  }
  (void)stop_travel;

  const double pickup_lift = lift_target;
  // ---- Close.
  phase = "close";
  Command closing = pose;
  set_action(closing, close_name, close_value, false, 0);
  run(sim, drive(closing, 0, 0), close_s, observe);
  // Where the flex wheels moved the piece while closing: + is deeper into the mouth.
  metric["drawn_in_m"] = -mouth_offset(0)[1] - metric["mouth_depth_m_0"];
  Command holding = pose;
  if (squeeze == "hold") holding = closing; else clear_action(holding, close_name);
  run(sim, drive(holding, 0, 0), .2, observe);

  // ---- Raise and hold: the pick-up test.
  phase = "raise";
  std::vector<double> lift_before(pieces.size());
  for (size_t i = 0; i < pieces.size(); ++i) lift_before[i] = lowest(int(i));
  const double grip_before = read_mouth(sim).centre[2];
  if (lift_body && raise > 0) {
    lift_target = std::min(lift_body->max, lift_target + raise);
    set_action(holding, lift_body->command, 0, true, lift_target);
  }
  run(sim, drive(holding, 0, 0), 1.2, observe);
  const double grip_rise = read_mouth(sim).centre[2] - grip_before;
  std::vector<std::array<double, 3>> held_at(pieces.size());
  std::vector<std::array<double, 3>> held_axis(pieces.size());
  run(sim, drive(holding, 0, 0), .5, observe);
  auto is_held = [&](int i) {
    const auto t = touches(i);
    return !t.floor && !t.goal && lowest(i) > .015 && (t.grip || t.other_piece);
  };
  // A nested Pin rides its Cup: the field welds a starting pair until either tips
  // past 15 degrees, so it may touch nothing while it is carried. It counts as held
  // when it is still seated in a held Cup.
  // Seated means on the Cup's own axis, whatever the pair's lean: the Pin's
  // centre 6-11 cm along it and within 2 cm of it.
  auto nested_in = [&](int pin, int cup) {
    const auto a = position(cup), b = position(pin), u = axis(cup);
    const double delta[3]{b[0] - a[0], b[1] - a[1], b[2] - a[2]};
    const double along = std::abs(delta[0] * u[0] + delta[1] * u[1] + delta[2] * u[2]);
    const double off = std::sqrt(std::max(0., delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2] - along * along));
    return off < .02 && along > .06 && along < .11;
  };
  int held_pins = 0, held_cups = 0;
  std::vector<char> held_flag(pieces.size(), 0);
  for (size_t i = 0; i < pieces.size(); ++i) {
    bool held = is_held(int(i));
    if (!held && kind == "pair") {
      // Either member of a nested pair may be the one the claw grips.
      const int other = 1 - int(i);
      const auto t = touches(int(i)), u = touches(other);
      held = !t.floor && !t.goal && !u.floor && !u.goal && nested_in(1, 0) && (u.grip || is_held(other));
    }
    held = held && lowest(int(i)) - lift_before[i] > .5 * grip_rise;
    held_flag[i] = held;
    metric["lifted_m_" + std::to_string(i)] = lowest(int(i)) - lift_before[i];
    held_at[i] = in_claw(int(i)); held_axis[i] = axis_in_claw(int(i));
    if (held) (config.field.pieces[i].type == "pin" ? held_pins : held_cups)++;
  }
  metric["grip_rise_m"] = grip_rise;
  metric["held_pins"] = held_pins; metric["held_cups"] = held_cups;
  const int expected = kind == "pair" ? 2 : 1;
  const int held_total = held_pins + held_cups;
  // A failure is named after the first thing that went wrong, so its cause is the
  // reason given rather than the symptom downstream.
  auto pickup_failure = [&]() -> std::string {
    const int i = 0;
    const auto mo = mouth_offset(i);
    if (metric["tilt_before_close_deg_0"] > 30) return "knocked_over_on_approach";
    if (metric["pushed_m_0"] > .04 && std::abs(metric["mouth_depth_m_0"]) > .03)
      return "pushed_away_before_mouth (first touched " + (first_part[0].empty() ? std::string("nothing") : first_part[0]) + ")";
    if (std::abs(metric["mouth_lateral_m_0"]) > mouth.width / 2) return "not_between_grip_wheels";
    (void)mo;
    if (touches(i).parts.empty()) return "no_grip_contact";
    return "slipped_on_raise";
  };
  if (task == "capacity") {
    metric["capacity_violation"] = held_pins > 1 || held_cups > 1;
    // Success here is the limit holding: one Pin and one Cup at most, physically.
    if (held_pins > 1 || held_cups > 1) failure = "capacity_exceeded";
    else notes.push_back(held_total == 0 ? "picked nothing" : "held " + std::to_string(held_pins) + " Pin(s) and " +
                         std::to_string(held_cups) + " Cup(s)");
  } else if (task == "retrieve") {
    if (held_total < expected) failure = "not_retrieved: " + pickup_failure();
  } else if (held_total < expected) {
    failure = kind == "pair" && held_total == 1 ? "pair_split_on_pickup" : pickup_failure();
  }
  // Seating in the claw at pick-up: the piece's axis against the claw's own.
  if (held_total > 0) {
    metric["held_axis_tilt_deg"] = tilt(0);
    metric["held_lateral_m"] = mouth_offset(0)[0];
    metric["held_depth_m"] = -mouth_offset(0)[1];
  }

  // ---- Carry: drive, turn and stop hard, then release on the floor.
  auto relative_shift = [&](int i) {
    const auto c = in_claw(i);
    return std::sqrt(std::pow(c[0] - held_at[i][0], 2) + std::pow(c[1] - held_at[i][1], 2) + std::pow(c[2] - held_at[i][2], 2));
  };
  auto relative_tilt = [&](int i) {
    const auto a = axis_in_claw(i); const auto& b = held_axis[i];
    return deg(std::acos(std::clamp(std::abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2]), 0., 1.)));
  };
  double carry_shift = 0, carry_tilt = 0;
  std::string dropped_in;
  auto watch_carry = [&] {
    observe();
    for (size_t i = 0; i < pieces.size(); ++i) {
      if (i > 0 && kind != "pair") continue;
      carry_shift = std::max(carry_shift, relative_shift(int(i)));
      carry_tilt = std::max(carry_tilt, relative_tilt(int(i)));
      if (dropped_in.empty() && (touches(int(i)).floor || lowest(int(i)) < .01)) dropped_in = phase;
    }
    return false;
  };
  if (failure.empty() && task == "carry") {
    phase = "carry_drive";
    run(sim, drive(holding, speed, 0), 6, [&] { watch_carry(); return forward_travel() - metric["approach_travel_m"] >= carry_m; });
    phase = "carry_stop";
    run(sim, drive(holding, 0, 0), .5, watch_carry);
    phase = "carry_turn";
    const double h0 = sim.state().heading_rad;
    run(sim, drive(holding, 0, .6), 4, [&] {
      watch_carry(); double turned = std::abs(std::remainder(sim.state().heading_rad - h0, 2 * pi)); return deg(turned) >= carry_turn; });
    phase = "carry_stop";
    run(sim, drive(holding, 0, 0), .5, watch_carry);
    phase = "carry_reverse";
    run(sim, drive(holding, -speed, 0), .6, watch_carry);
    run(sim, drive(holding, 0, 0), .5, watch_carry);
    metric["carry_shift_m"] = carry_shift; metric["carry_tilt_deg"] = carry_tilt;
    if (!dropped_in.empty()) failure = "dropped_during_" + dropped_in;
    else if (carry_shift > .03) failure = "shifted_in_claw";
  }

  // ---- Score: raise above the Goal, drive over it, lower, release.
  double goal_lateral_error = 0;
  if (failure.empty() && task == "score") {
    phase = "score_raise";
    const double goal_top = goal.size_m[2];
    Command raising = holding; clear_action(raising, lift_body->command); set_action(raising, lift_body->command, .6, false, 0);
    bool clear = run(sim, drive(raising, 0, 0), 4, [&] { watch_carry(); return lowest(0) > goal_top + .035; });
    // Latch where it stopped: the hold law keeps it there.
    clear_action(holding, lift_body->command);
    run(sim, drive(holding, 0, 0), .4, watch_carry);
    // A driver may swing the claw pivot to its other end once the piece is off the
    // floor (score_pivot=min|max), so a piece picked up leaning is carried upright.
    // It uses the robot's own piston; the piece stays where the contacts keep it.
    const std::string score_pivot = opt.text("score_pivot", "");
    if (clear && !score_pivot.empty()) {
      if (!pivot_body || (score_pivot != "min" && score_pivot != "max")) throw std::runtime_error("score_pivot needs a pneumatic pivot and min or max");
      phase = "score_pivot";
      set_action(holding, pivot_body->command, 0, true, score_pivot == "max" ? pivot_body->max : pivot_body->min);
      run(sim, drive(holding, 0, 0), .8, watch_carry);
      if (!dropped_in.empty()) failure = "dropped_during_" + dropped_in;
      clear = run(sim, drive(raising, 0, 0), 4, [&] { watch_carry(); return lowest(0) > goal_top + .035; });
      clear_action(holding, lift_body->command);
      run(sim, drive(holding, 0, 0), .4, watch_carry);
      metric["tilt_after_pivot_deg"] = tilt(0);
    }
    if (!clear) failure = "could_not_raise_above_goal";
    phase = "score_drive";
    if (failure.empty()) {
      // A driver steering the held piece at the Goal: forward at the trial speed,
      // turning in proportion to the bearing error, stopping once over it.
      bool over = false;
      for (int tick = 0; tick < static_cast<int>(8 / config.timestep_s) && !over; ++tick) {
        const auto p = position(0);
        const auto* R = d->xmat + 9 * chassis;
        const double dx = goal_xy[0] - p[0], dy = goal_xy[1] - p[1];
        const double along = R[1] * dx + R[4] * dy, across = R[0] * dx + R[3] * dy;
        if (along <= 0 || std::hypot(dx, dy) < .01) { over = true; break; }
        // A Goal on the robot's right (across > 0) needs a clockwise turn.
        const double turn = std::clamp(-ccw_per_turn * 2.5 * across / std::max(along, .08), -.3, .3);
        sim.step(drive(holding, std::min(speed, .12 + along), turn));
        watch_carry();
      }
      run(sim, drive(holding, 0, 0), .4, watch_carry);
      const auto p = position(0);
      goal_lateral_error = std::hypot(p[0] - goal_xy[0], p[1] - goal_xy[1]);
      metric["over_goal_error_m"] = goal_lateral_error;
      if (!over) {
        // Name what stopped the robot short of the Goal: a part already against it.
        std::set<std::string> against;
        std::string detail;
        for (int k = 0; k < d->ncon; ++k) {
          const auto& con = d->contact[k];
          const int b1 = m->geom_bodyid[con.geom[0]], b2 = m->geom_bodyid[con.geom[1]];
          int mine = -1;
          if (b1 == goal_body && robot(b2)) mine = con.geom[1];
          if (b2 == goal_body && robot(b1)) mine = con.geom[0];
          if (mine < 0) continue;
          against.insert(body_name(m->geom_bodyid[mine]));
          // Which proxy, and where on the robot: a body name alone cannot tell a real
          // surface from a proxy that spans an opening (docs/COLLISION_AUDIT.md).
          const char* gn = mj_id2name(m, mjOBJ_GEOM, mine);
          const auto* R = d->xmat + 9 * chassis; const auto* o = d->xpos + 3 * chassis;
          const double delta[3]{con.pos[0] - o[0], con.pos[1] - o[1], con.pos[2] - o[2]};
          std::ostringstream where; where << std::setprecision(3) << (detail.empty() ? "" : "; ") << (gn ? gn : "geom")
            << " at robot [" << R[0] * delta[0] + R[3] * delta[1] + R[6] * delta[2] << ','
            << R[1] * delta[0] + R[4] * delta[1] + R[7] * delta[2] << ',' << con.pos[2] << ']';
          if (detail.find(gn ? gn : "geom") == std::string::npos) detail += where.str();
        }
        blocked_detail = detail;
        failure = "did_not_reach_goal";
        if (!against.empty()) failure += " (blocked by " + *against.begin() + ")";
        else if (touches(0).goal) failure += " (piece hit the Goal)";
      }
      if (!dropped_in.empty()) failure = "dropped_during_" + dropped_in;
    }
    if (failure.empty()) {
      phase = "score_lower";
      Command lowering = holding; set_action(lowering, lift_body->command, -.25, false, 0);
      run(sim, drive(lowering, 0, 0), 1.5, [&] { observe(); return touches(0).goal; });
      run(sim, drive(holding, 0, 0), .2, observe);
    }
  }

  // ---- Release (carry and score): lower to the floor for a carry, open, back off.
  double dragged = 0, release_gap = 0;
  if (failure.empty() && (task == "carry" || task == "score")) {
    if (task == "carry" && lift_body) {
      phase = "release_lower";
      set_action(holding, lift_body->command, 0, true, pickup_lift);
      run(sim, drive(holding, 0, 0), 1.2, observe);
    }
    phase = "release_open";
    Command opening = holding; set_action(opening, open_name, open_value, false, 0);
    run(sim, drive(opening, 0, 0), .6, observe);
    std::vector<std::array<double, 3>> released(pieces.size());
    for (size_t i = 0; i < pieces.size(); ++i) released[i] = position(int(i));
    phase = "release_back";
    const double bx = d->xpos[3 * chassis], by = d->xpos[3 * chassis + 1];
    // Whether the robot touched a released piece while backing off. A piece that moves
    // with no contact fell on its own; calling that a drag blamed the claw for it.
    bool touched_after_release = false;
    auto watch_release = [&] {
      for (size_t i = 0; i < pieces.size(); ++i) if (!touches(int(i)).parts.empty()) touched_after_release = true;
    };
    run(sim, drive(opening, -speed, 0), 6, [&] {
      observe(); watch_release(); return std::hypot(d->xpos[3 * chassis] - bx, d->xpos[3 * chassis + 1] - by) >= .3; });
    run(sim, drive(opening, 0, 0), 1.0, [&] { const bool stop = observe(); watch_release(); return stop; });
    metric["touched_after_release"] = touched_after_release;
    for (size_t i = 0; i < pieces.size(); ++i)
      dragged = std::max(dragged, std::hypot(position(int(i))[0] - released[i][0], position(int(i))[1] - released[i][1]));
    metric["dragged_on_release_m"] = dragged;
    // Every released piece: clear of the robot, and the lowest one on the floor
    // (or on the Goal when scoring) with the rest supported by it.
    metric["released_tilt_deg"] = tilt(0);
    std::string trapped;
    bool supported = false;
    double low = 1e9;
    for (size_t i = 0; i < pieces.size(); ++i) {
      const auto t = touches(int(i));
      if (!t.parts.empty() && trapped.empty()) trapped = *t.parts.begin();
      if (lowest(int(i)) < low) { low = lowest(int(i)); supported = t.floor || t.goal; }
    }
    metric["released_lowest_m"] = low;
    if (!trapped.empty()) failure = "trapped_in_claw (touching " + trapped + ")";
    else if (dragged > .05 && touched_after_release) failure = "dragged_on_release";
    else if (dragged > .05) failure = "fell_after_release (no robot contact)";
    else if (task == "carry" && !supported) failure = "not_on_floor_after_release";
    if (kind == "pair") {
      const bool nested = nested_in(1, 0) && position(1)[2] > position(0)[2];
      metric["pair_nested_after_release"] = nested;
      if (failure.empty() && !nested) failure = "pair_separated_on_release";
    }
    if (failure.empty() && task == "score") {
      const auto p = position(0);
      const double off = std::hypot(p[0] - goal_xy[0], p[1] - goal_xy[1]);
      metric["goal_centre_error_m"] = off;
      // Scored means resting on the Goal, upright and centred on its socket.
      const int bottom = kind == "pair" ? 0 : 0;
      if (!touches(bottom).goal) failure = "missed_goal";
      else if (tilt(bottom) > 15) failure = "tipped_on_goal";
      else if (off > .02) failure = "off_centre_on_goal";
    }
    (void)release_gap;
  }

  // ---- Physical sanity, kept from Step 5: nothing moved before it was touched,
  // and nothing was thrown faster than the robot and the flex wheels can move it.
  const double surface_speed = [&] {
    double s = 0;
    for (const auto& b : config.bodies) if (!b.ratchet_from.empty()) {
      const auto* source = find_body(b.ratchet_from);
      s = std::max(s, source->cartridge_rpm / 60 * 2 * pi * std::abs(b.output_per_motor_rev) * .0206 * 1.2);
    }
    return s;
  }();
  double worst_launch = 0, worst_moved = 0;
  for (size_t i = 0; i < pieces.size(); ++i) {
    worst_launch = std::max(worst_launch, peak_speed[i] - (peak_robot_speed + surface_speed + .3));
    worst_moved = std::max(worst_moved, moved_before_contact[i]);
  }
  const bool phantom = worst_moved > .005;
  const bool launched = worst_launch > 0;
  if (phantom) notes.push_back("a piece moved before any robot part touched it");
  if (launched) notes.push_back("a piece moved faster than the robot and flex wheels can account for");

  std::ostringstream out; out << std::setprecision(6);
  out << "{\"format\":\"vexsim-claw-trial/1\",\"profile\":" << json_text(config.name) << ",\"piece\":\"" << kind << "\",\"task\":\"" << task
      << "\",\"options\":" << json_text(option_list) << ",\"success\":" << (failure.empty() && !phantom && !launched ? "true" : "false")
      << ",\"reason\":" << json_text(failure.empty() ? (phantom ? "phantom_contact" : launched ? "launched" : "ok") : failure)
      << ",\"mouth\":{\"centre_m\":[" << mouth.centre[0] << ',' << mouth.centre[1] << ',' << mouth.centre[2] << "],\"grip_spacing_m\":" << mouth.width
      << ",\"grip_z_m\":[" << mouth.z_low << ',' << mouth.z_high << "]}"
      << ",\"first_contact\":" << json_text(first_part[0].empty() ? "none" : first_part[0])
      << ",\"first_contact_detail\":" << json_text(first_detail[0])
      << ",\"blocked_by_detail\":" << json_text(blocked_detail)
      << ",\"first_contact_t_s\":" << first_contact_t[0]
      << ",\"moved_before_contact_m\":" << worst_moved
      << ",\"visible_gap_at_first_contact_m\":";
  if (visual && first_contact_gap[0] >= -1 + 1e-9 && !first_part[0].empty()) out << first_contact_gap[0]; else out << "null";
  out << ",\"piece_peak_speed_m_s\":" << *std::max_element(peak_speed.begin(), peak_speed.end())
      << ",\"robot_peak_speed_m_s\":" << peak_robot_speed << ",\"robot_peak_tilt_deg\":" << peak_tilt_robot
      << ",\"robot_peak_rise_m\":" << peak_rise_robot;
  for (const auto& [k, v] : metric) out << ",\"" << k << "\":" << v;
  out << ",\"touched\":{";
  {
    bool first = true;
    for (const auto& [k, v] : phase_touch) { out << (first ? "" : ",") << json_text(k) << ':'; if (v < 0) out << "null"; else out << v; first = false; }
  }
  out << "}";
  out << ",\"notes\":[";
  for (size_t i = 0; i < notes.size(); ++i) out << (i ? "," : "") << json_text(notes[i]);
  out << "]}";
  return out.str();
}
