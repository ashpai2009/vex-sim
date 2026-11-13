// Step 8 Pin and Cup trials (docs/PIECE_TRIALS.md, tools/piece-trials.py).
//
// Each test builds a small scene from the profile's own piece types and solver
// settings (robot parked where the profile starts it, pieces at a clear site),
// disturbs it in one stated, repeatable way and prints one JSON line: what the
// pieces did (tip, slide, roll, rebound, seat, collapse) plus checks that apply
// to every test:
//  - unexplained force: the largest change in a piece's momentum over a step in
//    which it touched nothing and no constraint acted on it, beyond gravity;
//  - energy: the largest rise of the pieces' mechanical energy above its value
//    just after the disturbance (a passive scene can only lose energy), and any
//    positive work by the simulator's field assists, from the Step 5 ledger;
//  - penetration into the floor, a Goal or another piece, and sinking through a
//    Goal socket below its seat;
//  - an implausible lean: a settled piece leaning past its balance angle while
//    touching only the floor.
// Disturbances are velocity jumps equivalent to a short horizontal impulse at a
// stated point, gravity rotated as a tilt board, or a release from rest. Nothing
// here moves a piece into place after the start of the run.
#include "vexsim/simulation.hpp"
#include "vexsim/field.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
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
double deg(double radians) { return radians * 180 / pi; }

struct Options {
  std::map<std::string, std::string> values;
  double number(const std::string& key, double fallback) const {
    const auto found = values.find(key);
    if (found == values.end()) return fallback;
    size_t used = 0; const double value = std::stod(found->second, &used);
    if (used != found->second.size() || !std::isfinite(value)) throw std::runtime_error("piece-trial option " + key + " must be a finite number");
    return value;
  }
  std::string text(const std::string& key, const std::string& fallback) const {
    const auto found = values.find(key); return found == values.end() ? fallback : found->second;
  }
};
Options parse(const std::string& list) {
  static const std::set<std::string> keys{"piece", "pose", "tilt_deg", "heading_deg", "speed", "height_m", "second", "rate_deg_s",
                                          "max_deg", "spin", "combo", "goal", "stack", "level", "offset_m", "gap_m", "weld",
                                          "pull", "guard", "sleep", "hold_s", "impratio", "noslip", "field", "contact_time_s", "rolling", "duration", "settle_s", "which", "trace"};
  Options o; std::stringstream stream(list);
  for (std::string item; std::getline(stream, item, ',');) {
    if (item.empty()) continue;
    const auto eq = item.find('=');
    if (eq == std::string::npos || !keys.count(item.substr(0, eq)))
      throw std::runtime_error("unknown piece-trial option (expected key=value): " + item);
    o.values[item.substr(0, eq)] = item.substr(eq + 1);
  }
  return o;
}
std::string number(double v) {
  if (!std::isfinite(v)) return "null";
  std::ostringstream s; s.imbue(std::locale::classic()); s << std::setprecision(6) << v; return s.str();
}
// Contact seats from the drawn geometry (docs/PIECE_TRIALS.md): centre-to-centre
// offsets of an upper object resting on a lower one, as contact alone settles them.
double seat_offset(const std::string& lower, const std::string& upper) {
  if (lower == "cup" && upper == "pin") return .0833;    // flange on the rim, lower cone on the web
  if (lower == "pin" && upper == "cup") return .0833;    // Cup web on the Pin tip
  if (lower == "pin" && upper == "pin") return .165;
  if (lower == "cup" && upper == "cup") return .1645;
  throw std::runtime_error("unknown stack pairing " + lower + "/" + upper);
}
double half_height(const std::string& type) { return type == "pin" ? .0825 : .08225; }
// Balance angle of a standing piece: its end's contact radius against the height
// of its centre of mass above that end (Pin tip 17.8 mm, Cup rim 40.1 mm).
double balance_deg(const std::string& type, double com_fraction) {
  return deg(std::atan((type == "pin" ? .0178 : .0401) / ((type == "pin" ? .165 : .1645) * com_fraction)));
}
}  // namespace

std::string run_piece_trial(vexsim::Config config, const std::string& test, const std::string& option_list) {
  const auto opt = parse(option_list);
  static const std::set<std::string> tests{"stand", "tilt", "knock", "roll", "spin", "drop", "nest", "cluster", "stack", "release"};
  if (!tests.count(test)) throw std::runtime_error("piece-trial test must be stand, tilt, knock, roll, spin, drop, nest, cluster, stack or release");
  // field=PATH replaces the profile's field (tools/piece-eval.py fits piece types
  // this way); contact_time_s replaces the profile's contact stiffness for this run.
  if (opt.values.count("field")) { config.field = vexsim::load_field(opt.text("field", "")); config.has_field = true; config.field_side_m = config.field.field_side_m; }
  if (opt.values.count("contact_time_s")) {
    const double t = opt.number("contact_time_s", config.contact_time_s);
    if (t < 2 * config.timestep_s || t > .1) throw std::runtime_error("contact_time_s must be at least two timesteps and at most 0.1 s");
    config.contact_time_s = t;
  }
  if (!config.has_field) throw std::runtime_error("piece trials need a profile with a field_file defining pin and cup types, or field=PATH");
  if (config.field.game != "Override") throw std::runtime_error("piece trials need an Override field (Pin and Cup shapes)");
  const auto* pin_type = config.field.find_type("pin");
  const auto* cup_type = config.field.find_type("cup");
  if (!pin_type || !cup_type || pin_type->shape != "override_pin" || cup_type->shape != "override_cup")
    throw std::runtime_error("the field must define override_pin `pin` and override_cup `cup` types");
  const std::string piece = opt.text("piece", "pin");
  if (piece != "pin" && piece != "cup" && piece != "pair") throw std::runtime_error("piece must be pin, cup or pair");
  const std::string pose = opt.text("pose", "stand");
  if (pose != "stand" && pose != "flip" && pose != "side" && pose != "tilt") throw std::runtime_error("pose must be stand, flip, side or tilt");
  const double tilt0 = opt.number("tilt_deg", 0), heading = rad(opt.number("heading_deg", 0));
  const double speed = opt.number("speed", 0), second = opt.number("second", 0);
  const double settle_s = opt.number("settle_s", 1.0), duration = opt.number("duration", 0);
  const bool guard = opt.number("guard", 1) != 0, weld = opt.number("weld", 1) != 0;
  if (std::abs(tilt0) > 90 || std::abs(speed) > 10 || std::abs(second) > 10 || settle_s < 0 || settle_s > 10 || duration < 0 || duration > 30)
    throw std::runtime_error("tilt_deg within +-90, speed/second within +-10 m/s, settle_s 0..10 and duration 0..30 s");

  // ---- Scene. A clear site away from where the profile parks the robot.
  const std::array<double, 2> site{config.start_x_m > 0 ? -.8 : .8, config.start_y_m > 0 ? -.8 : .8};
  const auto goals = config.field.structures;
  config.field.pieces.clear(); config.field.structures.clear(); config.field.toggles.clear(); config.field.zones.clear();
  double goal_top = -1;
  const std::string goal_kind = opt.text("goal", test == "release" ? "low" : "none");
  if (goal_kind != "none") {
    const double want = goal_kind == "low" ? .0825 : goal_kind == "high" ? .1465 : goal_kind == "centre" ? .2227 : -1;
    if (want < 0) throw std::runtime_error("goal must be none, low, high or centre");
    bool found = false;
    for (auto s : goals) if (s.shape == "override_goal" && std::abs(s.size_m[2] - want) < 1e-4) {
      s.position_m = {site[0], site[1], 0}; s.heading_deg = 0; config.field.structures.push_back(s); found = true; break; }
    if (!found) throw std::runtime_error("the profile's field has no " + goal_kind + " Goal");
    goal_top = want;
  }
  // Every piece is listed with the centre pose it should start at. Pieces that
  // must not be welded spawn displaced sideways (the field welds only coaxial
  // Cup+Pin placements) and are moved to their start pose before the first step.
  struct Item { std::string type; std::array<double, 3> centre; double roll_deg{}, yaw_deg{}; bool spawn_apart{}; };
  std::vector<Item> items;
  auto add = [&](const std::string& type, double x, double y, double z, double roll = 0, double yaw = 0, bool apart = false) {
    items.push_back({type, {x, y, z}, roll, yaw, apart}); return static_cast<int>(items.size() - 1); };
  const double floor_base = goal_top > 0 ? goal_top : 0;
  auto single = [&](const std::string& type, double lift) {
    // Lying with its axis across `heading` (roll 90 about yaw-rotated X puts the axis
    // at (sin yaw, -cos yaw)), so a push along heading rolls it.
    if (pose == "side") return add(type, site[0], site[1], .0411 + lift, 90, deg(heading));
    return add(type, site[0], site[1], floor_base + half_height(type) + lift, pose == "flip" ? 180 : 0);
  };
  std::vector<std::string> stack_types;
  if (test == "stack" || test == "nest" || (piece == "pair" && (test == "drop" || test == "release" || test == "knock" || test == "stand" || test == "tilt"))) {
    std::string spec = test == "stack" ? opt.text("stack", "pin") : test == "nest" ? opt.text("combo", "pin_in_cup") : "cup-pin";
    if (spec == "pin_in_cup" || spec == "pair") spec = "cup-pin";
    else if (spec == "cup_on_pin") spec = "pin-cup";
    else if (spec == "pin_on_pin") spec = "pin-pin";
    else if (spec == "cup_on_cup") spec = "cup-cup";
    else if (spec.rfind("pairs", 0) == 0) {
      // N Pin/Cup pairs: on a Goal they alternate from a Pin in the socket, on the
      // floor from a Cup (a nested pair is a Pin in a Cup).
      const int pairs = std::stoi(spec.substr(5));
      if (pairs < 1 || pairs > 4) throw std::runtime_error("pairsN takes N in 1..4");
      spec.clear();
      for (int k = 0; k < 2 * pairs; ++k) spec += std::string(k ? "-" : "") + ((k % 2 == 0) == (goal_top > 0) ? "pin" : "cup");
    }
    std::stringstream parts(spec);
    for (std::string t; std::getline(parts, t, '-');) {
      if (t != "pin" && t != "cup") throw std::runtime_error("stack members are pin or cup, joined by '-': " + spec);
      stack_types.push_back(t);
    }
    if (stack_types.empty() || stack_types.size() > 9) throw std::runtime_error("a stack has 1..9 members");
    const double gap = opt.number("gap_m", test == "nest" ? .02 : .003);
    if (gap < 0 || gap > .3) throw std::runtime_error("gap_m must be 0..0.3");
    // The bottom member starts `gap` above its seat: a Pin in the Goal socket
    // (centre at the rim), anything else on the rim or the floor.
    // (A Pin's cone is wider than the socket 8 mm below its flange, so it rides 7.8 mm proud.)
    double z = floor_base + (goal_top > 0 && stack_types[0] == "pin" ? .0078 : half_height(stack_types[0])) + std::min(gap, .003);
    for (size_t k = 0; k < stack_types.size(); ++k) {
      // A welded Pin-in-Cup starts at the official field's spacing (bases 83.5 mm
      // apart); everything else `gap` above its contact seat.
      const bool pair = k && stack_types[k - 1] == "cup" && stack_types[k] == "pin" && weld && test != "nest";
      if (k) z += pair ? .08375 : seat_offset(stack_types[k - 1], stack_types[k]) + gap;
      // A Cup+Pin start pair is welded only when spawned coaxial, as the field does.
      add(stack_types[k], site[0], site[1], z, 0, 0, !weld || test == "nest");
    }
  } else if (test == "cluster") {
    // The official cluster: an upright (inverted) Cup with four Pins lying radially,
    // tips at its rim (robots/1516X/field.json pieces 53-57).
    add("cup", site[0], site[1], .08225, 180);
    const double r = .1228;
    add("pin", site[0] - r, site[1], .0401, 90, -90);
    add("pin", site[0] + r, site[1], .0401, 90, 90);
    add("pin", site[0], site[1] - r, .0401, 90, 0);
    add("pin", site[0], site[1] + r, .0401, 90, 180);
  } else {
    if (piece == "pair") throw std::runtime_error("piece=pair is for stand, tilt, knock, drop and release");
    single(piece, 0);
  }
  for (size_t i = 0; i < items.size(); ++i) {
    const auto& it = items[i];
    vexsim::PieceInstance p; p.type = it.type; p.top_color = "yellow"; p.bottom_color = "yellow";
    const double base = it.centre[2] - (std::abs(std::sin(rad(it.roll_deg))) > .5 ? .0401 : half_height(it.type));
    // Spawned apart: a row 0.25 m away so nothing overlaps before the move.
    p.position_m = it.spawn_apart ? std::array<double, 3>{site[0] + .25 + .1 * i, site[1] - .4, 0}
                                  : std::array<double, 3>{it.centre[0], it.centre[1], std::max(0., base)};
    p.roll_deg = it.spawn_apart ? 0 : it.roll_deg; p.heading_deg = it.spawn_apart ? 0 : it.yaw_deg;
    config.field.pieces.push_back(p);
  }
  vexsim::Simulation sim(config);
  sim.set_lean_sleep_guard(guard);
  auto* m = const_cast<mjModel*>(sim.model()); auto* d = sim.render_data();
  // Diagnostics: sleep=0 keeps every body awake; rolling=0 zeroes the pieces'
  // rolling and torsional friction, to separate those terms from contact geometry.
  // The tilt board defaults to sleep=0: MuJoCo does not wake a sleeping body when
  // gravity turns, while nothing on a real board is asleep.
  if (opt.number("sleep", test == "tilt" ? 0 : 1) == 0) m->opt.enableflags &= ~mjENBL_SLEEP;
  // Solver diagnostics for friction creep (docs/PIECE_TRIALS.md).
  if (opt.values.count("impratio")) m->opt.impratio = opt.number("impratio", 1);
  if (opt.values.count("noslip")) m->opt.noslip_iterations = static_cast<int>(opt.number("noslip", 0));
  const double dt = config.timestep_s, g = config.gravity_m_s2;
  const int n = static_cast<int>(items.size());
  std::vector<int> body(n), qadr(n), dadr(n);
  for (int i = 0; i < n; ++i) {
    const auto name = "piece" + std::to_string(i);
    body[i] = mj_name2id(m, mjOBJ_BODY, name.c_str());
    const int joint = mj_name2id(m, mjOBJ_JOINT, (name + "_free").c_str());
    qadr[i] = m->jnt_qposadr[joint]; dadr[i] = m->jnt_dofadr[joint];
    // rolling=V: every contact geom of the piece gets rolling friction V (a Pin's
    // narrow tips keep the smaller of V and their own); rolling=0 also zeroes torsion.
    if (opt.values.count("rolling")) {
      const double v = opt.number("rolling", 0);
      if (v < 0 || v > 1) throw std::runtime_error("rolling must be 0..1 m");
      const double tip = items[i].type == "pin" ? pin_type->tip_rolling_friction : -1;
      for (int gm = 0; gm < m->ngeom; ++gm) if (m->geom_bodyid[gm] == body[i] && m->geom_contype[gm]) {
        const bool narrow = tip >= 0 && std::abs(m->geom_friction[3 * gm + 2] - std::min(pin_type->rolling_friction, tip)) < 1e-12 && tip < pin_type->rolling_friction;
        m->geom_friction[3 * gm + 2] = narrow ? std::min(v, tip) : v;
        if (v == 0) m->geom_friction[3 * gm + 1] = 0;
      }
    }
  }
  auto set_pose = [&](int i, const std::array<double, 3>& centre, double roll_deg, double yaw_deg, double tilt_deg, double tilt_heading) {
    // Roll about the yaw-rotated X axis, then an extra tilt about a horizontal
    // axis perpendicular to tilt_heading, so the top leans toward tilt_heading.
    double q[4]{std::cos(rad(yaw_deg) / 2), 0, 0, std::sin(rad(yaw_deg) / 2)};
    double r[4]{std::cos(rad(roll_deg) / 2), std::sin(rad(roll_deg) / 2), 0, 0}, qr[4];
    mju_mulQuat(qr, q, r);
    double t[4]{std::cos(rad(tilt_deg) / 2), -std::sin(tilt_heading) * std::sin(rad(tilt_deg) / 2), std::cos(tilt_heading) * std::sin(rad(tilt_deg) / 2), 0}, out[4];
    mju_mulQuat(out, t, qr);
    auto* p = d->qpos + qadr[i];
    p[0] = centre[0]; p[1] = centre[1]; p[2] = centre[2];
    for (int a = 0; a < 4; ++a) p[3 + a] = out[a];
    mju_zero(d->qvel + dadr[i], 6);
  };
  for (int i = 0; i < n; ++i) if (items[i].spawn_apart) set_pose(i, items[i].centre, items[i].roll_deg, items[i].yaw_deg, 0, 0);
  // A standing piece released at a tilt rests on its lower rim edge.
  if ((pose == "tilt" || (test == "stand" && tilt0 != 0)) && test != "stack" && test != "nest" && test != "cluster" && piece != "pair") {
    const auto& type = items[0].type;
    const double a = rad(std::abs(tilt0)), edge = type == "pin" ? .0178 * std::cos(pi / 12) : .0401;
    auto c = items[0].centre; c[2] = floor_base + half_height(type) * std::cos(a) + edge * std::sin(a) + .0001;
    set_pose(0, c, 0, 0, tilt0, heading);
  }
  mj_forward(m, d);

  // ---- Measurement helpers.
  auto zaxis = [&](int i) { const auto* r = d->xmat + 9 * body[i]; return std::array<double, 3>{r[2], r[5], r[8]}; };
  auto tilt = [&](int i) { return deg(std::acos(std::clamp(std::abs(zaxis(i)[2]), 0., 1.))); };
  auto com = [&](int i) { const auto* p = d->xipos + 3 * body[i]; return std::array<double, 3>{p[0], p[1], p[2]}; };
  auto omega_world = [&](int i) {
    const auto* r = d->xmat + 9 * body[i]; const auto* w = d->qvel + dadr[i] + 3;
    return std::array<double, 3>{r[0] * w[0] + r[1] * w[1] + r[2] * w[2], r[3] * w[0] + r[4] * w[1] + r[5] * w[2], r[6] * w[0] + r[7] * w[1] + r[8] * w[2]};
  };
  auto com_velocity = [&](int i) {
    const auto w = omega_world(i); const auto* v = d->qvel + dadr[i];
    const double rr[3]{d->xipos[3 * body[i]] - d->xpos[3 * body[i]], d->xipos[3 * body[i] + 1] - d->xpos[3 * body[i] + 1], d->xipos[3 * body[i] + 2] - d->xpos[3 * body[i] + 2]};
    return std::array<double, 3>{v[0] + w[1] * rr[2] - w[2] * rr[1], v[1] + w[2] * rr[0] - w[0] * rr[2], v[2] + w[0] * rr[1] - w[1] * rr[0]};
  };
  auto angular_momentum = [&](int i) {   // world frame, about the COM; inertial frame = body frame here.
    const auto* r = d->ximat + 9 * body[i]; const auto* I = m->body_inertia + 3 * body[i];
    const auto w = omega_world(i); double local[3], L[3];
    for (int a = 0; a < 3; ++a) local[a] = (r[a] * w[0] + r[3 + a] * w[1] + r[6 + a] * w[2]) * I[a];
    for (int a = 0; a < 3; ++a) L[a] = r[3 * a] * local[0] + r[3 * a + 1] * local[1] + r[3 * a + 2] * local[2];
    return std::array<double, 3>{L[0], L[1], L[2]};
  };
  auto kinetic = [&](int i) {
    const auto v = com_velocity(i); const auto* w = d->qvel + dadr[i] + 3; const auto* I = m->body_inertia + 3 * body[i];
    // qvel angular part is in the body frame, which is the inertial frame for these pieces.
    return .5 * m->body_mass[body[i]] * (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) + .5 * (I[0] * w[0] * w[0] + I[1] * w[1] * w[1] + I[2] * w[2] * w[2]);
  };
  auto energy = [&]() {
    double e = 0;
    for (int i = 0; i < n; ++i) e += kinetic(i) - m->body_mass[body[i]] * (m->opt.gravity[0] * com(i)[0] + m->opt.gravity[1] * com(i)[1] + m->opt.gravity[2] * com(i)[2]);
    return e;
  };
  std::vector<int> goal_body;
  for (int b = 0; b < m->nbody; ++b) { const char* nm = mj_id2name(m, mjOBJ_BODY, b); if (nm && std::string(nm).rfind("goal", 0) == 0) goal_body.push_back(b); }
  auto piece_of = [&](int b) { for (int i = 0; i < n; ++i) if (body[i] == b) return i; return -1; };
  auto robot = [&](int b) { const int chassis = mj_name2id(m, mjOBJ_BODY, "chassis"); for (; b > 0; b = m->body_parentid[b]) if (b == chassis) return true; return false; };
  // What each piece touched during the last step: floor/wall, goal, piece, robot.
  struct Touch { bool any{}, floor{}, goal{}, piece{}, robot{}; double penetration{}; };
  auto touches = [&]() {
    std::vector<Touch> t(n);
    for (int k = 0; k < d->ncon; ++k) {
      const auto& c = d->contact[k]; if (c.efc_address < 0) continue;
      const int b[2]{m->geom_bodyid[c.geom[0]], m->geom_bodyid[c.geom[1]]};
      for (int s = 0; s < 2; ++s) {
        const int i = piece_of(b[s]); if (i < 0) continue;
        const int o = b[1 - s]; auto& x = t[i]; x.any = true; x.penetration = std::max(x.penetration, -c.dist);
        if (o == 0) x.floor = true; else if (piece_of(o) >= 0) x.piece = true; else if (robot(o)) x.robot = true;
        else if (std::find(goal_body.begin(), goal_body.end(), o) != goal_body.end()) x.goal = true; else x.floor = true;
      }
    }
    return t;
  };
  auto welded = [&](int i) {
    for (int e = 0; e < m->neq; ++e) if (d->eq_active[e] && m->eq_type[e] == mjEQ_WELD && (m->eq_obj1id[e] == body[i] || m->eq_obj2id[e] == body[i])) return true;
    return false;
  };
  auto active_welds = [&]() { int c = 0; for (int e = 0; e < m->neq; ++e) if (d->eq_active[e] && m->eq_type[e] == mjEQ_WELD) {
    const int a = piece_of(m->eq_obj1id[e]), b = piece_of(m->eq_obj2id[e]); if (a >= 0 && b >= 0) ++c; } return c; };
  const int initial_welds = active_welds();

  double unexplained_force = 0, unexplained_torque = 0, max_penetration = 0, energy_ref = std::numeric_limits<double>::quiet_NaN(), energy_excess = 0;
  double sunk = 0; int steps_run = 0;
  std::vector<std::array<double, 3>> p_before(n), l_before(n);
  std::ostringstream trace;
  const bool tracing = opt.number("trace", 0) != 0;
  auto step = [&]() {
    for (int i = 0; i < n; ++i) { const auto v = com_velocity(i); for (int a = 0; a < 3; ++a) p_before[i][a] = m->body_mass[body[i]] * v[a]; l_before[i] = angular_momentum(i); }
    std::vector<char> asleep_before(n), welded_before(n);
    for (int i = 0; i < n; ++i) { asleep_before[i] = d->body_awake[body[i]] == mjS_ASLEEP; welded_before[i] = welded(i); }
    sim.step({}); ++steps_run;
    const auto t = touches();
    for (int i = 0; i < n; ++i) {
      max_penetration = std::max(max_penetration, t[i].penetration);
      if (goal_top > 0) {
        const auto c = com(i);
        if (std::hypot(c[0] - site[0], c[1] - site[1]) < .03 && items[i].type == "pin") sunk = std::max(sunk, goal_top - c[2]);
      }
      if (t[i].any || welded(i) || welded_before[i] || (asleep_before[i] && d->body_awake[body[i]] == mjS_ASLEEP)) continue;
      const auto v = com_velocity(i); const auto L = angular_momentum(i);
      double df = 0, dl = 0;
      for (int a = 0; a < 3; ++a) {
        const double expect = m->body_mass[body[i]] * m->opt.gravity[a] * dt;
        df += std::pow(m->body_mass[body[i]] * v[a] - p_before[i][a] - expect, 2); dl += std::pow(L[a] - l_before[i][a], 2);
      }
      unexplained_force = std::max(unexplained_force, std::sqrt(df) / dt); unexplained_torque = std::max(unexplained_torque, std::sqrt(dl) / dt);
    }
    if (std::isfinite(energy_ref)) energy_excess = std::max(energy_excess, energy() - energy_ref);
    if (opt.number("trace", 0) == 2 && steps_run < 200) trace << (trace.tellp() > 0 ? "," : "") << d->tree_asleep[m->body_treeid[body[0]]];
    if (tracing && opt.number("trace", 0) == 1 && steps_run % 10 == 0) {
      trace << (trace.tellp() > 0 ? "," : "") << "[" << number(d->time);
      for (int i = 0; i < n; ++i) { const auto c = com(i); trace << "," << number(c[0]) << "," << number(c[1]) << "," << number(c[2]) << "," << number(tilt(i)); }
      trace << "]";
    }
  };
  auto run = [&](double seconds, auto&& each) { const int count = static_cast<int>(std::lround(seconds / dt)); for (int k = 0; k < count; ++k) { step(); if (each()) return true; } return false; };
  auto settled = [&]() { for (int i = 0; i < n; ++i) if (d->body_awake[body[i]] != mjS_ASLEEP && kinetic(i) > 2e-7) return false; return true; };
  // Run until every piece has stayed settled for 0.3 s (or is asleep); returns the time taken.
  auto settle = [&](double limit) {
    const double start = d->time; double quiet = 0;
    run(limit, [&] { quiet = settled() ? quiet + dt : 0; return quiet >= .3; });
    return d->time - start;
  };
  // Horizontal impulse J = mass * dv along `dir` at a world point: a velocity jump
  // equivalent to a short strike there (floor friction during the strike ignored).
  auto strike = [&](int i, double dv, double dir, const std::array<double, 3>& point) {
    const double mass = m->body_mass[body[i]], J[3]{mass * dv * std::cos(dir), mass * dv * std::sin(dir), 0};
    const auto c = com(i); const double r[3]{point[0] - c[0], point[1] - c[1], point[2] - c[2]};
    const double tq[3]{r[1] * J[2] - r[2] * J[1], r[2] * J[0] - r[0] * J[2], r[0] * J[1] - r[1] * J[0]};
    const auto* R = d->ximat + 9 * body[i]; const auto* I = m->body_inertia + 3 * body[i];
    double local[3]; for (int a = 0; a < 3; ++a) local[a] = (R[a] * tq[0] + R[3 + a] * tq[1] + R[6 + a] * tq[2]) / I[a];
    auto* v = d->qvel + dadr[i];
    // qvel: world linear velocity of the body origin, body-frame angular velocity.
    for (int a = 0; a < 3; ++a) { v[a] += J[a] / mass; v[3 + a] += local[a]; }
    const double o[3]{d->xpos[3 * body[i]] - c[0], d->xpos[3 * body[i] + 1] - c[1], d->xpos[3 * body[i] + 2] - c[2]};
    // Keep the COM velocity at J/m: the origin moves by w x (origin - com) as well.
    const double wl[3]{R[0] * local[0] + R[1] * local[1] + R[2] * local[2], R[3] * local[0] + R[4] * local[1] + R[5] * local[2], R[6] * local[0] + R[7] * local[1] + R[8] * local[2]};
    v[0] += wl[1] * o[2] - wl[2] * o[1]; v[1] += wl[2] * o[0] - wl[0] * o[2]; v[2] += wl[0] * o[1] - wl[1] * o[0];
    mj_forward(m, d);
  };
  auto mark_energy = [&] { energy_ref = energy(); };

  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << "{\"format\":\"vexsim-piece-trial/1\",\"test\":\"" << test << "\",\"profile\":\"" << config.name << "\",\"options\":\"" << option_list
      << "\",\"lean_sleep_guard\":" << (guard ? "true" : "false") << ",\"pieces\":[";
  for (int i = 0; i < n; ++i) out << (i ? "," : "") << "\"" << items[i].type << "\"";
  out << "],\"mass_kg\":{\"pin\":" << number(pin_type->mass_kg) << ",\"cup\":" << number(cup_type->mass_kg) << "},\"friction\":{\"slide\":"
      << number(pin_type->friction) << ",\"pin_rolling_m\":" << number(pin_type->rolling_friction) << ",\"pin_tip_rolling_m\":" << number(pin_type->tip_rolling_friction)
      << ",\"cup_rolling_m\":" << number(cup_type->rolling_friction) << ",\"torsional_m\":" << number(pin_type->torsional_friction) << "}"
      << ",\"balance_deg\":{\"pin\":" << number(balance_deg("pin", pin_type->com_fraction)) << ",\"cup\":" << number(balance_deg("cup", cup_type->com_fraction)) << "}"
      << ",\"initial_welds\":" << initial_welds;
  sim.set_energy_ledger(true);
  const double assist_start = sim.energy_ledger().field_assist_positive_j;
  auto assist = [&] { return sim.energy_ledger().field_assist_positive_j - assist_start; };
  const std::array<double, 3> start0 = n ? com(0) : std::array<double, 3>{};

  if (test == "stand") {
    // Released from rest (upright, flipped, or leaning on its rim edge); does it
    // stay, recover or fall, and where does it come to rest?
    mark_energy();
    const double t_settle = settle(std::max(3., duration));
    out << ",\"start_tilt_deg\":" << number(tilt0) << ",\"settle_s\":" << number(t_settle) << ",\"final_tilt_deg\":" << number(tilt(0))
        << ",\"fell\":" << (tilt(0) > 45 ? "true" : "false") << ",\"travel_m\":" << number(std::hypot(com(0)[0] - start0[0], com(0)[1] - start0[1]))
        << ",\"asleep\":" << (d->body_awake[body[0]] == mjS_ASLEEP ? "true" : "false");
  } else if (test == "tilt") {
    // Tilt board: gravity rotated toward heading at rate_deg_s, the equivalent of
    // slowly raising one edge of a rigid board. Reports the board angle at which the
    // piece first tips (axis more than 5 deg off the board normal), slides (5 mm
    // with under 3 deg of rotation) or rolls (5 mm with over 10 deg of rotation).
    const double rate = opt.number("rate_deg_s", 1), max_deg = opt.number("max_deg", 50);
    if (rate <= 0 || rate > 20 || max_deg <= 0 || max_deg > 80) throw std::runtime_error("rate_deg_s 0..20 and max_deg 0..80");
    settle(settle_s);
    // The contact end: the lower end of a standing piece's axis, or the COM of a lying one.
    auto base = [&] {
      const auto c = com(0); const auto z = zaxis(0); const double h = half_height(items[0].type), s = z[2] >= 0 ? -1 : 1;
      return pose == "side" ? c : std::array<double, 3>{c[0] + s * h * z[0], c[1] + s * h * z[1], c[2] + s * h * z[2]};
    };
    const auto b0 = base(); double q0[4]; mju_copy(q0, d->qpos + qadr[0] + 3, 4);
    const double t0 = d->time; double tip = NAN, slide = NAN, roll = NAN, angle = 0, start_tilt = tilt(0);
    while (angle < max_deg) {
      angle = std::min(max_deg, rate * (d->time - t0));
      m->opt.gravity[0] = g * std::sin(rad(angle)) * std::cos(heading); m->opt.gravity[1] = g * std::sin(rad(angle)) * std::sin(heading);
      m->opt.gravity[2] = -g * std::cos(rad(angle));
      step();
      const auto b = base(); const double moved = std::hypot(b[0] - b0[0], b[1] - b0[1]);
      double qi[4], dq[4]; mju_negQuat(qi, q0); mju_mulQuat(dq, d->qpos + qadr[0] + 3, qi);
      const double turned = deg(2 * std::acos(std::clamp(std::abs(dq[0]), 0., 1.)));
      if (std::isnan(tip) && pose != "side" && std::abs(tilt(0) - start_tilt) > 5) tip = angle;
      if (std::isnan(slide) && moved > .005 && turned < 5) slide = angle;
      if (std::isnan(roll) && moved > .005 && turned > 10 && pose == "side") roll = angle;
      if (moved > .05 || (pose != "side" && tilt(0) > 45)) break;
    }
    // hold_s: keep the board at max_deg and measure creep of the contact end.
    const double hold = opt.number("hold_s", 0);
    double creep = NAN;
    if (hold > 0 && angle >= max_deg) {
      const auto h0 = base(); run(hold, [&] { return false; });
      creep = std::hypot(base()[0] - h0[0], base()[1] - h0[1]) / hold;
    }
    out << ",\"creep_m_s\":" << number(creep) << ",\"board_deg\":" << number(angle);
    out << ",\"rate_deg_s\":" << number(rate) << ",\"tip_deg\":" << number(tip) << ",\"slide_deg\":" << number(slide) << ",\"roll_deg\":" << number(roll)
        << ",\"slide_friction_angle_deg\":" << number(deg(std::atan(pin_type->friction)));
  } else if (test == "knock" || test == "roll" || test == "spin") {
    settle(settle_s);
    const int target = n - 1;  // a pair is struck on its Pin, the top member
    const auto c0 = com(target);
    double h = opt.number("height_m", test == "knock" ? (items[target].type == "pin" ? .165 : .1645) : 0);
    if (test == "knock") {
      // Height above the base of the bottom member (the board/floor contact).
      const double base = items[0].centre[2] - (pose == "side" ? .0401 : half_height(items[0].type));
      strike(target, speed, heading, {c0[0], c0[1], base + h});
    } else if (test == "roll") {
      // Roll across the floor perpendicular to the lying axis without slipping.
      if (pose != "side") throw std::runtime_error("roll needs pose=side");
      auto* v = d->qvel + dadr[target];
      v[0] = speed * std::cos(heading); v[1] = speed * std::sin(heading);
      // Rolling without slip: w = (z x u) v / r for the rim (Cup) or flange (Pin) radius.
      const double r = items[target].type == "pin" ? .04015 : .0401;
      const double ww[3]{-std::sin(heading) * speed / r, std::cos(heading) * speed / r, 0};
      const auto* R = d->ximat + 9 * body[target];
      for (int a = 0; a < 3; ++a) v[3 + a] = R[a] * ww[0] + R[3 + a] * ww[1] + R[6 + a] * ww[2];
      mj_forward(m, d);
    } else {
      const double rate = opt.number("spin", 6);
      if (std::abs(rate) > 100) throw std::runtime_error("spin rate within +-100 rad/s");
      const auto* R = d->ximat + 9 * body[target]; auto* v = d->qvel + dadr[target];
      for (int a = 0; a < 3; ++a) v[3 + a] = R[6 + a] * rate;  // world z spin in body axes
      mj_forward(m, d);
    }
    mark_energy();
    const double ke0 = kinetic(target);
    double max_tilt = tilt(target), path = 0, turned = 0, stop_t = NAN, half_t = NAN; auto last = com(target);
    std::vector<double> speeds;
    const double v0 = std::hypot(com_velocity(target)[0], com_velocity(target)[1]);
    const double w0 = std::abs(omega_world(target)[2]);
    const double t0 = d->time;
    run(std::max(test == "knock" ? 2.5 : 6., duration), [&] {
      max_tilt = std::max(max_tilt, tilt(target)); const auto c = com(target);
      path += std::hypot(c[0] - last[0], c[1] - last[1]); last = c; turned += omega_world(target)[2] * dt;
      const auto v = com_velocity(target); const double sp = std::hypot(v[0], v[1]);
      const double measure = test == "spin" ? std::abs(omega_world(target)[2]) : sp;
      const double initial = test == "spin" ? w0 : v0;
      if (std::isnan(half_t) && measure < initial / 2) half_t = d->time - t0;
      if (static_cast<int>(std::lround((d->time - t0) / dt)) % 50 == 0) speeds.push_back(measure);
      if (std::isnan(stop_t) && measure < (test == "spin" ? .05 : .005) && kinetic(target) < 1e-5) stop_t = d->time - t0;
      return !std::isnan(stop_t) && d->time - t0 > 1.0 && settled();
    });
    const double fall_tilt = tilt(target); const auto c1 = com(target);
    out << ",\"struck\":\"" << items[target].type << "\",\"speed_m_s\":" << number(speed) << ",\"height_m\":" << number(h)
        << ",\"impulse_n_s\":" << number(m->body_mass[body[target]] * speed) << ",\"kinetic_after_j\":" << number(ke0)
        << ",\"max_tilt_deg\":" << number(max_tilt) << ",\"final_tilt_deg\":" << number(fall_tilt)
        << ",\"toppled\":" << (fall_tilt > 45 ? "true" : "false") << ",\"travel_m\":" << number(std::hypot(c1[0] - c0[0], c1[1] - c0[1]))
        << ",\"path_m\":" << number(path) << ",\"stop_s\":" << number(stop_t) << ",\"half_speed_s\":" << number(half_t)
        << ",\"turned_deg\":" << number(deg(turned)) << ",\"speed_every_0_1s\":[";
    for (size_t k = 0; k < speeds.size() && k < 60; ++k) out << (k ? "," : "") << number(speeds[k]);
    out << "]";
    if (test == "knock" && n > 1) {
      int toppled = 0; for (int i = 0; i < n; ++i) toppled += tilt(i) > 45;
      out << ",\"members_toppled\":" << toppled << ",\"welds_after\":" << active_welds();
    }
    if (test == "knock" && second != 0) {
      // Strike the now-settled piece again at its centre height: a fallen piece rolls.
      settle(3);
      const auto c2 = com(target);
      strike(target, second, heading, c2);
      mark_energy();
      double path2 = 0; auto prev = c2;
      run(4, [&] { const auto c = com(target); path2 += std::hypot(c[0] - prev[0], c[1] - prev[1]); prev = c; return false; });
      out << ",\"second_speed_m_s\":" << number(second) << ",\"second_tilt_before_deg\":" << number(fall_tilt)
          << ",\"second_travel_m\":" << number(std::hypot(com(target)[0] - c2[0], com(target)[1] - c2[1])) << ",\"second_path_m\":" << number(path2);
    }
  } else if (test == "drop" || test == "release") {
    // Released from rest with its lowest point height_m above the floor (drop) or
    // above its seat on a Goal (release, with a lateral offset and tilt).
    const double h = opt.number("height_m", test == "drop" ? .25 : .03), off = opt.number("offset_m", 0);
    if (h < 0 || h > 1.5 || std::abs(off) > .2) throw std::runtime_error("height_m 0..1.5 and offset_m within +-0.2");
    for (int i = 0; i < n; ++i) {
      // offset_m places the base (the lower end's centre), not the centre of mass: a
      // piece leaning toward `heading` has its centre of mass further along.
      auto c = items[i].centre;
      const double lean = test == "release" && pose != "side" ? half_height(items[0].type) * std::sin(rad(tilt0)) : 0;
      c[0] += (off + lean) * std::cos(heading); c[1] += (off + lean) * std::sin(heading);
      c[2] += h;
      if (pose == "side" && n == 1) set_pose(i, c, 90, deg(heading), tilt0, heading);
      else set_pose(i, c, pose == "flip" ? 180 : 0, 0, tilt0, heading);
    }
    mj_forward(m, d);
    mark_energy();
    const int lowest = 0; double impact_v = NAN, rebound_v = 0, rebound_rise = 0, contact_z = NAN, first_t = NAN; int bounces = 0;
    bool in_contact = false; double airborne = 0;
    const double t0 = d->time;
    run(std::max(3., duration), [&] {
      const auto t = touches(); const auto v = com_velocity(lowest); const auto c = com(lowest);
      if (t[lowest].any && std::isnan(first_t)) { first_t = d->time - t0; impact_v = -v[2]; contact_z = c[2]; }
      if (!std::isnan(first_t) && d->time - t0 - first_t < .06) rebound_v = std::max(rebound_v, v[2]);
      if (!std::isnan(first_t)) rebound_rise = std::max(rebound_rise, c[2] - contact_z);
      if (t[lowest].any) { if (!in_contact && airborne > .004) ++bounces; in_contact = true; airborne = 0; }
      else { if (in_contact) airborne = 0; in_contact = false; airborne += dt; }
      return false;
    });
    const double rest_t = settle(5);
    const auto c = com(n - 1); const auto cb = com(0);
    std::string outcome = "rest";
    if (test == "release") {
      const double radial = std::hypot(cb[0] - site[0], cb[1] - site[1]);
      const double seat = goal_top + (items[0].type == "pin" ? 0 : .08225);
      bool upright = true; for (int i = 0; i < n; ++i) upright = upright && tilt(i) < 10;
      outcome = upright && radial < .015 && std::abs(cb[2] - seat) < .01 ? "seated" : upright && cb[2] > goal_top ? "perched"
              : cb[2] > goal_top - .02 && radial < .1 ? "toppled_on_goal" : "off_goal";
    }
    out << ",\"height_m\":" << number(h) << ",\"offset_m\":" << number(off) << ",\"tilt_deg\":" << number(tilt0)
        << ",\"impact_speed_m_s\":" << number(impact_v) << ",\"rebound_speed_m_s\":" << number(rebound_v)
        << ",\"restitution\":" << number(impact_v > 0 ? rebound_v / impact_v : NAN) << ",\"rebound_rise_m\":" << number(rebound_rise)
        << ",\"bounces\":" << bounces << ",\"rest_after_s\":" << number(rest_t) << ",\"final_tilt_deg\":" << number(tilt(n - 1))
        << ",\"final_up\":" << (zaxis(n - 1)[2] > .9 ? "\"up\"" : zaxis(n - 1)[2] < -.9 ? "\"flipped\"" : tilt(n - 1) > 60 ? "\"side\"" : "\"leaning\"")
        << ",\"outcome\":\"" << outcome << "\",\"rest_com_z_m\":" << number(c[2]) << ",\"welds_after\":" << active_welds();
    if (test == "release") out << ",\"radial_m\":" << number(std::hypot(cb[0] - site[0], cb[1] - site[1])) << ",\"goal_top_m\":" << number(goal_top);
  } else if (test == "nest" || test == "stack") {
    // Members lowered from a small gap onto each other (or a Goal) settle under
    // contact; report each seat, then optionally pull or knock.
    mark_energy();
    const double t_settle = settle(std::max(3., duration));
    out << ",\"settle_s\":" << number(t_settle) << ",\"members\":[";
    double top = 0;
    for (int i = 0; i < n; ++i) {
      const auto c = com(i);
      const double seat = i ? c[2] - com(i - 1)[2] : c[2] - (goal_top > 0 ? goal_top : 0);
      const double radial = i ? std::hypot(c[0] - com(i - 1)[0], c[1] - com(i - 1)[1]) : std::hypot(c[0] - site[0], c[1] - site[1]);
      top = std::max(top, c[2] + half_height(items[i].type));
      out << (i ? "," : "") << "{\"type\":\"" << items[i].type << "\",\"com_z_m\":" << number(c[2]) << ",\"seat_above_lower_m\":" << number(seat)
          << ",\"radial_m\":" << number(radial) << ",\"tilt_deg\":" << number(tilt(i)) << ",\"welded\":" << (welded(i) ? "true" : "false") << "}";
    }
    out << "],\"top_m\":" << number(top) << ",\"welds\":" << active_welds();
    // Gap between a welded Pin and its Cup: how far the weld holds it off its contact seat.
    if (n >= 2) {
      double gap = std::numeric_limits<double>::infinity();
      for (int a = 0; a < m->ngeom; ++a) if (m->geom_bodyid[a] == body[n - 1] && m->geom_contype[a])
        for (int b = 0; b < m->ngeom; ++b) if (m->geom_bodyid[b] == body[n - 2] && m->geom_contype[b])
          gap = std::min(gap, mj_geomDistance(m, d, a, b, .02, nullptr));
      out << ",\"top_pair_contact_gap_m\":" << number(gap);
    }
    const std::string pull = opt.text("pull", "");
    if (!pull.empty()) {
      // up: draw the top member straight up at 0.35 m/s (as a claw lifting a Pin);
      // knock: strike member `level` at its centre height; slide: strike the base member.
      const int top_i = n - 1; const auto lower0 = com(std::max(0, n - 2)); const int welds_before = active_welds();
      double broke_at = NAN; const double t0 = d->time;
      if (pull == "up") {
        run(1.2, [&] { d->qvel[dadr[top_i] + 2] = .35; d->qvel[dadr[top_i]] = d->qvel[dadr[top_i] + 1] = 0;
          if (std::isnan(broke_at) && active_welds() < welds_before) broke_at = d->time - t0; return false; });
      } else if (pull == "knock" || pull == "slide") {
        const int level = pull == "slide" ? 0 : static_cast<int>(opt.number("level", n - 1));
        if (level < 0 || level >= n) throw std::runtime_error("level must name a stack member, 0 = bottom");
        strike(level, speed, heading, com(level)); mark_energy();
        run(3, [&] { if (std::isnan(broke_at) && active_welds() < welds_before) broke_at = d->time - t0; return false; });
        settle(3);
      } else throw std::runtime_error("pull must be up, knock or slide");
      int toppled = 0; for (int i = 0; i < n; ++i) toppled += tilt(i) > 45;
      out << ",\"pull\":\"" << pull << "\",\"speed_m_s\":" << number(speed) << ",\"weld_broke_s\":" << number(broke_at) << ",\"welds_after\":" << active_welds()
          << ",\"members_toppled\":" << toppled << ",\"lower_member_rise_m\":" << number(com(std::max(0, n - 2))[2] - lower0[2])
          << ",\"top_rise_m\":" << number(com(top_i)[2] - lower0[2]);
      out << ",\"final\":[";
      for (int i = 0; i < n; ++i) out << (i ? "," : "") << "{\"tilt_deg\":" << number(tilt(i)) << ",\"com_z_m\":" << number(com(i)[2]) << "}";
      out << "]";
    }
  } else if (test == "cluster") {
    // Settle the five, then strike one Pin (which: 1 = -X ... 4 = +Y) toward the Cup,
    // then strike the Cup: after the knockdown every member must move on its own.
    const double t_settle = settle(settle_s + 1);
    std::vector<std::array<double, 3>> before(n); for (int i = 0; i < n; ++i) before[i] = com(i);
    double rest_drift = 0; for (int i = 0; i < n; ++i) rest_drift = std::max(rest_drift, std::hypot(before[i][0] - items[i].centre[0], before[i][1] - items[i].centre[1]));
    const int which = static_cast<int>(opt.number("which", 1));
    if (which < 1 || which > 4) throw std::runtime_error("which names Pin 1..4");
    const double toward = std::atan2(site[1] - com(which)[1], site[0] - com(which)[0]);
    strike(which, speed == 0 ? 1.5 : speed, toward, com(which)); mark_energy();
    run(2.5, [&] { return false; }); settle(3);
    std::vector<double> travel(n); for (int i = 0; i < n; ++i) travel[i] = std::hypot(com(i)[0] - before[i][0], com(i)[1] - before[i][1]);
    // Second strike on the Cup alone.
    std::vector<std::array<double, 3>> mid(n); for (int i = 0; i < n; ++i) mid[i] = com(i);
    const double second_speed = second == 0 ? 1.0 : second;
    strike(0, second_speed, toward + pi / 2, com(0)); mark_energy();
    run(2.5, [&] { return false; }); settle(3);
    out << ",\"settle_s\":" << number(t_settle) << ",\"rest_drift_m\":" << number(rest_drift) << ",\"struck_pin\":" << which
        << ",\"speed_m_s\":" << number(speed == 0 ? 1.5 : speed) << ",\"travel_m\":[";
    for (int i = 0; i < n; ++i) out << (i ? "," : "") << number(travel[i]);
    out << "],\"cup_tilt_deg\":" << number(tilt(0)) << ",\"second_speed_m_s\":" << number(second_speed) << ",\"second_travel_m\":[";
    for (int i = 0; i < n; ++i) out << (i ? "," : "") << number(std::hypot(com(i)[0] - mid[i][0], com(i)[1] - mid[i][1]));
    out << "],\"welds\":" << active_welds();
  }

  // ---- Checks common to every test.
  const auto t = touches(); std::string hang = "none"; double worst_lean = 0;
  for (int i = 0; i < n; ++i) {
    const double balance = balance_deg(items[i].type, items[i].type == "pin" ? pin_type->com_fraction : cup_type->com_fraction);
    const double lean = tilt(i);
    // Resting on the floor alone, a piece is upright, on its side (a Pin's double
    // cone lies about 15 deg off flat, a Cup's rims put it at 0) or falling.
    if (settled() && t[i].floor && !t[i].piece && !t[i].goal && !t[i].robot && lean > balance + 1 && lean < 70) {
      if (lean > worst_lean) { worst_lean = lean; hang = items[i].type + std::to_string(i); }
    }
  }
  out << ",\"checks\":{\"unexplained_force_n\":" << number(unexplained_force) << ",\"unexplained_torque_nm\":" << number(unexplained_torque)
      << ",\"energy_excess_j\":" << number(energy_excess) << ",\"field_assist_positive_work_j\":" << number(assist())
      << ",\"max_penetration_m\":" << number(max_penetration) << ",\"sunk_below_goal_seat_m\":" << number(goal_top > 0 ? sunk : NAN)
      << ",\"implausible_lean\":\"" << hang << "\",\"implausible_lean_deg\":" << number(worst_lean)
      << ",\"all_asleep\":" << (std::all_of(body.begin(), body.end(), [&](int b) { return d->body_awake[b] == mjS_ASLEEP; }) ? "true" : "false")
      << ",\"steps\":" << steps_run << "}";
  if (tracing) out << ",\"trace\":[" << trace.str() << "]";
  out << "}";
  return out.str();
}
