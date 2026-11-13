#include "vexsim/simulation.hpp"
#include "vexsim/match_clock.hpp"
#include "vexsim/autonomous.hpp"
#include "vexsim/external_auton.hpp"
#include "vexsim/driver.hpp"
#include "vexsim/v5_input.hpp"
#include <chrono>
#include <iomanip>
#include <cmath>
#include <fstream>
#include <map>
#include <set>
#include <iostream>
#include <stdexcept>
#include <vector>
#include <algorithm>
#include <array>
#include <sstream>
namespace {
// A scripted V5 Controller for driver-plugin runs. One line per segment:
//   UNTIL_S [left_x=N] [left_y=N] [right_x=N] [right_y=N] [buttons=r1,l2,...] [connected=0|1]
// Each segment holds its controller state until UNTIL_S (simulated seconds);
// unspecified fields are neutral and connected defaults to 1. # starts a comment.
// drive-trace scripts may also set left=PCT right=PCT (direct drive-side voltage,
// -100..100, bypassing the stick curve as a test program's move_voltage does),
// stop=coast|brake for those direct segments, and label=NAME for the trace.
struct ControllerSegment {
  double until_s{}; vexsim_controller_input input{}; std::string text, label;
  bool direct{}; double left{}, right{}; vexsim::Command::Stop stop{vexsim::Command::Stop::Default};
};
std::vector<ControllerSegment> load_controller_script(const std::string& path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("cannot read controller script " + path);
  static const std::array<const char*, VEXSIM_CONTROLLER_BUTTONS> names{
    "l1","l2","r1","r2","y","b","x","a","up","down","left","right"};
  static const std::array<const char*, 4> axes{"left_x","left_y","right_x","right_y"};
  std::vector<ControllerSegment> script;
  int number = 0;
  for (std::string line; std::getline(file, line);) {
    ++number;
    line = line.substr(0, line.find('#'));
    std::istringstream words(line);
    ControllerSegment segment;
    if (!(words >> segment.until_s)) continue;
    const std::string where = path + ":" + std::to_string(number) + ": ";
    if (!std::isfinite(segment.until_s) || segment.until_s <= (script.empty() ? 0 : script.back().until_s) || segment.until_s > 60)
      throw std::runtime_error(where + "times must increase and stay within 60 s");
    segment.input.connected = 1;
    for (std::string word; words >> word;) {
      const auto equals = word.find('=');
      if (equals == std::string::npos) throw std::runtime_error(where + "expected field=value, got " + word);
      const std::string key = word.substr(0, equals), value = word.substr(equals + 1);
      segment.text += (segment.text.empty() ? "" : " ") + word;
      if (key == "connected") segment.input.connected = value == "1" || value == "true";
      else if (key == "label") segment.label = value;
      else if (key == "left" || key == "right") {
        const double percent = std::stod(value);
        if (!std::isfinite(percent) || std::abs(percent) > 100) throw std::runtime_error(where + key + " must be in -100..100");
        segment.direct = true;
        (key == "left" ? segment.left : segment.right) = percent / 100;
      } else if (key == "stop") {
        if (value == "coast") segment.stop = vexsim::Command::Stop::Coast;
        else if (value == "brake") segment.stop = vexsim::Command::Stop::Brake;
        else throw std::runtime_error(where + "stop must be coast or brake");
      }
      else if (key == "buttons") {
        std::istringstream list(value);
        for (std::string button; std::getline(list, button, ',');) {
          const auto found = std::find(names.begin(), names.end(), button);
          if (found == names.end()) throw std::runtime_error(where + "unknown button " + button);
          segment.input.buttons |= 1u << (found - names.begin());
        }
      } else {
        const auto found = std::find(axes.begin(), axes.end(), key);
        if (found == axes.end()) throw std::runtime_error(where + "unknown field " + key);
        const int count = std::stoi(value);
        if (count < -127 || count > 127) throw std::runtime_error(where + key + " must be in -127..127");
        segment.input.analog[found - axes.begin()] = count;
      }
    }
    if (segment.stop != vexsim::Command::Stop::Default && !segment.direct)
      throw std::runtime_error(where + "stop= needs direct left=/right= drive (use left=0 right=0 for a stop)");
    if (segment.text.empty()) segment.text = "neutral";
    script.push_back(segment);
  }
  if (script.empty()) throw std::runtime_error(path + " has no controller segments");
  return script;
}
void require_sticks_only(const std::vector<ControllerSegment>& script) {
  for (const auto& segment : script) if (segment.direct)
    throw std::runtime_error("left=/right= direct drive is only for drive-trace; this mode reads sticks");
}
// Modeled current, the same law as the PROS facade's get_current_draw: the
// linear motor's load fraction of its 2.5 A stall current, zero when coasting
// with open windings. It is a model output, never a measurement.
double modeled_current_a(const vexsim::Config& c, double voltage_v, double motor_rpm, bool coasting) {
  if (coasting && std::abs(voltage_v) < 1e-12) return 0;
  return 2.5 * std::min(1.0, std::abs(voltage_v / c.supply_voltage_v - motor_rpm / (c.free_speed_rpm * c.drive_response.free_speed_scale)));
}
}

// ---- Step 4 contact tests (tools/contact-eval.py) ------------------------------------
// Each reproduces one bench test a team can do with a spring scale, a tape measure and
// the robot, and prints one JSON line. The field's game objects are removed; the tile
// floor and perimeter remain. Pulls are velocity-controlled, as a steady hand pull is.
std::string run_contact_test(vexsim::Config config, const std::string& test, const std::string& options) {
  std::map<std::string, double> opt{{"speed", .05}, {"height", -1}, {"v0", .5}, {"effort", 1}, {"seconds", 3}, {"trace", 0}};
  std::stringstream list(options);
  for (std::string item; std::getline(list, item, ',');) {
    if (item.empty()) continue;
    const auto eq = item.find('=');
    if (eq == std::string::npos || !opt.count(item.substr(0, eq)))
      throw std::runtime_error("contact-test option must be one of speed, height, v0, effort, seconds, trace as key=value: " + item);
    opt[item.substr(0, eq)] = std::stod(item.substr(eq + 1));
  }
  static const std::set<std::string> tests{"pull_locked_forward", "pull_free_forward", "pull_locked_lateral",
                                           "pull_free_lateral", "lateral_glide", "forward_glide", "wall_push", "wall_slide", "wall_bump"};
  if (!tests.count(test)) throw std::runtime_error("unknown contact test: " + test);
  config.has_field = false; config.field = {}; config.keep_upright = false;
  vexsim::Simulation sim(config);
  const double dt = config.timestep_s, weight = config.mass_kg * config.gravity_m_s2;
  const bool bump = test == "wall_bump";
  double contact_y = 0;
  const bool wall = test == "wall_push" || test == "wall_slide";
  const bool glide = test == "lateral_glide" || test == "forward_glide";
  if (wall) {
    // Closest legal placement facing the +Y wall, then 2 cm back.
    double lo = 0, hi = config.field_side_m / 2;
    for (int i = 0; i < 30; ++i) {
      const double mid = (lo + hi) / 2;
      try { sim.place_robot(0, mid, 0); lo = mid; } catch (const std::exception&) { hi = mid; }
    }
    sim.place_robot(0, lo - .02, 0);
  } else if (bump) {
    // Coasting robot rolled at the +Y wall and let go 3 cm short: ordinary low-speed contact.
    double lo = 0, hi = config.field_side_m / 2;
    for (int i = 0; i < 30; ++i) {
      const double mid = (lo + hi) / 2;
      try { sim.place_robot(0, mid, 0); lo = mid; } catch (const std::exception&) { hi = mid; }
    }
    contact_y = lo;
    sim.place_robot(0, lo - .35, 0);
  } else sim.place_robot(0, 0, 0);
  const size_t n = config.wheels.size();
  vexsim::Command idle; idle.wheel_effort.assign(n, 0.0);
  idle.wheel_stop.assign(n, vexsim::Command::Stop::Coast);
  const bool locked = test.find("locked") != std::string::npos;
  sim.set_wheel_lock(locked);
  for (int i = 0; i < static_cast<int>(.5 / dt); ++i) sim.step(idle);
  const auto rest = sim.state();
  const double z0 = rest.z_m;
  const double height = opt["height"] >= 0 ? opt["height"] : z0;  // pull height above the floor
  // Robot axes: the chassis drives along its +Y; +X is its right.
  const auto axes = [&](const vexsim::State& s, bool lateral) {
    const double c = std::cos(s.heading_rad), d = std::sin(s.heading_rad);
    return lateral ? std::array<double, 2>{c, d} : std::array<double, 2>{-d, c};
  };
  const bool lateral = test.find("lateral") != std::string::npos || test == "wall_slide";
  vexsim::Command drive = idle;
  if (wall) {
    drive.wheel_effort = vexsim::mix_drive(config, {opt["effort"], 0, 0});
    drive.wheel_stop.clear();
  }
  const double mass = config.mass_kg, kp = 40 * mass, ki = 600 * mass;
  double integral = 0, force = 0, sum_force = 0, sum_speed = 0, sum_wall = 0, sum_slip = 0, peak_z = 0, peak_tilt = 0;
  double peak_ke_late = 0, ke_mid = -1, peak_speed_late = 0, released_at = -1, release_speed = 0, glided = 0;
  int samples = 0;
  const double total = glide ? 12.0 : bump ? 3.0 : opt["seconds"];
  double impact_speed = 0, rebound_speed = 0, ke_before = 0, ke_after_max = 0;
  bool touched = false;
  const int steps = static_cast<int>(std::llround(total / dt));
  const double inertia_z = sim.model()->body_inertia[3 * mj_name2id(sim.model(), mjOBJ_BODY, "chassis") + 2];
  std::array<double, 2> start_xy{rest.x_m, rest.y_m}, release_xy{};
  std::set<std::string> touching;
  for (int i = 0; i < steps; ++i) {
    const auto s = sim.state();
    const double t = i * dt;
    const auto dir = axes(s, lateral);
    const double v = s.vx_m_s * dir[0] + s.vy_m_s * dir[1];
    const bool pulling = test.rfind("pull_", 0) == 0 || test == "wall_slide" || ((glide || bump) && released_at < 0);
    if (pulling) {
      const double target = glide || bump ? opt["v0"] : opt["speed"];
      integral += (target - v) * dt;
      force = std::clamp(kp * (target - v) + ki * integral, -3 * weight, 3 * weight);
      sim.set_external_force({force * dir[0], force * dir[1], 0}, {0, 0, height - z0});
      if ((glide && t > .3 && (v >= .97 * opt["v0"] || t > 2.5)) || (bump && s.y_m >= contact_y - .03)) {
        released_at = t; release_speed = v; release_xy = {s.x_m, s.y_m}; sim.clear_external_force();
      }
    } else sim.clear_external_force();
    sim.step(wall ? drive : idle);
    const auto after = sim.state();
    {  // Which robot geoms touch the perimeter during the run: tells a bumper from a wheel or a mechanism.
      const auto* m = sim.model(); const auto* d = sim.data();
      for (int k = 0; k < d->ncon; ++k) {
        const int a = d->contact[k].geom[0], b = d->contact[k].geom[1];
        for (const auto& [wall_geom, other] : {std::pair{a, b}, std::pair{b, a}}) {
          const char* name = mj_id2name(m, mjOBJ_GEOM, wall_geom);
          if (name && std::string(name).rfind("wall", 0) == 0 && m->body_rootid[m->geom_bodyid[other]] != 0) {
            const char* o = mj_id2name(m, mjOBJ_GEOM, other);
            touching.insert(std::string(o ? o : "geom") + "@" + mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[other]));
          }
        }
      }
    }
    if (opt["trace"] > 0 && i % static_cast<int>(opt["trace"]) == 0)
      std::cerr << t << ' ' << after.x_m << ' ' << after.y_m << ' ' << after.z_m - z0 << ' ' << after.vx_m_s << ' '
                << after.vy_m_s << ' ' << after.yaw_rate_rad_s << ' ' << after.wall_force_n << ' ' << after.tilt_deg << '\n';
    peak_z = std::max(peak_z, after.z_m - z0);
    peak_tilt = std::max(peak_tilt, after.tilt_deg);
    const double ke = .5 * mass * (after.vx_m_s * after.vx_m_s + after.vy_m_s * after.vy_m_s)
                    + .5 * inertia_z * after.yaw_rate_rad_s * after.yaw_rate_rad_s;
    if (t >= total / 2 && ke_mid < 0) ke_mid = ke;
    if (t >= total / 2) {
      peak_ke_late = std::max(peak_ke_late, ke);
      peak_speed_late = std::max(peak_speed_late, std::hypot(after.vx_m_s, after.vy_m_s));
    }
    if (bump && released_at >= 0) {
      // Speed toward the wall just before first contact, and the fastest retreat after it.
      const double toward = after.vy_m_s;
      if (!touched && after.wall_force_n > 0) { touched = true; impact_speed = std::max(impact_speed, toward); ke_before = ke; }
      if (!touched) { impact_speed = toward; ke_before = ke; }
      if (touched) { rebound_speed = std::max(rebound_speed, -toward); ke_after_max = std::max(ke_after_max, after.wall_force_n > 0 ? 0.0 : ke); }
    }
    if (t >= total / 2 && !glide && !bump) {
      ++samples; sum_force += force; sum_speed += v; sum_wall += after.wall_force_n;
      double slip = 0; for (const auto& w : after.wheels) slip += std::abs(w.slip_m_s); sum_slip += slip / n;
    }
    if (glide && released_at >= 0) {
      const auto d2 = axes(after, lateral);
      glided = (after.x_m - release_xy[0]) * d2[0] + (after.y_m - release_xy[1]) * d2[1];
      if (t > released_at + .05 && std::abs(after.vx_m_s * d2[0] + after.vy_m_s * d2[1]) < .005) break;
    }
  }
  std::ostringstream out; out << std::setprecision(8);
  out << "{\"test\":\"" << test << "\",\"weight_n\":" << weight << ",\"pull_height_m\":" << height;
  if (bump) {
    if (!touched) throw std::runtime_error("wall_bump never reached the wall");
    out << ",\"impact_speed_m_s\":" << impact_speed << ",\"rebound_speed_m_s\":" << rebound_speed
        << ",\"kinetic_energy_before_j\":" << ke_before << ",\"kinetic_energy_after_max_j\":" << ke_after_max;
  } else if (glide) {
    if (released_at < 0) throw std::runtime_error(test + " never released");
    out << ",\"release_speed_m_s\":" << release_speed << ",\"distance_m\":" << glided;
  } else {
    out << ",\"force_n\":" << (samples ? sum_force / samples : 0) << ",\"speed_m_s\":" << (samples ? sum_speed / samples : 0)
        << ",\"wall_force_n\":" << (samples ? sum_wall / samples : 0) << ",\"mean_wheel_slip_m_s\":" << (samples ? sum_slip / samples : 0);
  }
  out << ",\"peak_rise_m\":" << peak_z << ",\"peak_tilt_deg\":" << peak_tilt << ",\"kinetic_energy_mid_j\":" << std::max(0.0, ke_mid)
      << ",\"peak_kinetic_energy_late_j\":" << peak_ke_late << ",\"peak_speed_late_m_s\":" << peak_speed_late
      << ",\"drift_m\":" << std::hypot(sim.state().x_m - start_xy[0], sim.state().y_m - start_xy[1]);
  out << ",\"wall_geoms\":[";
  bool first = true;
  for (const auto& g : touching) { out << (first ? "" : ",") << '"' << g << '"'; first = false; }
  out << "]}";
  return out.str();
}
// Step 5 impact scenarios, in impact.cpp.
std::string run_impact_test(vexsim::Config config, const std::string& scenario, const std::string& options);
// Step 6 claw trials, in claw_trial.cpp.
std::string run_claw_trial(vexsim::Config config, const std::string& piece, const std::string& options);
// Step 7 lift and pivot trials, in lift_trial.cpp.
std::string run_lift_trial(vexsim::Config config, const std::string& options);
// Step 8 Pin and Cup trials, in piece_trial.cpp.
std::string run_piece_trial(vexsim::Config config, const std::string& test, const std::string& options);
std::string run_collision_audit(vexsim::Config config, const std::string& options);
int main(int argc, char** argv) {
  try {
    if (argc < 2 || argc > 5) throw std::runtime_error("Usage: vex-sim-headless PROFILE [forward|strafe|turn|coast|brake|idle|lift|claw|intake|mechanisms|visual-poses|pickup|mechanics-cycle|route|score-route|field-audit|auton|auton-plugin|driver-plugin|controller|drive-trace|contact-test|impact|claw-trial|lift-trial|piece-trial|collision-audit] [seconds|routine.json|plugin.dylib] [output.csv|limit_s|controller-script]");
    const std::string mode = argc > 2 ? argv[2] : "forward";
    // Physical scenarios omit private render assets. The visual-poses audit
    // explicitly loads them and inspects MuJoCo's prepared scene without GLFW.
    // An impact run with visual=1 also loads the render meshes, to measure how far
    // the visible robot still is from the target when its collision proxies touch.
    const bool impact_visual = (((mode=="impact"||mode=="claw-trial") && argc>4 && std::string(argv[4]).find("visual=1")!=std::string::npos) ||
                               (mode=="lift-trial" && argc>3 && std::string(argv[3]).find("visual=1")!=std::string::npos));
    // The collision audit compares render meshes with proxies, so it always loads them.
    auto config = vexsim::load_config(argv[1], mode!="visual-poses" && mode!="collision-audit" && !impact_visual);
    if(config.cad_preview)throw std::runtime_error("CAD preview has no verified physics mapping; headless driving is disabled");
    if(mode=="contact-test"){
      if(argc<4)throw std::runtime_error("Usage: vex-sim-headless PROFILE contact-test TEST [key=value,...]");
      std::cout<<run_contact_test(config,argv[3],argc>4?argv[4]:"")<<'\n';
      return 0;
    }
    if(mode=="piece-trial"){
      if(argc<4)throw std::runtime_error("Usage: vex-sim-headless PROFILE piece-trial stand|tilt|knock|roll|spin|drop|nest|cluster|stack|release [key=value,...]");
      std::cout<<run_piece_trial(config,argv[3],argc>4?argv[4]:"")<<'\n';
      return 0;
    }
    if(mode=="collision-audit"){
      std::cout<<run_collision_audit(config,argc>3?argv[3]:"")<<'\n';
      return 0;
    }
    if(mode=="lift-trial"){
      std::cout<<run_lift_trial(config,argc>3?argv[3]:"")<<'\n';
      return 0;
    }
    if(mode=="claw-trial"){
      if(argc<4)throw std::runtime_error("Usage: vex-sim-headless PROFILE claw-trial pin|cup|pair [key=value,...]");
      std::cout<<run_claw_trial(config,argv[3],argc>4?argv[4]:"")<<'\n';
      return 0;
    }
    if(mode=="impact"){
      if(argc<4)throw std::runtime_error("Usage: vex-sim-headless PROFILE impact wall|goal|toggle|pieces [key=value,...]");
      std::cout<<run_impact_test(config,argv[3],argc>4?argv[4]:"")<<'\n';
      return 0;
    }
    if(mode=="visual-poses"){
      if(config.visual_meshes.empty())throw std::runtime_error("visual-poses needs per-body CAD meshes");
      vexsim::Simulation sim(config);
      mjvScene scene{};mjv_makeScene(sim.model(),&scene,5000);
      mjvOption options{};mjv_defaultOption(&options);options.geomgroup[2]=1;
      mjvCamera camera{};mjv_defaultCamera(&camera);camera.type=mjCAMERA_FREE;
      camera.distance=std::max(2.,config.field_side_m);
      auto scene_geom=[&](int id){
        mjv_updateScene(sim.model(),sim.render_data(),&options,nullptr,&camera,mjCAT_ALL,&scene);
        for(int i=0;i<scene.ngeom;++i)if(scene.geoms[i].objtype==mjOBJ_GEOM&&scene.geoms[i].objid==id)
          return scene.geoms[i];
        throw std::runtime_error("CAD geom missing from prepared scene: "+std::to_string(id));
      };
      std::vector<int> mesh_ids;
      for(size_t i=0;i<config.visual_meshes.size();++i){
        const auto& mesh=config.visual_meshes[i];
        const int id=mj_name2id(sim.model(),mjOBJ_GEOM,("imported_geom"+std::to_string(i)).c_str());
        const int body=mj_name2id(sim.model(),mjOBJ_BODY,mesh.body.c_str());
        if(id<0||body<0||sim.model()->geom_bodyid[id]!=body||sim.model()->geom_type[id]!=mjGEOM_MESH)
          throw std::runtime_error("CAD mesh is not attached to declared body: "+mesh.body);
        (void)scene_geom(id);mesh_ids.push_back(id);
      }
      int moved=0;
      for(const auto& body:config.bodies){
        if(body.joint=="fixed")continue;
        std::vector<int> attached;
        const int body_id=mj_name2id(sim.model(),mjOBJ_BODY,body.name.c_str());
        for(int id:mesh_ids)if(sim.model()->geom_bodyid[id]==body_id)attached.push_back(id);
        if(attached.empty())throw std::runtime_error("moving body has no CAD mesh: "+body.name);
        const int joint=mj_name2id(sim.model(),mjOBJ_JOINT,(body.name+"_joint").c_str());
        if(joint<0)throw std::runtime_error("moving body has no joint: "+body.name);
        const int address=sim.model()->jnt_qposadr[joint];
        const double scale=body.joint=="slide"?1:vexsim::pi/180;
        sim.render_data()->qpos[address]=body.start*scale;mj_forward(sim.model(),sim.render_data());
        std::vector<mjvGeom> baseline;for(int id:attached)baseline.push_back(scene_geom(id));
        double max_motion=0;
        for(double target:{body.min,body.min+.25*(body.max-body.min),body.max}){
          sim.render_data()->qpos[address]=target*scale;mj_forward(sim.model(),sim.render_data());
          for(size_t i=0;i<attached.size();++i){
            const auto shown=scene_geom(attached[i]);
            double motion=0;
            for(int axis=0;axis<3;++axis)motion+=std::pow(shown.pos[axis]-baseline[i].pos[axis],2);
            for(int axis=0;axis<9;++axis)motion+=.01*std::pow(shown.mat[axis]-baseline[i].mat[axis],2);
            max_motion=std::max(max_motion,std::sqrt(motion));
          }
        }
        sim.render_data()->qpos[address]=body.start*scale;mj_forward(sim.model(),sim.render_data());
        if(max_motion<1e-3)throw std::runtime_error("CAD mesh stays fixed while joint moves: "+body.name);
        std::cout<<"PASS "<<body.name<<": CAD mesh changes pose in prepared scene\n";++moved;
      }
      mjv_freeScene(&scene);
      if(!moved)throw std::runtime_error("visual-poses found no moving imported bodies");
      std::cout<<"PASS: "<<config.visual_meshes.size()<<" render meshes attached; "<<moved
               <<" moving bodies change visual pose without a window\n";
      return 0;
    }
    const double seconds = (argc > 3 && mode != "field-audit" && mode != "auton" && mode != "auton-plugin" &&
                            mode != "driver-plugin" && mode != "controller" && mode != "drive-trace" && mode != "match") ? std::stod(argv[3]) : 2;
    if (!std::isfinite(seconds) || seconds <= 0 || seconds > 3600) throw std::runtime_error("seconds must be in (0, 3600]");
    vexsim::Command command{};
    const bool cycle=mode=="mechanics-cycle";
    const bool pickup = mode == "pickup"||cycle;
    // The fixed full-field benchmark route: it is the only scenario that touches
    // every mechanism and both field elements a driver actually uses, so timings
    // taken on different revisions are comparable.
    const bool route = mode == "route";
    const bool score_route = mode == "score-route";
    // A named inventory of everything the compiled model actually contains. It
    // audits the model rather than the JSON, which is the only way to catch an
    // element that loads somewhere other than where it was authored.
    const bool audit = mode == "field-audit";
    // auton runs a routine file instead of a scripted scenario, so the third
    // argument is a path rather than a duration.
    const bool auton = mode == "auton";
    const bool auton_plugin = mode == "auton-plugin";
    // driver-plugin runs the team's driver code (opcontrol) against a scripted
    // controller: vex-sim-headless PROFILE driver-plugin LIBRARY SCRIPT
    const bool driver_plugin = mode == "driver-plugin";
    // controller drives the profile itself -- its sticks and its own button
    // bindings, no team code -- from a scripted V5 Controller, and prints the
    // pose and every imported joint at the end of each script segment:
    //   vex-sim-headless PROFILE controller SCRIPT
    const bool controller = mode == "controller";
    // drive-trace: the same scripted Controller, plus direct drive-side voltage
    // segments, recorded at the control rate in the driver-trace format that
    // tools/driver-eval.py compares with a real robot (docs/DRIVER_EVALUATION.md):
    //   vex-sim-headless PROFILE drive-trace SCRIPT OUT.csv
    const bool drive_trace = mode == "drive-trace";
    // match: one Head-to-Head Match on the profile's Override field, timed and scored
    // per manual 2.1 (include/vexsim/match_clock.hpp): 0:15 Autonomous with the
    // controller disabled (no team program runs in it here), 1:45 Driver Control from
    // an optional controller script whose times count from the start of Driver
    // Control, the Endgame, the Autonomous Bonus at 0:15, and the SC1 final score.
    //   vex-sim-headless PROFILE match [SCRIPT]
    const bool match = mode == "match";
    // The Skills preset is a different layout, so it needs auditing separately:
    //   field-audit           the practice preset the profile ships with
    //   field-audit skills    the same audit after the Skills transform
    const bool audit_skills = audit && argc > 3 && std::string(argv[3]) == "skills";
    if (mode == "forward" || mode == "coast" || mode == "brake") command.forward = .65;
    else if (mode == "strafe") command.strafe = .65;
    else if (mode == "turn") command.turn = .5;
    else if (mode == "lift") command.lift = 1;
    else if (mode == "claw") command.claw = 1;
    else if (mode == "intake") command.intake = 1;
    else if (mode != "idle" && mode != "mechanisms" && !pickup && !route && !score_route && !audit && !auton && !auton_plugin && !driver_plugin && !controller && !drive_trace && !match) throw std::runtime_error("Unknown test mode: " + mode);
    if ((mode == "lift" || mode == "claw" || pickup || route || score_route) && !config.lift.enabled)
      throw std::runtime_error("this profile has no mechanisms; add a mechanisms block first");
    if(config.has_field){
      const auto unconfirmed=config.field.unconfirmed();
      if(!unconfirmed.empty()){
        std::cout << "WARNING: " << unconfirmed.size() << " unconfirmed field element(s); scoring is not official\n";
      }
    }
    if(!config.provisional.empty()){
      std::cout << "provisional parameters:";
      for(const auto& name:config.provisional) std::cout << ' ' << name;
      std::cout << "\n";
    }
    // Drive every imported mechanism to both ends of its measured travel. A profile
    // can validate, load and render and still describe a joint that cannot move --
    // a ratio out by a decade, an axis through the wrong hole, a proxy wedged in the
    // chassis -- and this is the only check that tells those apart from a working
    // import, because it asks the physics rather than the JSON.
    if (drive_trace) {
      if (argc < 5) throw std::runtime_error("drive-trace needs a script and an output CSV");
      if (config.drivetrain_type != "tank") throw std::runtime_error("drive-trace records left/right drive sides, so it needs a tank profile");
      const auto script = load_controller_script(argv[3]);
      vexsim::Simulation sim(config);
      const auto& c = sim.config();
      // A `start X_M Y_M HEADING_DEG` line places the robot first, so a long run
      // can begin at the perimeter instead of the profile's start pose. Other
      // modes skip it, because it does not begin with a time.
      {
        std::ifstream file(argv[3]);
        for (std::string line; std::getline(file, line);) {
          std::istringstream words(line.substr(0, line.find('#')));
          std::string word;
          double x, y, heading;
          if (!(words >> word) || word != "start") continue;
          if (!(words >> x >> y >> heading)) throw std::runtime_error(std::string(argv[3]) + ": start needs X_M Y_M HEADING_DEG");
          sim.place_robot(x, y, heading);
        }
      }
      vexsim::DriverInput driver(c);
      driver.reset(sim.state());
      // One representative powered wheel per side; +1 where its positive spin drives
      // forward, so every side column reads positive when the robot moves forward.
      int side_wheel[2]{-1, -1};
      double side_sign[2]{1, 1};
      for (size_t i = 0; i < c.wheels.size(); ++i) {
        const int side = c.wheels[i].x_m < 0 ? 0 : 1;
        if (side_wheel[side] < 0 && c.wheel_motors[i] > 0) {
          side_wheel[side] = static_cast<int>(i);
          side_sign[side] = std::sin(c.wheels[i].drive_angle_deg * vexsim::pi / 180) < 0 ? -1 : 1;
        }
      }
      if (side_wheel[0] < 0 || side_wheel[1] < 0) throw std::runtime_error("drive-trace needs a powered wheel on each side");
      // Drive motors with ports get their own columns, as a real log has per port.
      std::vector<size_t> drive_motor;
      std::vector<int> drive_motor_side;
      for (size_t m = 0; m < c.motors.size(); ++m) {
        const auto& a = c.motors[m].assignment;
        if (c.motors[m].port <= 0 || a.rfind("wheel", 0) != 0) continue;
        const int wheel = std::stoi(a.substr(5));
        drive_motor.push_back(m);
        drive_motor_side.push_back(c.wheels.at(wheel).x_m < 0 ? 0 : 1);
      }
      std::ofstream out(argv[4]);
      if (!out) throw std::runtime_error("Could not open trace output");
      out << "# vexsim-driver-trace/1 source=sim profile=" << argv[1] << " script=" << argv[3]
          << " physics=" << (c.physics.empty() ? "detailed" : c.physics) << " mass_kg=" << c.mass_kg
          << " supply_v=" << c.supply_voltage_v << " control_hz=" << 1 / (c.control_ticks() * c.timestep_s) << "\n";
      out << "time_s,segment,stick_left_y,stick_right_x,cmd_left,cmd_right,stop"
          << ",left_voltage_v,right_voltage_v,left_current_a,right_current_a,left_rpm,right_rpm"
          << ",left_encoder_deg,right_encoder_deg,imu_rotation_deg,imu_yaw_rate_deg_s"
          << ",x_m,y_m,heading_deg,lift_m,battery_v";
      for (size_t m : drive_motor) for (const char* f : {"voltage_v", "current_a", "rpm", "encoder_deg"})
        out << ",m" << c.motors[m].port << '_' << f;
      out << "\n" << std::setprecision(9);
      const int ticks = c.control_ticks();
      const double dt = ticks * c.timestep_s;
      static const std::array<const char*, 12> names{"l1","l2","r1","r2","y","b","x","a","up","down","left","right"};
      const auto lift_position = [](const vexsim::State& s) {
        for (const auto& joint : s.joints) if (joint.name.find("lift") != std::string::npos) return joint.position;
        return s.mechanisms.lift_height_m;
      };
      // heading_deg is the direction the front points, counter-clockwise from +X,
      // as a tracking camera would report it: the chassis drives along its +Y, so
      // that is the simulator heading plus 90. Unwrapped, so a full point turn
      // reads 360 rather than jumping back to -180.
      double heading_deg = sim.state().heading_rad * 180 / vexsim::pi + 90, previous_rad = sim.state().heading_rad;
      double peak_tilt = 0;
      const auto write = [&](const ControllerSegment& segment, const vexsim::Command& command) {
        const auto s = sim.state();
        double delta = s.heading_rad - previous_rad;
        while (delta > vexsim::pi) delta -= 2 * vexsim::pi;
        while (delta < -vexsim::pi) delta += 2 * vexsim::pi;
        heading_deg += delta * 180 / vexsim::pi;
        previous_rad = s.heading_rad;
        const bool coasting = command.wheel_stop.empty() ? !c.brake : command.wheel_stop[0] == vexsim::Command::Stop::Coast;
        double v[2], rpm[2], cmd[2];
        for (int side = 0; side < 2; ++side) {
          const auto& w = s.wheels[side_wheel[side]];
          v[side] = w.voltage_v * side_sign[side];
          rpm[side] = w.encoder_rpm * side_sign[side];
          cmd[side] = v[side] / c.supply_voltage_v;
        }
        out << s.time_s << ',' << (segment.label.empty() ? "-" : segment.label) << ','
            << segment.input.analog[1] << ',' << segment.input.analog[2] << ',' << cmd[0] << ',' << cmd[1] << ','
            << (command.wheel_stop.empty() ? (c.brake ? "brake" : "coast") : coasting ? "coast" : "brake")
            << ',' << v[0] << ',' << v[1] << ',' << modeled_current_a(c, v[0], rpm[0], coasting) << ','
            << modeled_current_a(c, v[1], rpm[1], coasting) << ',' << rpm[0] << ',' << rpm[1] << ','
            << s.wheels[side_wheel[0]].encoder_deg * side_sign[0] << ',' << s.wheels[side_wheel[1]].encoder_deg * side_sign[1]
            << ',' << s.imu.rotation_deg << ',' << s.imu.yaw_rate_deg_s << ',' << s.x_m << ',' << s.y_m << ','
            << heading_deg << ',' << lift_position(s) << ',' << c.supply_voltage_v;
        // Every motor on a side shares its gear train, so each reads that side's
        // voltage and speed; the encoder is the motor's own, from the simulator.
        for (size_t k = 0; k < drive_motor.size(); ++k) {
          const int side = drive_motor_side[k];
          out << ',' << v[side] << ',' << modeled_current_a(c, v[side], rpm[side], coasting) << ',' << rpm[side] << ','
              << s.motors[drive_motor[k]].encoder_deg;
        }
        out << '\n';
      };
      for (const auto& segment : script) {
        while (sim.state().time_s + 1e-9 < segment.until_s) {
          vexsim::V5Frame frame;
          frame.connected = segment.input.connected;
          for (int a = 0; a < 4; ++a) frame.sticks[a] = segment.input.analog[a];
          frame.buttons = segment.input.buttons;
          const auto& controls = c.controls;
          auto command = driver.shape(vexsim::v5_axis(frame, controls.forward), vexsim::v5_axis(frame, controls.strafe),
                                      vexsim::v5_axis(frame, controls.turn), sim.state(), dt);
          std::vector<std::string> held;
          for (size_t b = 0; b < names.size(); ++b) if (vexsim::v5_button(frame, names[b])) held.push_back(names[b]);
          std::vector<std::pair<std::string, double>> axes;
          for (const char* name : {"left_x", "left_y", "right_x", "right_y"}) axes.emplace_back(name, vexsim::v5_axis(frame, {name, false}));
          command.actions = vexsim::resolve_actions(controls, held, {}, axes);
          if (segment.direct) {
            // Profile reversal still applies in step(), so undo the forward sign here
            // and the side reads exactly the requested fraction of supply.
            command.wheel_effort.assign(c.wheels.size(), 0);
            for (size_t i = 0; i < c.wheels.size(); ++i) {
              const int side = c.wheels[i].x_m < 0 ? 0 : 1;
              command.wheel_effort[i] = (side ? segment.right : segment.left) * side_sign[side] * c.wheel_sign[i];
            }
            if (segment.stop != vexsim::Command::Stop::Default) command.wheel_stop.assign(c.wheels.size(), segment.stop);
          }
          for (int tick = 0; tick < ticks; ++tick) {
            sim.step(command);
            const auto s = sim.state();
            if (!std::isfinite(s.x_m) || !std::isfinite(s.z_m)) throw std::runtime_error("the simulation went non-finite");
            peak_tilt = std::max(peak_tilt, s.tilt_deg);
          }
          write(segment, command);
        }
      }
      if (!out.good()) throw std::runtime_error("trace write failed");
      std::cout << "drive trace " << argv[4] << ": " << sim.state().time_s << " s, peak tilt " << peak_tilt << " deg\n";
      return 0;
    }
    if (match) {
      if (!config.has_field) throw std::runtime_error("match needs a profile with an Override field_file");
      if (config.field.skills_rules)
        throw std::runtime_error("this is the Robot Skills field (RSC rules, one 1:00 period); a Head-to-Head Match needs the match field");
      std::vector<ControllerSegment> script;
      if (argc > 3) { script = load_controller_script(argv[3]); require_sticks_only(script); }
      vexsim::Simulation sim(config);
      vexsim::DriverInput driver(sim.config());
      vexsim::MatchClock clock;
      // SC1 gives no speed for "at rest"; 5 mm/s (or 5 mrad/s) on every degree of
      // freedom is this run's reading of it, and is printed with the result.
      constexpr double rest_speed = .005;
      const int ticks = config.control_ticks();
      const double dt = ticks * config.timestep_s;
      static const std::array<const char*, 12> names{"l1","l2","r1","r2","y","b","x","a","up","down","left","right"};
      std::cout << std::fixed << std::setprecision(2)
                << "simulated Head-to-Head Match, manual 2.1 timing: practice only, no referee, "
                   "violations not checked, not an official result\n";
      auto phase_name = [](vexsim::MatchPhase p) {
        return p == vexsim::MatchPhase::Autonomous ? "Autonomous" : p == vexsim::MatchPhase::Driver ? "Driver Control"
             : p == vexsim::MatchPhase::Ended ? "Match ended" : "Scored";
      };
      auto score_of = [](const vexsim::FieldState& f) {
        vexsim::OverrideScore s;
        s.red = f.official_red; s.blue = f.official_blue;
        s.autonomous_red = f.official_autonomous_red; s.autonomous_blue = f.official_autonomous_blue;
        return s;
      };
      auto previous = clock.phase();
      bool endgame_said = false;
      const double give_up = clock.timing().end_s() + clock.timing().score_after_s + 1;
      std::cout << "0:00.00 Autonomous: controller disabled\n";
      while (clock.phase() != vexsim::MatchPhase::Scored) {
        const double t = sim.state().time_s;
        if (t > give_up) throw std::runtime_error("the match clock never reached its final score");
        vexsim::Command command{};
        if (clock.phase() == vexsim::MatchPhase::Driver) {
          const double driving = t - clock.timing().autonomous_s;
          const ControllerSegment* segment = nullptr;
          for (const auto& s : script) if (driving + 1e-9 < s.until_s) { segment = &s; break; }
          vexsim::V5Frame frame;
          if (segment) {
            frame.connected = segment->input.connected;
            for (int a = 0; a < 4; ++a) frame.sticks[a] = segment->input.analog[a];
            frame.buttons = segment->input.buttons;
          } else frame.connected = true;   // script over: sticks at rest
          const auto& c = sim.config().controls;
          command = driver.shape(vexsim::v5_axis(frame, c.forward), vexsim::v5_axis(frame, c.strafe),
                                 vexsim::v5_axis(frame, c.turn), sim.state(), dt);
          std::vector<std::string> held;
          for (size_t b = 0; b < names.size(); ++b) if (vexsim::v5_button(frame, names[b])) held.push_back(names[b]);
          command.actions = vexsim::resolve_actions(c, held, {});
        }
        for (int tick = 0; tick < ticks; ++tick) sim.step(command);
        const auto s = sim.state();
        if (!std::isfinite(s.x_m) || !std::isfinite(s.z_m)) throw std::runtime_error("the simulation went non-finite");
        const auto phase = clock.update(s.time_s, score_of(s.field), sim.at_rest(rest_speed));
        auto stamp = [&]() {
          const int whole = int(s.time_s);
          char text[32]; std::snprintf(text, sizeof text, "%d:%05.2f", whole / 60, s.time_s - 60 * (whole / 60));
          return std::string(text);
        };
        if (phase != previous) {
          if (previous == vexsim::MatchPhase::Autonomous) {
            const auto& r = clock.result();
            std::cout << stamp() << " Autonomous ended: red " << r.autonomous_red << ", blue " << r.autonomous_blue
                      << " (SC7.1: no Midfield Robots or Midfield Ownership); Autonomous Bonus red " << r.bonus_red
                      << ", blue " << r.bonus_blue << " (violations not checked)\n";
            driver.reset(s);
          }
          if (previous == vexsim::MatchPhase::Driver)
            std::cout << stamp() << " Match ended; robots disabled"
                      << (phase == vexsim::MatchPhase::Ended ? "; SC1: waiting up to 5 s for rest" : "") << '\n';
          if (phase != vexsim::MatchPhase::Ended && phase != vexsim::MatchPhase::Scored) std::cout << stamp() << ' ' << phase_name(phase) << '\n';
          previous = phase;
        }
        if (clock.endgame() && !endgame_said) { std::cout << stamp() << " Endgame (last 10 s)\n"; endgame_said = true; }
      }
      const auto& r = clock.result();
      std::cout << "final score at " << r.final_time_s << " s ("
                << (r.final_at_rest ? "everything at rest" : "5 s after the end") << ", rest = every DOF under "
                << std::setprecision(3) << rest_speed << std::setprecision(2) << "): field red " << r.field_red << ", blue " << r.field_blue << "; with the Autonomous Bonus red "
                << r.total_red << ", blue " << r.total_blue << "\n"
                << "not official: no referee, violations (SG/GG, SC7.3-7.4) not checked, SC8 Autonomous Win Point not evaluated\n";
      return 0;
    }
    if (controller) {
      if (argc < 4) throw std::runtime_error("controller needs a controller script");
      const auto script = load_controller_script(argv[3]);
      require_sticks_only(script);
      vexsim::Simulation sim(config);
      vexsim::DriverInput driver(sim.config());
      driver.reset(sim.state());
      const int ticks = config.control_ticks();
      const double dt = ticks * config.timestep_s;
      static const std::array<const char*, 12> names{"l1","l2","r1","r2","y","b","x","a","up","down","left","right"};
      double peak_tilt = 0, peak_z = sim.state().z_m;
      std::cout << std::fixed << std::setprecision(4);
      for (const auto& segment : script) {
        while (sim.state().time_s + 1e-9 < segment.until_s) {
          vexsim::V5Frame frame;
          frame.connected = segment.input.connected;
          for (int a = 0; a < 4; ++a) frame.sticks[a] = segment.input.analog[a];
          frame.buttons = segment.input.buttons;
          const auto& c = sim.config().controls;
          auto command = driver.shape(vexsim::v5_axis(frame, c.forward), vexsim::v5_axis(frame, c.strafe),
                                      vexsim::v5_axis(frame, c.turn), sim.state(), dt);
          std::vector<std::string> held;
          for (size_t b = 0; b < names.size(); ++b) if (vexsim::v5_button(frame, names[b])) held.push_back(names[b]);
          std::vector<std::pair<std::string, double>> axes;
          for (const char* name : {"left_x", "left_y", "right_x", "right_y"}) axes.emplace_back(name, vexsim::v5_axis(frame, {name, false}));
          command.actions = vexsim::resolve_actions(c, held, {}, axes);
          for (int tick = 0; tick < ticks; ++tick) {
            sim.step(command);
            const auto s = sim.state();
            if (!std::isfinite(s.x_m) || !std::isfinite(s.z_m)) throw std::runtime_error("the simulation went non-finite");
            peak_tilt = std::max(peak_tilt, s.tilt_deg);
            peak_z = std::max(peak_z, s.z_m);
          }
        }
        const auto s = sim.state();
        std::cout << "t=" << s.time_s << " [" << segment.text << "] x=" << s.x_m << " y=" << s.y_m << " z=" << s.z_m
                  << " heading=" << s.heading_rad * 180 / vexsim::pi << " tilt=" << s.tilt_deg;
        for (const auto& joint : s.joints) std::cout << ' ' << joint.name << '=' << joint.position;
        std::cout << '\n';
      }
      std::cout << "peak tilt " << peak_tilt << " deg, peak chassis height " << peak_z << " m\n";
      return 0;
    }
    if (mode == "mechanisms") {
      if (config.bodies.empty())
        throw std::runtime_error("this profile declares no `bodies`, so there are no imported mechanisms to exercise");
      vexsim::Simulation sim(config);
      int driven = 0, failed = 0;
      for (const auto& body : config.bodies) {
        if (body.joint == "fixed") { std::cout << "     " << body.name << ": fixed to " << body.parent << "\n"; continue; }
        if (!body.ratchet_from.empty()) {
          std::cout << "     " << body.name << ": driven through a one-way clutch by " << body.ratchet_from << "'s motor\n";
          continue;
        }
        if (body.command.empty()) { std::cout << "     " << body.name << ": passive " << body.joint << " joint, nothing drives it\n"; continue; }
        ++driven;
        if (body.continuous) {
          // A shaft with no end stop has no travel to reach; it has to turn each way
          // when driven, at no more than its free speed.
          const auto position = [&] {
            for (const auto& joint : sim.state().joints) if (joint.name == body.name) return joint.position;
            throw std::runtime_error("imported joint vanished from telemetry: " + body.name);
          };
          const double free_deg_s = body.cartridge_rpm / 60 * 360 * std::abs(body.output_per_motor_rev);
          double turned[2]{};
          for (int way = 0; way < 2; ++way) {
            vexsim::Command drive{};
            drive.actions.push_back({body.command, way ? -1.0 : 1.0, false, 0});
            const double before = position();
            for (int tick = 0; tick < static_cast<int>(1 / config.timestep_s); ++tick) sim.step(drive);
            turned[way] = position() - before;
          }
          const bool ok = turned[0] > 90 && turned[1] < -90 && std::abs(turned[0]) < 1.1 * free_deg_s &&
                          std::abs(turned[1]) < 1.1 * free_deg_s;
          if (!ok) ++failed;
          std::cout << (ok ? "PASS " : "FAIL ") << body.name << ": continuous; turned " << turned[0] << " and "
                    << turned[1] << " deg in one second each way (free speed " << free_deg_s << " deg/s)\n";
          for (int tick = 0; tick < static_cast<int>(.5 / config.timestep_s); ++tick) sim.step({});
          continue;
        }
        const double travel = body.max - body.min;
        // How long this joint should need, taken from its own gearing rather than
        // one budget for every mechanism: a 100 rpm turret through a 5:1 is thirty
        // times slower than a 600 rpm spool, and a fixed timeout would report the
        // slow one as jammed. Four times the free-speed traverse leaves room for
        // gravity, friction and the acceleration at each end.
        const double free_rate = body.cartridge_rpm / 60 * std::abs(body.output_per_motor_rev)
                               * (body.joint == "slide" ? 1 : 360);
        const double budget = std::min(30.0, std::max(seconds, 4 * travel / free_rate));
        const int ticks = static_cast<int>(budget / config.timestep_s);
        const auto position = [&] {
          for (const auto& joint : sim.state().joints) if (joint.name == body.name) return joint.position;
          throw std::runtime_error("imported joint vanished from telemetry: " + body.name);
        };
        double reached[2]{};
        for (int end = 0; end < 2; ++end) {
          vexsim::Command drive{};
          drive.actions.push_back({body.command, end ? 1.0 : -1.0, false, 0});
          for (int tick = 0; tick < ticks; ++tick) sim.step(drive);
          reached[end] = position();
        }
        // Then let go. A mechanism that reaches the top and sags back down the
        // moment the button is released is not holding, and a driver finds that out
        // by dropping a game piece rather than by reading a profile.
        for (int tick = 0; tick < static_cast<int>(1 / config.timestep_s); ++tick) sim.step({});
        const double held = position();
        // The stop itself is compliant, as a real one is, so a joint counts as
        // arrived when it is within 5 percent of travel of the limit, not exactly on it.
        const double tolerance = .05 * travel;
        const bool low_ok = std::abs(reached[0] - body.min) <= tolerance;
        const bool high_ok = std::abs(reached[1] - body.max) <= tolerance;
        const bool hold_ok = !body.hold || std::abs(held - reached[1]) <= tolerance;
        if (!low_ok || !high_ok || !hold_ok) ++failed;
        const char* units = body.joint == "slide" ? "m" : "deg";
        std::cout << (low_ok && high_ok && hold_ok ? "PASS " : "FAIL ") << body.name << ": reached "
                  << reached[0] << " and " << reached[1] << ' ' << units << " against profile limits "
                  << body.min << " .. " << body.max << " in " << budget << " s each way; held "
                  << held << ' ' << units << " one second after release\n";
      }
      if (!driven) throw std::runtime_error("no body in this profile is driven; every mechanism is passive");
      if (failed) throw std::runtime_error(std::to_string(failed) + " mechanism(s) could not reach their measured travel or hold it");
      std::cout << driven << " mechanism(s) reached both ends of their measured travel and held\n";
      return 0;
    }
    if (route && !config.has_field) throw std::runtime_error("the route needs a field profile; it exercises the Loaders and Toggles");
    if(cycle){
      // Deliberately staged test scene: one existing loose Pin is set end-first
      // at the floor intake. All field structures, stock and other pieces stay.
      auto it=std::find_if(config.field.pieces.begin(),config.field.pieces.end(),[](const auto& p){return p.type=="pin"&&!p.match_load&&p.roll_deg==90;});
      if(it==config.field.pieces.end())throw std::runtime_error("mechanics-cycle needs an existing loose Pin");
      const double a=vexsim::radians(config.start_heading_deg),direction=config.claw.floor_intake_direction;
      it->position_m={config.start_x_m-.29*direction*std::sin(a),config.start_y_m+.29*direction*std::cos(a),0};
      it->roll_deg=90;it->heading_deg=config.start_heading_deg;
    }
    if(score_route||audit_skills){
      if(!config.has_field)throw std::runtime_error("this mode needs an Override field profile");
      // Before the model is built, or the audit would compare the Skills layout
      // against a model compiled from the practice one.
      config.field=vexsim::override_skills_field(std::move(config.field));
    }
    const auto score_goal=std::find_if(config.field.structures.begin(),config.field.structures.end(),
      [](const auto& structure){return structure.name=="goal_6"&&structure.shape=="override_goal";});
    if(score_route&&score_goal==config.field.structures.end())
      throw std::runtime_error("score-route needs Skills Goal goal_6");
    const std::array<double,3> score_goal_position=score_route?score_goal->position_m:std::array<double,3>{};
    vexsim::Simulation sim(config);
    if(auton_plugin){
      if(argc<4)throw std::runtime_error("auton-plugin needs a compiled library path");
      const double limit=argc>4?std::stod(argv[4]):60;
      if(!std::isfinite(limit)||limit<=0||limit>60)
        throw std::runtime_error("auton-plugin limit_s must be in (0, 60]");
      vexsim::ExternalAuton plugin(argv[3],sim.config());
      plugin.reset(sim.state());
      const int ticks=config.control_ticks();
      const double dt=ticks*config.timestep_s;
      for(int cycle=0;cycle<static_cast<int>(std::ceil(limit/dt));++cycle){
        const auto command=plugin.advance(sim.state(),dt);
        if(!command){
          const auto s=sim.state();
          std::cout<<"AUTONOMOUS PLUG-IN done at "<<s.time_s<<" s; robot at "
                   <<s.x_m<<", "<<s.y_m<<" m, heading "<<s.heading_rad*180/vexsim::pi
                   <<" deg; "<<s.field.scored<<" pieces scored\n";
          return 0;
        }
        const auto load=plugin.load_request();
        if(load.kind==3)sim.introduce_match_pair(load.loader);
        else if(load.kind)sim.introduce_match_load(load.loader,load.kind==2);
        for(int tick=0;tick<ticks;++tick)sim.step(*command);
      }
      throw std::runtime_error("autonomous plug-in exceeded its "+std::to_string(limit)+" s limit");
    }
    if(driver_plugin){
      if(argc<5)throw std::runtime_error("driver-plugin needs a compiled library and a controller script");
      const auto script=load_controller_script(argv[4]);
      require_sticks_only(script);
      vexsim::ExternalAuton plugin(argv[3],sim.config());
      plugin.reset(sim.state(),true);
      const int ticks=config.control_ticks();
      const double dt=ticks*config.timestep_s;
      auto report=[&](const char* what){
        const auto s=sim.state();
        std::cout<<what<<" "<<s.time_s<<" s; robot at "<<s.x_m<<", "<<s.y_m<<" m, heading "
                 <<s.heading_rad*180/vexsim::pi<<" deg; lift "<<s.mechanisms.lift_height_m<<" m, claw "
                 <<s.mechanisms.claw_angle_deg<<" deg";
        for(const auto& joint:s.joints)std::cout<<"; "<<joint.name<<" "<<joint.position;
        std::cout<<"\n";
      };
      size_t segment=0;
      while(segment<script.size()){
        const auto command=plugin.advance(sim.state(),dt,&script[segment].input);
        if(!command){report("DRIVER PLUG-IN opcontrol() returned at");return 0;}
        for(int tick=0;tick<ticks;++tick)sim.step(*command);
        if(sim.state().time_s+1e-9>=script[segment].until_s){
          std::cout<<"  ["<<script[segment].text<<"]";report(" until");++segment;
        }
      }
      report("DRIVER PLUG-IN script finished at");
      return 0;
    }
    if (auton) {
      if (argc < 4) throw std::runtime_error("auton needs a routine file: vex-sim-headless PROFILE auton routines/NAME.json");
      const auto program = vexsim::load_auton(argv[3]);
      std::cout << "AUTONOMOUS  " << program.name << "  (" << program.steps.size() << " steps)\n";
      if (program.start.set)
        std::cout << "  starting pose " << program.start.x_m << ", " << program.start.y_m
                  << " m facing " << program.start.heading_deg << " deg\n";
      else
        std::cout << "  starting from the profile pose " << config.start_x_m << ", " << config.start_y_m
                  << " m facing " << config.start_heading_deg << " deg\n";
      const auto outcome = vexsim::run_auton(sim, program);
      for (size_t i = 0; i < outcome.steps.size(); ++i) {
        const auto& step = outcome.steps[i];
        std::cout << "  " << (i+1) << ". " << (step.finished ? "done      " : "TIMED OUT ")
                  << step.action << "  " << step.seconds << " s";
        if (step.error > 0) std::cout << ", ended " << step.error << " from target";
        if (!step.note.empty()) std::cout << "   " << step.note;
        std::cout << "\n";
      }
      const auto state = sim.state();
      std::cout << "routine finished at " << outcome.seconds << " s: " << outcome.completed
                << " step(s) done, " << outcome.timed_out << " timed out\n"
                << "  robot at " << state.x_m << ", " << state.y_m << " facing "
                << state.heading_rad*180/3.14159265358979323846 << " deg; lift "
                << state.mechanisms.lift_height_m << " m, claw " << state.mechanisms.claw_angle_deg << " deg\n"
                << "  placements " << outcome.scored << ", red " << outcome.points_red
                << ", blue " << outcome.points_blue << "\n";
      return outcome.ok() ? 0 : 1;
    }
    if (audit) {
      if (!config.has_field) throw std::runtime_error("field-audit needs a field profile");
      const auto* m = sim.model();
      auto* d = sim.data();
      auto body_of = [&](const std::string& name){ return mj_name2id(m, mjOBJ_BODY, name.c_str()); };
      auto world_position = [&](int body, int axis){ return body >= 0 ? d->xpos[3*body+axis] : 0.0; };
      const double half = config.field_side_m/2, tile = config.field_side_m/6;
      const double wall_face = half;   // model.cpp places the wall boxes outside the playing surface
      std::cout << "FIELD AUDIT  " << config.field.game << "  profile " << config.name << "\n";
      std::cout << "  playing surface " << config.field_side_m << " m across, wall inner face at +/-"
                << wall_face << " m, wall height " << config.wall_height_m << " m, thickness "
                << config.wall_thickness_m << " m\n";
      std::cout << "  36 tiles of " << tile << " m; tile boundaries at";
      for (int line = 0; line <= 6; ++line) std::cout << ' ' << -half + line*tile;
      std::cout << "\n  corners at (+/-" << half << ", +/-" << half << ")\n";

      // The audit is a gate, not just a listing: anything below that could only
      // be an authoring or compilation error is collected and reported at the end
      // with a non-zero exit, so it can run in the suite.
      std::vector<std::string> problems;
      // Tape is decorative and unnamed, so it is identified by what it is: thin
      // boxes lying on the tiles at z = 1 mm. All of it has to be inside the wall
      // face, and the middle diamond has to sit on the tile grid.
      int tape_geoms = 0; double tape_reach = 0, tape_nearest = 1e9;
      for (int g = 0; g < m->ngeom; ++g) {
        if (m->geom_bodyid[g] != 0 || m->geom_type[g] != mjGEOM_BOX) continue;
        if (std::abs(m->geom_pos[3*g+2]-.001) > 2e-4 || m->geom_size[3*g+2] > .001) continue;
        ++tape_geoms;
        const double reach = std::max(std::abs(m->geom_pos[3*g])+m->geom_size[3*g],
                                     std::abs(m->geom_pos[3*g+1])+m->geom_size[3*g+1]);
        tape_reach = std::max(tape_reach, reach);
        tape_nearest = std::min(tape_nearest, std::hypot(m->geom_pos[3*g], m->geom_pos[3*g+1]));
      }
      std::cout << "TAPE  " << tape_geoms << " strips, furthest edge " << tape_reach
                << " m against a " << wall_face << " m wall face, innermost strip centre "
                << (tape_geoms ? tape_nearest : 0) << " m from the middle"
                << "  (agreement with official drawings is blocked on C08.01)\n";
      std::cout << "STRUCTURES (" << config.field.structures.size() << ")\n";
      for (const auto& structure : config.field.structures) {
        const int body = body_of(structure.name);
        std::cout << "  " << structure.name << "  " << structure.shape
                  << "  authored (" << structure.position_m[0] << ", " << structure.position_m[1]
                  << ", " << structure.position_m[2] << ")  size (" << structure.size_m[0] << ", "
                  << structure.size_m[1] << ", " << structure.size_m[2] << ")";
        if (body >= 0) {
          int collide = 0;
          for (int g = m->body_geomadr[body]; g < m->body_geomadr[body]+m->body_geomnum[body]; ++g)
            if (m->geom_contype[g] || m->geom_conaffinity[g]) ++collide;
          std::cout << "  compiled (" << world_position(body,0) << ", " << world_position(body,1)
                    << ", " << world_position(body,2) << ")  geoms " << m->body_geomnum[body]
                    << " of which solid " << collide;
        } else { std::cout << "  NO COMPILED BODY"; problems.push_back(structure.name+" has no compiled body"); }
        std::cout << (structure.confirmed ? "" : "  [unconfirmed]") << "\n";
      }

      std::cout << "TOGGLES (" << config.field.toggles.size() << ")\n";
      for (const auto& toggle : config.field.toggles) {
        const int body = body_of(toggle.name);
        const int joint = mj_name2id(m, mjOBJ_JOINT, (toggle.name+"_hinge").c_str());
        // Blades sweep a circle of the bar's half diagonal, so the standoff has to
        // beat that or the bar starts the match inside the perimeter.
        const double sweep = std::hypot(toggle.size_m[1], toggle.size_m[2])/2;
        double standoff = 1e9;
        for (int axis = 0; axis < 2; ++axis) standoff = std::min(standoff, wall_face - std::abs(toggle.position_m[axis]));
        std::cout << "  " << toggle.name << (toggle.rotary ? "  rotary" : "  hinged")
                  << "  axis (" << toggle.axis[0] << ", " << toggle.axis[1] << ", " << toggle.axis[2] << ")"
                  << "  at (" << toggle.position_m[0] << ", " << toggle.position_m[1] << ", " << toggle.position_m[2] << ")"
                  << "  length " << toggle.size_m[0] << "  blade sweep " << sweep
                  << "  wall standoff " << standoff << (standoff < sweep ? "  *** BLADES REACH THE WALL ***" : "")
                  << "  mass " << toggle.mass_kg << "  damping " << toggle.damping_nm_s
                  << "  start " << toggle.start_angle_deg << " deg"
                  << (joint >= 0 && m->jnt_limited[joint] ? "  limited" : "  free-spinning")
                  << (body >= 0 ? "" : "  NO COMPILED BODY")
                  << (toggle.confirmed ? "" : "  [unconfirmed]") << "\n";
        if (standoff < sweep) problems.push_back(toggle.name+" blades sweep into the perimeter wall");
        if (body < 0) problems.push_back(toggle.name+" has no compiled body");
      }

      std::cout << "LOADERS\n";
      int loader_index = 0;
      for (const auto& structure : config.field.structures) {
        if (structure.shape != "override_loader") continue;
        const int body = body_of(structure.name);
        const int joint = mj_name2id(m, mjOBJ_JOINT, (structure.name+"_slide").c_str());
        // A Loader sits against one wall, so its clearance is measured against the
        // nearer face, not along the diagonal.
        const double clearance = wall_face - std::max(std::abs(structure.position_m[0]), std::abs(structure.position_m[1]));
        std::cout << "  " << structure.name << "  at (" << structure.position_m[0] << ", "
                  << structure.position_m[1] << ", " << structure.position_m[2] << ")"
                  << "  chute base " << world_position(body,2) << " m, top " << structure.size_m[2] << " m"
                  << "  nearer-wall clearance " << clearance << " m";
        if (joint >= 0)
          std::cout << "  travel " << m->jnt_range[2*joint] << " to " << m->jnt_range[2*joint+1] << " m";
        else { std::cout << "  NO SLIDE JOINT"; problems.push_back(structure.name+" has no slide joint"); }
        // Stock is indexed by Loader, not by position in the structure list.
        std::cout << "  stock " << sim.match_stock(loader_index, false) << " Pins / "
                  << sim.match_stock(loader_index, true) << " Cups\n";
        ++loader_index;
      }

      std::cout << "PIECES\n";
      std::map<std::string,int> on_field, reserves;
      std::map<std::string,int> colours;
      int free_joints = 0, missing = 0;
      for (size_t i = 0; i < config.field.pieces.size(); ++i) {
        const auto& piece = config.field.pieces[i];
        (piece.match_load ? reserves : on_field)[piece.type]++;
        if (piece.type == "pin") colours[piece.bottom_color+"/"+piece.top_color]++;
        const int body = body_of("piece"+std::to_string(i));
        if (body < 0) { ++missing; continue; }
        for (int j = m->body_jntadr[body]; j < m->body_jntadr[body] + m->body_jntnum[body]; ++j)
          if (m->jnt_type[j] == mjJNT_FREE) ++free_joints;
      }
      for (const auto& [type, count] : on_field)
        std::cout << "  on field  " << type << "  " << count << "\n";
      for (const auto& [type, count] : reserves)
        std::cout << "  reserve   " << type << "  " << count << "\n";
      for (const auto& [pattern, count] : colours)
        std::cout << "  Pin halves " << pattern << "  " << count << "\n";
      std::cout << "  total " << config.field.pieces.size() << " pieces, " << free_joints
                << " piece free joints in the model, " << missing << " pieces with no body\n";
      if (missing) problems.push_back(std::to_string(missing)+" piece(s) have no compiled body");
      if (free_joints != static_cast<int>(config.field.pieces.size()))
        problems.push_back("the model has "+std::to_string(free_joints)+" piece free joints for "
          +std::to_string(config.field.pieces.size())+" pieces, so the layout and the model disagree");

      // 180-degree rotational symmetry, which is how a VRC field is laid out.
      auto partnered = [](const std::array<double,3>& at, const std::vector<std::array<double,3>>& all){
        for (const auto& other : all)
          if (std::hypot(other[0]+at[0], other[1]+at[1]) < 2e-3 && std::abs(other[2]-at[2]) < 2e-3) return true;
        return false;
      };
      int unmatched_pieces = 0, unmatched_structures = 0;
      std::vector<std::array<double,3>> piece_places, structure_places;
      for (const auto& piece : config.field.pieces) if (!piece.match_load) piece_places.push_back(piece.position_m);
      for (const auto& structure : config.field.structures) structure_places.push_back(structure.position_m);
      for (const auto& at : piece_places) if (!partnered(at, piece_places)) ++unmatched_pieces;
      for (const auto& at : structure_places) if (!partnered(at, structure_places)) ++unmatched_structures;
      std::cout << "SYMMETRY  " << unmatched_pieces << " on-field pieces and " << unmatched_structures
                << " structures without a 180-degree partner\n";
      if (unmatched_pieces) problems.push_back(std::to_string(unmatched_pieces)+" on-field piece(s) have no 180-degree partner");
      if (unmatched_structures) problems.push_back(std::to_string(unmatched_structures)+" structure(s) have no 180-degree partner");

      // Interpenetration at load, which is how the seated-Pin and buried-Toggle
      // errors were both found.
      auto deepest = [&]{
        double worst = 0; std::string pair;
        for (int c = 0; c < d->ncon; ++c) {
          if (d->contact[c].dist >= worst) continue;
          worst = d->contact[c].dist;
          const char* a = mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[d->contact[c].geom[0]]);
          const char* b = mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[d->contact[c].geom[1]]);
          pair = std::string(a?a:"?") + " <-> " + (b?b:"?");
        }
        return std::make_pair(worst, pair);
      };
      const auto spawn = deepest();
      std::cout << "OVERLAP  deepest at load " << spawn.first << " m (" << spawn.second << ")\n";
      // The Cup rows are laid out rim to rim, so touching neighbours read about
      // 2 mm. Anything past that is an authoring error like the seated Pins were.
      if (spawn.first < -.0025) problems.push_back("something overlaps at load by more than touching neighbours do");
      if (tape_geoms && tape_reach > wall_face + 1e-6) problems.push_back("tape reaches past the perimeter wall");
      const int settle_steps = static_cast<int>(std::llround(3.0/config.timestep_s));
      double furthest_drift = 0, fastest = 0;
      std::vector<double> start_height;
      std::vector<int> piece_bodies;
      for (size_t i = 0; i < config.field.pieces.size(); ++i) {
        if (config.field.pieces[i].match_load) continue;
        const int body = body_of("piece"+std::to_string(i));
        if (body < 0) continue;
        piece_bodies.push_back(body);
        start_height.push_back(d->xpos[3*body+2]);
      }
      for (int step = 0; step < settle_steps; ++step) sim.step({});
      for (size_t i = 0; i < piece_bodies.size(); ++i) {
        furthest_drift = std::max(furthest_drift, std::abs(d->xpos[3*piece_bodies[i]+2]-start_height[i]));
        const int dof = m->jnt_dofadr[m->body_jntadr[piece_bodies[i]]];
        fastest = std::max(fastest, std::hypot(d->qvel[dof], d->qvel[dof+1]));
      }
      const auto settled = deepest();
      std::cout << "SETTLING over 3 s  largest height change " << furthest_drift
                << " m, fastest residual " << fastest << " m/s, deepest overlap " << settled.first << " m ("
                << settled.second << ")\n";
      if (furthest_drift > .01) problems.push_back("a starting piece drifts more than 10 mm while settling");
      if (fastest > .01) problems.push_back("the starting field is still creeping after 3 s");
      const auto unconfirmed = config.field.unconfirmed();
      std::cout << "UNCONFIRMED  " << unconfirmed.size() << " element(s):";
      for (const auto& name : unconfirmed) std::cout << ' ' << name;
      std::cout << "\n";
      if (problems.empty()) { std::cout << "FIELD AUDIT PASSED\n"; return 0; }
      std::cout << "FIELD AUDIT FAILED\n";
      for (const auto& problem : problems) std::cout << "  " << problem << "\n";
      return 1;
    }
    std::ofstream csv;
    if (argc > 4) { csv.open(argv[4]); if (!csv) throw std::runtime_error("Could not open CSV output"); vexsim::csv_header(csv, sim.config().wheels.size()); vexsim::csv_row(csv, sim.state()); }
    double grabbed_at = -1,carried_height=0,parallel_at=-1;bool presented_upright=false;int carried_pin=-1,pickup_phase=0;
    // Both scripted routes now steer at a Pin instead of driving blind along +Y.
    // The starting layout puts a Cup with a Pin nested in it straight ahead, and a
    // Cup is twice the width of the 86 mm intake throat, so driving straight just
    // shoves it: the robot has to point its intake at a loose Pin, as a driver would.
    const bool seeking = pickup || route || score_route;
    auto nearest_loose_pin = [&](const vexsim::State& now) {
      int best = -1; double closest = 1e9;
      for (size_t i = 0; i < config.field.pieces.size(); ++i) {
        const auto& piece = config.field.pieces[i];
        if (piece.type != "pin" || piece.match_load) continue;
        const int body = mj_name2id(sim.model(), mjOBJ_BODY, ("piece"+std::to_string(i)).c_str());
        if (body < 0) continue;
        const auto* at = sim.data()->xpos + 3*body;
        // A Pin already sitting in a Goal socket rides well above the tiles, and
        // driving at one only jams the robot against the Goal.
        if (at[2] > .10) continue;
        // The floor intake receives a lying Pin end-first. Standing Pins need
        // to be knocked over first; this acceptance route chooses a loose one.
        if(std::abs(sim.data()->xmat[9*body+8])>.35)continue;
        bool nested = false;
        for (size_t j = 0; j < config.field.pieces.size() && !nested; ++j) {
          if (config.field.pieces[j].type != "cup") continue;
          const int cup = mj_name2id(sim.model(), mjOBJ_BODY, ("piece"+std::to_string(j)).c_str());
          if (cup < 0) continue;
          const auto* seat = sim.data()->xpos + 3*cup;
          nested = std::hypot(at[0]-seat[0], at[1]-seat[1]) < .08;
        }
        if (nested) continue;
        // Reject an approach occupied by an anchored Goal. The closest Pin can
        // have its intake approach inside a Goal; choose another loose Pin.
        const auto* rotation=sim.data()->xmat+9*body;
        double ax=rotation[2],ay=rotation[5];
        if(ax*(at[0]-now.x_m)+ay*(at[1]-now.y_m)<0){ax=-ax;ay=-ay;}
        const double approach_x=at[0]-.27*ax,approach_y=at[1]-.27*ay;
        bool blocked=false;
        for(const auto& structure:config.field.structures)if(structure.shape=="override_goal"&&
          std::hypot(approach_x-structure.position_m[0],approach_y-structure.position_m[1])<.36)blocked=true;
        if(blocked)continue;
        const double range = std::hypot(at[0]-now.x_m, at[1]-now.y_m);
        if (range < closest) { closest = range; best = static_cast<int>(i); }
      }
      return best;
    };
    // Point the intake at a target and close on it. Heading 0 faces +Y, so the
    // robot's forward axis is (-sin yaw, cos yaw) and its right axis (cos yaw, sin yaw).
    auto drive_at = [&](const vexsim::State& now, int piece) {
      vexsim::Command out{};
      if(piece<0)return out;
      const int body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(piece)).c_str());
      const auto* at=sim.data()->xpos+3*body;const auto* rotation=sim.data()->xmat+9*body;
      double ax=rotation[2],ay=rotation[5];const double norm=std::hypot(ax,ay);
      if(norm<.8)return out;ax/=norm;ay/=norm;
      if(ax*(at[0]-now.x_m)+ay*(at[1]-now.y_m)<0){ax=-ax;ay=-ay;}
      const double desired=std::atan2(-config.claw.floor_intake_direction*ax,config.claw.floor_intake_direction*ay);
      const double error=std::remainder(desired-now.heading_rad,2*vexsim::pi);
      const double approach_x=at[0]-.27*ax,approach_y=at[1]-.27*ay;
      const double side_error=ay*(now.x_m-at[0])-ax*(now.y_m-at[1]);
      const bool lined_up=std::abs(error)<vexsim::radians(2)&&std::abs(side_error)<.002;
      const double dx=(lined_up?at[0]-.12*ax:approach_x)-now.x_m;
      const double dy=(lined_up?at[1]-.12*ay:approach_y)-now.y_m;
      out.turn=std::clamp(2.5*error,-.5,.5);
      out.strafe=std::clamp(2*(std::cos(now.heading_rad)*dx+std::sin(now.heading_rad)*dy),-.4,.4);
      out.forward=std::clamp(2*(-std::sin(now.heading_rad)*dx+std::cos(now.heading_rad)*dy),-.3,.3);
      // Turn before translating, then align laterally before entering the
      // 86 mm throat: an 80.3 mm flange leaves only 3 mm per side.
      if(std::abs(error)>vexsim::radians(2))out.forward=out.strafe=0;
      else if(std::abs(side_error)>.002&&config.claw.floor_intake_direction*out.forward>0)out.forward=0;
      out.intake=1;out.wrist_pose=vexsim::WristPose::Perpendicular;
      return out;
    };
    int target = -1;double score_heading=0,score_ejected=-1,score_goal_support=0;
    bool score_raised=false;
    // The Toggle leg backs the rear rollers into the nearest Toggle. Driving a
    // fixed heading only measured whatever the robot happened to be pointing at,
    // and every Toggle read the same spurious angle before the wall standoff was
    // corrected, so the leg now steers at a named element.
    auto back_into_toggle = [&](const vexsim::State& now) {
      vexsim::Command out{};
      out.intake = 1;
      int best = -1; double closest = 1e9;
      for (size_t t = 0; t < config.field.toggles.size(); ++t) {
        const auto& at = config.field.toggles[t].position_m;
        const double range = std::hypot(at[0]-now.x_m, at[1]-now.y_m);
        if (range < closest) { closest = range; best = static_cast<int>(t); }
      }
      if (best < 0) { out.forward = -.4; return out; }
      const auto& at = config.field.toggles[best].position_m;
      const double dx = at[0]-now.x_m, dy = at[1]-now.y_m, range = std::hypot(dx, dy);
      if (range < 1e-6) return out;
      const double ahead = (-std::sin(now.heading_rad)*dx + std::cos(now.heading_rad)*dy)/range;
      const double beside = ( std::cos(now.heading_rad)*dx + std::sin(now.heading_rad)*dy)/range;
      // Reversing flips the sign of the yaw-induced lateral change, so the
      // steering gain is positive here where drive_at's is negative.
      out.turn = std::clamp(2.5*beside, -.5, .5);
      out.forward = ahead < -.9 ? -.5 : ahead < -.5 ? -.25 : 0;
      return out;
    };
    // Route bookkeeping. Every number printed at the end comes from one of these.
    int loaded_pins = 0, stock_before = 0; double loader_raised_at = -1, ejected_at = -1, peak_lift_m = 0;
    std::vector<int> toggle_joint; std::vector<double> toggle_peak_deg;
    if (route) {
      stock_before = sim.match_stock(0, false);
      for (const auto& t : config.field.toggles) {
        toggle_joint.push_back(mj_name2id(sim.model(), mjOBJ_JOINT, (t.name + "_hinge").c_str()));
        toggle_peak_deg.push_back(0);
      }
    }
    const auto start = std::chrono::steady_clock::now();
    const auto steps = static_cast<std::uint64_t>(std::llround(seconds/config.timestep_s));
    for (std::uint64_t i = 0; i < steps; ++i) {
      auto drive = command;
      const double now = static_cast<double>(i)*config.timestep_s;
      if (now < .25) drive = {};
      // A closed-loop approach-intake-lift-present cycle: it drives until the
      // claw actually has a piece, then works from that, rather than on a timer.
      if (pickup) {
        const auto now_state = sim.state();
        drive = {};
        if (now < .25) {
          // Settle.
        } else if (!now_state.mechanisms.held && grabbed_at < 0) {
          if (target < 0) target = nearest_loose_pin(now_state);
          if(cycle){drive.intake=1;drive.wrist_pose=vexsim::WristPose::Perpendicular;}
          else drive = drive_at(now_state, target);
        } else {
          if (grabbed_at < 0) grabbed_at = now;
          // Clear the bottom hardware, rotate before the fixed tower brace,
          // then raise the upright payload. Solid CAD braces remain active.
          drive.intake = 1;
          if(pickup_phase==0){
            drive.lift=1;
            if(now_state.mechanisms.lift_height_m>=.095)pickup_phase=1;
          }else{
            drive.wrist_pose=vexsim::WristPose::Parallel;
            if(pickup_phase==1 && std::abs(now_state.mechanisms.claw_angle_deg)<2){pickup_phase=2;parallel_at=now;}
            if(pickup_phase==2){
              if(now-parallel_at<2.2)drive.lift=1;
              else pickup_phase=3;
            }
            if(pickup_phase==3)drive.intake=-1;
          }
        }
      }
      if (score_route) {
        const auto now_state = sim.state();drive = {};
        if(now >= .25 && grabbed_at < 0 && !now_state.mechanisms.held){
          if(target < 0)target=nearest_loose_pin(now_state);
          drive=drive_at(now_state,target);
        }else if(now >= .25 && (now_state.mechanisms.held || grabbed_at >= 0)){
          if(grabbed_at < 0){grabbed_at=now;score_heading=now_state.heading_rad;}
          drive.intake=1;
          if(now_state.mechanisms.lift_height_m<.10){drive.lift=1;drive.wrist_pose=vexsim::WristPose::Perpendicular;}
          else {
            drive.wrist_pose=vexsim::WristPose::Parallel;
            if(std::abs(now_state.mechanisms.claw_angle_deg)<3){
              // Raise clear of the Goal shell, then come back down to the rim
              // before releasing. Ejecting from the top of the lift drops the Pin
              // 240 mm onto the socket and it bounces off the rim as often as it
              // seats; releasing near the rim is what makes it go in.
              if(now_state.mechanisms.lift_height_m<.29&&!score_raised)drive.lift=1;
              else if(score_ejected<0){
                score_raised=true;
                const int body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(target)).c_str());
                const auto* pin=sim.data()->xpos+3*body;
                const auto& goal=score_goal_position;
                const double dx=goal[0]-pin[0],dy=goal[1]-pin[1];
                // Square up to the Goal face rather than holding the heading the
                // Pin happened to be grabbed at. The casing is axis-aligned, so a
                // face-on bumper stops 71.25 mm from the socket axis while a
                // corner-on one stops 100.8 mm away, and the claw overhang is set
                // for the face-on case.
                const double to_goal=std::atan2(goal[1]-now_state.y_m,goal[0]-now_state.x_m);
                const double square=std::round(to_goal/(vexsim::pi/2))*(vexsim::pi/2)-vexsim::pi/2;
                const double heading_error=std::remainder(square-now_state.heading_rad,2*vexsim::pi);
                drive.turn=std::clamp(2*heading_error,-.35,.35);
                // Proportional effort alone stalls the last few centimetres: at a
                // 30 mm offset a 1.5 gain asks for 0.045, which does not overcome
                // the drivetrain's own friction, so the route used to grind to a
                // halt just outside the alignment window and never release. Keep a
                // floor under the effort while the offset is still open, the way
                // the autonomous score step does.
                const double range=std::hypot(dx,dy);
                // Finish squaring before translating. Turning and closing in at the
                // same time swings the payload off the socket as the heading moves.
                const bool squared=std::abs(heading_error)<vexsim::pi/60;
                if(squared){
                  const double effort=std::clamp(range/.12,.28,1.0)*.4;
                  drive.strafe=(std::cos(now_state.heading_rad)*dx+std::sin(now_state.heading_rad)*dy)/std::max(range,1e-6)*effort;
                  drive.forward=(-std::sin(now_state.heading_rad)*dx+std::cos(now_state.heading_rad)*dy)/std::max(range,1e-6)*effort;
                }
                // Lowering swings the payload forward, so it happens before the
                // last centimetres are closed rather than after.
                // "Low enough" means the carriage has stopped coming down, not
                // that it reached zero: carrying with the claw parallel the lift
                // bottoms against its own hardware around 100 mm, which leaves the
                // payload about 46 mm over a tall Goal's rim. Waiting for zero here
                // deadlocked the route with the Pin held half a metre out.
                const bool stalled=now-grabbed_at>1.0&&now_state.mechanisms.lift_speed_m_s>-.002;
                const bool low_enough=now_state.field.nearest_goal_clearance_m<=.050||
                  now_state.mechanisms.lift_height_m<=.003||(score_raised&&stalled);
                if(squared&&!low_enough){drive.lift=-1;drive.forward=drive.strafe=0;}
                else if(range<.02 && now_state.field.goal_aligned && squared && low_enough &&
                  std::abs(now_state.yaw_rate_rad_s)<.05 &&
                  std::hypot(now_state.vx_m_s,now_state.vy_m_s)<.05){
                  drive.forward=drive.strafe=0;drive.intake=-1;score_ejected=now;}
              }
            }
          }
          if(score_ejected>=0)drive.intake=now-score_ejected<.5?-1:0;
        }
      }
      if (route) {
        const auto now_state = sim.state();
        drive = {};
        // A Loader cycle runs on its own clock beside the driving, because that
        // is how a match load happens: the driver never stops to watch it.
        if (now >= .25 && loader_raised_at < 0) { sim.toggle_loader(0); loader_raised_at = now; }
        else if (loader_raised_at > 0 && now - loader_raised_at > .75 && loaded_pins == 0) {
          if (sim.introduce_match_load(0, false)) ++loaded_pins;
        } else if (loaded_pins > 0 && now - loader_raised_at > 1.25 && loader_raised_at > 0) {
          sim.toggle_loader(0); loader_raised_at = -1;
        }
        if (now < .25) {
          // Settle.
        } else if (!now_state.mechanisms.held && grabbed_at < 0 && now < 18) {
          if (target < 0) target = nearest_loose_pin(now_state);
          drive = drive_at(now_state, target);
        } else if (now_state.mechanisms.held || grabbed_at > 0) {
          if (grabbed_at < 0) grabbed_at = now;
          const double since = now - grabbed_at;
          if (since < 2.2) { drive.intake = 1; drive.lift = 1; }
          else if (since < 3.4) { drive.intake = 1; drive.wrist_pose=vexsim::WristPose::Parallel; }
          else if (since < 4.2) { drive.intake = -1; if (ejected_at < 0) ejected_at = now; }
          // Intake off from here, so the ejected Pin stays ejected and the
          // Toggle leg measures the rear rollers rather than a second pickup.
          else { drive = back_into_toggle(now_state); drive.wrist_pose=vexsim::WristPose::Perpendicular; }
        } else {
          // The claw never closed within its window; still drive the Toggle leg
          // so one failure does not silently drop the rest of the route.
          drive = back_into_toggle(now_state);
        }
        peak_lift_m = std::max(peak_lift_m, now_state.mechanisms.lift_height_m);
        for (size_t t = 0; t < toggle_joint.size(); ++t) if (toggle_joint[t] >= 0)
          toggle_peak_deg[t] = std::max(toggle_peak_deg[t],
            std::abs(sim.data()->qpos[sim.model()->jnt_qposadr[toggle_joint[t]]]) * 180 / 3.14159265358979323846);
      }
      if ((mode == "coast" || mode == "brake") && static_cast<double>(i)*config.timestep_s >= 1) {
        drive = {}; sim.set_brake(mode == "brake");
      }
      sim.step(drive);
      if(score_route&&score_ejected>=0&&target>=0){
        const int pin_body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(target)).c_str());
        const int goal_body=mj_name2id(sim.model(),mjOBJ_BODY,"goal_6");
        for(int k=0;k<sim.data()->ncon;++k){const auto& contact=sim.data()->contact[k];
          const int first=sim.model()->geom_bodyid[contact.geom[0]],second=sim.model()->geom_bodyid[contact.geom[1]];
          if((first==pin_body&&second==goal_body)||(first==goal_body&&second==pin_body)){
            mjtNum force[6]{};mj_contactForce(sim.model(),sim.data(),k,force);
            score_goal_support=std::max(score_goal_support,double(force[0]));
          }
        }
      }
      if(cycle&&sim.held_pin()>=0){
        carried_pin=sim.held_pin();
        const int body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(sim.held_pin())).c_str());
        carried_height=std::max(carried_height,sim.data()->xpos[3*body+2]);
        if(std::abs(sim.state().mechanisms.claw_angle_deg)<2&&std::abs(sim.data()->xmat[9*body+8])>.9)presented_upright=true;

      }
      if (csv && sim.ticks()%static_cast<std::uint64_t>(config.control_ticks()) == 0) vexsim::csv_row(csv, sim.state());
    }
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    const auto& profile = sim.step_profile();
    if (profile.steps) {
      const double per = 1000.0/static_cast<double>(profile.steps);
      std::cout << "per-step ms: traction=" << profile.traction_s*per << " grip=" << profile.grip_s*per
        << " score=" << profile.score_s*per << " mechanisms=" << profile.mechanism_s*per
        << " mj_step1=" << profile.collision_s*per << " mj_step2=" << profile.mujoco_s*per << " steps=" << profile.steps << '\n';
      // MuJoCo's own phase timers need an mjcb_time callback whose overhead
      // distorts what it measures: installing one cost 65% of realtime factor on
      // this host and produced inconsistent totals, so it is deliberately absent.
      std::cout << "  contacts=" << sim.data()->ncon << " awake trees=" << sim.data()->ntree_awake
        << " of " << sim.model()->ntree << '\n';
    }
    const auto s = sim.state();
    if(cycle){
      if(grabbed_at<0||carried_height<.4||!presented_upright||sim.held_pin()>=0)
        throw std::runtime_error("mechanics-cycle: capture="+std::to_string(grabbed_at)+" height="+std::to_string(carried_height)+" upright="+std::to_string(presented_upright)+" final-held="+std::to_string(sim.held_pin()));
      const int body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(carried_pin)).c_str());
      const int site=mj_name2id(sim.model(),mjOBJ_SITE,"claw_grip");
      const double separation=mju_dist3(sim.data()->xpos+3*body,sim.data()->site_xpos+3*site);
      if(separation<.2)throw std::runtime_error("mechanics-cycle: released Pin remains trapped at the claw");
      std::cout<<"PASS mechanics-cycle: capture, carry to "<<carried_height<<"m, wrist presentation and physical release; separation "<<separation<<"m\n";
    }
    if(seeking){
      std::cout<<"pickup: target="<<target<<" capture="<<grabbed_at<<"s";
      if(target>=0){
        const int body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(target)).c_str());
        const auto* p=sim.data()->xpos+3*body;const auto* r=sim.data()->xmat+9*body;
        std::cout<<" final Pin="<<p[0]<<','<<p[1]<<','<<p[2]<<" axis="<<r[2]<<','<<r[5]<<','<<r[8];
      }
      std::cout<<'\n';
      if(mode=="pickup"&&grabbed_at<0)throw std::runtime_error("pickup route did not capture an untouched-field Pin");
    }
    if(score_route){
      if(target<0||grabbed_at<0||score_ejected<0||sim.held_pin()>=0)
        throw std::runtime_error("score-route did not capture and physically release a Skills Pin");
      const int body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(target)).c_str());
      const auto* pin=sim.data()->xpos+3*body;
      const double offset=std::hypot(pin[0]-score_goal_position[0],pin[1]-score_goal_position[1]);
      const double seat_height=pin[2]-score_goal_position[2]-score_goal->size_m[2];
      const int free_dof=sim.model()->jnt_dofadr[sim.model()->body_jntadr[body]];
      if(offset>.025||seat_height<.003||seat_height>.04||
         std::abs(sim.data()->xmat[9*body+8])<.95||
         std::abs(sim.data()->qvel[free_dof+2])>.05||score_goal_support<.02||
         sim.data()->warning[mjWARN_BADQACC].number>0)
        throw std::runtime_error("score-route settlement: offset="+std::to_string(offset)+" height="+std::to_string(pin[2])+" upright="+std::to_string(sim.data()->xmat[9*body+8])+" support="+std::to_string(score_goal_support));
      std::cout<<"PASS score-route: untouched Skills Pin captured at "<<grabbed_at
        <<"s, ejected at "<<score_ejected<<"s, settled on goal_6 at "
        <<pin[0]<<','<<pin[1]<<','<<pin[2]<<"m, offset="<<offset<<"m peak Goal contact="<<score_goal_support<<"N\n";
    }
    if (route) {
      std::cout << "route: match_loads=" << loaded_pins << " loader0_stock " << stock_before << "->"
        << sim.match_stock(0, false) << " capture=" << grabbed_at << "s eject=" << ejected_at
        << "s peak_lift=" << peak_lift_m << "m\n  toggles:";
      for (size_t t = 0; t < toggle_peak_deg.size(); ++t)
        std::cout << ' ' << config.field.toggles[t].name << '=' << toggle_peak_deg[t] << "deg";
      std::cout << '\n';
    }
    if(sim.model()->opt.enableflags & mjENBL_SLEEP)
      std::cout << "awake_trees=" << sim.data()->ntree_awake << " of " << sim.model()->ntree << "\n";
    if (config.lift.enabled)
      std::cout << "lift=" << s.mechanisms.lift_height_m << "m claw=" << s.mechanisms.claw_angle_deg
        << "deg held=" << s.mechanisms.held << '\n';
    if (config.has_field)
      std::cout << "score red=" << s.field.points_red << " blue=" << s.field.points_blue
        << " pieces_scored=" << s.field.scored << " of " << s.field.pieces << '\n';
    if (config.has_field && s.field.official && s.field.official_skills_rules)
      std::cout << "official skills (manual 2.1 RSC3) score=" << s.field.official_skills;
    else if (config.has_field && s.field.official)
      std::cout << "official (manual 2.1 SC2-SC6) red=" << s.field.official_red << " blue=" << s.field.official_blue;
    if (config.has_field && s.field.official)
      std::cout
        << " placed_pins=" << s.field.placed_pins << " placed_cups=" << s.field.placed_cups << " unowned_yellow_halves="
        << s.field.yellow_unowned << " midfield_robots=" << s.field.midfield_robots << " toggles="
        << std::string(s.field.toggle_set.begin(), s.field.toggle_set.end()) << '\n';
    std::cout << "time=" << s.time_s << "s x=" << s.x_m << "m y=" << s.y_m << "m yaw=" << s.heading_rad
      << "rad speed=" << std::hypot(s.vx_m_s,s.vy_m_s) << "m/s wall=" << wall << "s realtime_factor=" << s.time_s/wall << '\n';
    if (csv && !csv.good()) throw std::runtime_error("CSV write failed");
  } catch (const std::exception& e) { std::cerr << "ERROR: " << e.what() << '\n'; return 1; }
}
