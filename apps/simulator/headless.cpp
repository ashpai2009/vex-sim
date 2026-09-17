#include "vexsim/simulation.hpp"
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
int main(int argc, char** argv) {
  try {
    if (argc < 2 || argc > 5) throw std::runtime_error("Usage: vex-sim-headless PROFILE [forward|strafe|turn|coast|brake|idle|lift|claw|intake|pickup] [seconds] [output.csv]");
    auto config = vexsim::load_config(argv[1]);
    if(config.cad_preview)throw std::runtime_error("CAD preview has no verified physics mapping; headless driving is disabled");
    const std::string mode = argc > 2 ? argv[2] : "forward";
    const double seconds = argc > 3 ? std::stod(argv[3]) : 2;
    if (!std::isfinite(seconds) || seconds <= 0 || seconds > 3600) throw std::runtime_error("seconds must be in (0, 3600]");
    vexsim::Command command{};
    const bool pickup = mode == "pickup";
    if (mode == "forward" || mode == "coast" || mode == "brake") command.forward = .65;
    else if (mode == "strafe") command.strafe = .65;
    else if (mode == "turn") command.turn = .5;
    else if (mode == "lift") command.lift = 1;
    else if (mode == "claw") command.claw = 1;
    else if (mode == "intake") command.intake = 1;
    else if (mode != "idle" && !pickup) throw std::runtime_error("Unknown test mode: " + mode);
    if ((mode == "lift" || mode == "claw" || pickup) && !config.lift.enabled)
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
    vexsim::Simulation sim(config);
    std::ofstream csv;
    if (argc > 4) { csv.open(argv[4]); if (!csv) throw std::runtime_error("Could not open CSV output"); vexsim::csv_header(csv); vexsim::csv_row(csv, sim.state()); }
    double grabbed_at = -1;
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
          drive.forward = .4; drive.intake = 1;
          } else {
          if (grabbed_at < 0) grabbed_at = now;
          drive.intake = 1;
          if (now - grabbed_at < 2.2) drive.lift = 1;
          else if (now - grabbed_at < 3.4) drive.claw = 1;
          else drive.intake = -1;
        }
      }
      if ((mode == "coast" || mode == "brake") && static_cast<double>(i)*config.timestep_s >= 1) {
        drive = {}; sim.set_brake(mode == "brake");
      }
      sim.step(drive);
      if (csv && sim.ticks()%static_cast<std::uint64_t>(config.control_ticks()) == 0) vexsim::csv_row(csv, sim.state());
    }
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    const auto s = sim.state();
    if(sim.model()->opt.enableflags & mjENBL_SLEEP)
      std::cout << "awake_trees=" << sim.data()->ntree_awake << " of " << sim.model()->ntree << "\n";
    if (config.lift.enabled)
      std::cout << "lift=" << s.mechanisms.lift_height_m << "m claw=" << s.mechanisms.claw_angle_deg
        << "deg held=" << s.mechanisms.held << '\n';
    if (config.has_field)
      std::cout << "score red=" << s.field.points_red << " blue=" << s.field.points_blue
        << " pieces_scored=" << s.field.scored << " of " << s.field.pieces << '\n';
    std::cout << "time=" << s.time_s << "s x=" << s.x_m << "m y=" << s.y_m << "m yaw=" << s.heading_rad
      << "rad speed=" << std::hypot(s.vx_m_s,s.vy_m_s) << "m/s wall=" << wall << "s realtime_factor=" << s.time_s/wall << '\n';
    if (csv && !csv.good()) throw std::runtime_error("CSV write failed");
  } catch (const std::exception& e) { std::cerr << "ERROR: " << e.what() << '\n'; return 1; }
}
