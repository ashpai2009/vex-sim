#include "vexsim/simulation.hpp"
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
int main(int argc, char** argv) {
  try {
    if (argc < 2 || argc > 5) throw std::runtime_error("Usage: vex-sim-headless PROFILE [forward|strafe|turn|coast|brake|idle] [seconds] [output.csv]");
    auto config = vexsim::load_config(argv[1]);
    if(config.cad_preview)throw std::runtime_error("CAD preview has no verified physics mapping; headless driving is disabled");
    const std::string mode = argc > 2 ? argv[2] : "forward";
    const double seconds = argc > 3 ? std::stod(argv[3]) : 2;
    if (!std::isfinite(seconds) || seconds <= 0 || seconds > 3600) throw std::runtime_error("seconds must be in (0, 3600]");
    vexsim::Command command{};
    if (mode == "forward" || mode == "coast" || mode == "brake") command.forward = .65;
    else if (mode == "strafe") command.strafe = .65;
    else if (mode == "turn") command.turn = .5;
    else if (mode != "idle") throw std::runtime_error("Unknown test mode: " + mode);
    vexsim::Simulation sim(config);
    std::ofstream csv;
    if (argc > 4) { csv.open(argv[4]); if (!csv) throw std::runtime_error("Could not open CSV output"); vexsim::csv_header(csv); vexsim::csv_row(csv, sim.state()); }
    const auto start = std::chrono::steady_clock::now();
    const auto steps = static_cast<std::uint64_t>(std::llround(seconds/config.timestep_s));
    for (std::uint64_t i = 0; i < steps; ++i) {
      auto drive = command;
      if (static_cast<double>(i)*config.timestep_s < .25) drive = {};
      if ((mode == "coast" || mode == "brake") && static_cast<double>(i)*config.timestep_s >= 1) {
        drive = {}; sim.set_brake(mode == "brake");
      }
      sim.step(drive);
      if (csv && sim.ticks()%static_cast<std::uint64_t>(config.control_ticks()) == 0) vexsim::csv_row(csv, sim.state());
    }
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    const auto s = sim.state();
    std::cout << "time=" << s.time_s << "s x=" << s.x_m << "m y=" << s.y_m << "m yaw=" << s.heading_rad
      << "rad speed=" << std::hypot(s.vx_m_s,s.vy_m_s) << "m/s wall=" << wall << "s realtime_factor=" << s.time_s/wall << '\n';
    if (csv && !csv.good()) throw std::runtime_error("CSV write failed");
  } catch (const std::exception& e) { std::cerr << "ERROR: " << e.what() << '\n'; return 1; }
}
