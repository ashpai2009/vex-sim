#include "vexsim/config.hpp"
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
int main(int argc, char** argv) {
  try {
    if (argc != 2) throw std::runtime_error("expected profile path");
    auto c = vexsim::load_config(argv[1]);
    if (c.control_ticks() != 5) throw std::runtime_error("control tick conversion");
    auto rejects = [&](std::function<void(vexsim::Config&)> mutate) {
      auto bad = c; mutate(bad);
      try { bad.validate(); } catch (const std::exception&) { return; }
      throw std::runtime_error("invalid configuration accepted");
    };
    rejects([](auto& v) { v.mass_kg = -1; });
    rejects([](auto& v) { v.mass_kg = 0.1; });
    rejects([](auto& v) { v.wheel_radius_m = 0; });
    rejects([](auto& v) { v.drive_friction = std::numeric_limits<double>::quiet_NaN(); });
    rejects([](auto& v) { v.control_period_s = 0.009; });
    rejects([](auto& v) { v.drive_keys[1] = v.drive_keys[0]; });
    std::cout << "PASS: profile and physical parameter validation\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
