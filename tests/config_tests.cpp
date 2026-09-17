#include "vexsim/config.hpp"
#include <functional>
#include <fstream>
#include <filesystem>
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
    rejects([](auto& v) { v.drive_keys[0] = 'R'; });
    rejects([](auto& v) { for(auto& w:v.wheels)w.drive_angle_deg=0; });
    const auto temp=std::filesystem::temp_directory_path()/"vexsim-config-test.json";
    auto reject_file=[&](const std::string& contents,const std::string& expected){
      {std::ofstream out(temp);out<<contents;}
      std::string error;
      try{(void)vexsim::load_config(temp);}catch(const std::exception& e){error=e.what();}
      std::filesystem::remove(temp);
      if(error.find(expected)==std::string::npos || error.find(temp.string())==std::string::npos)
        throw std::runtime_error("configuration error must include filename and reason: "+expected);
    };
    reject_file("{broken", "parse_error");
    reject_file("{\"schema_version\":2}", "schema_version");
    reject_file("{\"schema_version\":1.5}", "integer 1");
    reject_file("{\"schema_version\":1}", "drivetrain_type");
    try{(void)vexsim::load_config(temp);throw std::runtime_error("missing profile accepted");}
    catch(const std::exception& e){if(std::string(e.what()).find("could not open file")==std::string::npos)throw;}
    std::cout << "PASS: profile and physical parameter validation\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
