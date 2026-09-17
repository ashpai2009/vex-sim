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
    rejects([](auto& v) { v.com_offset_m[2] = v.height_m*1.01; });
    rejects([](auto& v) { v.com_offset_m[0] = std::numeric_limits<double>::infinity(); });
    rejects([](auto& v) { v.has_chassis_inertia = true; v.chassis_inertia_kg_m2 = {0.1,0.1,0.1}; v.chassis_inertia_kg_m2[2] = -1; });
    rejects([](auto& v) { v.has_chassis_inertia = true; v.chassis_inertia_kg_m2 = {0.01,0.01,0.5}; });
    rejects([](auto& v) { v.has_chassis_inertia = true; v.chassis_inertia_kg_m2 = {1e4,1e4,1e4}; });
    rejects([](auto& v) { v.collision_boxes.assign(9, {{0.1,0.1,0.1},{0,0,0}}); });
    rejects([](auto& v) { v.collision_boxes = {{{0.1,0.1,0.1},{0,0,-0.09}}}; });
    rejects([](auto& v) { v.collision_boxes = {{{0.1,0,0.1},{0,0,0.1}}}; });
    rejects([](auto& v) { v.collision_boxes = {{{0.1,0.1,0.1},{0,0,-5}}}; });
    rejects([](auto& v) { v.physics_threads=0; });
    rejects([](auto& v) { v.physics_threads=9; });
    { auto threaded=c;threaded.physics_threads=4;threaded.validate(); }
    rejects([](auto& v) { v.height_m = 0.3; });  // Default proxy reaches below the wheels.
    rejects([](auto& v) { v.provisional.assign(33, "mass_kg"); });
    rejects([](auto& v) { v.provisional = {""}; });
    { auto ok = c; ok.collision_boxes = {{{0.2,0.2,0.05},{0,0,-0.02}},{{0.1,0.1,0.1},{0,0,0.1}}}; ok.validate(); }
    { auto ok = c; ok.com_offset_m = {0.01,-0.02,0.03}; ok.has_chassis_inertia = true;
      ok.chassis_inertia_kg_m2 = {0.06,0.07,0.09}; ok.provisional = {"mass_kg","com_offset_m"}; ok.validate(); }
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
