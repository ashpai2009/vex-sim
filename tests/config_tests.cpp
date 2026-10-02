#include "vexsim/config.hpp"
#include <json.hpp>
#include <functional>
#include <fstream>
#include <filesystem>
#include <iostream>
#include <limits>
#include <sstream>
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
    rejects([](auto& v) { v.wheels[0].tread = "mystery"; });
    rejects([](auto& v) { v.drive_friction = std::numeric_limits<double>::quiet_NaN(); });
    rejects([](auto& v) { v.control_period_s = 0.009; });
    rejects([](auto& v) { v.drive_keys[1] = v.drive_keys[0]; });
    rejects([](auto& v) { v.drive_keys[0] = 'R'; });
    // T selects the station camera and M switches the match-load type, so a
    // profile must not be able to bind either to a drive or mechanism control.
    // One smart port, one device: the IMU cannot sit on a motor's port.
    rejects([](auto& v) {
      v.imu.enabled = true; v.imu.port = 7;
      v.motors.push_back({"probe","lift",7,false,200});
    });
    rejects([](auto& v) { v.drive_keys[0] = 'T'; });
    rejects([](auto& v) { v.mechanism_keys[0] = 'T'; });
    rejects([](auto& v) { v.drive_keys[0] = 'M'; });
    rejects([](auto& v) { v.mechanism_keys[0] = 'M'; });
    rejects([](auto& v) { for(auto& w:v.wheels)w.drive_angle_deg=0; });
    rejects([](auto& v) { v.com_offset_m[2] = v.height_m*1.01; });
    rejects([](auto& v) { v.com_offset_m[0] = std::numeric_limits<double>::infinity(); });
    rejects([](auto& v) { v.has_chassis_inertia = true; v.chassis_inertia_kg_m2 = {0.1,0.1,0.1}; v.chassis_inertia_kg_m2[2] = -1; });
    rejects([](auto& v) { v.has_chassis_inertia = true; v.chassis_inertia_kg_m2 = {0.01,0.01,0.5}; });
    rejects([](auto& v) { v.has_chassis_inertia = true; v.chassis_inertia_kg_m2 = {1e4,1e4,1e4}; });
    rejects([](auto& v) { v.collision_boxes.assign(65, {{0.1,0.1,0.1},{0,0,0}}); });
    rejects([](auto& v) { v.collision_boxes = {{{0.1,0.1,0.1},{0,0,-0.09}}}; });
    rejects([](auto& v) { v.collision_boxes = {{{0.1,0,0.1},{0,0,0.1}}}; });
    rejects([](auto& v) { v.collision_boxes = {{{0.1,0.1,0.1},{0,0,-5}}}; });
    rejects([](auto& v) { v.collision_boxes = {{{.1,.1,.1},{0,0,.1},std::numeric_limits<double>::quiet_NaN()}}; });
    rejects([](auto& v) { v.collision_boxes = {{{.1,.1,.1},{0,0,.1},361}}; });
    {auto oriented=c;oriented.collision_boxes={{{.3,.02,.025},{0,0,.05},45}};oriented.validate();}
    rejects([](auto& v) { v.claw.enabled=true;v.claw.reach_extension_m=.16; });
    rejects([](auto& v) { v.claw.enabled=true;v.claw.reach_extension_m=-.01; });
    rejects([](auto& v) { v.claw.enabled=true;v.claw.reach_extension_m=std::numeric_limits<double>::infinity(); });
    rejects([](auto& v) { v.physics_threads=0; });
    rejects([](auto& v) { v.physics_threads=9; });
    { auto threaded=c;threaded.physics_threads=4;threaded.validate(); }
    rejects([](auto& v) { v.sleep_tolerance=0; });
    rejects([](auto& v) { v.sleep_tolerance=-1; });
    rejects([](auto& v) { v.sleep_tolerance=.2; });
    rejects([](auto& v) { v.sleep_tolerance=std::numeric_limits<double>::quiet_NaN(); });
    { auto drowsy=c;drowsy.sleep_tolerance=.02;drowsy.validate(); }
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
    // The compiled-model cache is the difference between a one-second and a
    // twenty-second launch, so a typo in the field must fail loudly, not silently
    // turn it off.
    if(!c.model_cache)throw std::runtime_error("the model cache defaults on");
    {
      std::ifstream source(argv[1]); std::ostringstream text; text << source.rdbuf();
      const auto body=text.str();
      reject_file(body.substr(0,body.rfind('}'))+",\"model_cache\":\"yes\"}", "model_cache must be a boolean");
      // A key nothing reads is a silent lie about what the profile configures, so
      // a misspelling has to fail rather than fall back to the default.
      reject_file(body.substr(0,body.rfind('}'))+",\"mass_kilograms\":9.0}", "unknown profile key 'mass_kilograms'");
      reject_file(body.substr(0,body.rfind('}'))+",\"vision\":{\"enabled\":true}}", "unknown profile key 'vision'");
      // Underscore notes are the documented exception, and both shipped profiles
      // rely on them, so they must still load.
      {
        const auto note=body.substr(0,body.rfind('}'))+",\"_note\":\"a comment nothing reads\"}";
        {std::ofstream out(temp);out<<note;}
        (void)vexsim::load_config(temp);
        std::filesystem::remove(temp);
      }
    }
    {
      std::ifstream source(argv[1]);std::ostringstream text;text<<source.rdbuf();
      const auto body=text.str();
      {std::ofstream out(temp);out<<body.substr(0,body.rfind('}'))
        <<R"(,"visual_meshes":[{"body":"chassis","file":"missing-private-render-mesh.obj"}]})";}
      bool rejected=false;try{(void)vexsim::load_config(temp);}catch(const std::exception&){rejected=true;}
      if(!rejected)throw std::runtime_error("normal profile load accepted a missing visual mesh");
      const auto headless=vexsim::load_config(temp,true);
      if(!headless.visual_meshes.empty()||headless.mass_kg!=c.mass_kg||headless.collision_boxes.size()!=c.collision_boxes.size())
        throw std::runtime_error("headless profile omission altered physical configuration");
      std::filesystem::remove(temp);
    }
    {
      // Standard physics: the profile keeps what the team knows about its robot,
      // and every friction, drag, efficiency and inertia figure is shared.
      std::ifstream source(argv[1]);auto profile=nlohmann::json::parse(source);
      for(const char* key:{"bearing_drag_nm_per_rad_s","collision_friction","drive_friction","efficiency",
          "max_torque_nm","nominal_voltage_v","reflected_inertia_kg_m2","resistance_speed_m_s","roller_friction",
          "roller_slip_speed_m_s","rolling_resistance","slip_speed_m_s","stall_torque_nm","supply_voltage_v",
          "wheel_axial_inertia_kg_m2","wheel_radial_inertia_kg_m2","timestep_s","control_period_s","contact_time_s",
          "gravity_m_s2"})profile.erase(key);
      profile["physics"]="standard";
      auto load=[&](const nlohmann::json& p){{std::ofstream out(temp);out<<p.dump();}
        auto loaded=vexsim::load_config(temp);std::filesystem::remove(temp);return loaded;};
      const auto standard=load(profile);
      const double rpm=standard.free_speed_rpm;
      if(standard.physics!="standard"||standard.drive_friction!=.9||standard.efficiency!=.85||standard.timestep_s!=.002)
        throw std::runtime_error("standard physics uses the shared constants and the fixed 500 Hz clock");
      if(std::abs(standard.stall_torque_nm-2.1*100/rpm)>1e-12||standard.max_torque_nm!=standard.stall_torque_nm)
        throw std::runtime_error("standard drive torque comes from the V5 cartridge specification");
      const double ratio=600/rpm*standard.external_ratio;
      if(std::abs(standard.reflected_inertia_kg_m2-5e-4*ratio*ratio)>1e-12)
        throw std::runtime_error("standard rotor inertia reflects through the cartridge and external gearing");
      if(standard.wheel_axial_inertia_kg_m2>2*standard.wheel_radial_inertia_kg_m2)
        throw std::runtime_error("standard wheel inertia must be physically possible");
      auto tuned=profile;tuned["drive_friction"]=.7;
      reject_file(tuned.dump(),"physics \"standard\" fixes drive_friction");
      auto lossy=profile;lossy["mechanisms"]={{"lift",{{"enabled",false},{"efficiency",.5}}}};
      reject_file(lossy.dump(),"fixes mechanisms.lift.efficiency");
      auto unknown=profile;unknown["physics"]="ideal";
      reject_file(unknown.dump(),"physics must be");
    }
    reject_file("{broken", "parse_error");
    reject_file("{\"schema_version\":2}", "schema_version");
    reject_file("{\"schema_version\":1.5}", "integer 1");
    reject_file("{\"schema_version\":1}", "drivetrain_type");
    try{(void)vexsim::load_config(temp);throw std::runtime_error("missing profile accepted");}
    catch(const std::exception& e){if(std::string(e.what()).find("could not open file")==std::string::npos)throw;}
    std::cout << "PASS: profile and physical parameter validation\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
