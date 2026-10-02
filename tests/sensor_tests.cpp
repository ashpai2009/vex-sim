#include "vexsim/simulation.hpp"
#include <cmath>
#include <functional>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
using namespace vexsim;
void require(bool condition, const std::string& why) { if (!condition) throw std::runtime_error(why); }
namespace {
void spin(Simulation& sim, double turn, double seconds) {
  const int ticks = static_cast<int>(std::llround(seconds/sim.config().timestep_s));
  for (int i = 0; i < ticks; ++i) sim.step({0, 0, turn});
}
}
int main(int argc, char** argv) {
  if (argc != 2) return 1;
  try {
    auto base = load_config(argv[1]);
    base.imu.enabled = true; base.imu.port = 18; base.imu.update_hz = 100;
    int failures = 0;
    auto test = [&](const char* name, std::function<void()> body) {
      try { body(); std::cout << "PASS " << name << '\n'; }
      catch (const std::exception& e) { ++failures; std::cerr << "FAIL " << name << ": " << e.what() << '\n'; }
    };

    test("a clean IMU reports the team's clockwise heading convention", [&] {
      Simulation sim(base);
      sim.step({});
      require(std::abs(sim.state().imu.rotation_deg) < 1e-6, "a fresh IMU starts at zero");
      spin(sim, 1, .3);
      // Let the turn stop first: the sensor is polled at update_hz, so mid-turn it
      // legitimately lags ground truth by up to one sample period.
      spin(sim, 0, .3);
      const auto s = sim.state();
      // HoloLib converts with (90 - vexDegrees), so a V5 heading runs clockwise
      // while the simulator's ground truth runs counterclockwise. They must differ
      // in sign, or every autonomous turn would go the wrong way.
      require(s.heading_rad > .05 && s.heading_rad < pi,
              "a positive turn command rotates counterclockwise in ground truth without wrapping");
      require(s.imu.rotation_deg < -2, "the same turn reads negative on a clockwise IMU");
      require(std::abs(s.imu.rotation_deg + s.heading_rad*180/pi) < .5,
              "IMU degrees are the negated ground-truth heading");
      require(s.imu.yaw_rate_deg_s < 0 && !s.imu.calibrating, "yaw rate follows the same sign convention");
    });

    test("a face-down IMU reads counterclockwise and odometry stays clockwise", [&] {
      auto upright = base; upright.odometry.enabled = true;
      auto flipped = upright; flipped.imu.mounted_upside_down = true;
      Simulation a(upright), b(flipped);
      for (auto* sim : {&a, &b}) { spin(*sim, 1, .3); spin(*sim, 0, .3); }
      const auto up = a.state(), down = b.state();
      require(std::abs(up.heading_rad - down.heading_rad) < 1e-9, "the mount changes only the reading, not the robot");
      require(std::abs(down.imu.rotation_deg + up.imu.rotation_deg) < 1e-9, "a face-down IMU reads the opposite sign");
      require(down.imu.rotation_deg > 2 && down.imu.yaw_rate_deg_s * up.imu.yaw_rate_deg_s <= 0,
              "rotation and yaw rate both flip");
      require(std::abs(down.odometry.heading_deg - up.odometry.heading_deg) < 1e-9,
              "the simulator's own odometry still reports the robot's clockwise heading");
    });

    test("IMU rotation is continuous across multiple turns", [&] {
      Simulation sim(base);
      spin(sim, -1, 6);   // Several full revolutions one way.
      const auto s = sim.state();
      require(s.imu.rotation_deg > 360, "rotation accumulates past a single revolution instead of wrapping");
      require(s.imu.heading_deg >= 0 && s.imu.heading_deg < 360, "heading stays wrapped into [0, 360)");
      const double wrapped = std::fmod(std::fmod(s.imu.rotation_deg, 360.) + 360., 360.);
      require(std::abs(wrapped - s.imu.heading_deg) < 1e-9, "wrapped heading agrees with continuous rotation");
      require(std::abs(s.heading_rad) <= pi, "ground truth stays wrapped, and is kept separate");
    });

    test("drift accumulates with time and noise is seeded and repeatable", [&] {
      auto drifting = base; drifting.imu.drift_deg_per_s = 2;
      Simulation sim(drifting);
      for (int i = 0; i < 500; ++i) sim.step({});
      const double after_one = sim.state().imu.rotation_deg;
      for (int i = 0; i < 500; ++i) sim.step({});
      const double after_two = sim.state().imu.rotation_deg;
      require(std::abs(after_one - 2) < .2, "one second of drift is one second's worth");
      require(std::abs(after_two - 4) < .2, "drift keeps accumulating rather than settling");
      auto noisy = base; noisy.imu.noise_deg = .5; noisy.imu.seed = 7;
      auto reading = [](Config config) {
        Simulation run(config);
        std::string trace;
        for (int i = 0; i < 300; ++i) { run.step({}); trace += std::to_string(run.state().imu.rotation_deg); }
        return trace;
      };
      require(reading(noisy) == reading(noisy), "the same seed replays exactly");
      auto other = noisy; other.imu.seed = 8;
      require(reading(noisy) != reading(other), "a different seed gives a different run");
      Simulation quiet(base);
      for (int i = 0; i < 300; ++i) quiet.step({});
      require(std::abs(quiet.state().imu.rotation_deg) < 1e-9, "a noiseless, driftless IMU is exact");
    });

    test("calibration blanks the sensor and reset restores it", [&] {
      auto calibrating = base; calibrating.imu.calibrate_s = .4; calibrating.imu.drift_deg_per_s = 5;
      Simulation sim(calibrating);
      spin(sim, 1, .3);
      require(sim.state().imu.calibrating && sim.state().imu.rotation_deg == 0,
              "a calibrating IMU reads zero and says so");
      spin(sim, 1, .4);
      require(!sim.state().imu.calibrating, "calibration ends on time");
      sim.reset();
      sim.step({});
      require(std::abs(sim.state().imu.rotation_deg) < 1e-9,
              "reset returns the sensor to zero");
      require(sim.state().imu.calibrating, "reset restarts calibration rather than trusting the old zero");
      spin(sim, 0, .5);
      require(!sim.state().imu.calibrating, "calibration completes again after a reset");
    });

    test("a disabled IMU reports nothing at all", [&] {
      auto off = base; off.imu.enabled = false;
      Simulation sim(off);
      spin(sim, 1, 1);
      const auto s = sim.state();
      require(s.imu.rotation_deg == 0 && s.imu.yaw_rate_deg_s == 0, "a disabled sensor stays silent");
      require(std::abs(s.heading_rad) > .05, "the robot still turned; only the sensor is absent");
    });

    test("encoders read motor degrees, stay continuous and tare", [&] {
      auto config = base;
      config.external_ratio = 2;
      Simulation sim(config);
      require(std::abs(sim.state().wheels[0].encoder_deg) < 1e-9, "encoders start at zero");
      for (int i = 0; i < 700; ++i) sim.step({.6, 0, 0});
      const auto moved = sim.state();
      const double expected = moved.wheels[0].position_rad*config.external_ratio*180/pi;
      require(std::abs(moved.wheels[0].encoder_deg-expected) < 1e-9,
              "encoder degrees are wheel radians through the external reduction");
      require(std::abs(moved.wheels[0].encoder_deg) > 360,
              "a driven wheel passes a full motor revolution and keeps counting");
      const double rpm = moved.wheels[0].speed_rad_s*config.external_ratio*60/(2*pi);
      require(std::abs(moved.wheels[0].encoder_rpm-rpm) < 1e-9, "encoder velocity is motor RPM");
      sim.tare_encoders();
      require(std::abs(sim.state().wheels[0].encoder_deg) < 1e-9, "tare zeroes where the wheel stands");
      require(std::abs(sim.state().wheels[0].position_rad) > 1, "tare does not move the wheel itself");
      for (int i = 0; i < 200; ++i) sim.step({.6, 0, 0});
      require(sim.state().wheels[0].encoder_deg > 1, "counting resumes from the tared zero");
      sim.reset();
      require(std::abs(sim.state().wheels[0].encoder_deg) < 1e-9, "reset clears the tare too");
    });
    test("odometry tracks a clean drive and is not ground truth", [&] {
      auto config = base;
      config.odometry.enabled = true; config.odometry.update_hz = 100;
      Simulation sim(config);
      require(sim.state().odometry.enabled, "odometry reports itself enabled");
      for (int i = 0; i < 250; ++i) sim.step({});
      for (int i = 0; i < 1000; ++i) sim.step({.5, 0, 0});
      const auto s = sim.state();
      const double travelled = std::hypot(s.x_m-config.start_x_m, s.y_m-config.start_y_m);
      const double estimated = std::hypot(s.odometry.x_m, s.odometry.y_m);
      require(travelled > .2, "the robot actually drove");
      require(estimated > .2, "odometry accumulated a distance");
      // With good traction the estimate should be close, but it is an estimate.
      require(std::abs(estimated-travelled) < .25*travelled, "a clean drive estimates within a quarter");
      require(s.odometry.error_m >= 0, "the error against ground truth is reported");
      auto& forward = s.odometry;
      require(std::abs(forward.y_m) > std::abs(forward.x_m), "driving forward moves the estimate forward");
    });
    test("X-drive odometry uses the imported wheel geometry", [&] {
      auto config=base;
      config.odometry.enabled=true;config.odometry.use_imu_heading=false;
      config.odometry.update_hz=1/config.timestep_s;
      // Deliberately asymmetric positions and non-45-degree drive axes. The
      // old four-wheel shortcut treated these as the standard square X-drive.
      config.wheels[0]={-.14,.18,38,-1};
      config.wheels[1]={.16,.15,137,-1};
      config.wheels[2]={-.15,-.13,132,-1};
      config.wheels[3]={.13,-.17,52,-1};
      Simulation sim(config);
      const double sideways=.04,forward=.07,yaw=.10;
      for(size_t i=0;i<config.wheels.size();++i){
        const auto& w=config.wheels[i];
        const double dx=std::cos(radians(w.drive_angle_deg));
        const double dy=std::sin(radians(w.drive_angle_deg));
        const double travel=dx*sideways+dy*forward+(w.x_m*dy-w.y_m*dx)*yaw;
        const int joint=mj_name2id(sim.model(),mjOBJ_JOINT,("hinge"+std::to_string(i)).c_str());
        sim.render_data()->qpos[sim.model()->jnt_qposadr[joint]]=travel/config.wheel_radius_m;
      }
      mj_forward(sim.model(),sim.render_data());sim.step({});
      const auto s=sim.state();
      const double cosine=std::cos(yaw),sine=std::sin(yaw);
      require(std::abs(s.odometry.x_m-(sideways*cosine-forward*sine))<.002&&
              std::abs(s.odometry.y_m-(sideways*sine+forward*cosine))<.002,
              "asymmetric wheel travel was decoded with the wrong X-drive geometry");
      require(std::abs(std::remainder(s.odometry.heading_deg+yaw*180/pi,360.))<.5,
              "wheel-only X-drive heading has the wrong sign or lever arm");
    });
    test("wheel-only X-drive odometry follows a physical point turn", [&] {
      auto config=base;config.odometry.enabled=true;config.odometry.use_imu_heading=false;
      Simulation sim(config);for(int i=0;i<250;++i)sim.step({});
      spin(sim,.6,.55);spin(sim,0,.15);
      const auto s=sim.state();
      const double error=std::remainder(s.odometry.heading_deg+s.heading_rad*180/pi,360.);
      require(std::abs(s.heading_rad)>.3,"the robot did not turn far enough to test wheel odometry");
      require(std::abs(error)<15,"wheel-only X-drive heading diverged from the physical turn");
    });
    test("odometry drifts when the wheels slip", [&] {
      // Traction is what makes odometry true. Remove it and the estimate keeps
      // counting wheel turns the robot never converted into motion.
      auto slippery = base;
      slippery.odometry.enabled = true;
      slippery.drive_friction = .02;
      Simulation sim(slippery);
      for (int i = 0; i < 250; ++i) sim.step({});
      for (int i = 0; i < 1200; ++i) sim.step({1, 0, 0});
      const auto s = sim.state();
      const double travelled = std::hypot(s.x_m-slippery.start_x_m, s.y_m-slippery.start_y_m);
      const double estimated = std::hypot(s.odometry.x_m, s.odometry.y_m);
      require(estimated > travelled+.1, "spinning wheels overestimate how far the robot went");
      require(s.odometry.error_m > .1, "the reported error grows with the slip");
    });
    test("odometry error under turning, impact and an airborne wheel", [&] {
      // Three ways a real run breaks dead reckoning, each measured separately so
      // the size of each contribution is on the record rather than lumped into one
      // route number. None of these is a failure: the point is that the estimate
      // degrades and says so through error_m, instead of quietly staying perfect.
      auto config = base;
      config.odometry.enabled = true; config.odometry.update_hz = 100;
      auto settle = [](Simulation& sim){ for (int i = 0; i < 250; ++i) sim.step({}); };
      auto report = [&](const char* label, const State& s, double travelled){
        // odometry.heading_deg is the V5 clockwise convention, so it is the
        // negative of the counterclockwise ground-truth heading.
        std::cout << "  " << label << ": travelled " << travelled << " m, estimate error "
                  << s.odometry.error_m << " m, heading error "
                  << std::remainder(s.odometry.heading_deg+s.heading_rad*180/pi,360.0) << " deg\n";
      };
      double turning_error = 0, impact_error = 0, airborne_error = 0;
      {
        // Pure rotation converts almost no wheel travel into displacement, so it
        // is the case where a kinematics or heading-sign error shows up largest.
        Simulation sim(config); settle(sim);
        for (int i = 0; i < 1500; ++i) sim.step({0, 0, .8});
        for (int i = 0; i < 250; ++i) sim.step({});
        const auto s = sim.state();
        const double travelled = std::hypot(s.x_m-config.start_x_m, s.y_m-config.start_y_m);
        turning_error = s.odometry.error_m;
        report("sustained turn", s, travelled);
        require(std::abs(s.heading_rad) > 1, "the robot actually turned");
        require(std::abs(std::remainder(s.odometry.heading_deg+s.heading_rad*180/pi,360.0)) < 15,
                "the IMU keeps the estimated heading within 15 degrees through a sustained turn");
        require(turning_error < .25, "turning in place does not run the position estimate away");
      }
      {
        // An impact displaces the chassis without turning a wheel, so the whole
        // displacement is invisible to dead reckoning and must land in error_m.
        Simulation sim(config); settle(sim);
        for (int i = 0; i < 400; ++i) sim.step({.4, 0, 0});
        const double before = sim.state().odometry.error_m;
        const int dof = sim.model()->jnt_dofadr[mj_name2id(sim.model(), mjOBJ_JOINT, "chassis_free")];
        if (dof >= 0) { sim.render_data()->qvel[dof] += 1.2; sim.render_data()->qvel[dof+1] -= .8; }
        for (int i = 0; i < 600; ++i) sim.step({});
        const auto s = sim.state();
        impact_error = s.odometry.error_m;
        report("side impact", s, std::hypot(s.x_m-config.start_x_m, s.y_m-config.start_y_m));
        require(impact_error > before, "an impact the wheels never saw shows up as estimate error");
      }
      {
        // Wheels off the tiles altogether: the chassis is held 0.3 m up each step
        // so nothing has traction, and the drive is commanded forward. Every wheel
        // turn is then travel the robot never made, which is the worst case dead
        // reckoning can face and the one a driver sees after being lifted.
        Simulation sim(config); settle(sim);
        const int chassis = mj_name2id(sim.model(), mjOBJ_JOINT, "chassis_free");
        require(chassis >= 0, "the chassis has a free joint to hold up");
        const int qadr = sim.model()->jnt_qposadr[chassis], dadr = sim.model()->jnt_dofadr[chassis];
        for (int i = 0; i < 1000; ++i) {
          sim.render_data()->qpos[qadr+2] = .30;
          for (int axis = 0; axis < 3; ++axis) sim.render_data()->qvel[dadr+axis] = 0;
          sim.step({.8, 0, 0});
        }
        const auto s = sim.state();
        airborne_error = s.odometry.error_m;
        const double travelled = std::hypot(s.x_m-config.start_x_m, s.y_m-config.start_y_m);
        report("wheels off the tiles", s, travelled);
        require(travelled < .05, "the held chassis really did not go anywhere");
        require(airborne_error > .2, "freely spinning wheels report travel the robot never made");
        require(std::isfinite(airborne_error), "the estimate stays finite while the wheels run away");
      }
      require(airborne_error > impact_error && impact_error > turning_error,
              "lost traction hurts dead reckoning more than an impact, and an impact more than turning");
    });
    test("reset returns every estimator to its startup reading", [&] {
      // Each sensor added since the last audit keeps state of its own, and a
      // reset that misses one silently carries a stale reading into the next
      // practice run. Compare a reset simulation against a freshly built one
      // rather than against zero, because the startup values are not all zero.
      auto config = base;
      config.odometry.enabled = true;
      Simulation fresh(config), used(config);
      fresh.step({});
      const auto want = fresh.state();
      spin(used, 1, .4);
      for (int i = 0; i < 150; ++i) used.step({.forward=.6});
      used.tare_encoders();
      for (int i = 0; i < 150; ++i) used.step({.forward=-.6, .turn=.3});
      require(std::abs(used.state().imu.rotation_deg) > 1 && std::abs(used.state().odometry.x_m
              + used.state().odometry.y_m) > .01, "the run actually moved the estimators");
      used.reset(); used.step({});
      const auto got = used.state();
      auto same = [&](double a, double b, const char* what) { require(std::abs(a-b) < 1e-9, what); };
      same(got.imu.rotation_deg, want.imu.rotation_deg, "IMU rotation resets");
      same(got.imu.heading_deg, want.imu.heading_deg, "IMU heading resets");
      same(got.imu.yaw_rate_deg_s, want.imu.yaw_rate_deg_s, "IMU yaw rate resets");
      same(got.odometry.x_m, want.odometry.x_m, "odometry x resets");
      same(got.odometry.y_m, want.odometry.y_m, "odometry y resets");
      same(got.odometry.heading_deg, want.odometry.heading_deg, "odometry heading resets");
      same(got.odometry.error_m, want.odometry.error_m, "odometry error resets");
      for (size_t i = 0; i < 4; ++i) {
        same(got.wheels[i].encoder_deg, want.wheels[i].encoder_deg, "a tared encoder resets");
        same(got.wheels[i].encoder_rpm, want.wheels[i].encoder_rpm, "encoder speed resets");
      }
      same(got.x_m, want.x_m, "ground truth x resets"); same(got.y_m, want.y_m, "ground truth y resets");
      same(got.heading_rad, want.heading_rad, "ground truth heading resets");
      same(got.mechanisms.lift_height_m, want.mechanisms.lift_height_m, "lift travel resets");
      same(got.mechanisms.claw_angle_deg, want.mechanisms.claw_angle_deg, "claw angle resets");
      require(used.ticks() == 1, "the clock resets with it");
    });
    test("repeated construction and destruction leaves nothing behind", [&] {
      // A practice session builds and tears down a simulation every time the
      // profile is reloaded. Each one must be independent of the last.
      auto config = base;
      config.odometry.enabled = true;
      std::string first;
      for (int round = 0; round < 6; ++round) {
        Simulation sim(config);
        sim.step({});
        const auto state = sim.state();
        std::ostringstream reading;
        reading << state.x_m << ' ' << state.y_m << ' ' << state.heading_rad << ' '
                << state.imu.rotation_deg << ' ' << state.odometry.x_m << ' ' << state.mechanisms.lift_height_m;
        if (round == 0) first = reading.str();
        require(reading.str() == first, "every rebuild starts from the same state");
        for (int i = 0; i < 50; ++i) sim.step({.forward=.5});
        require(std::isfinite(sim.state().x_m), "each rebuild drives");
      }
    });
    test("invalid sensor configuration is refused", [&] {
      auto rejects = [&](std::function<void(Config&)> mutate) {
        auto bad = base; mutate(bad);
        try { bad.validate(); } catch (const std::exception&) { return; }
        throw std::runtime_error("invalid IMU configuration accepted");
      };
      rejects([](auto& v) { v.imu.port = 0; });
      rejects([](auto& v) { v.imu.port = 22; });
      rejects([](auto& v) { v.imu.update_hz = 0; });
      rejects([](auto& v) { v.imu.noise_deg = -1; });
      rejects([](auto& v) { v.imu.noise_deg = 90; });
      rejects([](auto& v) { v.imu.drift_deg_per_s = -1; });
      rejects([](auto& v) { v.imu.calibrate_s = 30; });
    });

    if (failures) { std::cerr << failures << " sensor test(s) failed\n"; return 1; }
    std::cout << "PASS: IMU convention, continuity, drift, seeded noise, calibration and refusals\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
