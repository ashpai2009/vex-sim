// A six-omni tank base, three wheels a side, each side on one chain. This is the
// layout the new 1516X uses and the common VEX competition drive, so it has to
// drive, turn and refuse to strafe on physics alone, and report odometry that
// follows what it actually did.
#include "vexsim/simulation.hpp"
#include <cmath>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
using namespace vexsim;
static void require(bool condition, const std::string& why) { if (!condition) throw std::runtime_error(why); }
static void run(Simulation& sim, Command c, double seconds) {
  const int ticks = static_cast<int>(std::llround(seconds/sim.config().timestep_s));
  for (int i = 0; i < ticks; ++i) sim.step(c);
}
// Three wheels a side at 90 degrees (driving +Y). With `chained`, the middle and
// back wheels ride the front wheel's chain and carry no motor of their own.
static Config tank(Config c, bool chained) {
  c.drivetrain_type = "tank";
  c.wheels.clear();
  for (double x : {-.14, .14}) for (double y : {.13, 0., -.13}) c.wheels.push_back({x, y, 90, -1});
  if (chained) for (size_t side = 0; side < 2; ++side) {
    c.wheels[side*3+1].coupled_to = static_cast<int>(side*3);
    c.wheels[side*3+2].coupled_to = static_cast<int>(side*3);
  }
  // Three motors a side either way: on the front wheel of a chain, or one a wheel.
  c.wheel_motors.assign(6, chained ? 0 : 1);
  if (chained) c.wheel_motors[0] = c.wheel_motors[3] = 3;
  c.wheel_sign.assign(6, 1.0);
  c.odometry.enabled = true; c.odometry.use_imu_heading = false;  // heading from the wheels alone
  return c;
}
int main(int argc, char** argv) {
  if (argc != 2) return 1;
  const auto base = load_config(argv[1]);
  int failures = 0;
  auto test = [&](const char* name, std::function<void()> body) {
    try { body(); std::cout << "PASS " << name << '\n'; }
    catch (const std::exception& e) { ++failures; std::cerr << "FAIL " << name << ": " << e.what() << '\n'; }
  };
  for (bool chained : {false, true}) {
    const std::string label = chained ? " (chained sides)" : " (a motor per wheel)";
    test(("full forward reaches the geared free speed in a straight line" + label).c_str(), [&] {
      Simulation sim(tank(base, chained));
      run(sim, {1, 0, 0}, 1);  // about a metre: well short of the wall
      const auto s = sim.state();
      const double free = base.free_speed_rpm * 2 * pi / 60 / base.external_ratio * base.wheel_radius_m;
      std::cout << "  speed " << s.vy_m_s << " m/s of " << free << " free, drift x " << s.x_m << " m\n";
      require(s.vy_m_s > .8 * free && s.vy_m_s < 1.01 * free, "forward speed is near the motors' free speed");
      require(std::abs(s.x_m) < .01 && std::abs(s.heading_rad) < radians(1), "it drives straight");
    });
    test(("a strafe command does nothing on a tank base" + label).c_str(), [&] {
      Simulation sim(tank(base, chained));
      run(sim, {0, 1, 0}, 1.5);
      const auto s = sim.state();
      require(std::hypot(s.x_m, s.y_m) < .005 && std::abs(s.heading_rad) < radians(.5), "strafe does not move it");
    });
    test(("positive turn spins it counterclockwise in place" + label).c_str(), [&] {
      Simulation sim(tank(base, chained));
      run(sim, {0, 0, 1}, 1);
      const auto s = sim.state();
      std::cout << "  yaw rate " << s.yaw_rate_rad_s << " rad/s, centre moved " << std::hypot(s.x_m, s.y_m) << " m\n";
      require(s.yaw_rate_rad_s > 1, "it turns counterclockwise, the X-drive's convention");
      require(std::hypot(s.x_m, s.y_m) < .03, "a point turn stays in place");
    });
    test(("odometry follows a drive-and-turn path" + label).c_str(), [&] {
      Simulation sim(tank(base, chained));
      run(sim, {.6, 0, 0}, 1); run(sim, {0, 0, .5}, .6); run(sim, {.6, 0, 0}, 1); run(sim, {}, .5);
      const auto s = sim.state();
      std::cout << "  odometry error " << s.odometry.error_m << " m over " << std::hypot(s.x_m, s.y_m) << " m\n";
      require(std::hypot(s.x_m, s.y_m) > .5, "the robot actually travelled");
      require(s.odometry.error_m < .05 * std::hypot(s.x_m, s.y_m) + .01, "odometry stays within 5% of distance");
    });
  }
  test("chained wheels turn together", [&] {
    Simulation sim(tank(base, true));
    run(sim, {.7, 0, .3}, 1);
    const auto s = sim.state();
    for (size_t side = 0; side < 2; ++side) for (size_t k = 1; k < 3; ++k)
      require(std::abs(s.wheels[side*3+k].speed_rad_s - s.wheels[side*3].speed_rad_s) < .05 * std::abs(s.wheels[side*3].speed_rad_s) + .05,
              "a chained wheel keeps pace with the driven one");
    require(s.wheels[0].speed_rad_s < s.wheels[3].speed_rad_s, "turning left, the right side runs faster");
  });
  test("traction tank resists a lateral shove that slides an omni tank", [&] {
    auto shoved=[&](const std::string& tread){
      auto config=tank(base,false);
      for(auto& wheel:config.wheels)wheel.tread=tread;
      Simulation sim(config);
      run(sim,{},.2);
      const int joint=mj_name2id(sim.model(),mjOBJ_JOINT,"chassis_free");
      require(joint>=0,"test needs a free chassis");
      sim.render_data()->qvel[sim.model()->jnt_dofadr[joint]]=1;
      mj_forward(sim.model(),sim.render_data());
      const double start=sim.state().x_m;
      run(sim,{},.6);
      return sim.state().x_m-start;
    };
    const double omni=shoved("omni"),traction=shoved("traction");
    std::cout<<"  lateral shove: omni "<<omni<<" m, traction "<<traction<<" m\n";
    require(omni>traction+.1,"traction tread should resist sideways motion more than omni rollers");
    require(traction<.15,"traction tank slid too far across the tile");
  });
  // The 1516X cascade stage rails stand 0.113 m off centre, inside the 0.04 m
  // support sphere of a middle tank wheel at x 0.14. The thin wheel never touches
  // them, but the sphere did: it rubbed the middle wheels backwards and the base
  // barely accelerated.
  test("cascade stage rails beside the middle wheels do not drag them", [&] {
    auto config = tank(base, false);
    auto& lift = config.lift;
    lift.enabled = true; lift.channels = 2; lift.travel_m = .64; lift.carriage_mass_kg = 2; lift.stage_mass_kg = .25;
    // Lower than on 1516X so the rail feet stand level with this base's wheel tops.
    lift.position_m = {0, -.06, .05}; lift.size_m = {.12, .1, .14}; lift.stage_size_m = {.2625, .0254, .3683};
    for (double x : {-.1127, .1127}) lift.stage_collision_boxes.push_back({{.014, .0254, .3683}, {x, .0854, .1824}});
    Simulation sim(config);
    const auto* m = sim.model();
    const auto rubs = [&] {
      for (int k = 0; k < sim.data()->ncon; ++k) {
        const auto& contact = sim.data()->contact[k];
        const std::string a = mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[contact.geom[0]]);
        const std::string b = mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[contact.geom[1]]);
        if ((a.rfind("wheel", 0) == 0 && b.rfind("lift_stage", 0) == 0) || (b.rfind("wheel", 0) == 0 && a.rfind("lift_stage", 0) == 0))
          return true;
      }
      return false;
    };
    bool rubbed = false;
    for (int i = 0; i < 300; ++i) { sim.step({.65, 0, 0}); rubbed = rubbed || rubs(); }
    const auto s = sim.state();
    std::cout << "  speed " << s.vy_m_s << " m/s after 0.6 s; middle wheels " << s.wheels[1].encoder_deg << ", "
              << s.wheels[4].encoder_deg << " deg vs front " << s.wheels[0].encoder_deg << '\n';
    require(!rubbed, "a wheel support touched a cascade stage");
    for (size_t side = 0; side < 2; ++side)
      require(std::abs(s.wheels[side*3+1].encoder_deg - s.wheels[side*3].encoder_deg) < .05 * std::abs(s.wheels[side*3].encoder_deg),
              "a middle wheel turns with the front wheel while the base drives forward");
    auto plain = config; plain.lift = {};
    Simulation bare(plain);
    run(bare, {.65, 0, 0}, .6);
    require(s.vy_m_s > .8 * bare.state().vy_m_s, "the lift does not hold the base back");
  });
  test("tank layouts that cannot work are refused", [&] {
    auto refused = [&](const std::function<void(Config&)>& edit, const char* why) {
      auto c = tank(base, true); edit(c);
      bool threw = false; try { c.validate(); Simulation sim(c); } catch (const std::exception&) { threw = true; }
      require(threw, why);
    };
    refused([](Config& c) { c.wheels[0].drive_angle_deg = 0; c.wheels[1].drive_angle_deg = 0; c.wheels[2].drive_angle_deg = 0; },
            "a sideways tank wheel");
    refused([](Config& c) { for (auto& w : c.wheels) w.x_m = .14; }, "all wheels on one side cannot turn in place");
    refused([](Config& c) { c.wheels[0].coupled_to = 1; }, "a coupling loop");
    refused([](Config& c) { c.wheel_motors[0] = 0; }, "a chain with no motor");
    refused([](Config& c) { c.drivetrain_type = "hovercraft"; }, "an unknown drivetrain");
  });
  if (failures) { std::cerr << failures << " tank test(s) failed\n"; return 1; }
  std::cout << "PASS all tank drivetrain tests\n";
}
