#include "vexsim/driver.hpp"
#include "vexsim/simulation.hpp"
#include "vexsim/v5_input.hpp"
#include <array>
#include <cmath>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
using namespace vexsim;
void require(bool condition, const std::string& why) { if (!condition) throw std::runtime_error(why); }
int main(int argc, char** argv) {
  if (argc != 2) return 1;
  try {
    const auto base = load_config(argv[1]);
    int failures = 0;
    auto test = [&](const char* name, std::function<void()> body) {
      try { body(); std::cout << "PASS " << name << '\n'; }
      catch (const std::exception& e) { ++failures; std::cerr << "FAIL " << name << ": " << e.what() << '\n'; }
    };
    test("1516X controller presets and shared rollers", [&] {
      Controls controls;controls.wrist_presets=true;controls.coupled_intakes=true;
      MechanismButtons b;b.claw_up=true;
      require(mechanism_command(controls,b).wrist_pose==WristPose::Parallel,"L1 selects parallel");
      b.claw_down=true;
      require(mechanism_command(controls,b).wrist_pose==WristPose::MatchLoading,"both selects match-loading");
      b.claw_up=false;
      require(mechanism_command(controls,b).wrist_pose==WristPose::Perpendicular,"L2 selects perpendicular");
      b={};b.intake=true;auto c=mechanism_command(controls,b);
      require(c.intake==1&&c.gripper==1&&c.toggle_roller==1,"Y drives all linked rollers inward");
      b={};b.eject=true;c=mechanism_command(controls,b);
      require(c.intake==-1&&c.gripper==-1&&c.toggle_roller==-1,"B reverses all linked rollers");
      b.intake=true;b.lift_up=true;b.lift_down=true;c=mechanism_command(controls,b);
      require(c.intake==0&&c.lift==0,"opposed motor requests stop while both wrist buttons remain a pose");
    });
    test("joystick curve matches a V5 drive curve", [&] {
      DriveCurve curve{5. / 127, 1.01, 5. / 127};
      require(apply_curve(curve, 0) == 0 && apply_curve(curve, .03) == 0, "deadband rejects stick noise");
      require(std::abs(apply_curve(curve, 1) - 1) < 1e-12, "full travel reaches full output");
      require(std::abs(apply_curve(curve, -1) + 1) < 1e-12, "full reverse travel reaches full output");
      const double small = apply_curve(curve, .05);
      require(small >= curve.minimum_output - 1e-12, "just past the deadband still breaks static friction");
      require(apply_curve(curve, .5) < .5 && apply_curve(curve, .5) > .4, "a near-linear exponent stays near linear");
      DriveCurve square{0, 2, 0};
      require(std::abs(apply_curve(square, .5) - .25) < 1e-9, "exponent shapes the curve");
      require(apply_curve(curve, std::nan("")) == 0 && std::abs(apply_curve(curve, 5)) <= 1, "invalid axes are safe");
    });
    test("intake-forward mode rotates translation without reversing turn", [&] {
      const auto normal=orient_drive_axes({.75,-.25,.4},false);
      require(normal[0]==.75&&normal[1]==-.25&&normal[2]==.4,"claw-forward leaves every drive axis unchanged");
      const auto reversed=orient_drive_axes({.75,-.25,.4},true);
      require(reversed[0]==-.75&&reversed[1]==.25&&reversed[2]==.4,
        "intake-forward rotates forward/strafe by 180 degrees and preserves turn direction");
      require(orient_drive_axes(reversed,true)==normal,"applying the 180-degree transform twice returns claw-forward driving");
    });
    test("field-centric command rotates with heading", [&] {
      const auto straight = to_robot_frame(0, 1, 0, 0);
      require(std::abs(straight.forward - 1) < 1e-12 && std::abs(straight.strafe) < 1e-12, "zero heading is identity");
      const auto quarter = to_robot_frame(0, 1, 0, pi / 2);
      require(std::abs(quarter.forward) < 1e-9 && std::abs(quarter.strafe - 1) < 1e-9,
              "driving north with the robot turned left becomes a right strafe");
      const auto half = to_robot_frame(0, 1, 0, pi);
      require(std::abs(half.forward + 1) < 1e-9, "a reversed robot drives north by reversing");
      for (double heading : {0., .7, 2.1, -1.3}) {
        const auto command = to_robot_frame(.3, .6, 0, heading);
        require(std::abs(std::hypot(command.forward, command.strafe) - std::hypot(.3, .6)) < 1e-9,
                "field-centric rotation preserves command magnitude");
      }
    });
    test("heading hold re-arms after a turn and corrects drift", [&] {
      auto config = base;
      config.controls.field_centric = false;
      config.controls.heading_hold.kp = 2.0;   // Authority a driver would actually feel.
      config.input_scale = 1;
      DriverInput driver(config);
      State state{};
      driver.reset(state);
      require(driver.shape(0, 0, 1, state, .02).turn > 0, "turn input passes through");
      require(!driver.holding(), "no hold while the driver is turning");
      state.heading_rad = .5;
      driver.shape(0, 0, 0, state, .02);                 // Re-arms the target at the new heading.
      for (int i = 0; i < 20; ++i) driver.shape(0, 0, 0, state, .02);  // Settle delay elapses.
      require(std::abs(driver.target_heading_rad() - .5) < 1e-9, "target follows the last driven heading");
      state.heading_rad = .5 - radians(10);
      const auto correction = driver.shape(0, 0, 0, state, .02);
      require(driver.holding() && correction.turn > 0, "drift to the right is corrected to the left");
      state.heading_rad = .5 + radians(10);
      require(driver.shape(0, 0, 0, state, .02).turn < 0, "drift the other way corrects the other way");
      state.heading_rad = .5;
      driver.shape(0, 0, 0, state, .02);
      require(std::abs(driver.shape(0, 0, 0, state, .02).turn) < 1e-9, "inside tolerance the hold is silent");
      auto off = config; off.controls.heading_hold.enabled = false;
      DriverInput passive(off);
      passive.reset(state);
      state.heading_rad = 1.5;
      require(std::abs(passive.shape(0, 0, 0, state, .02).turn) < 1e-12 && !passive.holding(),
              "a disabled hold never steers");
    });
    test("heading hold takes its target where the robot comes to rest, not at stick release", [&] {
      // Regression for the 99R rehearsal's "heading unwinds at rest": the target was
      // the heading at release, so a robot still coasting through its turn was driven
      // back through the whole overshoot once the 0.15 s settle delay ran out.
      auto config = base;
      config.controls.field_centric = false;
      config.input_scale = 1;
      DriverInput driver(config);
      State state{};
      driver.reset(state);
      driver.shape(0, 0, 1, state, .01);
      state.yaw_rate_rad_s = 2;                          // Released while still turning.
      for (int i = 0; i < 100; ++i) {                    // One second of coasting.
        state.heading_rad += state.yaw_rate_rad_s * .01;
        state.yaw_rate_rad_s *= .97;
        const auto command = driver.shape(0, 0, 0, state, .01);
        if (std::abs(state.yaw_rate_rad_s) > radians(config.controls.heading_hold.tolerance_deg) /
                                                config.controls.heading_hold.settle_s)
          require(!driver.holding() && command.turn == 0, "no correction while the robot is still turning");
      }
      state.yaw_rate_rad_s = 0;
      for (int i = 0; i < 30; ++i) driver.shape(0, 0, 0, state, .01);
      require(std::abs(driver.target_heading_rad() - state.heading_rad) < 1e-9,
              "the target is the heading the robot came to rest at");
      require(std::abs(driver.shape(0, 0, 0, state, .01).turn) < 1e-12, "and at rest there it is not steered");
      const double rest = state.heading_rad;
      state.heading_rad = rest - radians(10);            // A bump after it settled is still corrected.
      require(driver.shape(0, 0, 0, state, .01).turn > 0 && driver.holding(), "a later disturbance is corrected");
    });
    test("after a turn the example robot stays where it stops, in physics", [&] {
      // The same failure through the real drive: spin, let go, wait. Before the fix
      // the example robot kept yawing back (2.7 deg over 8 s; the 99R fixture 120 deg).
      auto config = base;
      config.controls.field_centric = false;
      Simulation sim(config);
      DriverInput driver(sim.config());
      const double dt = sim.config().timestep_s * sim.config().control_ticks();
      Command command{};
      auto run = [&](double seconds, double turn_axis) {
        for (int tick = 0; tick < static_cast<int>(std::lround(seconds / sim.config().timestep_s)); ++tick) {
          if (tick % sim.config().control_ticks() == 0) command = driver.shape(0, 0, turn_axis, sim.state(), dt);
          sim.step(command);
        }
      };
      driver.reset(sim.state());
      run(1, 1);
      run(2, 0);
      const double settled = sim.state().heading_rad;
      run(6, 0);
      const double drift = std::abs(sim.state().heading_rad - settled) * 180 / pi;
      std::cout << "  heading moved " << drift << " deg in the 6 s after settling\n";
      require(drift < sim.config().controls.heading_hold.tolerance_deg,
              "with every command at zero the heading stays within the hold tolerance");
    });
    test("the default stick mapping turns clockwise on a right stick, in physics", [&] {
      // A profile with no controls.turn uses the built-in binding. Right stick right
      // must turn a V5 robot clockwise (negative yaw); the old default turned it left.
      auto config = base;
      config.controls = Controls{};
      config.controls.heading_hold.enabled = false;
      Simulation sim(config);
      DriverInput driver(sim.config());
      V5Frame frame{}; frame.connected = true; frame.sticks = {0, 0, 127, 0};
      const double dt = sim.config().timestep_s * sim.config().control_ticks();
      Command command{};
      for (int tick = 0; tick < static_cast<int>(.5 / sim.config().timestep_s); ++tick) {
        if (tick % sim.config().control_ticks() == 0)
          command = driver.shape(v5_axis(frame, sim.config().controls.forward), v5_axis(frame, sim.config().controls.strafe),
                                 v5_axis(frame, sim.config().controls.turn), sim.state(), dt);
        sim.step(command);
      }
      std::cout << "  right stick turned the default robot " << sim.state().heading_rad * 180 / pi << " deg\n";
      require(sim.state().heading_rad < -radians(5), "right stick right turns clockwise");
    });
    test("driver scaling and field-centric round trip", [&] {
      auto config = base;
      config.controls.field_centric = true;
      config.input_scale = .5;
      DriverInput driver(config);
      State state{}; state.heading_rad = pi / 2;
      driver.reset(state);
      const auto command = driver.shape(1, 0, 0, state, .02);
      require(std::abs(command.strafe - .5) < 1e-6 && std::abs(command.forward) < 1e-6,
              "input_scale limits travel and the field frame is applied");
    });
    test("keyboard commands survive a connected idle or moving gamepad", [&] {
      const std::array<double,3> none{0,0,0};
      require(select_driver_axes<3>({1,0,0},none)[0]==1, "idle controller cannot swallow W");
      require(select_driver_axes<3>({0,1,0},{1,0,0})[1]==1, "keyboard overrides the complete drive group");
      require(select_driver_axes<3>(none,{.3,0,0})[0]==.3, "gamepad remains usable without keyboard input");
      // Mechanism axes share the rule, so a held grip key beats an idle controller.
      const std::array<double,4> idle{0,0,0,0};
      require(select_driver_axes<4>({0,0,0,1},idle)[3]==1, "a held grip key wins over an idle controller");
      require(select_driver_axes<4>(idle,{0,0,1,0})[2]==1, "the controller still drives the intake when keys are idle");
    });
    if (failures) { std::cerr << failures << " driver test(s) failed\n"; return 1; }
    std::cout << "PASS: drive curves, field-centric transform, heading hold and command scaling\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
