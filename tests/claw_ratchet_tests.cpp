// One-way-clutch (ratchet) drive, continuous hinges, 5.5 W motors and mechanism
// motors whose ports are not decided yet. Runs on tests/profiles/ratchet_claw.json,
// a synthetic six-wheel tank with no private CAD: a pneumatic claw pivot, two
// gear-linked jaws on one 5.5 W motor, flex wheels behind a ratchet, and a
// continuously spinning toggle wheel.
#include "vexsim/simulation.hpp"
#include "vexsim/model.hpp"
#include <cmath>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
namespace {
int failures = 0;
void check(bool passed, const std::string& what) {
  std::cout << (passed ? "PASS " : "FAIL ") << what << '\n';
  if (!passed) ++failures;
}
double joint_of(const vexsim::State& state, const std::string& name) {
  for (const auto& joint : state.joints) if (joint.name == name) return joint.position;
  throw std::runtime_error("no such imported joint: " + name);
}
double speed_of(const vexsim::State& state, const std::string& name) {
  for (const auto& joint : state.joints) if (joint.name == name) return joint.speed;
  throw std::runtime_error("no such imported joint: " + name);
}
void run(vexsim::Simulation& sim, const vexsim::Command& command, double seconds) {
  const int ticks = static_cast<int>(seconds / sim.config().timestep_s);
  for (int tick = 0; tick < ticks; ++tick) sim.step(command);
}
vexsim::Command claw(double value) {
  vexsim::Command command{};
  command.actions.push_back({"claw", value, false, 0});
  return command;
}
vexsim::BodySpec& body(vexsim::Config& config, const std::string& name) {
  for (auto& b : config.bodies) if (b.name == name) return b;
  throw std::runtime_error("no such body: " + name);
}
}
int main(int argc, char** argv) {
  try {
    if (argc != 2) throw std::runtime_error("expected the ratchet claw fixture profile path");
    const auto config = vexsim::load_config(argv[1]);

    // --- unassigned ports are stated, not guessed --------------------------------
    {
      int unassigned = 0;
      for (const auto& motor : config.motors) if (!motor.port_assigned) ++unassigned;
      check(unassigned == 2, "mechanism motors written with \"port\": null load as unassigned");
      check(std::abs(vexsim::motor_stall_nm(200, 5.5) - .525) < 1e-12 &&
            std::abs(vexsim::motor_stall_nm(200, 11) - 1.05) < 1e-12,
            "a 5.5 W motor is not given the 11 W torque curve");
    }

    // --- the ratchet: closing drives the flex wheels, opening does not -----------
    {
      vexsim::Simulation sim(config);
      run(sim, {}, .3);
      const double start = joint_of(sim.state(), "flex");
      run(sim, claw(1), 1);
      auto state = sim.state();
      check(std::abs(joint_of(state, "jaw") - 35) < 2, "closing drives the jaws to their stop");
      const double closing = joint_of(state, "flex") - start;
      check(closing > 360, "closing spins the flex wheels inward through the ratchet");
      check(std::abs(joint_of(state, "flex_mirror") + joint_of(state, "flex")) < 1,
            "the opposite flex wheel turns the other way, so both pull inward");
      const double at_stop = joint_of(state, "flex");
      run(sim, claw(1), 1);
      state = sim.state();
      check(std::abs(joint_of(state, "jaw") - 35) < 2, "a held close keeps the jaws on their stop");
      check(joint_of(state, "flex") - at_stop > 600,
            "the flex wheels keep spinning inward after the jaws reach their stop");
      // Free speed bound: the 200 rpm motor through 1:1 is 1200 deg/s.
      check(joint_of(state, "flex") - at_stop < 1.05 * 1200, "and no faster than the motor's free speed");
      run(sim, {}, 1);
      check(std::abs(speed_of(sim.state(), "flex")) < 5, "a released ratchet shaft coasts to rest");
      const double before_open = joint_of(sim.state(), "flex");
      run(sim, claw(-1), 1);
      state = sim.state();
      check(std::abs(joint_of(state, "jaw")) < 2, "opening drives the jaws back to their open stop");
      check(std::abs(joint_of(state, "flex") - before_open) < 10, "opening does not spin the flex wheels");
    }

    // --- a continuous hinge has no end stop ----------------------------------------
    {
      vexsim::Simulation sim(config);
      vexsim::Command spin{};
      spin.actions.push_back({"toggle", 1, false, 0});
      run(sim, spin, 2);
      check(joint_of(sim.state(), "toggle") > 400, "a continuous hinge turns past a full turn while driven");
    }

    // --- nothing in the mechanism launches the chassis -----------------------------
    {
      vexsim::Simulation sim(config);
      vexsim::Command fire{};
      fire.actions.push_back({"pivot", 0, false, 0});
      fire.actions.back().toggle = true;
      double tilt = 0, height = 0;
      for (int cycle = 0; cycle < 4; ++cycle) {
        for (int tick = 0; tick < 50; ++tick) { sim.step(fire); tilt = std::max(tilt, sim.state().tilt_deg); height = std::max(height, sim.state().z_m); }
        for (int tick = 0; tick < 250; ++tick) { sim.step(claw(cycle % 2 ? -1 : 1)); tilt = std::max(tilt, sim.state().tilt_deg); height = std::max(height, sim.state().z_m); }
      }
      check(tilt < 3 && height < config.start_z_m + .02, "cycling the piston and claw leaves the chassis on its wheels");
    }

    // --- refusals ------------------------------------------------------------------
    {
      const std::string path = argv[1];
      auto refused = [&](const std::string& what, const std::function<void(vexsim::Config&)>& change) {
        auto bad = vexsim::load_config(path);
        change(bad);
        try { bad.validate(); } catch (const std::exception&) { check(true, "refused: " + what); return; }
        check(false, "refused: " + what);
      };
      refused("a drive motor with no port", [](auto& c) { c.motors[0].port_assigned = false; c.motors[0].port = 0; });
      refused("a 5.5 W motor on a 600 rpm cartridge", [](auto& c) { c.motors[6].cartridge_rpm = 600; });
      refused("a 5.5 W drive motor given the 11 W drive curve", [](auto& c) {
        c.motors[0].power_w = 5.5; c.motors[0].cartridge_rpm = 200; });
      refused("a 5.5 W motor wired to a body modelled as 11 W", [](auto& c) { body(c, "jaw").motor_power_w = 11; });
      refused("a ratchet body with a command of its own", [](auto& c) { body(c, "flex").command = "claw"; });
      refused("a ratchet body that holds a pose", [](auto& c) { body(c, "flex").hold = true; });
      refused("a ratchet with no engaging direction", [](auto& c) { body(c, "flex").ratchet_direction = 0; });
      refused("a ratchet whose source drives nothing", [](auto& c) { body(c, "flex").ratchet_from = "jaw_mirror"; });
      refused("a continuous slide", [](auto& c) { body(c, "toggle").joint = "slide"; body(c, "toggle").min = 0;
                                                  body(c, "toggle").max = .1; body(c, "toggle").output_per_motor_rev = .01; });
      refused("a continuous hinge asked to hold a pose", [](auto& c) { body(c, "toggle").hold = true; });
      // Step 6 additions: round proxies, rotated boxes, the pawl and series elasticity.
      refused("a collision cylinder of zero length", [](auto& c) { body(c, "flex").collision_cylinders.push_back({{0, 0, 0}, {0, 0, 0}, .02}); });
      refused("a collision cylinder with no radius", [](auto& c) { body(c, "flex").collision_cylinders.push_back({{0, 0, 0}, {0, 0, .02}, 0}); });
      refused("a body box with both heading and rotation", [](auto& c) {
        vexsim::CollisionBox box{{.01, .01, .01}, {0, 0, 0}, 30}; box.rotation_deg = {10, 0, 0}; body(c, "jaw").collision_boxes.push_back(box); });
      refused("an unknown ratchet back-drive", [](auto& c) { body(c, "flex").ratchet_backdrive = "slips"; });
      refused("series elasticity on a passive joint", [](auto& c) { body(c, "jaw_mirror").series_stiffness = 5; });
      refused("series elasticity on a pneumatic joint", [](auto& c) { body(c, "claw").series_stiffness = 5; });
      refused("negative series elasticity", [](auto& c) { body(c, "jaw").series_stiffness = -1; });
      // A 5.5 W motor has half the torque: a jaw an 11 W motor could hold is refused.
      refused("a 5.5 W joint too weak for its own mass", [](auto& c) {
        auto& jaw = body(c, "jaw"); jaw.mass_kg = 1.5; jaw.com_offset_m = {0, .05, 0}; c.mass_kg = 9; });
      {
        auto fine = vexsim::load_config(path);
        auto& jaw = body(fine, "jaw"); jaw.mass_kg = 1.5; jaw.com_offset_m = {0, .05, 0}; fine.mass_kg = 9;
        jaw.motor_power_w = 11; fine.motors[6].power_w = 11;
        bool accepted = true;
        try { fine.validate(); } catch (const std::exception&) { accepted = false; }
        check(accepted, "the same jaw on an 11 W motor is accepted");
      }
      // Six wheels, not four, come out of the chassis mass.
      refused("bodies that leave no chassis mass once all six wheels are counted", [](auto& c) {
        double bodies = 0; for (const auto& b : c.bodies) bodies += b.mass_kg;
        c.mass_kg = bodies + 5 * c.wheel_mass_kg + .06; });
    }
  } catch (const std::exception& error) {
    std::cerr << "ERROR: " << error.what() << '\n';
    return 1;
  }
  if (failures) { std::cerr << failures << " check(s) failed\n"; return 1; }
  std::cout << "all ratchet claw checks passed\n";
  return 0;
}
