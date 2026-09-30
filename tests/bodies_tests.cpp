#include <algorithm>
// Imported mechanisms: the generic body tree, its actuation, and the button
// chords that reach it. Everything here runs on tests/profiles/arm.json, a
// synthetic three-joint robot with no private CAD: a yaw turret, a geared arm
// hinge that has to work against gravity, and a slide riding on top of both.
#include "vexsim/simulation.hpp"
#include "vexsim/driver.hpp"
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
void run(vexsim::Simulation& sim, const vexsim::Command& command, double seconds) {
  const int ticks = static_cast<int>(seconds / sim.config().timestep_s);
  for (int tick = 0; tick < ticks; ++tick) sim.step(command);
}
}
int main(int argc, char** argv) {
  try {
    if (argc != 2) throw std::runtime_error("expected the arm fixture profile path");
    const auto config = vexsim::load_config(argv[1]);
    if (config.bodies.size() != 3) throw std::runtime_error("the arm fixture should declare three bodies");

    // --- the tree is what the profile said it was -----------------------------
    {
      vexsim::Simulation sim(config);
      const auto state = sim.state();
      check(state.joints.size() == 3, "every imported body reports a joint in telemetry");
      check(std::abs(joint_of(state, "arm") - 0) < 1e-6 &&
            std::abs(joint_of(state, "extension") - 0) < 1e-9,
            "imported joints start at their stated rest pose");
    }

    // --- a reduction reflects its motors' inertia ------------------------------
    {
      // 20:1 on two motors: 2 * 5e-4 * 400. Without this the joint gains hundreds
      // of degrees per second in one 2 ms step at stall and chatters between its
      // limits instead of moving, which is what this number exists to prevent.
      const auto& arm = config.bodies[1];
      check(std::abs(vexsim::body_armature(arm) - 0.4) < 1e-9,
            "a geared hinge carries its motors' reflected rotor inertia");
      const auto& slide = config.bodies[2];
      check(vexsim::body_armature(slide) > 10,
            "a fine-pitch slide reflects tens of kilograms no part of the robot weighs");
    }

    // --- a driven joint reaches, and then keeps, a commanded pose --------------
    {
      vexsim::Simulation sim(config);
      vexsim::Command raise{};
      raise.actions.push_back({"arm", 1, false, 0});
      run(sim, raise, 14);
      const double top = joint_of(sim.state(), "arm");
      check(std::abs(top - config.bodies[1].max) < 5, "a geared arm reaches its measured upper limit");
      run(sim, {}, 2);
      check(std::abs(joint_of(sim.state(), "arm") - top) < 5,
            "an unheld arm holds its pose instead of sagging under gravity");
    }

    // --- a latched action is a pose request, not a jog -------------------------
    {
      vexsim::Simulation sim(config);
      vexsim::Command preset{};
      preset.actions.push_back({"arm", 0, true, 90});
      run(sim, preset, 12);
      const double angle = joint_of(sim.state(), "arm");
      check(std::abs(angle - 90) < 5, "a latched action drives the joint to its target pose");
      // Let go of the chord: a preset is a position, so the arm stays where it was
      // put rather than falling back the way a released jog would.
      run(sim, {}, 2);
      check(std::abs(joint_of(sim.state(), "arm") - angle) < 5, "a latched pose survives the button being let go");
    }

    // --- mechanisms do not cost the robot its drive ---------------------------
    {
      vexsim::Simulation sim(config);
      vexsim::Command drive{};
      drive.forward = .65;
      drive.actions.push_back({"arm", 1, false, 0});
      run(sim, drive, 2);
      const auto state = sim.state();
      const double travelled = std::hypot(state.x_m - config.start_x_m, state.y_m - config.start_y_m);
      check(travelled > .5, "a robot with imported mechanisms still drives while working them");
      check(joint_of(state, "arm") > 5, "the arm moves during that drive rather than after it");
    }

    // --- button chords -------------------------------------------------------
    {
      const auto& controls = config.controls;
      auto request = [&](const std::vector<std::string>& held) {
        return vexsim::resolve_actions(controls, held, {});
      };
      const auto single = request({"r1"});
      check(single.size() == 1 && single[0].name == "arm" && single[0].value == 1 && !single[0].latch,
            "one button runs its own action as a jog");
      // R1 and R2 are each bound alone and together. Holding both must run only the
      // chord: without the shadowing rule the two jogs would fire as well and their
      // +1 and -1 would cancel, so a chord would silently do nothing at all.
      const auto chord = request({"r1", "r2"});
      check(chord.size() == 1 && chord[0].latch && chord[0].target == 90,
            "a two-button chord runs alone and shadows both of its own buttons");
      // A chord must not swallow an unrelated action held at the same time.
      const auto mixed = request({"r1", "r2", "l1"});
      check(mixed.size() == 2, "an unrelated action held during a chord still fires");
      const auto opposed = request({"left", "right"});
      check(opposed.size() == 1 && opposed[0].value == 0,
            "opposed jogs on one action cancel rather than fighting");
      check(request({"start"}).empty(), "an unbound button asks for nothing");
      check(request({}).empty(), "no buttons held is no request");
      // Release: a jog exists only while the button is down. Nothing latches, so
      // letting go is the whole stopping mechanism.
      const auto pressed = request({"r1"});
      const auto released = request({});
      check(!pressed.empty() && released.empty(),
            "a jog stops the moment the button is released");

      // Keyboard, the same resolver and the same bindings.
      const auto typed = vexsim::resolve_actions(controls, {}, {'I'});
      check(typed.size() == 1 && typed[0].name == "arm" && typed[0].value == 1,
            "a keyboard key reaches the same action its button does");
      check(vexsim::resolve_actions(controls, {}, {'Q'}).empty(),
            "a key nothing is bound to asks for nothing");

      // Analog axes: proportional, deadbanded, and signed by the binding.
      auto axis = [&](double value) {
        return vexsim::resolve_actions(controls, {}, {}, {{"trigger_r", value}});
      };
      check(axis(.05).empty(), "an axis inside its deadband asks for nothing");
      const auto half = axis(.55);
      check(half.size() == 1 && half[0].name == "extension" && half[0].value > .4 && half[0].value < .6,
            "an axis drives its joint proportionally, rescaled past the deadband");
      const auto full = axis(1.);
      check(full.size() == 1 && std::abs(full[0].value - 1) < 1e-9,
            "a fully pushed axis asks for full command, not more");
      const auto back = axis(-1.);
      check(back.size() == 1 && std::abs(back[0].value + 1) < 1e-9,
            "an axis pushed the other way runs the joint the other way");
      // An axis and a button on one action add rather than shadow: the axis is not
      // part of any chord, so chord shadowing must leave it alone.
      const auto mixed_axis = vexsim::resolve_actions(controls, {"l1"}, {}, {{"trigger_r", 1.}});
      check(mixed_axis.size() == 1 && mixed_axis[0].value > 1 - 1e-9,
            "an axis and a button on one action combine and clamp");
    }

    // --- a child is carried by its parent -------------------------------------
    {
      // The extension rides on the arm, which rides on the turret. Turning the
      // turret alone has to sweep the extension around with it: a tree that
      // simulates each joint correctly and still hangs the child off the chassis
      // looks completely normal until the parent moves.
      vexsim::Simulation sim(config);
      const int body = mj_name2id(sim.model(), mjOBJ_BODY, "extension");
      if (body < 0) throw std::runtime_error("the extension body is missing from the model");
      const auto world = [&] {
        const auto* p = sim.data()->xpos + 3 * body;
        return std::array<double,3>{p[0], p[1], p[2]};
      };
      // Let the chassis settle onto its wheels first. The robot spawns a little
      // above the tiles, so a height measured at t=0 is measuring the drop, not
      // the turret.
      run(sim, {}, 1);
      const auto before = world();
      vexsim::Command turn{};
      turn.actions.push_back({"turret", 1, false, 0});
      run(sim, turn, 6);
      const auto after = world();
      const double swept = std::hypot(after[0] - before[0], after[1] - before[1]);
      check(joint_of(sim.state(), "turret") > 20 && swept > .05,
            "a child body is swept around by its parent's joint, not left on the chassis");
      check(std::abs(after[2] - before[2]) < .02,
            "a yaw parent moves its child horizontally and does not lift it");
      check(std::abs(joint_of(sim.state(), "extension")) < 1e-3,
            "the child's own joint reads zero while only its parent moved");
    }

    // --- stops hold, and a reset is a reset ------------------------------------
    {
      vexsim::Simulation sim(config);
      vexsim::Command push{};
      push.actions.push_back({"arm", 1, false, 0});
      run(sim, push, 20);                       // Well past the time needed to arrive.
      const double resting = joint_of(sim.state(), "arm");
      check(resting <= config.bodies[1].max + 1.,
            "a joint driven into its stop for twenty seconds stays at the stop");
      run(sim, push, 5);
      check(std::abs(joint_of(sim.state(), "arm") - resting) < .5,
            "holding against the stop does not walk the joint past it");

      sim.reset();
      const auto after_reset = sim.state();
      bool at_rest = true;
      for (size_t i = 0; i < config.bodies.size(); ++i)
        at_rest = at_rest && std::abs(after_reset.joints[i].position - config.bodies[i].start) < 1e-6;
      check(at_rest, "reset puts every imported joint back on its stated rest pose");

      // Determinism: the same inputs from the same reset give the same state. A
      // mechanism that drifts between runs cannot be practised against.
      vexsim::Command mixed{};
      mixed.forward = .4;
      mixed.actions.push_back({"arm", 1, false, 0});
      mixed.actions.push_back({"turret", -1, false, 0});
      run(sim, mixed, 3);
      const auto first = sim.state();
      sim.reset();
      run(sim, mixed, 3);
      const auto second = sim.state();
      bool identical = std::abs(first.x_m - second.x_m) < 1e-9 && std::abs(first.y_m - second.y_m) < 1e-9;
      for (size_t i = 0; i < first.joints.size(); ++i)
        identical = identical && std::abs(first.joints[i].position - second.joints[i].position) < 1e-9;
      check(identical, "the same commands after a reset reproduce the same state exactly");
    }

    // --- a negative ratio is a reversed mechanism ------------------------------
    {
      auto reversed = config;
      reversed.bodies[1].output_per_motor_rev = -reversed.bodies[1].output_per_motor_rev;
      reversed.validate();
      vexsim::Simulation sim(reversed);
      vexsim::Command raise{};
      raise.actions.push_back({"arm", 1, false, 0});
      run(sim, raise, 6);
      check(joint_of(sim.state(), "arm") < -5,
            "a negative output_per_motor_rev runs the joint the other way for the same command");
    }

    // --- the armature is what stops a geared joint chattering ------------------
    {
      // Free joint speed for the arm: 100 rpm through 0.05 joint turns per motor
      // turn is 30 deg/s. Before reflected rotor inertia existed this same drive
      // reached 722 deg/s in one step and bounced between the limits without
      // advancing. The check is that the joint never exceeds its own free speed by
      // more than half, at the shipped timestep and at a quarter of it.
      const auto& arm = config.bodies[1];
      const double free_deg_s = arm.cartridge_rpm / 60 * std::abs(arm.output_per_motor_rev) * 360;
      for (double timestep : {0.002, 0.0005}) {
        auto stepped = config;
        stepped.timestep_s = timestep;
        stepped.control_period_s = timestep * 5;
        stepped.contact_time_s = std::max(stepped.contact_time_s, 2 * timestep);
        stepped.validate();
        vexsim::Simulation sim(stepped);
        vexsim::Command stall{};
        stall.actions.push_back({"arm", 1, false, 0});
        double peak = 0;
        const int ticks = static_cast<int>(3 / timestep);
        for (int tick = 0; tick < ticks; ++tick) {
          sim.step(stall);
          for (const auto& joint : sim.state().joints)
            if (joint.name == "arm") peak = std::max(peak, std::abs(joint.speed));
        }
        std::cout << "      timestep " << timestep << " s: peak " << peak
                  << " deg/s against a free speed of " << free_deg_s << " deg/s\n";
        check(peak < free_deg_s * 1.5,
              "a geared joint driven at stall stays near its free speed at timestep "
              + std::to_string(timestep));
      }
    }

    // --- imported actions do not disturb the built-in mechanisms ---------------
    {
      // The 1516X's lift and claw are a different code path. A robot that has both
      // has to work both, and an imported action must not reach into them.
      vexsim::Simulation sim(config);
      vexsim::Command both{};
      both.lift = 1; both.claw = 1; both.intake = 1;
      both.actions.push_back({"arm", 1, false, 0});
      run(sim, both, 2);
      const auto state = sim.state();
      check(state.mechanisms.lift_height_m == 0 && state.mechanisms.claw_angle_deg == 0,
            "built-in lift and claw commands do nothing on a robot that has neither");
      check(joint_of(state, "arm") > 5,
            "the imported joint still runs while those commands are being sent");
    }

    // --- refusals ------------------------------------------------------------
    {
      auto rejects = [&](const std::string& what, std::function<void(vexsim::Config&)> mutate) {
        auto bad = config; mutate(bad);
        try { bad.validate(); } catch (const std::exception&) { check(true, "refused: " + what); return; }
        check(false, "refused: " + what);
      };
      rejects("a body whose parent does not exist", [](auto& v) { v.bodies[0].parent = "nowhere"; });
      rejects("a parent chain that loops", [](auto& v) { v.bodies[0].parent = "extension"; });
      rejects("a joint with no measured travel", [](auto& v) { v.bodies[1].max = v.bodies[1].min; });
      rejects("a start pose outside the measured travel", [](auto& v) { v.bodies[1].start = 200; });
      rejects("a gearing that cannot hold the joint's own mass",
              [](auto& v) { v.bodies[1].output_per_motor_rev = 20; });
      rejects("a mechanism no button reaches", [](auto& v) { v.controls.actions.clear(); });
      rejects("an action bound to a mechanism that does not exist",
              [](auto& v) { v.controls.actions[0].action = "ghost"; });
      rejects("two actions on the same button combination",
              [](auto& v) { v.controls.actions[1].buttons = v.controls.actions[0].buttons; });
      rejects("a latched target outside the joint's travel", [](auto& v) { v.controls.actions[4].target = 400; });
      rejects("a driven body with no motor wired to it",
              [](auto& v) { v.motors.erase(v.motors.begin() + 4); });
      rejects("a body wired to fewer motors than it states",
              [](auto& v) { v.motors.erase(v.motors.begin() + 5); });
      rejects("a motor assigned to nothing on the robot", [](auto& v) { v.motors[4].assignment = "ghost"; });
      rejects("two motors on one smart port", [](auto& v) { v.motors[4].port = v.motors[0].port; });
      rejects("a body name that is already a built-in body", [](auto& v) { v.bodies[0].name = "chassis"; });
      rejects("two bodies with the same name", [](auto& v) { v.bodies[1].name = v.bodies[0].name; });
      rejects("bodies that weigh more than the robot", [](auto& v) { v.bodies[0].mass_kg = v.mass_kg; });
      rejects("a body whose mass has no extents to spread over",
              [](auto& v) { v.bodies[0].inertia_size_m = {}; });
      // Every button an action may name has to be one the V5 path can actually read,
      // or the binding is real on a desktop gamepad and dead on the robot.
      rejects("a mechanism bound to a button the V5 Controller does not have",
              [](auto& v) { v.controls.actions[0].buttons = {"start"}; });
      rejects("an action bound to both an axis and buttons",
              [](auto& v) { v.controls.actions.back().buttons = {"a"}; });
      rejects("an axis that is also a latched pose",
              [](auto& v) { v.controls.actions.back().latch = true; v.controls.actions.back().target = 0.1; });
      rejects("an axis name that is not an axis",
              [](auto& v) { v.controls.actions.back().axis = "throttle"; });
      rejects("a deadband that swallows the whole axis",
              [](auto& v) { v.controls.actions.back().deadband = 1.0; });
      rejects("a pose latched to a joint that cannot hold one",
              [](auto& v) { v.bodies[1].hold = false; });
      rejects("a joint that is both linked and driven",
              [](auto& v) { v.bodies[1].linked_to = "turret"; });
    }

    {
      // A piston on the extension: no motor, one button that flips it each press,
      // and full stroke in a fraction of a second, which is what makes a pneumatic
      // clamp feel different from a motor-driven one.
      auto piston = config;
      auto& extension = piston.bodies[2];
      extension.actuator = "pneumatic";
      extension.pneumatic_force = 40;
      piston.motors.erase(std::remove_if(piston.motors.begin(), piston.motors.end(),
                                         [](const auto& m) { return m.assignment == "extension"; }), piston.motors.end());
      piston.controls.actions.erase(std::remove_if(piston.controls.actions.begin(), piston.controls.actions.end(),
                                                   [](const auto& a) { return a.action == "extension"; }),
                                    piston.controls.actions.end());
      vexsim::ActionBinding toggle; toggle.action = "extension"; toggle.buttons = {"a"}; toggle.toggle = true;
      piston.controls.actions.push_back(toggle);
      piston.validate();
      vexsim::Simulation sim(piston);
      vexsim::Command press; press.actions = {{"extension", 0, false, 0, true}};
      run(sim, {}, .3);
      check(joint_of(sim.state(), "extension") < .01, "a piston starts retracted at its rest pose");
      run(sim, press, .05); run(sim, {}, .4);
      const double out = joint_of(sim.state(), "extension");
      check(out > .24, "one press drives the piston to full stroke within half a second, with no motor");
      run(sim, press, .8);
      check(joint_of(sim.state(), "extension") < .01, "the next press brings it back");
      check(joint_of(sim.state(), "extension") < .01, "and holding that press for most of a second does not flip it again");
      vexsim::Command out_cmd; out_cmd.actions = {{"extension", 1, false, 0, false}};
      run(sim, out_cmd, .5); run(sim, {}, 1);
      check(joint_of(sim.state(), "extension") > .24, "a held extend button sets the end and it stays there");
    }

    if (failures) throw std::runtime_error(std::to_string(failures) + " imported-mechanism test(s) failed");
    std::cout << "PASS: imported mechanism tree, actuation, chords and refusals\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
