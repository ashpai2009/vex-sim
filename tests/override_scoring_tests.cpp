// Override scoring per Game Manual v2.1 SC2-SC6 (src/override_scoring.cpp,
// docs/RULES_CHECK.md): synthetic placements with known answers, then the shipped
// field's starting state and a Robot in the Midfield through the real Simulation.
#include "vexsim/override_scoring.hpp"
#include "vexsim/match_clock.hpp"
#include "vexsim/config.hpp"
#include "vexsim/simulation.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace vexsim;
namespace {
int failures = 0;
void check(bool ok, const std::string& what) {
  std::cout << (ok ? "PASS " : "FAIL ") << what << '\n';
  if (!ok) ++failures;
}
// A Goal at (x, y) whose rim is at top_z; a Pin standing in it, its bottom tip 20 mm below the rim.
ScoringGoal goal(double x, double y, double top, bool mid = false) { return {{x, y, 0}, top, mid}; }
ScoringPin pin_in(const ScoringGoal& g, std::string top, std::string bottom) {
  return {{g.base[0], g.base[1], g.top_z - .02 + pin_half_length_m}, {0, 0, 1}, top, bottom};
}
ScoringRobot robot_at(double x, double y, double half, std::string alliance = "red") {
  ScoringRobot r; r.alliance = alliance;
  r.footprint = {{{x - half, y - half}, {x + half, y - half}, {x + half, y + half}, {x - half, y + half}}};
  return r;
}
}  // namespace

int main(int argc, char** argv) {
  try {
    const std::array<char, 4> neutral{{'n', 'n', 'n', 'n'}};
    const auto low = goal(-1.1961, -.5981, .0825);   // quadrant 3 (-x wall)
    const auto mid = goal(0, 0, .2227, true);
    check(override_quadrant(-1.1961, -.5981) == 3 && override_quadrant(.5981, -1.1961) == 0 &&
          override_quadrant(1.2, .5) == 1 && override_quadrant(.2, 1.3) == 2, "Quadrants follow the diagonals to each wall");

    // SC3: the half in the Goal is hidden; the other is Scored by its colour.
    auto s = score_override({pin_in(low, "red", "yellow")}, {}, {low}, neutral, {}, .297);
    check(s.placed_pins == 1 && s.red == 5 && s.blue == 0, "red half up in a Goal scores 5 for red, the hidden yellow half nothing");
    s = score_override({pin_in(low, "yellow", "red")}, {}, {low}, neutral, {}, .297);
    check(s.red == 0 && s.yellow_unowned == 1, "yellow half up with a neutral Toggle is not Owned (0)");
    s = score_override({pin_in(low, "yellow", "red")}, {}, {low}, {{'n', 'n', 'n', 'b'}}, {}, .297);
    check(s.blue == 10 && s.yellow_blue == 1, "SC5: the Quadrant's Toggle set to blue Owns the yellow half (10)");
    s = score_override({pin_in(low, "yellow", "red")}, {}, {low}, {{'n', 'n', 'n', 'Y'}}, {}, .297);
    check(s.red + s.blue == 0, "a Toggle set to yellow Owns nothing");

    // SC2: Pin lying on the floor beside a Goal, or held above it, is not Placed.
    ScoringPin lying{{low.base[0] + .12, low.base[1], .04}, {1, 0, 0}, "red", "yellow"};
    ScoringPin above{{low.base[0], low.base[1], low.top_z + .05 + pin_half_length_m}, {0, 0, 1}, "red", "yellow"};
    s = score_override({lying, above}, {}, {low}, neutral, {}, .297);
    check(s.placed_pins == 0 && s.red == 0, "Pins lying beside or held 50 mm above a Goal are not Placed");

    // SC2 chain: Pin in Goal, Cup over its top, second Pin in the Cup.
    const auto base = pin_in(low, "yellow", "yellow");
    const double cup_z = base.centre[2] + pin_half_length_m + cup_half_length_m - .03;  // Cup's lower bore over the Pin tip
    ScoringCup gray_up{{low.base[0], low.base[1], cup_z}, {0, 0, 1}, true};
    ScoringPin second{{low.base[0], low.base[1], cup_z + cup_half_length_m - .03 + pin_half_length_m}, {0, 0, 1}, "red", "blue"};
    s = score_override({base, second}, {gray_up}, {low}, {{'n', 'n', 'n', 'r'}}, {}, .297);
    // base: bottom in Goal (hidden), top in the Cup's clear lower half (visible, yellow, Owned by red: 10);
    // second: bottom in the gray upper half (hidden), top red (5).
    check(s.placed_pins == 2 && s.placed_cups == 1 && s.red == 15 && s.blue == 0,
          "Pin-Cup-Pin stack: Cup Placed, its gray half hides the blue end, clear half shows the yellow (red 15)");
    ScoringCup clear_up = gray_up; clear_up.top_opaque = false;
    s = score_override({base, second}, {clear_up}, {low}, {{'n', 'n', 'n', 'r'}}, {}, .297);
    check(s.red == 5 && s.blue == 5, "clear side up: the second Pin's blue end shows (5 each); the yellow under the gray half is hidden");

    // SC5/SC6: Midfield Goal Ownership by Robots in the Midfield, 8 each.
    s = score_override({pin_in(mid, "yellow", "yellow")}, {}, {mid}, neutral, {robot_at(.25, 0, .16)}, .297);
    check(s.midfield_red == 1 && s.red == 8 + 10, "a red Robot in the Midfield scores 8 and Owns the Midfield Goal's yellow half");
    s = score_override({pin_in(mid, "yellow", "yellow")}, {}, {mid}, neutral,
                       {robot_at(.25, 0, .16), robot_at(-.25, 0, .16, "blue")}, .297);
    check(s.red == 8 && s.blue == 8 && s.yellow_unowned == 1, "tied Robots in the Midfield: 8 each, no Ownership");
    // SC7.1: the Autonomous Period's score leaves out the Midfield Robot and the
    // Midfield Goal's yellow Ownership; a red half in a Quadrant Goal still counts.
    s = score_override({pin_in(mid, "yellow", "yellow"), pin_in(low, "red", "yellow")}, {}, {low, mid}, neutral,
                       {robot_at(.25, 0, .16)}, .297);
    check(s.red == 8 + 10 + 5 && s.autonomous_red == 5 && s.autonomous_blue == 0,
          "SC7.1: Autonomous score excludes the Midfield Robot (8) and Midfield yellow Ownership (10): 23 -> 5");

    // Match clock (manual 2.1): 0:15 Autonomous, 1:45 Driver, Endgame the last 10 s,
    // final score 5 s after the end or once everything rests (SC1), bonus at 0:15 (SC7).
    {
      OverrideScore red_ahead; red_ahead.red = red_ahead.autonomous_red = 10; red_ahead.blue = red_ahead.autonomous_blue = 5;
      OverrideScore tie{};
      MatchClock clock;
      check(clock.update(14.998, red_ahead, false) == MatchPhase::Autonomous && !clock.result().autonomous_evaluated,
            "clock: 14.998 s is still Autonomous; no bonus yet");
      check(clock.update(15.0, red_ahead, false) == MatchPhase::Driver && clock.result().bonus_red == 12
            && clock.result().bonus_blue == 0 && clock.result().autonomous_red == 10,
            "clock: at 0:15 Driver Control starts and the Alliance ahead gets 12");
      OverrideScore later = red_ahead; later.autonomous_red = 0; later.autonomous_blue = 40;
      clock.update(30, later, false);
      check(clock.result().bonus_red == 12, "clock: the bonus is frozen at 0:15; later scoring does not change it");
      clock.update(109.998, later, false);
      check(!clock.endgame() && std::abs(clock.remaining_s() - 10.002) < 1e-9, "clock: 109.998 s is not yet Endgame");
      clock.update(110.0, later, false);
      check(clock.endgame() && clock.phase() == MatchPhase::Driver, "clock: Endgame is the last 10 s (from 1:50)");
      check(clock.update(120.0, later, false) == MatchPhase::Ended && !clock.result().final_evaluated,
            "clock: at 2:00 the Match ends; nothing has stopped yet, so no final score");
      check(clock.update(124.998, later, false) == MatchPhase::Ended, "clock: still waiting at 4.998 s after the end");
      OverrideScore end; end.red = 30; end.blue = 41;
      check(clock.update(125.0, end, false) == MatchPhase::Scored && clock.result().total_red == 30 + 12
            && clock.result().total_blue == 41 && !clock.result().final_at_rest,
            "SC1: 5 s after the end the score is taken (field + bonus: red 42, blue 41)");
      OverrideScore changed = end; changed.blue = 99;
      clock.update(140, changed, true);
      check(clock.result().total_blue == 41, "SC1: the final score is frozen once taken");
      check(!clock.result().violations_checked, "every result says violations were not checked");

      MatchClock resting;
      resting.update(15, tie, false);
      check(resting.result().bonus_red == 6 && resting.result().bonus_blue == 6, "SC7.2: a 0-0 Autonomous tie gives 6 each");
      resting.update(119.9, end, true);
      check(resting.phase() == MatchPhase::Driver, "SC1: at rest before the end changes nothing");
      check(resting.update(121.0, end, true) == MatchPhase::Scored && resting.result().final_at_rest
            && resting.result().final_time_s == 121.0, "SC1: everything at rest 1 s after the end scores then, not at 5 s");
      bool refused = false;
      try { resting.update(100, end, true); } catch (const std::exception&) { refused = true; }
      check(refused, "clock: Match time never goes back");
      double br = 0, bb = 0; autonomous_bonus(3, 8, br, bb);
      check(br == 0 && bb == 12, "SC7: blue ahead after Autonomous gets 12");
    }
    check(!in_midfield(robot_at(.5, .5, .15), .297) && in_midfield(robot_at(.44, 0, .15), .297),
          "Midfield counts a Robot partly inside the square and not one beside it");

    // RSC3 (Robot Skills): a Quadrant's colour is its Alliance Goal's; red/blue halves
    // score only in their own colour's Quadrant or the Midfield Goal; yellow halves only
    // when that Quadrant's Toggle shows the Quadrant's colour (Midfield: Robot in it).
    auto red_goal = low; red_goal.colour = 'r';                      // quadrant 3, red
    const auto neutral_q3 = goal(-1.1961, .5981, .1465);             // also quadrant 3
    const auto blue_goal = [&] { auto g = goal(1.1961, .5981, .0825); g.colour = 'b'; return g; }();  // quadrant 1
    const std::vector<ScoringGoal> skills_goals{red_goal, neutral_q3, blue_goal, mid};
    s = score_override({pin_in(neutral_q3, "red", "yellow"), pin_in(neutral_q3, "blue", "yellow")}, {}, skills_goals,
                       neutral, {}, .297, true);
    check(s.quadrant_colour[3] == 'r' && s.quadrant_colour[1] == 'b' && s.skills == 5 && s.red == 0 && s.blue == 0,
          "RSC3: in a red Quadrant the red half scores 5 to the team, the blue half nothing");
    s = score_override({pin_in(neutral_q3, "yellow", "red")}, {}, skills_goals, {{'n', 'n', 'n', 'b'}}, {}, .297, true);
    check(s.skills == 0 && s.yellow_unowned == 1, "RSC3: a blue Toggle in a red Quadrant Owns nothing (manual's example)");
    s = score_override({pin_in(neutral_q3, "yellow", "red")}, {}, skills_goals, {{'n', 'n', 'n', 'r'}}, {}, .297, true);
    check(s.skills == 10, "RSC3: the red Quadrant's Toggle set to red Owns its yellow half (10)");
    s = score_override({pin_in(mid, "blue", "yellow"), pin_in(mid, "yellow", "red")}, {}, skills_goals, neutral, {}, .297, true);
    check(s.skills == 5 && s.yellow_unowned == 1, "RSC3: Midfield Goal scores any alliance colour; its yellow needs a Robot in the Midfield");
    s = score_override({pin_in(mid, "yellow", "red")}, {}, skills_goals, neutral, {robot_at(.25, 0, .16)}, .297, true);
    check(s.skills == 8 + 10, "RSC3: the Robot in the Midfield scores 8 and Owns the Midfield Goal's yellow half");

    // The real field: Toggles start set to yellow (official setup), five Pins Placed.
    if (argc > 1) {
      auto config = load_config(argv[1], false);
      if (!config.has_field || config.field.game != "Override") throw std::runtime_error("expected an Override profile");
      Simulation sim(config);
      for (int i = 0; i < 250; ++i) sim.step(Command{});
      auto f = sim.state().field;
      check(f.official && std::string(f.toggle_set.begin(), f.toggle_set.end()) == "YYYY",
            "all four Toggles start seated and set to yellow (Override manual setup drawings)");
      check(f.placed_pins == 5 && f.official_red == 0 && f.official_blue == 0,
            "starting field: 5 Pins Placed, no points (yellow halves unowned) (" + std::to_string(f.placed_pins) + ")");
      sim.place_robot(.30, 0, 0);
      for (int i = 0; i < 50; ++i) sim.step(Command{});
      f = sim.state().field;
      std::cout << "  robot at (" << sim.state().x_m << ", " << sim.state().y_m << "), midfield robots " << f.midfield_robots
                << ", red " << f.official_red << ", blue " << f.official_blue << '\n';
      // 8 for the Robot (SC6) plus 10: the Midfield Goal's starting yellow Pin half is now
      // Owned by the only Alliance with a Robot in the Midfield (SC5).
      check(f.midfield_robots == 1 && f.official_red + f.official_blue == 18,
            "Robot across the Midfield edge: 8 for the Robot and 10 for the now-Owned Midfield Goal yellow half");
      // Skills field (RSC4: empty Goals) scored under RSC3, through the real Simulation.
      config.field = override_skills_field(std::move(config.field));
      Simulation skills(config);
      for (int i = 0; i < 250; ++i) skills.step(Command{});
      f = skills.state().field;
      check(f.official_skills_rules && f.placed_pins == 0 && f.official_skills == 0 && f.official_red + f.official_blue == 0,
            "Skills field: RSC3 scoring, empty Goals, nothing scored at the start");
      skills.place_robot(.30, 0, 0);
      for (int i = 0; i < 50; ++i) skills.step(Command{});
      f = skills.state().field;
      check(f.official_skills == 8, "Skills field: the Robot in the Midfield scores 8 (" + std::to_string(f.official_skills) + ")");
    }
  } catch (const std::exception& e) {
    std::cerr << "ERROR: " << e.what() << '\n';
    return 1;
  }
  std::cout << failures << " failure(s)\n";
  return failures ? 1 : 0;
}
