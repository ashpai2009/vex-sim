#pragma once
// A V5RC Override Head-to-Head Match clock and its scoring lifecycle, per Game Manual
// v2.1 (October 8, 2026, current on 2026-11-11), Section 2, read through a summarising
// fetch tool (docs/RULES_CHECK.md says how):
//
//   * "a fifteen (0:15) second Autonomous Period followed by a one minute and
//     forty-five second (1:45) Driver Controlled Period": the Match ends at 2:00 of
//     Match time (the pause between the periods is not Match time).
//   * Endgame: "the last 10 seconds of a Head-to-Head Match" (glossary).
//   * SC7: the Autonomous Bonus "is evaluated immediately after the Autonomous Period
//     ends": 12 points to the Alliance with the most points; a tie, "including a
//     zero-to-zero tie", 6 each (SC7.2). SC7.1 leaves Midfield Robots and Midfield Goal
//     yellow Ownership out (OverrideScore::autonomous_red/blue). SC7.3/SC7.4 move or
//     cancel the bonus for Violations, which the simulator does not detect, so a result
//     here always says violations_checked = false and is never an official result.
//   * SC1: "All scoring statuses are evaluated after the Match ends", "five seconds
//     after the Match ends" or "once all Scoring Objects, Field Elements, and Robots on
//     the Field come to rest, whichever comes first". The caller decides "at rest".
//
// Not here: SC8 Autonomous Win Point (needs the Autonomous Line, per-Goal counts and
// Field Perimeter contact evidence) and every violation. Free Practice and Robot Skills
// do not use this clock (Skills is one 1:00 period scored under RSC3).
#include "vexsim/override_scoring.hpp"

namespace vexsim {
enum class MatchPhase { Autonomous, Driver, Ended, Scored };

struct MatchTiming {
  double autonomous_s{15}, driver_s{105}, endgame_s{10}, score_after_s{5};
  double end_s() const { return autonomous_s + driver_s; }
};

struct MatchResult {
  bool autonomous_evaluated{};
  double autonomous_red{}, autonomous_blue{};   // SC7.1 scores at the end of Autonomous
  double bonus_red{}, bonus_blue{};             // SC7 / SC7.2, before any violation
  bool final_evaluated{};
  double final_time_s{};                        // Match time the final score was taken
  bool final_at_rest{};                         // taken early because everything rested
  double field_red{}, field_blue{};             // SC2-SC6 at that moment
  double total_red{}, total_blue{};             // field + bonus
  bool violations_checked{false};               // always false: nothing detects them
};

class MatchClock {
 public:
  explicit MatchClock(MatchTiming timing = {}) : timing_(timing) {}
  // Advance to `match_time_s` (seconds of Match time since Autonomous began) with the
  // field's current score; `at_rest` says nothing on the field is moving. Returns the
  // phase after the update. Scores taken at a boundary are frozen afterwards.
  MatchPhase update(double match_time_s, const OverrideScore& score, bool at_rest);
  MatchPhase phase() const { return phase_; }
  bool endgame() const;
  double remaining_s() const;
  const MatchResult& result() const { return result_; }
  const MatchTiming& timing() const { return timing_; }
  double time_s() const { return time_s_; }
 private:
  MatchTiming timing_;
  MatchPhase phase_{MatchPhase::Autonomous};
  double time_s_{};
  MatchResult result_;
};
// The SC7/SC7.2 bonus for two Autonomous Period scores (no violations considered).
void autonomous_bonus(double red, double blue, double& bonus_red, double& bonus_blue);
}
