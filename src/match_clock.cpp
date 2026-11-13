#include "vexsim/match_clock.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace vexsim {
void autonomous_bonus(double red, double blue, double& bonus_red, double& bonus_blue) {
  bonus_red = bonus_blue = 0;
  if (red == blue) bonus_red = bonus_blue = 6;   // SC7.2, including 0-0
  else (red > blue ? bonus_red : bonus_blue) = 12;
}

bool MatchClock::endgame() const {
  return phase_ == MatchPhase::Driver && time_s_ >= timing_.end_s() - timing_.endgame_s;
}

double MatchClock::remaining_s() const { return std::max(0., timing_.end_s() - time_s_); }

MatchPhase MatchClock::update(double t, const OverrideScore& score, bool at_rest) {
  if (!std::isfinite(t) || t < time_s_) throw std::runtime_error("match time must be finite and never go back");
  time_s_ = t;
  if (phase_ == MatchPhase::Autonomous && t >= timing_.autonomous_s) {
    // "evaluated immediately after the Autonomous Period ends": the score passed with
    // the first update at or after 0:15 is taken as the score at 0:15.
    result_.autonomous_evaluated = true;
    result_.autonomous_red = score.autonomous_red;
    result_.autonomous_blue = score.autonomous_blue;
    autonomous_bonus(score.autonomous_red, score.autonomous_blue, result_.bonus_red, result_.bonus_blue);
    phase_ = MatchPhase::Driver;
  }
  if (phase_ == MatchPhase::Driver && t >= timing_.end_s()) phase_ = MatchPhase::Ended;
  if (phase_ == MatchPhase::Ended) {
    const bool waited = t >= timing_.end_s() + timing_.score_after_s;
    if (waited || at_rest) {
      result_.final_evaluated = true;
      result_.final_time_s = t;
      result_.final_at_rest = at_rest && !waited;
      result_.field_red = score.red;
      result_.field_blue = score.blue;
      result_.total_red = score.red + result_.bonus_red;
      result_.total_blue = score.blue + result_.bonus_blue;
      phase_ = MatchPhase::Scored;
    }
  }
  return phase_;
}
}
