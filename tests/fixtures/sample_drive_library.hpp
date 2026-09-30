#pragma once
#include <algorithm>

// A tiny stand-in for team-owned desktop C++ control logic. The plug-in calls
// this library; no simulator internals are exposed to it.
class SampleDriveLibrary {
 public:
  void reset(double position) { start_=position; }
  double command(double position) const {
    const double remaining=.24-(position-start_);
    return remaining<=.012?0:std::clamp(remaining*2.5,.18,.48);
  }
 private:
  double start_{};
};
