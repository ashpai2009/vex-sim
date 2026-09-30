#pragma once
#include "vexsim/auton_plugin.h"
#include "vexsim/simulation.hpp"
#include <filesystem>
#include <optional>

namespace vexsim {
// Loads a team-supplied desktop dynamic library. Deliberately separate from
// AutonRunner: the routine editor remains deterministic JSON, while this path
// executes code the user has explicitly built and selected on their machine.
class ExternalAuton {
 public:
  ExternalAuton(const std::filesystem::path& library, const Config& profile);
  ~ExternalAuton();
  ExternalAuton(const ExternalAuton&) = delete;
  ExternalAuton& operator=(const ExternalAuton&) = delete;
  void reset(const State& state);
  // nullopt means finished. Throws on plug-in error or invalid motor output.
  std::optional<Command> advance(const State& state, double dt_s);
  bool running() const { return running_; }
 private:
  void* handle_{};
  const Config& profile_;
  int (*reset_)(const vexsim_auton_state*){};
  int (*step_)(const vexsim_auton_state*,double,vexsim_auton_command*){};
  bool running_{};
};
}
