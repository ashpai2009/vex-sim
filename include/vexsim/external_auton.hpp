#pragma once
#include "vexsim/auton_plugin.h"
#include "vexsim/simulation.hpp"
#include <filesystem>
#include <optional>

namespace vexsim {
struct ExternalLoadRequest {int kind{},loader{};};
// Loads a team-supplied desktop dynamic library. Deliberately separate from
// AutonRunner: the routine editor remains deterministic JSON, while this path
// executes code the user has explicitly built and selected on their machine.
class ExternalAuton {
 public:
  ExternalAuton(const std::filesystem::path& library, const Config& profile);
  ~ExternalAuton();
  ExternalAuton(const ExternalAuton&) = delete;
  ExternalAuton& operator=(const ExternalAuton&) = delete;
  // driver selects the team's driver code (opcontrol) instead of autonomous;
  // it throws when the library has no driver-control extension.
  void reset(const State& state, bool driver = false);
  // True when the library exports the optional driver-control functions.
  bool supports_driver() const { return mode_ && controller_; }
  bool driver() const { return driver_; }
  // nullopt means finished. Throws on plug-in error or invalid motor output.
  // In driver mode, controller is this control tick's input (nullptr: neutral).
  std::optional<Command> advance(const State& state, double dt_s,
                                 const vexsim_controller_input* controller = nullptr);
  bool running() const { return running_; }
  ExternalLoadRequest load_request() const { return load_request_; }
 private:
  void* handle_{};
  const Config& profile_;
  int (*reset_)(const vexsim_auton_state*){};
  int (*step_)(const vexsim_auton_state*,double,vexsim_auton_command*){};
  int (*mode_)(int32_t){};
  void (*controller_)(const vexsim_controller_input*){};
  const char* (*error_)(){};
  bool running_{}, driver_{};
  ExternalLoadRequest load_request_{};
};
}
