#pragma once
#include "vexsim/simulation.hpp"
#include <filesystem>
#include <string>
#include <vector>

namespace vexsim {
// An autonomous routine is a list of steps a driver could have written down. Each
// step names what to do and the condition that finishes it, so a routine is
// readable, reviewable and deterministic: the same routine on the same profile
// produces the same run, because nothing here reads a clock or a random number.
//
// Steps end on whichever of their conditions comes first, and every step carries a
// timeout so a routine can never hang. A step that times out is recorded as such
// rather than silently treated as success, because an autonomous that quietly
// skipped its intake is worse than one that reports it.
struct AutonStep {
  std::string action;        // built-in action, joint (pose), or motor (timed effort)
  std::string joint;         // imported body's command name for joint or motor
  double value{};            // metres, degrees, height in metres, or a command level
  double timeout_s{3};
  double tolerance{};        // metres or degrees; defaults per action when zero
  double power{.5};          // drive/turn effort in (0,1]
  int loader{-1};            // load: which Loader, -1 for the nearest
  bool cups{};               // load: Cup instead of Pin
  bool pair{};               // load: a Pin already seated in a Cup, as one object
  std::string note;          // free text, carried through to the report
};
// Where the robot is set down before the routine runs. A routine that leaves this
// out starts from the profile's own start pose, so existing routines are
// unaffected; one that sets it is placed there first, the way a driver lines the
// robot up against a tile edge before autonomous.
struct AutonStart {
  bool set{};
  double x_m{}, y_m{}, heading_deg{};
};
struct AutonProgram {
  std::string name;
  AutonStart start{};
  std::vector<AutonStep> steps;
  void validate() const;
};
struct AutonStepResult {
  std::string action, note;
  double seconds{}, error{};   // time the step took, and how far it ended from its target
  bool finished{};             // false means it timed out
};
struct AutonResult {
  std::vector<AutonStepResult> steps;
  double seconds{};
  int completed{}, timed_out{};
  double points_red{}, points_blue{};
  int scored{};
  bool ok() const { return timed_out == 0; }
};
// Parses and validates a routine file. Throws with the filename and the reason,
// the same contract load_config uses.
AutonProgram load_auton(const std::filesystem::path& path);
AutonProgram parse_auton(const std::string& text, const std::string& where);
// Save an editor-built routine in the same schema used by --auton and headless.
// Validation happens before touching the destination; a temporary file is then
// renamed over it so an interrupted save cannot leave a half-written routine.
void save_auton(const AutonProgram& program, const std::filesystem::path& path);
// Runs the routine against a live simulation, stepping it at its own timestep.
// Returns when every step is done or has timed out.
AutonResult run_auton(Simulation& sim, const AutonProgram& program);
// One control decision, exposed so a GUI can drive a routine frame by frame
// instead of running it to completion. Returns false once the routine is over.
class AutonRunner {
 public:
  AutonRunner(const AutonProgram& program, const State& start, const Config* profile=nullptr);
  bool running() const { return step_ < program_.steps.size(); }
  size_t step_index() const { return step_; }
  const AutonProgram& program() const { return program_; }
  // Advances the routine by one control period and returns the command to apply.
  // `loader` and `cups` are set when the step asks for a match load this tick.
  Command advance(const State& now, double dt, int* loader, bool* cups, bool* pairs=nullptr);
  const AutonResult& result() const { return result_; }
 private:
  void begin(const State& now);
  AutonProgram program_;
  const Config* profile_{};
  std::vector<size_t> body_indices_; // per step; checked against the active profile at construction
  AutonResult result_;
  size_t step_{};
  double elapsed_{}, start_x_{}, start_y_{}, start_heading_{};
  int phase_{};          // score walks through present, lower, align, release
  double phase_at_{};    // elapsed time when the current score phase began
  bool begun_{};
};
}
