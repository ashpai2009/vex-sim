#pragma once
#include <atomic>
#include <filesystem>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace vexsim {
// One autonomous a team can pick from the simulator's Saved Autons list. It is
// either the team's own PROS or VEXcode project, built into a desktop program
// that drives the virtual robot, or a built-in routine JSON. Listed in
// autons.json beside the robot profile; `./sim save-auton` adds entries.
struct SavedAuton {
  std::string name;
  std::string kind;                 // "pros", "vexcode" or "routine"
  std::filesystem::path source;     // project folder, or routine file
  std::filesystem::path executable; // built team program (code autons only)
  // Where the team lines the robot up for this auton, as chosen in setup: a
  // quadrant (R1, R2, B1, B2), its start wall, the fraction along it and a
  // heading. The code only moves relative to this, so it is part of the auton.
  bool has_start{};
  std::string start_quadrant, start_wall;
  double start_fraction{.5}, start_heading_deg{};
  bool code() const { return kind != "routine"; }
};
// Reads autons.json beside the profile. Paths in it are relative to that file.
// A missing file is an empty list; a malformed one throws with the reason.
std::vector<SavedAuton> load_saved_autons(const std::filesystem::path& profile,
                                          const std::filesystem::path& repo_root);
// True when the built program is missing or older than the team source, the
// robot profile or the simulator's device layer it was compiled against.
bool saved_auton_stale(const SavedAuton& auton, const std::filesystem::path& profile,
                       const std::filesystem::path& repo_root);

// Builds one code auton in the background so the window keeps drawing. The
// compiler's output goes to a log file next to the program.
class AutonBuild {
 public:
  enum class Status { Idle, Building, Succeeded, Failed };
  ~AutonBuild();
  void start(const SavedAuton& auton, const std::filesystem::path& profile,
             const std::filesystem::path& repo_root);
  Status status() const { return status_.load(); }
  // Last few compiler lines of a failed build, for the on-screen notice.
  std::string failure() const;
  void acknowledge() { if (status_ != Status::Building) status_ = Status::Idle; }
 private:
  std::thread worker_;
  std::atomic<Status> status_{Status::Idle};
  std::filesystem::path log_;
};
}
