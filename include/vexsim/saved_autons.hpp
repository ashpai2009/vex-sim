#pragma once
#include <atomic>
#include <chrono>
#include <filesystem>
#include <memory>
#include <mutex>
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
  // Mirrored source, generated port map and per-file objects of the build.
  std::filesystem::path cache() const { return executable.string() + ".cache"; }
  // Edits made in the window's code editor (Step 10), laid over the mirrored
  // source at build time; the team's own checkout is untouched.
  std::filesystem::path edits() const { return executable.string() + ".edits"; }
};
// Reads autons.json beside the profile. Paths in it are relative to that file.
// A missing file is an empty list; a malformed one throws with the reason.
std::vector<SavedAuton> load_saved_autons(const std::filesystem::path& profile,
                                          const std::filesystem::path& repo_root);
// How a built program compares with what it was built from, judged by file
// times against the last successful build (a quick check the window can make).
enum class AutonFreshness {
  Ready,        // nothing changed: run the existing program
  CheckDevices, // only the robot profile changed: the builder regenerates the
                // port/device map and recompiles only if that map changed
  Stale,        // never built, or team source or the simulator's device layer changed
};
AutonFreshness saved_auton_freshness(const SavedAuton& auton, const std::filesystem::path& profile,
                                     const std::filesystem::path& repo_root);
bool saved_auton_stale(const SavedAuton& auton, const std::filesystem::path& profile,
                       const std::filesystem::path& repo_root);

// Builds one code auton in a background process so the window keeps drawing.
// The builder's output goes to a log file in the build cache, and its progress
// lines become the stage shown on screen. A build that runs longer than its
// timeout, is cancelled, or outlives this object is killed, so a stuck
// compiler can never leave the window waiting.
class AutonBuild {
 public:
  enum class Status { Idle, Building, Succeeded, Failed };
  struct Progress {
    std::string stage;  // scan, copy, portmap, compile, link, done, failed
    std::string detail; // the builder's last note for that stage
    int done{}, total{}; // compiled files so far, of those that needed compiling
    double elapsed_s{};
  };
  ~AutonBuild();
  // timeout_s <= 0 reads VEXSIM_AUTON_BUILD_TIMEOUT_S, else 15 minutes.
  void start(const SavedAuton& auton, const std::filesystem::path& profile,
             const std::filesystem::path& repo_root, double timeout_s = 0);
  Status status() const { return status_.load(); }
  Progress progress() const;
  void cancel() { cancel_ = true; }
  // Why a failed build failed: the first compiler errors, or a timeout,
  // cancellation or exit status when there were none.
  std::string failure() const;
  const std::filesystem::path& log() const { return log_; }
  void acknowledge() { if (status_ != Status::Building) status_ = Status::Idle; }
 private:
  void run(std::vector<std::string> argv, double timeout_s);
  std::thread worker_;
  std::atomic<Status> status_{Status::Idle};
  std::atomic<bool> cancel_{};
  std::filesystem::path log_, mirror_;
  mutable std::mutex mutex_;
  Progress progress_;
  std::vector<std::string> errors_;
  std::string reason_;
  std::chrono::steady_clock::time_point started_;
};
}
