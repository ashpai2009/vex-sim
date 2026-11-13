#include "vexsim/saved_autons.hpp"
#include <json.hpp>
#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <sstream>
#include <stdexcept>
#include <sys/wait.h>
#include <unistd.h>

extern char** environ;

namespace vexsim {
namespace fs = std::filesystem;
namespace {
std::string slug(const std::string& name) {
  std::string out;
  for (unsigned char ch : name) {
    if (std::isalnum(ch)) out.push_back(static_cast<char>(std::tolower(ch)));
    else if (!out.empty() && out.back() != '-') out.push_back('-');
  }
  while (!out.empty() && out.back() == '-') out.pop_back();
  return out.empty() ? "auton" : out;
}
// Newest time among a file, or a tree's files and folders. A folder's own
// time changes when an entry is added, removed or renamed in it.
fs::file_time_type newest(const fs::path& path) {
  std::error_code error;
  fs::file_time_type latest = fs::last_write_time(path, error);
  if (error) return {};
  if (!fs::is_directory(path, error)) return latest;
  for (auto it = fs::recursive_directory_iterator(path, fs::directory_options::skip_permission_denied, error);
       it != fs::recursive_directory_iterator(); it.increment(error)) {
    if (error) break;
    if (it->is_directory() && it->path().filename().string().front() == '.') { it.disable_recursion_pending(); continue; }
    latest = std::max(latest, it->last_write_time(error));
  }
  return latest;
}
}

std::vector<SavedAuton> load_saved_autons(const fs::path& profile, const fs::path& repo_root) {
  const fs::path file = profile.parent_path() / "autons.json";
  if (!fs::exists(file)) return {};
  std::ifstream input(file);
  nlohmann::json document;
  try { input >> document; }
  catch (const std::exception& error) { throw std::runtime_error(file.string() + ": " + error.what()); }
  std::vector<SavedAuton> autons;
  for (const auto& entry : document.at("autons")) {
    SavedAuton auton;
    auton.name = entry.at("name").get<std::string>();
    auton.kind = entry.at("kind").get<std::string>();
    if (auton.kind != "pros" && auton.kind != "vexcode" && auton.kind != "routine")
      throw std::runtime_error(file.string() + ": auton '" + auton.name + "' kind must be pros, vexcode or routine");
    auton.source = fs::path(entry.at("source").get<std::string>());
    if (auton.source.is_relative()) auton.source = file.parent_path() / auton.source;
    if (entry.contains("start")) {
      const auto& start = entry.at("start");
      auton.has_start = true;
      auton.start_quadrant = start.at("quadrant").get<std::string>();
      auton.start_wall = start.at("wall").get<std::string>();
      auton.start_fraction = start.at("fraction").get<double>();
      auton.start_heading_deg = start.at("heading_deg").get<double>();
      static const std::vector<std::string> quadrants{"R1", "R2", "B1", "B2"}, walls{"north", "east", "south", "west"};
      if (std::find(quadrants.begin(), quadrants.end(), auton.start_quadrant) == quadrants.end() ||
          std::find(walls.begin(), walls.end(), auton.start_wall) == walls.end() ||
          !(auton.start_fraction >= 0 && auton.start_fraction <= 1))
        throw std::runtime_error(file.string() + ": auton '" + auton.name +
                                 "' start needs quadrant R1/R2/B1/B2, wall north/east/south/west and fraction 0..1");
    }
    if (auton.code())
      auton.executable = repo_root / "build/autons" / slug(profile.parent_path().filename().string() + "-" + auton.name) / "team-program";
    autons.push_back(std::move(auton));
  }
  return autons;
}

AutonFreshness saved_auton_freshness(const SavedAuton& auton, const fs::path& profile, const fs::path& repo_root) {
  if (!auton.code()) return AutonFreshness::Ready;
  std::error_code error;
  // The builder writes this stamp only after it succeeds, dated when that
  // build started, so an edit made during a build still counts as newer.
  const fs::path stamp = auton.cache() / "build.stamp";
  if (!fs::exists(auton.executable, error) || !fs::exists(stamp, error)) return AutonFreshness::Stale;
  const auto built = fs::last_write_time(stamp, error);
  if (error) return AutonFreshness::Stale;
  for (const fs::path& input : {auton.source, auton.edits(), repo_root / "tools/pros-runtime.cpp",
       repo_root / "tools/build-pros-program.py", repo_root / "include/vexsim/pros_compat",
       repo_root / "include/vexsim/vexcode_compat", repo_root / "include/vexsim/auton_plugin.h",
       repo_root / "include/vexsim/pros_wire.hpp"})
    if (fs::exists(input, error) && newest(input) > built) return AutonFreshness::Stale;
  // Most profile edits (mass, friction, geometry) never reach the compiled
  // program; the builder decides from the port/device map it generates.
  if (newest(profile) > built) return AutonFreshness::CheckDevices;
  return AutonFreshness::Ready;
}
bool saved_auton_stale(const SavedAuton& auton, const fs::path& profile, const fs::path& repo_root) {
  return saved_auton_freshness(auton, profile, repo_root) != AutonFreshness::Ready;
}

AutonBuild::~AutonBuild() {
  cancel_ = true;
  if (worker_.joinable()) worker_.join();
}
void AutonBuild::start(const SavedAuton& auton, const fs::path& profile, const fs::path& repo_root, double timeout_s) {
  if (status_ == Status::Building) return;
  if (worker_.joinable()) worker_.join();
  fs::create_directories(auton.cache());
  log_ = auton.cache() / "build.log";
  if (timeout_s <= 0) {
    const char* configured = std::getenv("VEXSIM_AUTON_BUILD_TIMEOUT_S");
    timeout_s = configured ? std::atof(configured) : 0;
    if (timeout_s <= 0) timeout_s = 15 * 60;
  }
  {
    std::lock_guard lock(mutex_);
    started_ = std::chrono::steady_clock::now();
    progress_ = {"starting", "", 0, 0, 0};
    errors_.clear();
    reason_.clear();
  }
  cancel_ = false;
  status_ = Status::Building;
  std::vector<std::string> argv{"python3", (repo_root / "tools/build-pros-program.py").string(), "--sdk", auton.kind,
                                profile.string(), auton.source.string(), "--output", auton.executable.string()};
  std::error_code exists_error;
  if (fs::is_directory(auton.edits(), exists_error)) { argv.push_back("--overlay"); argv.push_back(auton.edits().string()); }
  mirror_ = fs::weakly_canonical(auton.cache()) / "mirror";
  worker_ = std::thread([this, argv = std::move(argv), timeout_s] { run(argv, timeout_s); });
}

void AutonBuild::run(std::vector<std::string> argv, double timeout_s) {
  std::ofstream log(log_, std::ios::trunc);
  auto finish = [&](Status status, const std::string& reason) {
    {
      std::lock_guard lock(mutex_);
      reason_ = reason;
      progress_.elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - started_).count();
      if (status == Status::Failed) progress_.stage = "failed";
    }
    if (!reason.empty()) log << "[vexsim-build] " << reason << "\n";
    log.flush();
    status_ = status;
  };
  int pipe_fds[2];
  if (pipe(pipe_fds) != 0) return finish(Status::Failed, "could not start the builder: no pipe");
  posix_spawn_file_actions_t actions;
  posix_spawnattr_t attributes;
  posix_spawn_file_actions_init(&actions);
  posix_spawn_file_actions_addopen(&actions, 0, "/dev/null", O_RDONLY, 0);
  posix_spawn_file_actions_adddup2(&actions, pipe_fds[1], 1);
  posix_spawn_file_actions_adddup2(&actions, pipe_fds[1], 2);
  posix_spawnattr_init(&attributes);
  // Its own process group, so cancelling stops clang++ as well as Python, and
  // none of the window's other descriptors leak into the compiler.
  posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETPGROUP | POSIX_SPAWN_CLOEXEC_DEFAULT);
  posix_spawnattr_setpgroup(&attributes, 0);
  std::vector<char*> args;
  for (auto& arg : argv) args.push_back(arg.data());
  args.push_back(nullptr);
  pid_t child = -1;
  const int spawned = posix_spawnp(&child, args[0], &actions, &attributes, args.data(), environ);
  posix_spawn_file_actions_destroy(&actions);
  posix_spawnattr_destroy(&attributes);
  close(pipe_fds[1]);
  if (spawned != 0) {
    close(pipe_fds[0]);
    return finish(Status::Failed, std::string("could not start python3: ") + std::strerror(spawned));
  }
  auto take_line = [&](const std::string& line) {
    log << line << '\n';
    std::lock_guard lock(mutex_);
    static const std::string tag = "[vexsim-build] ";
    if (line.rfind(tag, 0) == 0) {
      std::istringstream fields(line.substr(tag.size()));
      std::string stage, at, detail;
      fields >> stage >> at;
      std::getline(fields >> std::ws, detail);
      progress_.stage = stage;
      progress_.detail = detail;
      int done = 0, total = 0;
      if (stage == "compile" && std::sscanf(detail.c_str(), "%d/%d", &done, &total) == 2) {
        progress_.done = done;
        progress_.total = total;
      } else if (stage == "compile" && std::sscanf(detail.c_str(), "%d of", &total) == 1) {
        progress_.done = 0;
        progress_.total = total;
      }
    } else if (errors_.size() < 3 && line.find("error:") != std::string::npos && line.rfind("error: compiling", 0) != 0) {
      // "/cache/mirror/src/file.cpp:12:3: error: ..." reads as "src/file.cpp:12:3: error: ...",
      // the path in the team's project; anything else keeps only its file name.
      const std::string prefix = mirror_.string() + "/";
      if (line.rfind(prefix, 0) == 0) errors_.push_back(line.substr(prefix.size()));
      else {
        const auto at = line.find(": error:");
        const auto slash = at == std::string::npos ? std::string::npos : line.rfind('/', at);
        errors_.push_back(slash == std::string::npos ? line : line.substr(slash + 1));
      }
    }
  };
  std::string pending, stop_reason;
  auto take_lines = [&] {
    for (size_t end; (end = pending.find('\n')) != std::string::npos; pending.erase(0, end + 1))
      take_line(pending.substr(0, end));
  };
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
  bool open = true, signalled = false;
  std::chrono::steady_clock::time_point signalled_at;
  while (true) {
    if (open) {
      pollfd ready{pipe_fds[0], POLLIN, 0};
      if (poll(&ready, 1, 100) > 0) {
        char buffer[4096];
        const ssize_t count = read(pipe_fds[0], buffer, sizeof buffer);
        if (count <= 0) open = false;
        else { pending.append(buffer, size_t(count)); take_lines(); }
      }
    } else std::this_thread::sleep_for(std::chrono::milliseconds(20));
    int wait_status = 0;
    if (waitpid(child, &wait_status, WNOHANG) == child) {
      // Whatever the builder wrote just before it exited.
      char buffer[4096];
      for (ssize_t count; open && (count = read(pipe_fds[0], buffer, sizeof buffer)) > 0;)
        pending.append(buffer, size_t(count));
      take_lines();
      if (!pending.empty()) take_line(pending);
      close(pipe_fds[0]);
      if (!stop_reason.empty()) return finish(Status::Failed, stop_reason);
      if (WIFEXITED(wait_status) && WEXITSTATUS(wait_status) == 0) return finish(Status::Succeeded, "");
      return finish(Status::Failed, WIFEXITED(wait_status) ?
        "builder exited with status " + std::to_string(WEXITSTATUS(wait_status)) :
        "builder stopped by signal " + std::to_string(WTERMSIG(wait_status)));
    }
    const auto now = std::chrono::steady_clock::now();
    if (!signalled && (cancel_ || now > deadline)) {
      stop_reason = cancel_ ? "build cancelled" : "build timed out after " + std::to_string(int(timeout_s)) + " s";
      kill(-child, SIGTERM);
      signalled = true;
      signalled_at = now;
    } else if (signalled && now - signalled_at > std::chrono::seconds(3)) {
      kill(-child, SIGKILL);
    }
  }
}

AutonBuild::Progress AutonBuild::progress() const {
  std::lock_guard lock(mutex_);
  Progress progress = progress_;
  if (status_ == Status::Building)
    progress.elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - started_).count();
  return progress;
}
std::string AutonBuild::failure() const {
  std::lock_guard lock(mutex_);
  std::string text;
  for (const auto& line : errors_) text += (text.empty() ? "" : "\n") + line.substr(0, 140);
  if (text.empty()) return reason_.empty() ? "build failed" : reason_;
  // A timeout or cancellation matters more than errors printed on the way.
  if (!reason_.empty() && reason_.rfind("builder exited", 0) != 0) text = reason_ + "\n" + text;
  return text;
}
}
