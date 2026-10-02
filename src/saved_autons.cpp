#include "vexsim/saved_autons.hpp"
#include <json.hpp>
#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <stdexcept>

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
fs::file_time_type newest(const fs::path& path) {
  std::error_code error;
  if (fs::is_regular_file(path, error)) return fs::last_write_time(path, error);
  fs::file_time_type latest{};
  for (auto it = fs::recursive_directory_iterator(path, fs::directory_options::skip_permission_denied, error);
       it != fs::recursive_directory_iterator(); it.increment(error)) {
    if (error) break;
    if (it->is_directory() && it->path().filename().string().front() == '.') { it.disable_recursion_pending(); continue; }
    if (it->is_regular_file(error)) latest = std::max(latest, it->last_write_time(error));
  }
  return latest;
}
std::string quoted(const fs::path& path) {
  std::string out = "'";
  for (char ch : path.string()) out += ch == '\'' ? std::string("'\\''") : std::string(1, ch);
  return out + "'";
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

bool saved_auton_stale(const SavedAuton& auton, const fs::path& profile, const fs::path& repo_root) {
  if (!auton.code()) return false;
  std::error_code error;
  if (!fs::exists(auton.executable, error)) return true;
  const auto built = fs::last_write_time(auton.executable, error);
  for (const fs::path& input : {auton.source, profile, repo_root / "tools/pros-runtime.cpp",
       repo_root / "tools/build-pros-program.py", repo_root / "include/vexsim/pros_compat",
       repo_root / "include/vexsim/vexcode_compat", repo_root / "include/vexsim/auton_plugin.h",
       repo_root / "include/vexsim/pros_wire.hpp"})
    if (fs::exists(input, error) && newest(input) > built) return true;
  return false;
}

AutonBuild::~AutonBuild() { if (worker_.joinable()) worker_.join(); }
void AutonBuild::start(const SavedAuton& auton, const fs::path& profile, const fs::path& repo_root) {
  if (status_ == Status::Building) return;
  if (worker_.joinable()) worker_.join();
  fs::create_directories(auton.executable.parent_path());
  log_ = auton.executable.parent_path() / "build.log";
  status_ = Status::Building;
  const std::string command = "python3 " + quoted(repo_root / "tools/build-pros-program.py") +
    " --sdk " + auton.kind + " " + quoted(profile) + " " + quoted(auton.source) +
    " --output " + quoted(auton.executable) + " > " + quoted(log_) + " 2>&1";
  worker_ = std::thread([this, command] {
    status_ = std::system(command.c_str()) == 0 ? Status::Succeeded : Status::Failed;
  });
}
std::string AutonBuild::failure() const {
  std::ifstream input(log_);
  std::deque<std::string> lines;
  for (std::string line; std::getline(input, line);) {
    if (line.find("error") == std::string::npos) continue;
    lines.push_back(line.substr(line.find_last_of('/') == std::string::npos ? 0 : line.find_last_of('/') + 1));
    if (lines.size() > 3) lines.pop_front();
  }
  std::string text = lines.empty() ? "build failed; see " + log_.string() : "";
  for (const auto& line : lines) text += (text.empty() ? "" : "\n") + line.substr(0, 110);
  return text;
}
}
