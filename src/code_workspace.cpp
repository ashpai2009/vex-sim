#include "vexsim/code_workspace.hpp"
#include "vexsim/autonomous.hpp"
#include <json.hpp>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <regex>
#include <sstream>
#include <stdexcept>

namespace vexsim {
namespace fs = std::filesystem;
namespace {
std::string read_file(const fs::path& path) {
  std::ifstream input(path, std::ios::binary);
  if (!input) throw std::runtime_error("cannot read " + path.string());
  std::ostringstream text; text << input.rdbuf(); return text.str();
}
void write_file(const fs::path& path, const std::string& text) {
  if (!path.parent_path().empty()) fs::create_directories(path.parent_path());
  const fs::path temporary = path.string() + ".tmp";
  { std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
    if (!output) throw std::runtime_error("cannot write " + path.string());
    output << text; }
  fs::rename(temporary, path);
}
// A relative path that stays inside its root.
void check_relative(const fs::path& relative) {
  if (relative.empty() || relative.is_absolute()) throw std::runtime_error("expected a project-relative path: " + relative.string());
  for (const auto& part : relative) if (part == "..") throw std::runtime_error("path leaves the project: " + relative.string());
}
std::string slug(const std::string& name) {
  std::string out;
  for (unsigned char ch : name) {
    if (std::isalnum(ch)) out.push_back(static_cast<char>(std::tolower(ch)));
    else if (!out.empty() && out.back() != '-') out.push_back('-');
  }
  while (!out.empty() && out.back() == '-') out.pop_back();
  return out.empty() ? "routine" : out;
}
// Byte offset to 1-based line and column.
std::pair<int, int> line_column(const std::string& text, size_t offset) {
  int line = 1, column = 1;
  for (size_t i = 0; i < offset && i < text.size(); ++i) {
    if (text[i] == '\n') { ++line; column = 1; } else ++column;
  }
  return {line, column};
}
}  // namespace

std::string BuildDiagnostic::text() const {
  std::ostringstream o;
  if (!file.empty()) {
    o << file;
    if (line > 0) o << ":" << line;
    if (column > 0) o << ":" << column;
    o << ": ";
  }
  o << severity << ": " << message;
  return o.str();
}

std::vector<BuildDiagnostic> parse_build_diagnostics(const std::string& output, const fs::path& mirror_root) {
  static const std::regex pattern(R"(^(.+?):(\d+):(\d+): (fatal error|error|warning|note): (.*)$)");
  std::vector<BuildDiagnostic> found;
  std::string mirror = mirror_root.empty() ? std::string() : fs::weakly_canonical(mirror_root).string();
  std::string raw_mirror = mirror_root.string();
  std::istringstream lines(output);
  for (std::string line; std::getline(lines, line);) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    std::smatch m;
    if (!std::regex_match(line, m, pattern)) continue;
    BuildDiagnostic d;
    d.file = m[1].str();
    d.line = std::stoi(m[2].str());
    d.column = std::stoi(m[3].str());
    d.severity = m[4].str();
    d.message = m[5].str();
    for (const auto& root : {mirror, raw_mirror}) {
      if (root.empty()) continue;
      const std::string prefix = root.back() == '/' ? root : root + "/";
      if (d.file.rfind(prefix, 0) == 0) { d.file = d.file.substr(prefix.size()); break; }
    }
    // The same error repeats for every file that includes a broken header.
    const bool repeat = std::any_of(found.begin(), found.end(), [&](const auto& e) {
      return e.file == d.file && e.line == d.line && e.column == d.column && e.message == d.message; });
    if (!repeat) found.push_back(std::move(d));
  }
  return found;
}

std::vector<BuildDiagnostic> check_routine_text(const std::string& text, const std::string& file_label) {
  try {
    (void)nlohmann::json::parse(text);
  } catch (const nlohmann::json::parse_error& error) {
    const auto [line, column] = line_column(text, error.byte > 0 ? error.byte - 1 : 0);
    std::string message = error.what();
    const auto at = message.find("syntax error");
    if (at != std::string::npos) message = message.substr(at);
    return {{file_label, line, column, "error", message}};
  }
  try {
    (void)parse_auton(text, file_label);
  } catch (const std::exception& error) {
    std::string message = error.what();
    // "(step 3, drive)": point at the third "action" key, which is the step's line.
    int line = 0;
    std::smatch m;
    static const std::regex step(R"(\(step (\d+),)");
    if (std::regex_search(message, m, step)) {
      const int wanted = std::stoi(m[1].str());
      size_t at = 0; int seen = 0;
      while ((at = text.find("\"action\"", at)) != std::string::npos) {
        if (++seen == wanted) { line = line_column(text, at).first; break; }
        at += 8;
      }
    }
    // An unknown action names itself: point at the step that uses it.
    static const std::regex unknown(R"(unknown action '([^']*)')");
    if (!line && std::regex_search(message, m, unknown)) {
      const std::regex use("\"action\"\\s*:\\s*\"" + std::regex_replace(m[1].str(), std::regex(R"([.^$|()\[\]{}*+?\\])"), R"(\$&)") + "\"");
      std::smatch where;
      if (std::regex_search(text, where, use)) line = line_column(text, static_cast<size_t>(where.position(0))).first;
    }
    for (const std::string prefix : {file_label + ": ", "Autonomous routine '" + file_label + "': "})
      if (message.rfind(prefix, 0) == 0) message = message.substr(prefix.size());
    return {{file_label, line, 0, "error", message}};
  }
  return {};
}

// ---------------------------------------------------------------- TextBuffer
void TextBuffer::load(const std::string& text) {
  lines_.clear();
  std::string line;
  for (char ch : text) {
    if (ch == '\n') { if (!line.empty() && line.back() == '\r') line.pop_back(); lines_.push_back(line); line.clear(); }
    else if (ch == '\t') line += "    ";
    else line.push_back(ch);
  }
  lines_.push_back(line);
  // A file ending in a newline does not have an extra empty line to edit.
  if (lines_.size() > 1 && lines_.back().empty() && !text.empty() && text.back() == '\n') lines_.pop_back();
  row_ = column_ = top_ = 0;
  dirty_ = false;
}
std::string TextBuffer::text() const {
  std::string out;
  for (const auto& line : lines_) { out += line; out += '\n'; }
  return out;
}
void TextBuffer::insert(const std::string& utf8) {
  std::string clean;
  for (char ch : utf8) {
    if (ch == '\t') clean += "    ";
    else if (ch != '\n' && ch != '\r') clean.push_back(ch);
  }
  if (clean.empty()) return;
  lines_[row_].insert(static_cast<size_t>(column_), clean);
  column_ += static_cast<int>(clean.size());
  dirty_ = true;
}
void TextBuffer::newline() {
  auto& line = lines_[row_];
  std::string rest = line.substr(static_cast<size_t>(column_));
  line.erase(static_cast<size_t>(column_));
  std::string indent;
  for (char ch : line) { if (ch == ' ') indent.push_back(ch); else break; }
  lines_.insert(lines_.begin() + row_ + 1, indent + rest);
  ++row_;
  column_ = static_cast<int>(indent.size());
  dirty_ = true;
}
void TextBuffer::backspace() {
  if (column_ > 0) {
    // Continuation bytes of a UTF-8 character go with it.
    int start = column_ - 1;
    while (start > 0 && (static_cast<unsigned char>(lines_[row_][start]) & 0xC0) == 0x80) --start;
    lines_[row_].erase(static_cast<size_t>(start), static_cast<size_t>(column_ - start));
    column_ = start;
  } else if (row_ > 0) {
    column_ = static_cast<int>(lines_[row_ - 1].size());
    lines_[row_ - 1] += lines_[row_];
    lines_.erase(lines_.begin() + row_);
    --row_;
  } else return;
  dirty_ = true;
}
void TextBuffer::erase() {
  if (column_ < static_cast<int>(lines_[row_].size())) {
    int end = column_ + 1;
    while (end < static_cast<int>(lines_[row_].size()) && (static_cast<unsigned char>(lines_[row_][end]) & 0xC0) == 0x80) ++end;
    lines_[row_].erase(static_cast<size_t>(column_), static_cast<size_t>(end - column_));
  } else if (row_ + 1 < static_cast<int>(lines_.size())) {
    lines_[row_] += lines_[row_ + 1];
    lines_.erase(lines_.begin() + row_ + 1);
  } else return;
  dirty_ = true;
}
void TextBuffer::move(int rows, int columns) {
  if (rows) {
    row_ = std::clamp(row_ + rows, 0, static_cast<int>(lines_.size()) - 1);
    column_ = std::min(column_, static_cast<int>(lines_[row_].size()));
  }
  for (; columns < 0; ++columns) {
    if (column_ > 0) --column_;
    else if (row_ > 0) { --row_; column_ = static_cast<int>(lines_[row_].size()); }
  }
  for (; columns > 0; --columns) {
    if (column_ < static_cast<int>(lines_[row_].size())) ++column_;
    else if (row_ + 1 < static_cast<int>(lines_.size())) { ++row_; column_ = 0; }
  }
}
void TextBuffer::home() {
  int indent = 0;
  while (indent < static_cast<int>(lines_[row_].size()) && lines_[row_][indent] == ' ') ++indent;
  column_ = column_ == indent ? 0 : indent;
}
void TextBuffer::end() { column_ = static_cast<int>(lines_[row_].size()); }
void TextBuffer::go_to(int row, int column) {
  row_ = std::clamp(row - 1, 0, static_cast<int>(lines_.size()) - 1);
  column_ = std::clamp(column - 1, 0, static_cast<int>(lines_[row_].size()));
}
int TextBuffer::first_visible(int visible_rows) {
  visible_rows = std::max(1, visible_rows);
  if (row_ < top_) top_ = row_;
  if (row_ >= top_ + visible_rows) top_ = row_ - visible_rows + 1;
  top_ = std::clamp(top_, 0, std::max(0, static_cast<int>(lines_.size()) - 1));
  return top_;
}

// ------------------------------------------------------------- CodeWorkspace
fs::path CodeWorkspace::edits_dir() const {
  return auton.code() ? fs::path(auton.executable.string() + ".edits") : fs::path();
}
std::vector<fs::path> CodeWorkspace::files() const {
  if (!auton.code()) return {auton.source.filename()};
  std::vector<fs::path> out;
  static const std::vector<std::string> extensions{".cpp", ".cc", ".cxx", ".c", ".h", ".hpp", ".hh"};
  for (const char* folder : {"src", "include", "custom"}) {
    const fs::path root = auton.source / folder;
    std::error_code error;
    if (!fs::is_directory(root, error)) continue;
    for (auto it = fs::recursive_directory_iterator(root, fs::directory_options::skip_permission_denied, error);
         it != fs::recursive_directory_iterator(); it.increment(error)) {
      if (error) break;
      const auto name = it->path().filename().string();
      if (it->is_directory() && (name.front() == '.' || name == "pros" || name == "okapi")) { it.disable_recursion_pending(); continue; }
      if (!it->is_regular_file()) continue;
      auto extension = it->path().extension().string();
      std::transform(extension.begin(), extension.end(), extension.begin(), [](unsigned char c) { return std::tolower(c); });
      if (std::find(extensions.begin(), extensions.end(), extension) == extensions.end()) continue;
      out.push_back(fs::relative(it->path(), auton.source));
      if (out.size() >= 400) break;
    }
  }
  // An edited file the original no longer has (it was removed upstream) stays listed.
  for (const auto& file : edited_files()) if (std::find(out.begin(), out.end(), file) == out.end()) out.push_back(file);
  // main.cpp and autons first: where a team usually looks.
  std::sort(out.begin(), out.end(), [](const fs::path& a, const fs::path& b) {
    auto rank = [](const fs::path& p) {
      const auto name = p.filename().string();
      if (p.parent_path() == "src" && name.rfind("main.", 0) == 0) return 0;
      if (name.find("auton") != std::string::npos) return 1;
      return p.begin()->string() == "src" ? 2 : 3;
    };
    return rank(a) != rank(b) ? rank(a) < rank(b) : a < b;
  });
  return out;
}
fs::path CodeWorkspace::original(const fs::path& relative) const {
  check_relative(relative);
  return auton.code() ? auton.source / relative : auton.source;
}
bool CodeWorkspace::edited(const fs::path& relative) const {
  if (!auton.code()) return false;
  check_relative(relative);
  std::error_code error;
  return fs::exists(edits_dir() / relative, error);
}
std::string CodeWorkspace::read(const fs::path& relative) const {
  if (edited(relative)) return read_file(edits_dir() / relative);
  return read_file(original(relative));
}
void CodeWorkspace::write(const fs::path& relative, const std::string& text) const {
  if (!auton.code()) { write_file(auton.source, text); return; }
  check_relative(relative);
  // Writing back exactly the original text drops the edit instead of keeping a copy.
  std::error_code error;
  if (fs::exists(original(relative), error) && read_file(original(relative)) == text) { discard(relative); return; }
  write_file(edits_dir() / relative, text);
}
void CodeWorkspace::discard(const fs::path& relative) const {
  if (!auton.code()) return;
  check_relative(relative);
  std::error_code error;
  fs::remove(edits_dir() / relative, error);
  // Touch the overlay folder so the build sees the change even when it is now empty.
  if (fs::exists(edits_dir(), error)) fs::last_write_time(edits_dir(), fs::file_time_type::clock::now(), error);
}
void CodeWorkspace::save_to_source(const fs::path& relative) const {
  if (!auton.code()) return;
  if (!edited(relative)) return;
  write_file(original(relative), read_file(edits_dir() / relative));
  discard(relative);
}
std::vector<fs::path> CodeWorkspace::edited_files() const {
  std::vector<fs::path> out;
  if (!auton.code()) return out;
  std::error_code error;
  if (!fs::is_directory(edits_dir(), error)) return out;
  for (auto it = fs::recursive_directory_iterator(edits_dir(), error); it != fs::recursive_directory_iterator(); it.increment(error)) {
    if (error) break;
    if (it->is_regular_file() && it->path().extension() != ".tmp") out.push_back(fs::relative(it->path(), edits_dir()));
  }
  std::sort(out.begin(), out.end());
  return out;
}

SavedAuton create_routine_auton(const fs::path& profile, const fs::path& repo_root, const std::string& name) {
  std::string trimmed = name;
  while (!trimmed.empty() && std::isspace(static_cast<unsigned char>(trimmed.back()))) trimmed.pop_back();
  while (!trimmed.empty() && std::isspace(static_cast<unsigned char>(trimmed.front()))) trimmed.erase(trimmed.begin());
  if (trimmed.empty() || trimmed.size() > 80) throw std::runtime_error("a routine name needs 1..80 characters");
  const fs::path list = profile.parent_path() / "autons.json";
  nlohmann::json document = {{"autons", nlohmann::json::array()}};
  if (fs::exists(list)) document = nlohmann::json::parse(read_file(list));
  for (const auto& entry : document.at("autons"))
    if (entry.value("name", "") == trimmed) throw std::runtime_error("Saved Autons already has '" + trimmed + "'");
  fs::path relative = fs::path("autons") / (slug(trimmed) + ".json");
  for (int n = 2; fs::exists(profile.parent_path() / relative); ++n) relative = fs::path("autons") / (slug(trimmed) + "-" + std::to_string(n) + ".json");
  AutonProgram program;
  program.name = trimmed;
  AutonStep wait; wait.action = "wait"; wait.timeout_s = .5; wait.note = "replace with your first step";
  program.steps = {wait};
  save_auton(program, profile.parent_path() / relative);
  document["autons"].push_back({{"name", trimmed}, {"kind", "routine"}, {"source", relative.string()}});
  write_file(list, document.dump(2) + "\n");
  for (auto& auton : load_saved_autons(profile, repo_root)) if (auton.name == trimmed) return auton;
  throw std::runtime_error("routine was written but is not listed");
}

// ------------------------------------------------------------ ExecutionTrace
void ExecutionTrace::clear() { entries_.clear(); last_ = -1e9; }
void ExecutionTrace::event(double time_s, const std::string& kind, const std::string& text) {
  entries_.push_back({time_s, kind, text});
}
void ExecutionTrace::sample(double time_s, const State& state, const Command& command) {
  if (time_s - last_ < period_ - 1e-9) return;
  last_ = time_s;
  std::ostringstream o; o.imbue(std::locale::classic());
  o << std::fixed << std::setprecision(3) << "x " << state.x_m << " m, y " << state.y_m << " m, heading "
    << std::setprecision(1) << state.heading_rad * 180 / 3.14159265358979323846 << " deg, speed "
    << std::setprecision(2) << std::hypot(state.vx_m_s, state.vy_m_s) << " m/s";
  if (!command.wheel_effort.empty()) {
    o << ", wheels";
    for (double e : command.wheel_effort) o << " " << std::setprecision(0) << e * 100 << "%";
  } else if (command.forward || command.turn || command.strafe) {
    o << std::setprecision(2) << ", fwd " << command.forward << " turn " << command.turn;
  }
  for (const auto& a : command.actions) if (std::abs(a.value) > 1e-9 || a.latch) o << ", " << a.name << " " << std::setprecision(2) << (a.latch ? a.target : a.value);
  if (state.mechanisms.held) o << ", holding a piece";
  entries_.push_back({time_s, "sample", o.str()});
}
std::string ExecutionTrace::csv() const {
  std::ostringstream o; o.imbue(std::locale::classic());
  o << "time_s,kind,text\n";
  for (const auto& e : entries_) {
    std::string text = e.text;
    for (auto& ch : text) if (ch == '\n') ch = ' ';
    std::string quoted = "\"";
    for (char ch : text) { if (ch == '"') quoted += '"'; quoted += ch; }
    o << std::fixed << std::setprecision(3) << e.time_s << "," << e.kind << "," << quoted << "\"\n";
  }
  return o.str();
}
std::string ExecutionTrace::signature() const {
  std::string all;
  for (const auto& e : entries_) if (e.kind == "sample") { all += std::to_string(e.time_s).substr(0, 6) + e.text + "\n"; }
  std::uint64_t h = 1469598103934665603ull;
  for (unsigned char ch : all) { h ^= ch; h *= 1099511628211ull; }
  std::ostringstream o; o << std::hex << h; return o.str();
}
}  // namespace vexsim
