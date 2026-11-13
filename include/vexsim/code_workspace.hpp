#pragma once
// Step 10: text-based autonomous work inside the simulator window
// (docs/CODE_WORKSPACE.md). Everything here is window-independent so it can be
// tested headless; apps/simulator/main.cpp draws it and feeds it keys.
//
// Edits to a team's code auton are kept in an overlay folder beside its build
// cache (`EXECUTABLE.edits/`), never in the team's own checkout. The builder
// (tools/build-pros-program.py --overlay) lays the overlay over its mirrored copy,
// so a build always uses the edited text, and the original repository changes only
// when the user explicitly saves a file back to it.
#include "vexsim/saved_autons.hpp"
#include "vexsim/simulation.hpp"
#include <filesystem>
#include <string>
#include <vector>

namespace vexsim {

// One compiler or routine diagnostic, with the path as the team knows it: relative
// to their project (src/autons.cpp), not to the simulator's mirrored copy.
struct BuildDiagnostic {
  std::string file;      // project-relative when it is the team's file; else as printed
  int line{}, column{};
  std::string severity;  // error, warning, note, fatal error
  std::string message;
  std::string text() const;  // "src/autons.cpp:12:3: error: ..."
};
// Reads clang/gcc style "PATH:LINE:COL: SEVERITY: MESSAGE" lines. Paths under
// `mirror_root` (the build cache's copy of the project) are reported relative to it,
// which is the same relative path in the team's source and in the overlay.
std::vector<BuildDiagnostic> parse_build_diagnostics(const std::string& output, const std::filesystem::path& mirror_root);
// Validates a routine's JSON text; empty when it is a valid routine. A JSON syntax
// error reports the line and column it was found at.
std::vector<BuildDiagnostic> check_routine_text(const std::string& text, const std::string& file_label);

// A plain multi-line text buffer with a cursor, edited one key at a time.
class TextBuffer {
 public:
  void load(const std::string& text);
  std::string text() const;
  const std::vector<std::string>& lines() const { return lines_; }
  int row() const { return row_; }
  int column() const { return column_; }
  bool dirty() const { return dirty_; }
  void mark_clean() { dirty_ = false; }
  void insert(const std::string& utf8);  // printable text; never newlines
  void newline();                        // splits the line and keeps its indentation
  void backspace();
  void erase();                          // forward delete
  void move(int rows, int columns);      // arrow keys; columns wrap across lines
  void home();
  void end();
  void go_to(int row, int column);       // 1-based, as diagnostics state them; clamped
  int first_visible(int visible_rows);   // scroll so the cursor stays on screen
 private:
  std::vector<std::string> lines_{""};
  int row_{}, column_{}, top_{};
  bool dirty_{};
};

// Files a user can open for one saved auton, and where their edits live.
struct CodeWorkspace {
  SavedAuton auton;
  std::filesystem::path edits_dir() const;   // EXECUTABLE.edits for code; empty for routines
  // Project-relative files worth editing: src/, include/ and custom/ sources and
  // headers for code autons (at most 400, vendored lib/ excluded); the routine file
  // itself for a routine.
  std::vector<std::filesystem::path> files() const;
  std::filesystem::path original(const std::filesystem::path& relative) const;
  bool edited(const std::filesystem::path& relative) const;
  // The overlay copy when there is one, else the original.
  std::string read(const std::filesystem::path& relative) const;
  // Code: writes the overlay only. Routine: a routine is the simulator's own file,
  // not team source, so saving writes it directly.
  void write(const std::filesystem::path& relative, const std::string& text) const;
  void discard(const std::filesystem::path& relative) const;
  // Explicit: copies the overlay into the team's own checkout and drops the overlay.
  void save_to_source(const std::filesystem::path& relative) const;
  std::vector<std::filesystem::path> edited_files() const;
};

// Adds a new built-in routine to the robot's Saved Autons list: writes
// autons/<slug>.json beside the profile with a one-step template and appends it to
// autons.json. Throws when the name is empty or already listed.
SavedAuton create_routine_auton(const std::filesystem::path& profile, const std::filesystem::path& repo_root,
                                const std::string& name);

// A time-stamped record of one run: build and run events, the program's commands,
// and the robot's state, sampled at a fixed simulated interval.
class ExecutionTrace {
 public:
  struct Entry {
    double time_s{};
    std::string kind;   // build, start, sample, finish, error, stop
    std::string text;
  };
  explicit ExecutionTrace(double sample_period_s = .1) : period_(sample_period_s) {}
  void clear();
  void event(double time_s, const std::string& kind, const std::string& text);
  // Records a sample when at least one period has passed since the last one.
  void sample(double time_s, const State& state, const Command& command);
  const std::vector<Entry>& entries() const { return entries_; }
  std::string csv() const;
  // A digest of the samples only (no wall-clock events), equal for two runs that
  // moved the robot identically.
  std::string signature() const;
 private:
  double period_, last_{-1e9};
  std::vector<Entry> entries_;
};
}
