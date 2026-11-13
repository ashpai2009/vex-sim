#pragma once
// Step 10: the window's code panel (docs/CODE_WORKSPACE.md). It edits one Saved
// Auton's files through vexsim::CodeWorkspace, shows build and run problems at
// file:line and a timestamped execution trace. Keys and drawing live here;
// main.cpp starts builds and runs and feeds the trace, because those touch the
// simulator. A code auton's edits go to its overlay folder, never to the team's
// checkout, unless the user presses Save to Source twice.
#include "vexsim/code_workspace.hpp"
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include "ui_paint.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

namespace codeui {
namespace fs = std::filesystem;

// What the panel asks the window to do; file operations it does itself.
enum class Request { None, Build, Run, Stop, NewRoutine, Close, ExportTrace };
enum class Phase { Idle, Building, Built, BuildFailed, Running, Finished, Failed, Stopped };

inline const char* phase_name(Phase p) {
  switch (p) {
    case Phase::Idle: return "Ready";
    case Phase::Building: return "Building";
    case Phase::Built: return "Build OK";
    case Phase::BuildFailed: return "Build failed";
    case Phase::Running: return "Running";
    case Phase::Finished: return "Finished";
    case Phase::Failed: return "Run failed";
    case Phase::Stopped: return "Stopped";
  }
  return "";
}

struct Panel {
  bool open{};
  int auton_index{-1};
  vexsim::CodeWorkspace workspace;
  std::vector<fs::path> files;
  size_t file{};
  vexsim::TextBuffer buffer;
  std::vector<vexsim::BuildDiagnostic> diagnostics;
  size_t diagnostic{};
  bool jumped{};          // Cmd+E has moved to a problem since they were set
  vexsim::ExecutionTrace trace{.1};
  bool show_trace{};
  Phase phase{Phase::Idle};
  std::string message;
  double message_until{};
  // Save to Source and Discard change files outside the overlay, so each needs a
  // second press of the same keys within four seconds.
  double confirm_until{};
  int confirm_key{};
  int hscroll{};          // first column drawn, so the cursor stays in view
  int trace_offset{};     // rows scrolled back from the newest trace entry
  std::string build_status;  // set by the window while a build runs

  bool code() const { return workspace.auton.code(); }
  void set_diagnostics(std::vector<vexsim::BuildDiagnostic> found) { diagnostics = std::move(found); diagnostic = 0; jumped = false; }
  bool has_file() const { return !files.empty(); }
  fs::path current() const { return files.empty() ? fs::path() : files[file]; }
  void say(std::string text, double now, double seconds = 5) { message = std::move(text); message_until = now + seconds; }

  void open_auton(const vexsim::SavedAuton& auton, int index, double now) {
    workspace = vexsim::CodeWorkspace{auton};
    auton_index = index;
    files = workspace.files();
    file = 0;
    set_diagnostics({});
    hscroll = 0;
    if (phase != Phase::Running && phase != Phase::Building) phase = Phase::Idle;
    load_file(now);
    open = true;
    if (files.empty()) say(auton.name + ": no src/, include/ or custom/ source files found", now, 8);
    else if (code()) say("Edits stay in this window's copy; the team checkout is untouched", now, 6);
  }
  void load_file(double now) {
    try { buffer.load(has_file() ? workspace.read(current()) : std::string()); }
    catch (const std::exception& e) { buffer.load(""); say(e.what(), now, 8); }
    hscroll = 0;
  }
  // Writes the buffer: the overlay copy for team code, the routine file itself for
  // a routine. A routine is checked on every save, so its problems show at once.
  bool save(double now, bool quiet = false) {
    if (!has_file()) return false;
    try {
      workspace.write(current(), buffer.text());
      buffer.mark_clean();
      if (!code()) {
        set_diagnostics(vexsim::check_routine_text(buffer.text(), current().generic_string()));
      }
      if (!quiet) say(code() ? (workspace.edited(current()) ? "Saved to the edit copy (team checkout unchanged)"
                                                            : "Saved; matches the original, so no edit copy is kept")
                             : "Saved " + workspace.auton.source.filename().string(), now, 4);
      return true;
    } catch (const std::exception& e) { say(std::string("Save failed: ") + e.what(), now, 8); return false; }
  }
  void switch_file(size_t index, double now) {
    if (index >= files.size() || index == file) return;
    if (buffer.dirty()) save(now, true);
    file = index;
    load_file(now);
  }
  // Opens the diagnostic's file at its line; a message with no project file
  // (a link error, a crash) only becomes the selected problem.
  void go_to(size_t index, double now) {
    if (index >= diagnostics.size()) return;
    diagnostic = index;
    const auto& d = diagnostics[index];
    for (size_t i = 0; i < files.size(); ++i)
      if (files[i].generic_string() == d.file) {
        switch_file(i, now);
        if (d.line > 0) buffer.go_to(d.line, std::max(1, d.column));
        show_trace = false;
        return;
      }
    if (!d.file.empty()) say(d.file + " is not one of this project's editable files", now, 5);
  }
  bool confirmed(int key, double now) {
    if (confirm_key == key && now < confirm_until) { confirm_key = 0; confirm_until = 0; return true; }
    confirm_key = key; confirm_until = now + 4;
    return false;
  }

  Request key(int key, int mods, double now) {
    const bool command = mods & (GLFW_MOD_SUPER | GLFW_MOD_CONTROL);
    const bool shift = mods & GLFW_MOD_SHIFT;
    if (key == GLFW_KEY_ESCAPE) { if (buffer.dirty()) save(now, true); return Request::Close; }
    if (command) {
      switch (key) {
        case GLFW_KEY_S:
          if (!shift) { save(now); return Request::None; }
          if (!code()) { save(now); return Request::None; }
          if (buffer.dirty()) save(now, true);
          if (!workspace.edited(current())) { say("No edits to save to source in " + current().generic_string(), now); return Request::None; }
          if (!confirmed(GLFW_KEY_S, now)) {
            say("Press Cmd+Shift+S again to overwrite " + current().generic_string() + " in the team checkout", now, 4);
            return Request::None;
          }
          try { workspace.save_to_source(current()); say("Wrote " + workspace.original(current()).string(), now, 6); }
          catch (const std::exception& e) { say(std::string("Save to source failed: ") + e.what(), now, 8); }
          return Request::None;
        case GLFW_KEY_D:
          if (!code()) { say("A routine has no original to go back to", now); return Request::None; }
          if (!workspace.edited(current()) && !buffer.dirty()) { say("No edits in " + current().generic_string(), now); return Request::None; }
          if (!confirmed(GLFW_KEY_D, now)) { say("Press Cmd+D again to discard edits to " + current().generic_string(), now, 4); return Request::None; }
          workspace.discard(current());
          load_file(now);
          say("Back to the team's original " + current().generic_string(), now);
          return Request::None;
        case GLFW_KEY_B: return Request::Build;
        case GLFW_KEY_R: return Request::Run;
        case GLFW_KEY_PERIOD: return Request::Stop;
        case GLFW_KEY_N: return Request::NewRoutine;
        case GLFW_KEY_K: return Request::ExportTrace;
        case GLFW_KEY_W: if (buffer.dirty()) save(now, true); return Request::Close;
        case GLFW_KEY_T: show_trace = !show_trace; trace_offset = 0; return Request::None;
        case GLFW_KEY_E:
          if (diagnostics.empty()) { say("No problems", now, 3); return Request::None; }
          // The first Cmd+E after a build goes to the first problem.
          go_to(!jumped ? 0 : shift ? (diagnostic + diagnostics.size() - 1) % diagnostics.size()
                                    : (diagnostic + 1) % diagnostics.size(), now);
          jumped = true;
          return Request::None;
        case GLFW_KEY_LEFT_BRACKET: if (!files.empty()) switch_file((file + files.size() - 1) % files.size(), now); return Request::None;
        case GLFW_KEY_RIGHT_BRACKET: if (!files.empty()) switch_file((file + 1) % files.size(), now); return Request::None;
        case GLFW_KEY_LEFT: buffer.home(); if (buffer.column()) buffer.home(); return Request::None;
        case GLFW_KEY_RIGHT: buffer.end(); return Request::None;
        case GLFW_KEY_UP: buffer.go_to(1, 1); return Request::None;
        case GLFW_KEY_DOWN: buffer.go_to(int(buffer.lines().size()), 1); buffer.end(); return Request::None;
        default: return Request::None;
      }
    }
    if (!has_file()) return Request::None;
    switch (key) {
      case GLFW_KEY_ENTER: case GLFW_KEY_KP_ENTER: buffer.newline(); break;
      case GLFW_KEY_BACKSPACE: buffer.backspace(); break;
      case GLFW_KEY_DELETE: buffer.erase(); break;
      case GLFW_KEY_TAB: buffer.insert("    "); break;
      case GLFW_KEY_LEFT: buffer.move(0, -1); break;
      case GLFW_KEY_RIGHT: buffer.move(0, 1); break;
      case GLFW_KEY_UP: buffer.move(-1, 0); break;
      case GLFW_KEY_DOWN: buffer.move(1, 0); break;
      case GLFW_KEY_HOME: buffer.home(); break;
      case GLFW_KEY_END: buffer.end(); break;
      case GLFW_KEY_PAGE_UP: buffer.move(-20, 0); break;
      case GLFW_KEY_PAGE_DOWN: buffer.move(20, 0); break;
      default: break;
    }
    return Request::None;
  }
  void character(unsigned codepoint) {
    if (!has_file()) return;
    std::string utf8;
    if (codepoint < 0x80) utf8 += char(codepoint);
    else if (codepoint < 0x800) { utf8 += char(0xC0 | (codepoint >> 6)); utf8 += char(0x80 | (codepoint & 0x3F)); }
    else if (codepoint < 0x10000) { utf8 += char(0xE0 | (codepoint >> 12)); utf8 += char(0x80 | ((codepoint >> 6) & 0x3F)); utf8 += char(0x80 | (codepoint & 0x3F)); }
    else { utf8 += char(0xF0 | (codepoint >> 18)); utf8 += char(0x80 | ((codepoint >> 12) & 0x3F)); utf8 += char(0x80 | ((codepoint >> 6) & 0x3F)); utf8 += char(0x80 | (codepoint & 0x3F)); }
    buffer.insert(utf8);
  }
};

// Panel geometry in window points (origin bottom left, like mjrRect).
struct Layout {
  mjrRect panel, header, files, editor, tabs, list, footer, prev_file, next_file, problems_tab, trace_tab;
  int list_rows{};
};
inline Layout layout(int ui_width, int ui_height) {
  Layout l;
  const int w = std::clamp(int(ui_width * .5), std::min(ui_width - 24, 500), 900);
  l.panel = {12, 12, w, ui_height - 24};
  const int left = l.panel.left + 14, inner = w - 28, top = l.panel.bottom + l.panel.height;
  l.header = {left, top - 52, inner, 44};
  l.files = {left, top - 86, inner, 30};
  l.prev_file = {left, l.files.bottom, 34, 30};
  l.next_file = {left + inner - 34, l.files.bottom, 34, 30};
  l.footer = {left, l.panel.bottom + 8, inner, 40};
  const int lower = std::clamp(int((l.panel.height - 140) * .32), 110, 300);
  l.list = {left, l.footer.bottom + l.footer.height + 6, inner, lower - 30};
  l.tabs = {left, l.list.bottom + l.list.height + 2, inner, 26};
  l.problems_tab = {left, l.tabs.bottom, 230, 26};
  l.trace_tab = {left + 236, l.tabs.bottom, 130, 26};
  const int editor_bottom = l.tabs.bottom + l.tabs.height + 8;
  l.editor = {left, editor_bottom, inner, std::max(40, l.files.bottom - 6 - editor_bottom)};
  l.list_rows = std::max(1, l.list.height / 20);
  return l;
}
// An axis-aligned quad for ui::fill, from left/bottom/right/top in pixels.
inline std::vector<ui::Point> quad(double left, double bottom, double right, double top) {
  return {{left, bottom}, {right, bottom}, {right, top}, {left, top}};
}
inline bool inside(const mjrRect& r, double x, double y) {
  return x >= r.left && x <= r.left + r.width && y >= r.bottom && y <= r.bottom + r.height;
}

// Handles a click at window point (x, y from the bottom). True when it hit the panel.
inline bool click(Panel& p, int ui_width, int ui_height, double x, double y, double now) {
  const auto l = layout(ui_width, ui_height);
  if (!inside(l.panel, x, y)) return false;
  if (inside(l.prev_file, x, y) && !p.files.empty()) p.switch_file((p.file + p.files.size() - 1) % p.files.size(), now);
  else if (inside(l.next_file, x, y) && !p.files.empty()) p.switch_file((p.file + 1) % p.files.size(), now);
  else if (inside(l.problems_tab, x, y)) p.show_trace = false;
  else if (inside(l.trace_tab, x, y)) { p.show_trace = true; p.trace_offset = 0; }
  else if (inside(l.list, x, y) && !p.show_trace) {
    const int row = int((l.list.bottom + l.list.height - y) / 20);
    const int first = std::max(0, int(p.diagnostic) - l.list_rows + 1);
    if (first + row < int(p.diagnostics.size())) p.go_to(size_t(first + row), now);
  }
  return true;
}
// Mouse wheel over the panel: scroll the editor or the trace.
inline bool scroll(Panel& p, int ui_width, int ui_height, double x, double y, double amount) {
  const auto l = layout(ui_width, ui_height);
  if (!inside(l.panel, x, y)) return false;
  const int rows = int(std::lround(-amount * 3));
  if (inside(l.list, x, y) && p.show_trace)
    p.trace_offset = std::clamp(p.trace_offset - rows, 0, std::max(0, int(p.trace.entries().size()) - 1));
  else if (p.has_file()) p.buffer.move(rows, 0);
  return true;
}

struct Canvas {
  const mjrContext& con;
  int width, height, ui_width, ui_height;
  double unit;
  mjrRect px(mjrRect b) const {
    return {b.left * width / ui_width, b.bottom * height / ui_height, b.width * width / ui_width, b.height * height / ui_height};
  }
};

// The longest prefix of `text` that fits in `limit` framebuffer pixels.
inline std::string fit(const mjrContext& con, const std::string& text, double limit) {
  std::string out;
  int used = 0;
  for (unsigned char ch : ui::ascii(text)) {
    const int w = con.charWidth[ch < 127 ? ch : ' '];
    if (used + w > limit) break;
    used += w; out += char(ch);
  }
  return out;
}
inline std::string fit_tail(const mjrContext& con, const std::string& text, double limit) {
  if (ui::text_width(con, mjFONT_NORMAL, ui::ascii(text)) <= limit) return text;
  std::string tail = text;
  while (tail.size() > 4 && ui::text_width(con, mjFONT_NORMAL, "..." + ui::ascii(tail)) > limit) tail.erase(0, 1);
  return "..." + tail;
}

// The panel draws about a hundred strings a frame. ui::text saves and restores all
// GL state around each one, which cost ~29 ms per frame here; queue them and draw
// them inside one saved state at the end instead (text always goes over the shapes).
struct TextBatch {
  struct Item { std::string text; double x, y; ui::Color color; };
  const mjrContext& con;
  int width, height;
  std::vector<Item> items;
  void text(const std::string& value, double x, double y, ui::Color color, ui::Align align = ui::Align::Left) {
    const std::string clean = ui::ascii(value);
    if (clean.empty()) return;
    if (align != ui::Align::Left) { const int w = ui::text_width(con, mjFONT_NORMAL, clean); x -= align == ui::Align::Center ? w / 2. : w; }
    items.push_back({clean, std::max(0., x), std::max(0., y), color});
  }
  void label(const std::string& value, mjrRect box, ui::Color color, ui::Align align = ui::Align::Center, double padding = 0) {
    const int line = ui::line_height(con, mjFONT_NORMAL);
    const double baseline = box.bottom + (box.height - line) / 2. + line * .02;
    const double x = align == ui::Align::Left ? box.left + padding : align == ui::Align::Right ? box.left + box.width - padding : box.left + box.width / 2.;
    text(value, x, baseline, color, align);
  }
  void flush() {
    for (const auto& item : items) ui::text(con, mjFONT_NORMAL, item.text, item.x, item.y, item.color, width, height);
    items.clear();
  }
};

inline void draw_content(Panel& p, const Canvas& c, double now) {
  const auto l = layout(c.ui_width, c.ui_height);
  TextBatch tb{c.con, c.width, c.height, {}};
  const ui::Color text{.92f, .95f, .98f, 1}, dim{.52f, .59f, .67f, 1}, accent{.20f, .86f, .67f, 1};
  const ui::Color red{.98f, .40f, .36f, 1}, amber{.99f, .76f, .38f, 1};
  const auto P = c.px(l.panel), E = c.px(l.editor), L = c.px(l.list);
  const int line_px = ui::line_height(c.con, mjFONT_NORMAL);
  const double pitch = std::max(1.0, std::round(line_px * 1.12));
  {
    ui::Scope paint(c.width, c.height);
    ui::rounded_rect(P.left, P.bottom, P.width, P.height, 14 * c.unit, {.040f, .050f, .066f, 1});
    ui::rounded_outline(P.left, P.bottom, P.width, P.height, 14 * c.unit, c.unit, {1, 1, 1, .08f});
    ui::rounded_rect(E.left, E.bottom, E.width, E.height, 8 * c.unit, {.022f, .028f, .038f, 1});
    ui::rounded_rect(L.left, L.bottom, L.width, L.height, 8 * c.unit, {.022f, .028f, .038f, 1});
  }
  // Header: what is open and what state it is in.
  const auto& auton = p.workspace.auton;
  const std::string title = p.auton_index < 0 ? "Code" : "Code  /  " + auton.name;
  const std::string kind = auton.kind == "pros" ? "PROS" : auton.kind == "vexcode" ? "VEXcode" : auton.kind == "routine" ? "Routine" : "";
  const auto H = c.px(l.header);
  tb.text(fit(c.con, title, H.width - 190 * c.unit), H.left + 4 * c.unit, H.bottom + H.height - line_px, text);
  tb.text(fit(c.con, kind + (p.code() ? "  edit copy only; team checkout untouched" : auton.kind.empty() ? "" : "  " + auton.source.filename().string()),
                                     H.width - 190 * c.unit), H.left + 4 * c.unit, H.bottom + 2 * c.unit, dim);
  {
    const mjrRect pill{l.header.left + l.header.width - 176, l.header.bottom + 9, 176, 26};
    const auto Q = c.px(pill);
    const bool bad = p.phase == Phase::BuildFailed || p.phase == Phase::Failed;
    const bool busy = p.phase == Phase::Building || p.phase == Phase::Running;
    {
      ui::Scope paint(c.width, c.height);
      ui::rounded_rect(Q.left, Q.bottom, Q.width, Q.height, 13 * c.unit,
                       bad ? ui::Color{.36f, .10f, .09f, 1} : busy ? ui::Color{.07f, .22f, .30f, 1} : ui::Color{.08f, .25f, .20f, 1});
    }
    std::string label = phase_name(p.phase);
    if (p.phase == Phase::Running && !p.trace.entries().empty()) {
      char t[32]; std::snprintf(t, sizeof t, "  %.1f s", p.trace.entries().back().time_s); label += t;
    }
    tb.label(label, Q, bad ? red : busy ? ui::Color{.55f, .85f, 1, 1} : accent);
  }
  // File row.
  {
    const auto F = c.px(l.files), A = c.px(l.prev_file), B = c.px(l.next_file);
    {
      ui::Scope paint(c.width, c.height);
      ui::rounded_rect(F.left, F.bottom, F.width, F.height, 7 * c.unit, {.075f, .092f, .118f, 1});
    }
    tb.label("<", A, dim);
    tb.label(">", B, dim);
    std::string name = p.has_file() ? p.current().generic_string() : "no file";
    if (p.buffer.dirty()) name += "  (unsaved)";
    else if (p.code() && p.has_file() && p.workspace.edited(p.current())) name += "  (edited copy)";
    char where[64];
    std::snprintf(where, sizeof where, "%zu/%zu   Ln %d, Col %d", p.files.empty() ? 0 : p.file + 1, p.files.size(), p.buffer.row() + 1, p.buffer.column() + 1);
    tb.label(fit_tail(c.con, name, F.width - 260 * c.unit), {F.left + int(40 * c.unit), F.bottom, F.width - int(80 * c.unit), F.height},
              p.buffer.dirty() ? amber : text, ui::Align::Left);
    tb.label(where, {F.left, F.bottom, F.width - int(42 * c.unit), F.height}, dim, ui::Align::Right);
  }
  // Editor.
  const int rows = std::max(1, int((E.height - 8 * c.unit) / pitch));
  const int top = p.buffer.first_visible(rows);
  const auto& lines = p.buffer.lines();
  const double gutter = ui::text_width(c.con, mjFONT_NORMAL, "00000") + 10 * c.unit;
  const double text_left = E.left + gutter + 6 * c.unit, text_width = E.width - gutter - 14 * c.unit;
  // Keep the cursor's column on screen.
  {
    const auto& line = lines[size_t(p.buffer.row())];
    const int column = std::min(p.buffer.column(), int(line.size()));
    if (column < p.hscroll) p.hscroll = std::max(0, column - 8);
    while (p.hscroll < column && ui::text_width(c.con, mjFONT_NORMAL, ui::ascii(line.substr(size_t(p.hscroll), size_t(column - p.hscroll)))) > text_width - 24 * c.unit) ++p.hscroll;
  }
  auto severity_of_line = [&](int row) {
    int worst = 0;
    for (const auto& d : p.diagnostics)
      if (p.has_file() && d.file == p.current().generic_string() && d.line == row + 1)
        worst = std::max(worst, d.severity == "warning" ? 1 : d.severity == "note" ? 0 : 2);
    return worst;
  };
  {
    ui::Scope paint(c.width, c.height);
    for (int i = 0; i < rows && top + i < int(lines.size()); ++i) {
      const double y = E.bottom + E.height - 4 * c.unit - (i + 1) * pitch;
      const int severity = severity_of_line(top + i);
      if (severity) ui::fill(quad(E.left + 2., y, E.left + E.width - 2., y + pitch),
                             severity == 2 ? ui::Color{.40f, .07f, .07f, .65f} : ui::Color{.36f, .26f, .05f, .55f}, 0);
      else if (top + i == p.buffer.row())
        ui::fill(quad(E.left + 2., y, E.left + E.width - 2., y + pitch), {1, 1, 1, .045f}, 0);
    }
    ui::line({E.left + gutter, E.bottom + 4 * c.unit}, {E.left + gutter, E.bottom + E.height - 4 * c.unit}, c.unit, {1, 1, 1, .07f});
  }
  for (int i = 0; i < rows && top + i < int(lines.size()); ++i) {
    const size_t row = size_t(top + i);
    const double base = E.bottom + E.height - 4 * c.unit - (i + 1) * pitch + (pitch - line_px) / 2 + line_px * .18;
    char number[16]; std::snprintf(number, sizeof number, "%d", int(row) + 1);
    tb.text(number, E.left + gutter - 6 * c.unit, base, int(row) == p.buffer.row() ? text : dim, ui::Align::Right);
    const auto& line = lines[row];
    if (int(line.size()) > p.hscroll) {
      const std::string shown = fit(c.con, line.substr(size_t(p.hscroll)), text_width);
      const bool comment = line.find_first_not_of(' ') != std::string::npos && line.compare(line.find_first_not_of(' '), 2, "//") == 0;
      tb.text(shown, text_left, base, comment ? ui::Color{.50f, .66f, .55f, 1} : ui::Color{.86f, .89f, .93f, 1});
    }
  }
  if (p.buffer.row() >= top && p.buffer.row() < top + rows && p.has_file()) {
    const auto& line = lines[size_t(p.buffer.row())];
    const int column = std::min(p.buffer.column(), int(line.size()));
    const double x = text_left + ui::text_width(c.con, mjFONT_NORMAL, ui::ascii(line.substr(size_t(p.hscroll), size_t(std::max(0, column - p.hscroll)))));
    const double y = E.bottom + E.height - 4 * c.unit - (p.buffer.row() - top + 1) * pitch;
    const bool on = std::fmod(now, 1.0) < .62;
    ui::Scope paint(c.width, c.height);
    if (on) ui::fill({{x, y + 2 * c.unit}, {x + 2 * c.unit, y + 2 * c.unit}, {x + 2 * c.unit, y + pitch - 2 * c.unit}, {x, y + pitch - 2 * c.unit}}, accent, 0);
  }
  if (lines.size() > size_t(rows)) {
    // Scroll position along the editor's right edge.
    const double fraction = double(rows) / lines.size(), start = double(top) / lines.size();
    const double h = std::max(12 * c.unit, (E.height - 8 * c.unit) * fraction);
    const double y = E.bottom + E.height - 4 * c.unit - start * (E.height - 8 * c.unit) - h;
    ui::Scope paint(c.width, c.height);
    ui::rounded_rect(E.left + E.width - 6 * c.unit, y, 3 * c.unit, h, 1.5 * c.unit, {1, 1, 1, .16f});
  }
  // Problems / Trace tabs.
  int errors = 0, warnings = 0;
  for (const auto& d : p.diagnostics) { if (d.severity == "warning") ++warnings; else if (d.severity != "note") ++errors; }
  {
    const auto A = c.px(l.problems_tab), B = c.px(l.trace_tab);
    {
      ui::Scope paint(c.width, c.height);
      ui::rounded_rect(A.left, A.bottom, A.width, A.height, 6 * c.unit, !p.show_trace ? ui::Color{.10f, .17f, .22f, 1} : ui::Color{.06f, .075f, .095f, 1});
      ui::rounded_rect(B.left, B.bottom, B.width, B.height, 6 * c.unit, p.show_trace ? ui::Color{.10f, .17f, .22f, 1} : ui::Color{.06f, .075f, .095f, 1});
    }
    char a[64], b[64];
    std::snprintf(a, sizeof a, "Problems  %d err  %d warn", errors, warnings);
    std::snprintf(b, sizeof b, "Trace  %zu", p.trace.entries().size());
    tb.label(a, A, errors ? red : !p.show_trace ? text : dim);
    tb.label(b, B, p.show_trace ? text : dim);
    if (!p.build_status.empty() && p.phase == Phase::Building) {
      const auto T = c.px(l.tabs);
      tb.label(fit_tail(c.con, p.build_status, T.width - 380 * c.unit), T, {.55f, .85f, 1, 1}, ui::Align::Right, 6 * c.unit);
    }
  }
  const double row_px = 20.0 * c.height / c.ui_height;
  if (!p.show_trace) {
    if (p.diagnostics.empty()) {
      const std::string idle = p.phase == Phase::Built ? "Build succeeded with no problems." :
                               p.phase == Phase::Building ? "Building..." :
                               p.code() ? "No problems. Cmd+B builds the edited copy; errors appear here as file:line." :
                                          "No problems. Routines are checked on every save.";
      tb.text(fit(c.con, idle, L.width - 16 * c.unit), L.left + 8 * c.unit, L.bottom + L.height - row_px + 4 * c.unit, dim);
    }
    const int first = std::max(0, int(p.diagnostic) - l.list_rows + 1);
    for (int i = 0; i < l.list_rows && first + i < int(p.diagnostics.size()); ++i) {
      const auto& d = p.diagnostics[size_t(first + i)];
      const double y = L.bottom + L.height - (i + 1) * row_px;
      if (size_t(first + i) == p.diagnostic) {
        ui::Scope paint(c.width, c.height);
        ui::fill(quad(L.left + 2., y, L.left + L.width - 2., y + row_px), {1, 1, 1, .06f}, 0);
      }
      const ui::Color tone = d.severity == "warning" ? amber : d.severity == "note" ? dim : red;
      std::string where = d.file.empty() ? "" : d.file + (d.line > 0 ? ":" + std::to_string(d.line) + (d.column > 0 ? ":" + std::to_string(d.column) : "") : "");
      const std::string head = (where.empty() ? "" : where + "  ") + d.severity + ":  ";
      const double base = y + (row_px - line_px) / 2 + line_px * .18;
      tb.text(fit(c.con, head, L.width * .6), L.left + 8 * c.unit, base, tone);
      const double used = ui::text_width(c.con, mjFONT_NORMAL, ui::ascii(fit(c.con, head, L.width * .6)));
      tb.text(fit(c.con, d.message, L.width - used - 20 * c.unit), L.left + 8 * c.unit + used, base, text);
    }
  } else {
    const auto& entries = p.trace.entries();
    if (entries.empty())
      tb.text("No run yet. Cmd+R builds if needed and runs; every 0.1 s of simulated time is recorded here.",
               L.left + 8 * c.unit, L.bottom + L.height - row_px + 4 * c.unit, dim);
    const int last = int(entries.size()) - 1 - p.trace_offset;
    const int first = std::max(0, last - l.list_rows + 1);
    for (int i = first, slot = 0; i <= last; ++i, ++slot) {
      const auto& e = entries[size_t(i)];
      const double y = L.bottom + L.height - (slot + 1) * row_px;
      const double base = y + (row_px - line_px) / 2 + line_px * .18;
      char stamp[32]; std::snprintf(stamp, sizeof stamp, "%7.2f s", e.time_s);
      const ui::Color tone = e.kind == "error" ? red : e.kind == "sample" ? dim : e.kind == "stop" ? amber : accent;
      tb.text(stamp, L.left + 8 * c.unit + ui::text_width(c.con, mjFONT_NORMAL, "0000.00 s"), base, dim, ui::Align::Right);
      const double x = L.left + 16 * c.unit + ui::text_width(c.con, mjFONT_NORMAL, "0000.00 s");
      tb.text(e.kind, x, base, tone);
      const double kx = x + ui::text_width(c.con, mjFONT_NORMAL, "sample  ");
      tb.text(fit(c.con, e.text, L.left + L.width - kx - 8 * c.unit), kx, base, e.kind == "sample" ? ui::Color{.78f, .83f, .89f, 1} : text);
    }
  }
  // Footer: the keys, and the latest message.
  const auto Fo = c.px(l.footer);
  const std::string keys = p.code() ? "Cmd+S save  Cmd+B build  Cmd+R run  Cmd+. stop  Cmd+E next problem  Cmd+T trace  Cmd+[ ] file"
                                    : "Cmd+S save+check  Cmd+B check  Cmd+R run  Cmd+. stop  Cmd+E next problem  Cmd+T trace";
  const std::string more = p.code() ? "Cmd+Shift+S to source (x2)  Cmd+D discard  Cmd+N routine  Cmd+K export  Esc close"
                                    : "Cmd+N new routine  Cmd+K export trace  Esc close";
  if (now < p.message_until) {
    tb.text(fit(c.con, p.message, Fo.width), Fo.left + 4 * c.unit, Fo.bottom + Fo.height - line_px, amber);
    tb.text(fit(c.con, keys, Fo.width), Fo.left + 4 * c.unit, Fo.bottom + 2 * c.unit, dim);
  } else {
    tb.text(fit(c.con, keys, Fo.width), Fo.left + 4 * c.unit, Fo.bottom + Fo.height - line_px, dim);
    tb.text(fit(c.con, more, Fo.width), Fo.left + 4 * c.unit, Fo.bottom + 2 * c.unit, dim);
  }
  tb.flush();
}

// Drawing the panel's text costs ~30 ms a frame (MuJoCo draws each glyph), far over
// a 60 Hz budget, yet the panel rarely changes between frames. The interior is drawn
// once per change (typing, the cursor blink, a new trace row, build progress) and
// copied to a texture; other frames draw that texture. The inset stays inside the
// rounded corners, so no stale 3D scene is ever copied.
struct Cache { GLuint texture{}; std::string key; mjrRect area{}; };
inline void draw(Panel& p, const Canvas& c, double now) {
  static Cache cache;
  const auto l = layout(c.ui_width, c.ui_height);
  const auto P = c.px(l.panel);
  const int inset_x = int(14 * c.unit), inset_y = int(8 * c.unit);
  const mjrRect area{P.left + inset_x, P.bottom + inset_y, P.width - 2 * inset_x, P.height - 2 * inset_y};
  std::string key;
  {
    char head[512];
    std::snprintf(head, sizeof head, "%d %d %d %d|%zu %zu %d %d %d %d|%d %zu %zu %d %zu %d|%d %d|%s|%s",
                  c.width, c.height, c.ui_width, c.ui_height, p.file, p.files.size(), p.buffer.row(), p.buffer.column(),
                  int(p.buffer.dirty()), p.hscroll, int(p.phase), p.diagnostics.size(), p.diagnostic, int(p.show_trace),
                  p.trace.entries().size(), p.trace_offset, int(std::fmod(now, 1.0) < .62), int(now < p.message_until),
                  p.build_status.c_str(), p.workspace.auton.name.c_str());
    key = head;
    key += p.message;
    key += std::to_string(std::hash<std::string>{}(p.buffer.text()));
    // The edited-copy marker reads the overlay folder; it only changes on a key press,
    // which changes the text, the cursor or the message above.
  }
  if (cache.texture && key == cache.key && area.width == cache.area.width && area.height == cache.area.height &&
      area.left == cache.area.left && area.bottom == cache.area.bottom) {
    ui::Scope paint(c.width, c.height);
    ui::rounded_rect(P.left, P.bottom, P.width, P.height, 14 * c.unit, {.040f, .050f, .066f, 1});
    ui::rounded_outline(P.left, P.bottom, P.width, P.height, 14 * c.unit, c.unit, {1, 1, 1, .08f});
    glDisable(GL_BLEND);
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, cache.texture);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
    glBegin(GL_QUADS);
    glTexCoord2f(0, 0); glVertex2d(area.left, area.bottom);
    glTexCoord2f(1, 0); glVertex2d(area.left + area.width, area.bottom);
    glTexCoord2f(1, 1); glVertex2d(area.left + area.width, area.bottom + area.height);
    glTexCoord2f(0, 1); glVertex2d(area.left, area.bottom + area.height);
    glEnd();
    glBindTexture(GL_TEXTURE_2D, 0);
    return;
  }
  draw_content(p, c, now);
  if (area.width <= 0 || area.height <= 0) return;
  glPushAttrib(GL_ALL_ATTRIB_BITS);
  if (!cache.texture) glGenTextures(1, &cache.texture);
  glBindTexture(GL_TEXTURE_2D, cache.texture);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  glCopyTexImage2D(GL_TEXTURE_2D, 0, GL_RGB8, area.left, area.bottom, area.width, area.height, 0);
  glBindTexture(GL_TEXTURE_2D, 0);
  glPopAttrib();
  cache.key = key; cache.area = area;
}
}  // namespace codeui
