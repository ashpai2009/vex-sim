// Step 10 (docs/CODE_WORKSPACE.md): the window's code workspace, headless.
//
// Unit checks: the text buffer, compiler-diagnostic parsing back to the team's own
// paths, routine JSON errors at file:line, creating a routine. End to end, against a
// scratch copy of the builder and a two-file PROS project: an edit goes to the
// overlay and leaves the team's file untouched; the build uses the edit; a compile
// error names src/main.cpp and its line; the built program runs through the same
// ExternalAuton path the window uses and leaves a time-stamped trace; a program
// that fails at run time is reported as a failure, not a finish; two runs of the
// same program give the same trace; discarding the edit and saving to the source
// both do what they say.
#include "vexsim/code_workspace.hpp"
#include "vexsim/external_auton.hpp"
#include "vexsim/simulation.hpp"
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <unistd.h>

namespace fs = std::filesystem;
using vexsim::AutonBuild;
namespace {
int checks = 0;
void require(bool okay, const std::string& why) { ++checks; if (!okay) throw std::runtime_error(why); }
std::string read(const fs::path& path) { std::ifstream in(path); std::stringstream s; s << in.rdbuf(); return s.str(); }
void write(const fs::path& path, const std::string& text) { fs::create_directories(path.parent_path()); std::ofstream(path) << text; }

void unit_checks() {
  vexsim::TextBuffer b;
  b.load("int main() {\n\treturn 0;\n}\n");
  require(b.lines().size() == 3 && b.lines()[1] == "    return 0;", "load splits lines and expands tabs");
  b.go_to(2, 100); b.newline();
  require(b.lines()[2] == "    " && b.row() == 2 && b.column() == 4, "newline keeps indentation");
  b.insert("x++;");
  require(b.lines()[2] == "    x++;" && b.dirty(), "insert");
  b.backspace(); b.backspace(); b.backspace(); b.backspace(); b.backspace();
  require(b.lines()[2] == "   ", "backspace");
  b.home(); b.backspace();  // cursor was at the indent, so Home goes to column 0
  require(b.lines().size() == 3 && b.lines()[1] == "    return 0;   ", "backspace at column 0 joins lines");
  b.move(-5, 0); require(b.row() == 0, "move clamps");
  b.end(); b.move(0, 1); require(b.row() == 1 && b.column() == 0, "right arrow wraps to the next line");
  require(b.text() == "int main() {\n    return 0;   \n}\n", "text round trip: " + b.text());
  for (int i = 0; i < 50; ++i) { b.end(); b.newline(); }
  require(b.first_visible(10) == b.row() - 9, "scroll keeps the cursor on screen");

  const std::string out =
    "/tmp/c/team-program.cache/mirror/src/autons.cpp:12:3: error: use of undeclared identifier 'chassis'\n"
    "In file included from /tmp/c/team-program.cache/mirror/src/main.cpp:1:\n"
    "/tmp/c/team-program.cache/mirror/include/robot.h:4:1: warning: unused\n"
    "/tmp/c/team-program.cache/mirror/src/autons.cpp:12:3: error: use of undeclared identifier 'chassis'\n"
    "/Users/x/vex-sim/include/vexsim/pros_compat/pros/motors.hpp:30:5: note: candidate\n";
  const auto d = vexsim::parse_build_diagnostics(out, "/tmp/c/team-program.cache/mirror");
  require(d.size() == 3, "three distinct diagnostics, got " + std::to_string(d.size()));
  require(d[0].file == "src/autons.cpp" && d[0].line == 12 && d[0].column == 3 && d[0].severity == "error", "mirror path mapped to project path");
  require(d[0].text() == "src/autons.cpp:12:3: error: use of undeclared identifier 'chassis'", "diagnostic text");
  require(d[1].file == "include/robot.h" && d[1].severity == "warning", "header warning");
  require(d[2].file.find("/pros_compat/") != std::string::npos, "simulator path kept as printed");

  auto r = vexsim::check_routine_text("{\n  \"name\": \"x\",\n  \"steps\": [\n    {\"action\": \"drive\" \"value\": 1}\n  ]\n}\n", "autons/x.json");
  require(r.size() == 1 && r[0].line == 4 && r[0].file == "autons/x.json", "JSON syntax error at line 4: " + (r.empty() ? "" : r[0].text()));
  r = vexsim::check_routine_text("{\"schema_version\":1,\"name\":\"x\",\"steps\":[\n {\"action\":\"wait\",\"timeout_s\":1},\n {\"action\":\"fly\",\"value\":1}\n]}", "x.json");
  require(r.size() == 1 && r[0].line == 3 && r[0].message.find("unknown action") != std::string::npos, "semantic error on step 2's line: " + (r.empty() ? "" : r[0].text()));
  r = vexsim::check_routine_text("{\"schema_version\":1,\"name\":\"x\",\"steps\":[{\"action\":\"wait\",\"timeout_s\":1}]}", "x.json");
  require(r.empty(), "valid routine has no diagnostics");
}
}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc != 3) throw std::runtime_error("usage: code-workspace-tests REPO_ROOT PROS_PROFILE");
    unit_checks();
    const fs::path repo(argv[1]), base_profile(argv[2]);
    const fs::path work = fs::temp_directory_path() / ("vexsim-code-workspace-" + std::to_string(getpid()));
    fs::remove_all(work);
    const fs::path root = work / "repo";
    fs::create_directories(root / "tools");
    for (const char* file : {"tools/build-pros-program.py", "tools/pros-runtime.cpp", "tools/build-auton-plugin.sh"})
      fs::copy_file(repo / file, root / file);
    fs::copy(repo / "include", root / "include", fs::copy_options::recursive);
    fs::create_directories(root / "src");
    fs::copy_file(repo / "src/pros_bridge.cpp", root / "src/pros_bridge.cpp");
    const fs::path bridge = root / "build/pros/bridge.dylib";
    fs::create_directories(bridge.parent_path());
    {
      const std::string command = "cd '" + root.string() + "' && ./tools/build-auton-plugin.sh build/pros/bridge.dylib src/pros_bridge.cpp > /dev/null";
      require(std::system(command.c_str()) == 0 && fs::exists(bridge), "could not build the PROS bridge");
    }
    const fs::path robot = work / "robots/testbot", profile = robot / "robot.json";
    fs::create_directories(robot);
    fs::copy_file(base_profile, profile);
    const fs::path project = work / "team";
    write(project / "project.pros", "TARGET=V5\n");
    write(project / "include/main.h", "#include \"api.h\"\ndouble power();\n");
    write(project / "include/api.h", "#error Original ARM PROS SDK was included\n");
    write(project / "src/power.cpp", "double power() { return 0.5; }\n");
    const std::string main_source =
      "#include \"main.h\"\npros::Motor left_front(1), right_front(-2), left_back(3), right_back(-4);\n"
      "void autonomous() {\n  int p = int(127 * power());\n  left_front.move(p); right_front.move(p); left_back.move(p); right_back.move(p);\n"
      "  pros::delay(800);\n  left_front.move(0); right_front.move(0); left_back.move(0); right_back.move(0);\n  pros::delay(200);\n}\n";
    write(project / "src/main.cpp", main_source);
    write(robot / "autons.json", "{\"autons\":[{\"name\":\"Editor test\",\"kind\":\"pros\",\"source\":\"" + project.string() + "\"}]}\n");
    auto autons = vexsim::load_saved_autons(profile, root);
    require(autons.size() == 1, "fixture auton did not load");
    vexsim::CodeWorkspace ws{autons[0]};

    const auto files = ws.files();
    require(!files.empty() && files[0] == "src/main.cpp", "main.cpp listed first");
    require(std::find(files.begin(), files.end(), "include/main.h") != files.end(), "headers listed");

    auto build = [&]() {
      AutonBuild builder;
      builder.start(ws.auton, profile, root);
      while (builder.status() == AutonBuild::Status::Building) std::this_thread::sleep_for(std::chrono::milliseconds(20));
      const auto diagnostics = vexsim::parse_build_diagnostics(read(builder.log()), ws.auton.cache() / "mirror");
      return std::make_pair(builder.status(), diagnostics);
    };
    auto run = [&](vexsim::ExecutionTrace& trace, double limit_s) {
      auto config = vexsim::load_config(profile);
      vexsim::Simulation sim(config);
      setenv("VEXSIM_PROS_EXECUTABLE", ws.auton.executable.c_str(), 1);
      vexsim::ExternalAuton program(bridge, sim.config());
      program.reset(sim.state());
      trace.event(sim.state().time_s, "start", "Editor test");
      const double dt = config.control_period_s;
      try {
        while (sim.state().time_s < limit_s) {
          const auto command = program.advance(sim.state(), dt);
          if (!command) { trace.event(sim.state().time_s, "finish", "autonomous() returned"); return std::string("finished"); }
          for (int i = 0; i < config.control_ticks(); ++i) sim.step(*command);
          trace.sample(sim.state().time_s, sim.state(), *command);
        }
      } catch (const std::exception& e) {
        trace.event(sim.state().time_s, "error", e.what());
        return std::string("failed");
      }
      trace.event(sim.state().time_s, "stop", "time limit");
      return std::string("limit");
    };

    // 1. An edit goes to the overlay; the team's file is untouched; the build uses it.
    const std::string original = read(project / "src/power.cpp");
    ws.write("src/power.cpp", "double power() { return 0.8; }\n");
    require(read(project / "src/power.cpp") == original, "editing changed the team's own file");
    require(ws.edited("src/power.cpp") && ws.read("src/power.cpp").find("0.8") != std::string::npos, "edit not kept in the overlay");
    require(vexsim::saved_auton_freshness(ws.auton, profile, root) == vexsim::AutonFreshness::Stale, "edit did not make the program stale");
    auto [status, diagnostics] = build();
    require(status == AutonBuild::Status::Succeeded, "edited program did not build");
    require(read(ws.auton.cache() / "mirror/src/power.cpp").find("0.8") != std::string::npos, "build did not use the edit");
    vexsim::ExecutionTrace first;
    require(run(first, 5) == "finished", "program did not finish");
    require(first.entries().size() > 5 && first.entries().front().kind == "start" && first.entries().back().kind == "finish", "trace has start, samples and finish");
    std::cout << "trace of the edited run: " << first.entries().size() << " entries, e.g. "
              << first.entries()[3].time_s << " s: " << first.entries()[3].text << "\n";
    require(first.csv().rfind("time_s,kind,text\n", 0) == 0, "trace CSV header");

    // 2. Repeat run: the same samples.
    vexsim::ExecutionTrace second;
    require(run(second, 5) == "finished" && second.signature() == first.signature(), "a repeat run gave a different trace");

    // 3. A compile error in the edited copy is reported at the team's path and line.
    ws.write("src/main.cpp", main_source + "this is not C++;\n");
    std::tie(status, diagnostics) = build();
    require(status == AutonBuild::Status::Failed, "broken edit built");
    require(!diagnostics.empty() && diagnostics[0].file == "src/main.cpp" && diagnostics[0].line == 10 && diagnostics[0].severity == "error",
            "compile error not at src/main.cpp:10: " + (diagnostics.empty() ? std::string("none") : diagnostics[0].text()));
    std::cout << "compile error: " << diagnostics[0].text() << "\n";
    require(read(project / "src/main.cpp") == main_source, "the broken edit reached the team's file");

    // 4. A program that fails at run time is a failure in the trace.
    ws.write("src/main.cpp", "#include \"main.h\"\n#include <cstdlib>\npros::Motor left_front(1);\nvoid autonomous() {\n  left_front.move(60);\n  pros::delay(300);\n  std::abort();\n}\n");
    std::tie(status, diagnostics) = build();
    require(status == AutonBuild::Status::Succeeded, "aborting program did not build");
    vexsim::ExecutionTrace failing;
    require(run(failing, 5) == "failed", "a program that aborted was not reported as failed");
    require(failing.entries().back().kind == "error" && failing.entries().back().time_s > .25, "failure not time-stamped after the program started");
    require(failing.entries().back().text.find("crashed") != std::string::npos && failing.entries().back().text.find("Abort") != std::string::npos,
            "failure does not say the program crashed with SIGABRT: " + failing.entries().back().text);
    std::cout << "runtime failure at " << failing.entries().back().time_s << " s: " << failing.entries().back().text << "\n";

    // 5. Discarding the edit returns to the original; saving writes the team file only on request.
    ws.discard("src/main.cpp");
    require(!ws.edited("src/main.cpp") && ws.read("src/main.cpp") == main_source, "discard did not restore the original");
    require(ws.edited_files().size() == 1, "power.cpp edit should remain");
    std::tie(status, diagnostics) = build();
    require(status == AutonBuild::Status::Succeeded, "discarded edit did not rebuild");
    ws.save_to_source("src/power.cpp");
    require(read(project / "src/power.cpp").find("0.8") != std::string::npos && !ws.edited("src/power.cpp"), "save to source");
    ws.write("src/power.cpp", read(project / "src/power.cpp"));
    require(!ws.edited("src/power.cpp"), "writing back the original text keeps no overlay copy");

    // 6. New routine: listed, editable and checked as text.
    auto routine = vexsim::create_routine_auton(profile, root, "Left side rush");
    require(routine.kind == "routine" && fs::exists(routine.source), "routine not created");
    require(vexsim::load_saved_autons(profile, root).size() == 2, "routine not listed");
    vexsim::CodeWorkspace rw{routine};
    require(rw.files().size() == 1, "routine has one file");
    const auto text = rw.read(rw.files()[0]);
    require(vexsim::check_routine_text(text, "x").empty(), "new routine is not valid");
    bool refused = false;
    try { vexsim::create_routine_auton(profile, root, "Left side rush"); } catch (const std::exception&) { refused = true; }
    require(refused, "duplicate routine name accepted");

    fs::remove_all(work);
    std::cout << "code workspace: " << checks << " checks passed\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "code-workspace-tests: " << e.what() << "\n";
    return 1;
  }
}
