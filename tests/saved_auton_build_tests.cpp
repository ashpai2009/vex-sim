// Saved Autons build cache: a cold build, an unchanged rerun that reuses the
// program, profile edits that do and do not change the compiled port map,
// team-source and SDK-facade edits, a compiler error the window can show, and
// a stuck compiler that must be stopped rather than leave "Building" up.
//
// Runs against a scratch copy of the builder, runtime and facade headers so
// it can edit the facade without touching the checkout.
#include "vexsim/saved_autons.hpp"
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <regex>
#include <signal.h>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <unistd.h>

namespace fs = std::filesystem;
using vexsim::AutonBuild;
using vexsim::AutonFreshness;
namespace {
void require(bool okay, const std::string& why) { if (!okay) throw std::runtime_error(why); }
std::string read(const fs::path& path) {
  std::ifstream input(path);
  std::stringstream text;
  text << input.rdbuf();
  return text.str();
}
void write(const fs::path& path, const std::string& text) {
  fs::create_directories(path.parent_path());
  std::ofstream(path) << text;
}
void replace(const fs::path& path, const std::string& from, const std::string& to) {
  std::string text = read(path);
  const auto at = text.find(from);
  require(at != std::string::npos, "fixture text not found in " + path.string() + ": " + from);
  write(path, text.replace(at, from.size(), to));
}
const char* name(AutonFreshness fresh) {
  return fresh == AutonFreshness::Ready ? "Ready" : fresh == AutonFreshness::CheckDevices ? "CheckDevices" : "Stale";
}
struct Outcome {
  AutonBuild::Status status;
  int compiled{-1}, units{-1};
  bool relinked{};
  double seconds{};
};
}

int main(int argc, char** argv) {
  try {
    if (argc != 3) throw std::runtime_error("usage: saved-auton-build-tests REPO_ROOT PROS_PROFILE");
    const fs::path repo(argv[1]), base_profile(argv[2]);
    const fs::path work = fs::temp_directory_path() / ("vexsim-saved-build-" + std::to_string(getpid()));
    fs::remove_all(work);
    // A scratch "repository" holding only what a team-code build reads.
    const fs::path root = work / "repo";
    fs::create_directories(root / "tools");
    for (const char* file : {"tools/build-pros-program.py", "tools/pros-runtime.cpp"})
      fs::copy_file(repo / file, root / file);
    fs::copy(repo / "include", root / "include", fs::copy_options::recursive);
    // A robot with a two-file PROS project: one file uses motors, one only math.
    const fs::path robot = work / "robots/testbot", profile = robot / "robot.json";
    fs::create_directories(robot);
    fs::copy_file(base_profile, profile);
    const fs::path project = work / "team";
    write(project / "project.pros", "TARGET=V5\n");
    write(project / "include/main.h", "#include \"api.h\"\ndouble helper_scale();\n");
    write(project / "include/api.h", "#error Original ARM PROS SDK was included\n");
    write(project / "src/helper.cpp", "double helper_scale() { return 0.5; }\n");
    const std::string main_source =
      "#include \"main.h\"\npros::Motor left_front(1), right_front(-2);\n"
      "void autonomous() {\n  left_front.move(int(100 * helper_scale()));\n  pros::delay(100);\n"
      "  left_front.move(0);\n}\n";
    write(project / "src/main.cpp", main_source);
    write(robot / "autons.json", "{\"autons\":[{\"name\":\"Cache test\",\"kind\":\"pros\",\"source\":\"" +
          project.string() + "\"}]}\n");
    auto autons = vexsim::load_saved_autons(profile, root);
    require(autons.size() == 1 && autons[0].code(), "fixture auton did not load");
    const auto& auton = autons[0];

    auto build = [&](double timeout_s = 0) {
      AutonBuild builder;
      const auto start = std::chrono::steady_clock::now();
      builder.start(auton, profile, root, timeout_s);
      require(builder.status() == AutonBuild::Status::Building, "build did not start");
      while (builder.status() == AutonBuild::Status::Building) std::this_thread::sleep_for(std::chrono::milliseconds(20));
      Outcome outcome{builder.status()};
      outcome.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
      const std::string log = read(builder.log());
      std::smatch match;
      if (std::regex_search(log, match, std::regex(R"((\d+) of (\d+) file\(s\) to compile)"))) {
        outcome.compiled = std::stoi(match[1]);
        outcome.units = std::stoi(match[2]);
      }
      outcome.relinked = log.find("] link ") != std::string::npos && log.find("program is up to date") == std::string::npos;
      if (outcome.status == AutonBuild::Status::Failed) std::cout << "  failure shown: " << builder.failure() << "\n";
      return outcome;
    };
    auto expect = [&](AutonFreshness want, const std::string& when) {
      const auto got = vexsim::saved_auton_freshness(auton, profile, root);
      require(got == want, when + ": freshness is " + name(got) + ", expected " + name(want));
    };
    auto expect_build = [&](const std::string& when, int compiled, bool relinked) {
      const auto outcome = build();
      std::cout << when << ": " << outcome.compiled << " of " << outcome.units << " compiled, "
                << (outcome.relinked ? "relinked" : "program reused") << ", " << outcome.seconds << " s\n";
      require(outcome.status == AutonBuild::Status::Succeeded, when + ": build failed");
      require(outcome.compiled == compiled, when + ": compiled " + std::to_string(outcome.compiled) +
              " files, expected " + std::to_string(compiled));
      require(outcome.relinked == relinked, when + (relinked ? ": program was not relinked" : ": program was relinked"));
      expect(AutonFreshness::Ready, when + ", after building");
    };

    // Cold: nothing built. Every file compiles, including the runtime.
    expect(AutonFreshness::Stale, "cold");
    expect_build("cold build", 3, true);
    const auto program_time = fs::last_write_time(auton.executable);

    // Warm: the quick check alone says the program is current, and asking the
    // builder anyway compiles and links nothing.
    expect(AutonFreshness::Ready, "unchanged");
    expect_build("unchanged rebuild", 0, false);
    require(fs::last_write_time(auton.executable) == program_time, "unchanged rebuild rewrote the program");

    // A profile edit that the compiled program cannot see (mass) is checked
    // but reuses everything.
    replace(profile, "\"mass_kg\": 8.0", "\"mass_kg\": 8.5");
    expect(AutonFreshness::CheckDevices, "mass edit");
    expect_build("mass edit", 0, false);
    // A drive motor reversal is compiled into the port map: only the runtime,
    // which includes the map, recompiles.
    replace(profile, "\"assignment\": \"wheel1\",", "\"assignment\": \"wheel1\",\n      \"reversed\": true,");
    expect(AutonFreshness::CheckDevices, "motor reversal edit");
    expect_build("motor reversal edit", 1, true);

    // Team source: only the edited file recompiles. An added file is noticed
    // through its folder's time.
    replace(project / "src/helper.cpp", "0.5", "0.25");
    expect(AutonFreshness::Stale, "helper.cpp edit");
    expect_build("helper.cpp edit", 1, true);
    write(project / "src/extra.cpp", "int extra_value() { return 3; }\n");
    expect(AutonFreshness::Stale, "added source file");
    expect_build("added source file", 1, true);
    fs::remove(project / "src/extra.cpp");
    expect(AutonFreshness::Stale, "removed source file");
    expect_build("removed source file", 0, true);

    // SDK facade: touching it without a change is checked by content and
    // reuses everything; a real change recompiles the files that include it.
    const fs::path facade = root / "include/vexsim/pros_compat/pros/api.hpp";
    fs::last_write_time(facade, fs::file_time_type::clock::now());
    expect(AutonFreshness::Stale, "facade touched");
    expect_build("facade touched", 0, false);
    write(facade, read(facade) + "\n// facade edited by saved-auton-build-tests\n");
    expect(AutonFreshness::Stale, "facade edited");
    expect_build("facade edited", 2, true); // the runtime and main.cpp, not helper.cpp

    // A compile error fails the build with the file and line, keeps the log,
    // and leaves the auton marked stale; fixing it recovers.
    write(project / "src/main.cpp", main_source + "this is not C++;\n");
    expect(AutonFreshness::Stale, "broken source");
    {
      AutonBuild builder;
      builder.start(auton, profile, root);
      while (builder.status() == AutonBuild::Status::Building) std::this_thread::sleep_for(std::chrono::milliseconds(20));
      require(builder.status() == AutonBuild::Status::Failed, "broken source built");
      const std::string failure = builder.failure();
      std::cout << "compile error shown as: " << failure << "\n";
      require(failure.find("main.cpp:8") != std::string::npos && failure.find("error:") != std::string::npos,
              "failure does not name the file, line and error: " + failure);
      require(fs::exists(builder.log()) && read(builder.log()).find("error:") != std::string::npos,
              "build log does not hold the compiler error");
      require(builder.progress().stage == "failed", "failed build does not say so");
      builder.acknowledge();
      require(builder.status() == AutonBuild::Status::Idle, "failed build was not acknowledged");
    }
    expect(AutonFreshness::Stale, "after failed build");
    write(project / "src/main.cpp", main_source);
    expect_build("fixed source", 1, true);

    // A compiler that never returns is stopped at the timeout, with its whole
    // process group, and cancelling or closing the window stops it too.
    const fs::path stuck = work / "stuck-cxx", pid_file = work / "stuck.pid";
    write(stuck, "#!/bin/sh\necho $$ > '" + pid_file.string() + "'\nexec sleep 120\n");
    fs::permissions(stuck, fs::perms::owner_all);
    setenv("CXX", stuck.c_str(), 1);
    {
      const auto outcome = build(1.5);
      require(outcome.status == AutonBuild::Status::Failed, "stuck build did not fail");
      require(outcome.seconds < 8, "stuck build took " + std::to_string(outcome.seconds) + " s to stop");
      const pid_t stuck_pid = std::stoi(read(pid_file));
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
      require(kill(stuck_pid, 0) != 0, "stuck compiler is still running after the timeout");
      std::cout << "stuck compiler stopped after " << outcome.seconds << " s\n";
    }
    {
      AutonBuild builder;
      builder.start(auton, profile, root);
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      builder.cancel();
      const auto start = std::chrono::steady_clock::now();
      while (builder.status() == AutonBuild::Status::Building) std::this_thread::sleep_for(std::chrono::milliseconds(20));
      require(builder.status() == AutonBuild::Status::Failed && builder.failure().find("cancelled") != std::string::npos,
              "cancelled build reported: " + builder.failure());
      require(std::chrono::steady_clock::now() - start < std::chrono::seconds(5), "cancel took too long");
    }
    {
      const auto start = std::chrono::steady_clock::now();
      {
        AutonBuild builder;
        builder.start(auton, profile, root);
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
      }
      require(std::chrono::steady_clock::now() - start < std::chrono::seconds(6), "closing during a build waited for it");
    }
    unsetenv("CXX");
    // The stopped builds removed the stamp, so the next run rebuilds what it must.
    expect(AutonFreshness::Stale, "after stopped builds");
    expect_build("after stopped builds", 0, false);

    fs::remove_all(work);
    std::cout << "PASS: saved auton build cache, invalidation, failure and timeout recovery\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "FAIL: " << error.what() << "\n";
    return 1;
  }
}
