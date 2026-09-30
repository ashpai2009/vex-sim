#include "vexsim/simulation.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace vexsim;
void require(bool condition, const char* message) { if (!condition) throw std::runtime_error(message); }
int main(int argc, char** argv) {
  try {
    require(argc == 2, "expected actual 1516X profile");
    Simulation sim(load_config(argv[1], true));
    for (int loader = 0; loader < 4; ++loader) sim.toggle_loader(loader);
    for (int i = 0; i < 1000; ++i) sim.step({});
    for (int loader = 0; loader < 4; ++loader)
      require(sim.state().field.loader_height_m[loader] > .21, "Loader must reach its raised stop");
    require(sim.match_stock(0, true) == 10 && sim.match_stock(0, false) == 11, "expected finite Cup and Pin stock");
    require(sim.introduce_match_load(0, true, false), "raised Loader must accept a Cup");
    require(sim.match_stock(0, true) == 9, "Cup stock must decrement");
    for (int i = 0; i < 1500; ++i) sim.step({});
    require(sim.introduce_match_load(0, false, false), "Loader must accept a Pin after Cup clears");
    require(sim.match_stock(0, false) == 10, "Pin stock must decrement");
    for (int loader = 0; loader < 4; ++loader) sim.toggle_loader(loader);
    for (int i = 0; i < 1000; ++i) sim.step({});
    for (int loader = 0; loader < 4; ++loader)
      require(sim.state().field.loader_height_m[loader] < .01, "Loader must return to its lowered stop");
    std::cout << "PASS all four Loaders lift and lower; Cup and Pin feed separately\n";
    // Robot driven up to the Loader with its claw under the raised chute, as when
    // taking a match load. The chute used to land on the claw 45 mm up and stay.
    auto against = load_config(argv[1], true);
    against.start_x_m = -1.40; against.start_y_m = -1.4926; against.start_heading_deg = 90;
    Simulation parked(against);
    Command push; push.forward = .3; push.wrist_pose = WristPose::MatchLoading;
    for (int i = 0; i < 2000; ++i) parked.step(push);
    for (int cycle = 0; cycle < 2; ++cycle) {
      parked.toggle_loader(0);
      for (int i = 0; i < 800; ++i) parked.step(push);
      require(parked.state().field.loader_height_m[0] > .21, "Loader rises with the robot against it");
      parked.toggle_loader(0);
      for (int i = 0; i < 800; ++i) parked.step(push);
      require(parked.state().field.loader_height_m[0] < .01, "Loader lowers past a claw parked beneath it");
    }
    std::cout << "PASS Loader lifts and lowers with the robot parked against it\n";
  } catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 1; }
}
