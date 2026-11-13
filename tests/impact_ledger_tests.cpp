// Step 5: the pieces of the impact harness that live in the core library.
//  * The energy ledger only observes: enabling it leaves the trajectory bit-identical.
//  * add_body_mass validates its input and adds exactly the requested mass.
//  * The start footprint covers imported mechanism proxies, so a legal start never
//    leaves one inside the perimeter, and place_robot refuses a pose that would.
//  * The contact filter honours MuJoCo's contype/conaffinity test, which installing
//    a filter callback otherwise discards.
//  * Wheel support spheres touch only the tile; a wheel meets everything else with
//    its tread, at the wheel's own radius and width.
#include "vexsim/simulation.hpp"
#include "vexsim/start_placement.hpp"
#include <cmath>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace vexsim;
namespace {
int failures = 0;
void check(bool ok, const std::string& what) {
  std::cout << (ok ? "PASS " : "FAIL ") << what << '\n';
  if (!ok) ++failures;
}
Command drive(int i) {
  Command c; c.forward = i < 600 ? 1 : 0; c.turn = i > 300 && i < 450 ? .4 : 0; return c;
}
}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc != 2) throw std::runtime_error("expected the impact fixture profile");
    const auto profile = std::filesystem::path(argv[1]);
    auto config = load_config(profile, true);

    {  // The ledger observes only.
      Simulation plain(config), booked(config);
      booked.set_energy_ledger(true);
      for (int i = 0; i < 1200; ++i) { plain.step(drive(i)); booked.step(drive(i)); }
      const auto* a = plain.data(); const auto* b = booked.data();
      check(std::memcmp(a->qpos, b->qpos, sizeof(mjtNum) * plain.model()->nq) == 0 &&
            std::memcmp(a->qvel, b->qvel, sizeof(mjtNum) * plain.model()->nv) == 0,
            "enabling the energy ledger leaves the trajectory bit-identical");
      const auto& L = booked.energy_ledger();
      check(L.drive_j > 1 && L.tile_friction_j < 0 && L.kinetic_j > 0, "the ledger books drive work and tile dissipation");
      booked.set_energy_ledger(false);
      check(booked.energy_ledger().steps == 0 && booked.energy_ledger().drive_j == 0, "disabling the ledger clears it");
    }
    {  // Payload.
      Simulation sim(config);
      const int lift = mj_name2id(sim.model(), mjOBJ_BODY, "lift");
      const double before = sim.model()->body_mass[lift];
      sim.add_body_mass("lift", .105);
      check(std::abs(sim.model()->body_mass[lift] - before - .105) < 1e-12, "add_body_mass adds exactly the payload");
      bool threw = false; try { sim.add_body_mass("no_such_body", .1); } catch (const std::exception&) { threw = true; }
      check(threw, "add_body_mass refuses an unknown body");
      threw = false; try { sim.add_body_mass("lift", -.1); } catch (const std::exception&) { threw = true; }
      check(threw, "add_body_mass refuses a negative mass");
    }
    {  // The footprint follows an imported proxy that reaches behind the chassis.
      auto reach = config;
      reach.bodies.front().collision_boxes.push_back({{.1, .04, .04}, {0, -.42, .1}});
      const auto with = start_footprint(reach, 0), without = start_footprint(config, 0);
      // The lift pivots 0.12 m forward of the chassis origin, so the box's rear face is at -0.32 m.
      check(std::abs(with.min_y - (.12 - .42 - .02)) < 1e-9 && without.min_y > with.min_y + .1,
            "the start footprint includes imported mechanism proxies at their start pose");
      // At heading 90 the robot's rear faces world +X, so the same reach appears there.
      const auto turned = start_footprint(reach, 90);
      check(std::abs(turned.max_x - (.42 - .12 + .02)) < 1e-9, "and turns with the robot's heading");
      Simulation sim(reach);
      const double half = reach.field_side_m / 2;
      bool threw = false; try { sim.place_robot(0, -half - with.min_y + 1e-4, 0); } catch (const std::exception&) { threw = true; }
      check(!threw, "a start flush against the wall by the extended footprint is accepted");
      threw = false; try { sim.place_robot(0, -half - with.min_y - .01, 0); } catch (const std::exception&) { threw = true; }
      check(threw, "a start that would bury the proxy in the perimeter is refused");
    }
    {  // Masks are honoured and wheels meet the field with their treads only.
      Simulation sim(config);
      for (int i = 0; i < 300; ++i) sim.step({});
      const auto* m = sim.model(); const auto* d = sim.data();
      const int floor = mj_name2id(m, mjOBJ_GEOM, "floor");
      int masked = 0, tread_on_floor = 0, sphere_off_floor = 0, sphere_on_floor = 0;
      for (int k = 0; k < d->ncon; ++k) {
        const int g1 = d->contact[k].geom[0], g2 = d->contact[k].geom[1];
        const bool pair = (g1 == floor || g2 == floor) &&
                          std::string(mj_id2name(m, mjOBJ_GEOM, g1 == floor ? g2 : g1) ? mj_id2name(m, mjOBJ_GEOM, g1 == floor ? g2 : g1) : "").rfind("support", 0) == 0;
        if (!pair && !(m->geom_contype[g1] & m->geom_conaffinity[g2]) && !(m->geom_contype[g2] & m->geom_conaffinity[g1])) ++masked;
        for (int g : {g1, g2}) {
          const char* name = mj_id2name(m, mjOBJ_GEOM, g);
          const std::string n = name ? name : "";
          const int other = g == g1 ? g2 : g1;
          if (n.rfind("tread", 0) == 0 && other == floor) ++tread_on_floor;
          if (n.rfind("support", 0) == 0) (other == floor ? sphere_on_floor : sphere_off_floor)++;
        }
      }
      check(masked == 0, "no contact exists between geoms whose contype/conaffinity forbid it");
      check(tread_on_floor == 0 && sphere_off_floor == 0 && sphere_on_floor == static_cast<int>(config.wheels.size()),
            "each wheel stands on exactly one support-sphere contact; treads never touch the tile");
      double load = 0; for (const auto& w : sim.state().wheels) load += w.load_n;
      check(std::abs(load - config.mass_kg * config.gravity_m_s2) < .01 * config.mass_kg * config.gravity_m_s2,
            "the support spheres carry the robot's whole weight");
      const int tread = mj_name2id(m, mjOBJ_GEOM, "tread0");
      check(tread >= 0 && m->geom_type[tread] == mjGEOM_CYLINDER && std::abs(m->geom_size[3 * tread] - config.wheel_radius_m) < 1e-12 &&
            std::abs(m->geom_size[3 * tread + 1] - config.wheel_width_m / 2) < 1e-12,
            "the tread proxy is the wheel's own radius and width");
    }
  } catch (const std::exception& error) {
    std::cerr << "ERROR: " << error.what() << '\n';
    return 1;
  }
  if (failures) { std::cout << failures << " impact ledger check(s) failed\n"; return 1; }
  std::cout << "all impact ledger checks passed\n";
  return 0;
}
