#include "vexsim/simulation.hpp"
#include <cmath>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
using namespace vexsim;
void require(bool condition, const std::string& why) { if (!condition) throw std::runtime_error(why); }
void run(Simulation& sim, Command c, double seconds) {
  const int ticks = static_cast<int>(std::llround(seconds/sim.config().timestep_s));
  for (int i = 0; i < ticks; ++i) sim.step(c);
}
int main(int argc, char** argv) {
  if (argc != 2) return 1;
  try {
    const auto base = load_config(argv[1]);
    int failures = 0;
    auto test = [&](const char* name, std::function<void()> body) {
      try { body(); std::cout << "PASS " << name << '\n'; }
      catch (const std::exception& e) { ++failures; std::cerr << "FAIL " << name << ": " << e.what() << '\n'; }
    };
    test("motor speed, reduction, and coast/brake", [&] {
      require(motor_torque(base,12,0,true) > 1, "finite starting torque");
      const double free = base.free_speed_rpm*2*pi/60;
      require(std::abs(motor_torque(base,12,free,true)) < .03, "free speed back EMF");
      require(std::abs(motor_torque(base,0,10,false)) < std::abs(motor_torque(base,0,10,true)), "coast disconnects braking");
      auto geared = base; geared.external_ratio = 2;
      require(motor_torque(geared,12,0,true) > 1.9*motor_torque(base,12,0,true), "external ratio multiplies torque");
    });
    test("wheel mixing signs and combined command limits", [&] {
      const auto f = mix_drive(base, {1,0,0}), s = mix_drive(base,{0,1,0}), t = mix_drive(base,{0,0,1});
      for (double v : f) require(v > 0, "forward wheel signs");
      require(s[0]>0 && s[1]<0 && s[2]<0 && s[3]>0, "strafe wheel signs");
      require(t[0]<0 && t[1]>0 && t[2]<0 && t[3]>0, "turn wheel signs");
      for (double v : mix_drive(base,{1,1,1})) require(std::abs(v)<=1, "combined saturation");
    });
    test("gravity and stable resting load", [&] {
      Simulation sim(base); const double z = sim.state().z_m; run(sim,{},.05);
      require(sim.state().z_m < z-.005, "robot falls under gravity");
      run(sim,{},1); const auto s = sim.state(); double load = 0;
      for (auto w : s.wheels) load += w.load_n;
      const double expected = base.wheel_radius_m-base.wheel_offset_z_m;
      require(std::abs(s.z_m-expected)<.004, "stable wheel support height");
      require(std::abs(load-base.mass_kg*base.gravity_m_s2)<2, "normal load supports weight");
      require(std::hypot(s.vx_m_s,s.vy_m_s)<.001, "rest does not drift");
    });
    test("forward, strafe, turn symmetry", [&] {
      for (int mode = 0; mode < 3; ++mode) {
        Simulation sim(base); run(sim,{},.25);
        Command c; if(mode==0)c.forward=.6; if(mode==1)c.strafe=.6; if(mode==2)c.turn=.4;
        run(sim,c,1); const auto s = sim.state();
        std::cout << "  mode=" << mode << " x=" << s.x_m << " y=" << s.y_m << " yaw=" << s.heading_rad << '\n';
        if(mode==0) require(s.y_m>.2 && std::abs(s.x_m)<.02 && std::abs(s.heading_rad)<.02,"forward trajectory");
        if(mode==1) require(s.x_m>.2 && std::abs(s.y_m)<.02 && std::abs(s.heading_rad)<.02,"strafe trajectory");
        if(mode==2) require(s.heading_rad>.2 && std::hypot(s.x_m,s.y_m)<.02,"rotation trajectory");
        require(std::abs(s.wheels[0].position_rad)>.1,"encoder follows wheel");
      }
    });
    test("body-to-world transform", [&] {
      auto c = base; c.start_heading_deg = 90; Simulation sim(c); run(sim,{},.25); run(sim,{.6,0,0},.5);
      require(sim.state().x_m<-.1 && std::abs(sim.state().y_m)<.02,"90-degree forward transforms to -X");
    });
    test("airborne wheels produce no translation", [&] {
      auto c = base; c.start_z_m=1.5; Simulation sim(c); run(sim,{1,0,0},.15); const auto s=sim.state();
      const int body=mj_name2id(sim.model(),mjOBJ_BODY,"chassis");
      const auto* com=sim.data()->subtree_com+3*body;
      require(std::hypot(com[0],com[1])<1e-9,"airborne total COM has no horizontal acceleration");
      require(std::abs(s.wheels[0].speed_rad_s)>1,"airborne motor spins");
      for (auto w:s.wheels) require(w.load_n==0 && w.force_n==0,"no ground force without support");
    });
    test("friction limits acceleration and slip", [&] {
      auto low=base; low.drive_friction=.08;
      Simulation a(base), b(low); run(a,{},.25); run(b,{},.25); run(a,{1,0,0},.15); run(b,{1,0,0},.15);
      const auto high=a.state(), slippery=b.state();
      require(high.vy_m_s>slippery.vy_m_s*1.5,"low traction reduces acceleration");
      require(std::abs(slippery.wheels[0].slip_m_s)>.1,"slip remains visible in encoder/contact telemetry");
      for (auto w:slippery.wheels) require(w.force_n <= (low.drive_friction+low.roller_friction+low.rolling_resistance)*w.load_n+1e-6,"friction bound");
    });
    test("mass affects acceleration", [&] {
      auto heavy=base; heavy.mass_kg=24;
      Simulation a(base), b(heavy); run(a,{},.25); run(b,{},.25); run(a,{.6,0,0},.15); run(b,{.6,0,0},.15);
      require(a.state().vy_m_s>b.state().vy_m_s*1.1,"heavier robot accelerates slower");
    });
    test("brake stops sooner than coast", [&] {
      Simulation coast(base), brake(base);
      for (auto* sim:{&coast,&brake}) {run(*sim,{},.25);run(*sim,{.6,0,0},.5);}
      coast.set_brake(false); brake.set_brake(true);
      const double start=brake.state().y_m; run(coast,{},.5);run(brake,{},.5);
      const double coast_distance=coast.state().y_m-start, brake_distance=brake.state().y_m-start;
      std::cout << "  stopping sample coast=" << coast_distance << "m brake=" << brake_distance << "m\n";
      require(brake_distance<coast_distance*.6,"brake reduces stopping distance");
      require(std::abs(brake.state().vy_m_s)<std::abs(coast.state().vy_m_s)*.5,"brake reduces residual speed");
    });
    test("wall collision contains robot", [&] {
      Simulation sim(base);run(sim,{},.25);run(sim,{1,0,0},5);const auto s=sim.state();
      require(s.y_m<base.field_side_m/2-base.length_m/2+.02,"cannot drive through perimeter");
      require(s.y_m>1,"actually reached wall");require(std::abs(s.vy_m_s)<.1,"wall stops chassis");
    });
    test("determinism and complete reset", [&] {
      Simulation sim(base);run(sim,{},.25);run(sim,{.4,.2,.1},.5);const auto first=sim.state();
      sim.reset();require(sim.ticks()==0 && sim.state().wheels[0].position_rad==0,"reset clock and encoder");
      run(sim,{},.25);run(sim,{.4,.2,.1},.5);const auto second=sim.state();
      require(first.x_m==second.x_m && first.y_m==second.y_m && first.heading_rad==second.heading_rad,"repeat trajectory exactly on same build/platform");
    });
    test("timestep convergence at 500/1000/2000 Hz", [&] {
      std::array<State,3> states;
      for(size_t i=0;i<3;++i){auto c=base;c.timestep_s=base.timestep_s/std::pow(2.0,static_cast<double>(i));
        Simulation sim(c);run(sim,{},.25);run(sim,{.4,.2,.1},.6);states[i]=sim.state();}
      for(size_t i=0;i<2;++i){const auto a=states[i],b=states[i+1];
        const double position=std::hypot(a.x_m-b.x_m,a.y_m-b.y_m), heading=std::abs(a.heading_rad-b.heading_rad);
        std::cout << "  dt pair " << i << " position_error=" << position << "m heading_error=" << heading << "rad\n";
        require(position<.015 && heading<.03,"smaller dt materially changes trajectory");}
    });
    return failures ? 1 : 0;
  } catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
