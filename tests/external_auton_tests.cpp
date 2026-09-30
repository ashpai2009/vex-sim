#include "vexsim/external_auton.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

int main(int argc,char** argv){
  try{
    if(argc!=7)throw std::runtime_error("expected two profiles and four compiled plug-ins");
    auto profile=vexsim::load_config(argv[1]);
    vexsim::Simulation sim(profile);
    vexsim::ExternalAuton plugin(argv[2],sim.config());
    const double start=sim.state().y_m;
    plugin.reset(sim.state());
    const int ticks=sim.config().control_ticks();
    bool finished=false;
    for(int cycle=0;cycle<1200;++cycle){
      const auto command=plugin.advance(sim.state(),ticks*sim.config().timestep_s);
      if(!command){finished=true;break;}
      for(int tick=0;tick<ticks;++tick)sim.step(*command);
    }
    if(!finished||sim.state().y_m-start<.20)
      throw std::runtime_error("team library did not drive the virtual robot to its target");
    if(plugin.advance(sim.state(),ticks*sim.config().timestep_s))
      throw std::runtime_error("completed plug-in resumed without reset");
    plugin.reset(sim.state());
    if(!plugin.advance(sim.state(),ticks*sim.config().timestep_s))
      throw std::runtime_error("plug-in did not restart at its new pose");
    bool rejected=false;
    try{vexsim::ExternalAuton old(argv[3],sim.config());(void)old;}
    catch(const std::exception&){rejected=true;}
    if(!rejected)throw std::runtime_error("plug-in built for an old ABI was accepted");
    vexsim::ExternalAuton invalid(argv[4],sim.config());invalid.reset(sim.state());
    rejected=false;
    try{(void)invalid.advance(sim.state(),ticks*sim.config().timestep_s);}
    catch(const std::exception&){rejected=true;}
    if(!rejected)throw std::runtime_error("out-of-range motor effort was accepted");
    auto field_profile=vexsim::load_config(argv[5],true); // Physics needs no private CAD art.
    vexsim::Simulation field(field_profile);
    vexsim::ExternalAuton loader(argv[6],field.config());
    const int before=field.match_pair_stock(0);
    loader.reset(field.state());
    const auto request=loader.advance(field.state(),field.config().control_period_s);
    const auto load=loader.load_request();
    if(!request||load.kind!=3||load.loader!=0||!field.introduce_match_pair(load.loader)||
       field.match_pair_stock(0)!=before-1)
      throw std::runtime_error("compiled autonomous code did not dispense a nested Match Load");
    std::cout<<"PASS: compiled team C++ library drove the simulated robot and reset cleanly\n";
    return 0;
  }catch(const std::exception& e){std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}
}
