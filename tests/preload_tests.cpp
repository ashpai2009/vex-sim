#include "vexsim/simulation.hpp"
#include "vexsim/start_placement.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace vexsim;
static void require(bool condition,const char* message){
  if(!condition)throw std::runtime_error(message);
}
static void check(Simulation& sim,const char* alliance){
  require(sim.select_preload(alliance),"could not select starting Preload");
  const int index=sim.held_pin();
  require(index>=0&&sim.held_cup()<0,"one Pin must begin in the claw");
  const auto& piece=sim.config().field.pieces[index];
  require(piece.preload&&piece.alliance==alliance&&piece.top_color=="yellow"&&
    piece.bottom_color==alliance,"Preload color or source is wrong");
  const int body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(index)).c_str());
  const int site=mj_name2id(sim.model(),mjOBJ_SITE,"claw_grip");
  require(body>=0&&site>=0,"Preload body or grip site is absent");
  const auto* position=sim.data()->xpos+3*body;
  const auto* grip=sim.data()->site_xpos+3*site;
  require(mju_dist3(position,grip)<.003,"Preload is not seated in the claw");
  require(sim.data()->xmat[9*body+8]>.999,"Preload yellow half is not upright");
}
int main(int argc,char** argv){
  try{
    if(argc!=2)throw std::runtime_error("expected 1516X robot profile");
    auto config=load_config(argv[1],true);
    require(config.has_field&&config.claw.enabled,"test requires Override claw robot");
    add_override_preloads(config.field);
    Simulation sim(config);
    const int stock=sim.match_stock(0,false);
    check(sim,"red");
    require(sim.match_stock(0,false)==stock,"Preload consumed Match Loader stock");
    const auto start=place_on_start_wall(sim.config(),StartQuadrant::R1,StartWall::West,.1,-90);
    sim.place_robot(start.x_m,start.y_m,start.heading_deg);
    require(sim.start_contact_violation().empty(),"Preloaded legal wall start was rejected");
    sim.place_robot(0,0,90);
    check(sim,"red");
    for(int i=0;i<30;++i)sim.step({});
    require(sim.held_pin()>=0,"Preload fell from the claw at idle");
    sim.reset();
    check(sim,"blue");
    require(sim.match_stock(0,false)==stock,"alliance switch changed Match Loader stock");
    auto skills=config;
    skills.field=override_skills_field(std::move(skills.field));
    add_override_preloads(skills.field);
    Simulation skills_sim(std::move(skills));
    check(skills_sim,"red");
    std::cout<<"Preload tests passed\n";
  }catch(const std::exception& error){
    std::cerr<<error.what()<<'\n';return 1;
  }
}
