#include "vexsim/simulation.hpp"
#include "vexsim/start_placement.hpp"
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace vexsim;
static void require(bool condition,const char* message){
  if(!condition)throw std::runtime_error(message);
}
// The Preload starts as a Pin the lowered claw has just intaken: aligned with
// the wrist and seated on its plate, not standing upright at the grip point.
// Returns its position in the claw's frame, so idle drift can be measured.
static std::array<mjtNum,3> check(Simulation& sim,const char* alliance){
  require(sim.select_preload(alliance),"could not select starting Preload");
  const int index=sim.held_pin();
  require(index>=0&&sim.held_cup()<0,"one Pin must begin in the claw");
  const auto& piece=sim.config().field.pieces[index];
  require(piece.preload&&piece.alliance==alliance&&piece.top_color=="yellow"&&
    piece.bottom_color==alliance,"Preload color or source is wrong");
  const int body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(index)).c_str());
  const int site=mj_name2id(sim.model(),mjOBJ_SITE,"claw_grip");
  require(body>=0&&site>=0,"Preload body or grip site is absent");
  const int claw=mj_name2id(sim.model(),mjOBJ_BODY,"claw");
  require(claw>=0,"claw body is absent");
  require(std::abs(sim.state().mechanisms.claw_angle_deg+90)<1,"claw must start lowered");
  const auto* pin=sim.data()->xmat+9*body;const auto* wrist=sim.data()->xmat+9*claw;
  require(std::abs(pin[2]*wrist[2]+pin[5]*wrist[5]+pin[8]*wrist[8])>.999,"Preload is not aligned with the claw");
  const auto* position=sim.data()->xpos+3*body;
  const auto* grip=sim.data()->site_xpos+3*site;
  require(mju_dist3(position,grip)<.12,"Preload is not in the claw");
  mjtNum delta[3];std::array<mjtNum,3> local{};
  mju_sub3(delta,position,sim.data()->xpos+3*claw);mju_mulMatTVec(local.data(),wrist,delta,3,3);
  return local;
}
static std::array<mjtNum,3> in_claw(const Simulation& sim){
  const int body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(sim.held_pin())).c_str());
  const int claw=mj_name2id(sim.model(),mjOBJ_BODY,"claw");
  mjtNum delta[3];std::array<mjtNum,3> local{};
  mju_sub3(delta,sim.data()->xpos+3*body,sim.data()->xpos+3*claw);
  mju_mulMatTVec(local.data(),sim.data()->xmat+9*claw,delta,3,3);
  return local;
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
    // It starts where an intaken Pin is held, so it does not slide into place;
    // the only settling is the compliant hold's gravity sag, g/35^2 = 8 mm.
    const auto seated=in_claw(sim);
    for(int i=0;i<500;++i)sim.step({});
    require(sim.held_pin()>=0,"Preload fell from the claw at idle");
    const auto settled=in_claw(sim);
    require(std::hypot(settled[0]-seated[0],settled[1]-seated[1],settled[2]-seated[2])<.01,
            "Preload moved in the claw at idle");
    sim.reset(); // a Preload can only be chosen before the first step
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
