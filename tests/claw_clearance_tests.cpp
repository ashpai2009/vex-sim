#include "vexsim/simulation.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace vexsim;
int main(int argc,char** argv){try{
  if(argc!=2)throw std::runtime_error("expected 1516X profile");
  Simulation sim(load_config(argv[1],true));
  for(int i=0;i<500;++i)sim.step({});
  const mjModel* m=sim.model();const mjData* d=sim.data();
  const int claw=mj_name2id(m,mjOBJ_BODY,"claw");
  if(claw<0)throw std::runtime_error("missing claw body");
  double lowest=1e9;const char* lowest_name="?";
  for(int g=0;g<m->ngeom;++g){
    if(!(m->geom_contype[g]||m->geom_conaffinity[g]))continue;
    int body=m->geom_bodyid[g];while(body>0&&body!=claw)body=m->body_parentid[body];
    if(body!=claw)continue;
    const mjtNum* size=m->geom_size+3*g;const mjtNum* r=d->geom_xmat+9*g;
    double extent=0;
    switch(m->geom_type[g]){
      case mjGEOM_BOX:extent=std::abs(r[6])*size[0]+std::abs(r[7])*size[1]+std::abs(r[8])*size[2];break;
      case mjGEOM_SPHERE:extent=size[0];break;
      case mjGEOM_CYLINDER:extent=size[0]*std::sqrt(std::max(0.,1-r[8]*r[8]))+size[1]*std::abs(r[8]);break;
      case mjGEOM_CAPSULE:extent=size[0]+size[1]*std::abs(r[8]);break;
      default:continue;
    }
    const double bottom=d->geom_xpos[3*g+2]-extent;
    if(bottom<lowest){lowest=bottom;lowest_name=mj_id2name(m,mjOBJ_GEOM,g);}
  }
  std::cout<<"lowest claw collision="<<lowest<<"m geom="<<(lowest_name?lowest_name:"?")<<" lift="<<sim.state().mechanisms.lift_height_m<<"m wrist="<<sim.state().mechanisms.claw_angle_deg<<"deg\n";
  if(lowest<.008||lowest>.018)throw std::runtime_error("lowered claw must hover 8-18 mm above the tiles");
  if(std::abs(sim.state().mechanisms.lift_height_m)>.003||
     std::abs(sim.state().mechanisms.claw_angle_deg+90)>2)
    throw std::runtime_error("clearance check did not use the resting pickup pose");
  for(int i=0;i<mjNWARNING;++i)if(d->warning[i].number)throw std::runtime_error("lowered claw diverged");
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
