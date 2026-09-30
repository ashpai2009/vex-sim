#include "vexsim/start_placement.hpp"
#include "vexsim/simulation.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>

using namespace vexsim;
namespace {
void require(bool okay,const char* why){if(!okay)throw std::runtime_error(why);}
StartWall wall_for(StartQuadrant q){
  switch(q){
    case StartQuadrant::R1:return StartWall::West;
    case StartQuadrant::R2:return StartWall::South;
    case StartQuadrant::B1:return StartWall::East;
    case StartQuadrant::B2:return StartWall::North;
  }
  throw std::runtime_error("unknown quadrant");
}
}
int main(int argc,char** argv){
  try{
    if(argc!=3)throw std::runtime_error("expected example and 1516X profile paths");
    for(const auto& path:{std::filesystem::path(argv[1]),std::filesystem::path(argv[2])}){
      auto c=load_config(path,true);
      Simulation sim(c);
      const double half=c.field_side_m/2;
      for(auto q:{StartQuadrant::R1,StartQuadrant::R2,StartQuadrant::B1,StartQuadrant::B2}){
        const auto wall=wall_for(q);
        for(double angle:{0.,35.,90.,157.})for(double fraction:{0.,.45,1.}){
          const auto pose=place_on_start_wall(c,q,wall,fraction,angle);
          const auto f=start_footprint(c,angle);
          require(pose.x_m+f.min_x>=-half-1e-6&&pose.x_m+f.max_x<=half+1e-6&&
                  pose.y_m+f.min_y>=-half-1e-6&&pose.y_m+f.max_y<=half+1e-6,
                  "wall start extends beyond the perimeter");
          const double x_low=pose.x_m+f.min_x,x_high=pose.x_m+f.max_x;
          const double y_low=pose.y_m+f.min_y,y_high=pose.y_m+f.max_y;
          const double max_abs_x=std::max(std::abs(x_low),std::abs(x_high));
          const double max_abs_y=std::max(std::abs(y_low),std::abs(y_high));
          const bool inside=q==StartQuadrant::R1?x_high<=-max_abs_y+1e-6:
            q==StartQuadrant::R2?y_high<=-max_abs_x+1e-6:
            q==StartQuadrant::B1?x_low>=max_abs_y-1e-6:
                                  y_low>=max_abs_x-1e-6;
          require(inside,"robot footprint crosses a diagonal quadrant border");
          const double edge=wall==StartWall::West?pose.x_m+f.min_x:
                            wall==StartWall::East?pose.x_m+f.max_x:
                            wall==StartWall::South?pose.y_m+f.min_y:pose.y_m+f.max_y;
          require(std::abs(std::abs(edge)-half)<1e-6,"robot footprint does not touch the chosen wall");
          sim.place_robot(pose.x_m,pose.y_m,pose.heading_deg);
          const auto state=sim.state();
          require(std::hypot(state.x_m-pose.x_m,state.y_m-pose.y_m)<1e-5,
                  "physics placed the robot somewhere other than the selected start");
        }
      }
      bool refused=false;
      try{(void)place_on_start_wall(c,StartQuadrant::R1,StartWall::East,.5,0);}
      catch(const std::exception&){refused=true;}
      require(refused,"a wall outside the chosen quadrant was accepted");
      refused=false;
      try{(void)place_on_start_wall(c,StartQuadrant::R1,StartWall::West,1.1,0);}
      catch(const std::exception&){refused=true;}
      require(refused,"an out-of-range wall position was accepted");
      if(c.has_field&&c.field.game=="Override"){
        require(allowed_skills_quadrant(c,StartQuadrant::R1),"red Skills start was refused");
        require(!allowed_skills_quadrant(c,StartQuadrant::B1),"opposite Skills start was accepted");
        const auto clear=place_on_start_wall(c,StartQuadrant::R1,StartWall::West,.1,-90);
        sim.place_robot(clear.x_m,clear.y_m,clear.heading_deg);
        require(sim.start_contact_violation().empty(),"default red wall start touches a field object");
        bool found_blocked=false;
        for(int step=0;step<=40;++step){
          const auto near_loader=place_on_start_wall(c,StartQuadrant::R1,
                                                     StartWall::West,step/40.,0);
          sim.place_robot(near_loader.x_m,near_loader.y_m,near_loader.heading_deg);
          if(!sim.start_contact_violation().empty()){found_blocked=true;break;}
        }
        require(found_blocked,"field contact audit missed every blocked wall start");
        c.field.skills_alliance="blue";
        require(allowed_skills_quadrant(c,StartQuadrant::B1)&&
          !allowed_skills_quadrant(c,StartQuadrant::R1),"blue Skills start must be beside the blue station");
      }
    }
    std::cout<<"PASS: projected footprint touches each chosen wall, stays in its quadrant and places in physics\n";
    return 0;
  }catch(const std::exception& e){std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}
}
