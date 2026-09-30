#include "vexsim/start_placement.hpp"
#include "vexsim/simulation.hpp"
#include <array>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>

using namespace vexsim;
namespace {
void require(bool okay,const char* why){if(!okay)throw std::runtime_error(why);}
bool west(StartQuadrant q){return q==StartQuadrant::Northwest||q==StartQuadrant::Southwest;}
bool north(StartQuadrant q){return q==StartQuadrant::Northwest||q==StartQuadrant::Northeast;}
}
int main(int argc,char** argv){
  try{
    if(argc!=3)throw std::runtime_error("expected example and 1516X profile paths");
    for(const auto& path:{std::filesystem::path(argv[1]),std::filesystem::path(argv[2])}){
      auto c=load_config(path,true);
      Simulation sim(c);
      const double half=c.field_side_m/2;
      for(auto q:{StartQuadrant::Northwest,StartQuadrant::Northeast,
                  StartQuadrant::Southwest,StartQuadrant::Southeast}){
        const std::array<StartWall,2> walls{west(q)?StartWall::West:StartWall::East,
                                            north(q)?StartWall::North:StartWall::South};
        for(auto wall:walls)for(double angle:{0.,35.,90.,157.})for(double fraction:{0.,.45,1.}){
          const auto pose=place_on_start_wall(c,q,wall,fraction,angle);
          const auto f=start_footprint(c,angle);
          require(pose.x_m+f.min_x>=-half-1e-6&&pose.x_m+f.max_x<=half+1e-6&&
                  pose.y_m+f.min_y>=-half-1e-6&&pose.y_m+f.max_y<=half+1e-6,
                  "wall start extends beyond the perimeter");
          require(west(q)?pose.x_m+f.max_x<=1e-6:pose.x_m+f.min_x>=-1e-6,
                  "wall start crosses the quadrant's vertical boundary");
          require(north(q)?pose.y_m+f.min_y>=-1e-6:pose.y_m+f.max_y<=1e-6,
                  "wall start crosses the quadrant's horizontal boundary");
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
      try{(void)place_on_start_wall(c,StartQuadrant::Southwest,StartWall::East,.5,0);}
      catch(const std::exception&){refused=true;}
      require(refused,"a wall outside the chosen quadrant was accepted");
      refused=false;
      try{(void)place_on_start_wall(c,StartQuadrant::Southwest,StartWall::South,1.1,0);}
      catch(const std::exception&){refused=true;}
      require(refused,"an out-of-range wall position was accepted");
      if(c.has_field&&c.field.game=="Override"){
        require(allowed_skills_quadrant(c,StartQuadrant::Southwest),"red Skills start was refused");
        require(!allowed_skills_quadrant(c,StartQuadrant::Northeast),"opposite Skills start was accepted");
        const auto clear=place_on_start_wall(c,StartQuadrant::Southwest,StartWall::South,.5,0);
        sim.place_robot(clear.x_m,clear.y_m,clear.heading_deg);
        require(sim.start_contact_violation().empty(),"default red wall start touches a field object");
        bool found_blocked=false;
        for(int step=0;step<=40;++step){
          const auto near_loader=place_on_start_wall(c,StartQuadrant::Southwest,
                                                     StartWall::West,step/40.,0);
          sim.place_robot(near_loader.x_m,near_loader.y_m,near_loader.heading_deg);
          if(!sim.start_contact_violation().empty()){found_blocked=true;break;}
        }
        require(found_blocked,"field contact audit missed every blocked wall start");
      }
    }
    std::cout<<"PASS: projected footprint touches each chosen wall, stays in its quadrant and places in physics\n";
    return 0;
  }catch(const std::exception& e){std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}
}
