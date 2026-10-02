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
        bool found_allowed=false;
        int protected_body=-1;
        WallStartPose protected_pose;
        for(double heading:{-90.,0.,45.,90.,180.})for(int step=0;step<=100&&!found_allowed;++step){
          const auto pose=place_on_start_wall(c,StartQuadrant::R1,
                                              StartWall::West,step/100.,heading);
          sim.place_robot(pose.x_m,pose.y_m,pose.heading_deg);
          if(sim.start_contact_grace_count()){
            require(sim.start_contact_violation().empty(),"a Pin, Cup or Toggle still blocks start selection");
            found_allowed=true;protected_pose=pose;
            const auto* model=sim.model();const auto* data=sim.data();
            const int chassis=mj_name2id(model,mjOBJ_BODY,"chassis");
            const auto is_robot=[&](int body){while(body>0){if(body==chassis)return true;body=model->body_parentid[body];}return false;};
            for(int contact=0;contact<data->ncon&&protected_body<0;++contact){
              const int b1=model->geom_bodyid[data->contact[contact].geom1];
              const int b2=model->geom_bodyid[data->contact[contact].geom2];
              const int other=is_robot(b1)&&!is_robot(b2)?b2:is_robot(b2)&&!is_robot(b1)?b1:-1;
              if(other<0)continue;
              const char* name=mj_id2name(model,mjOBJ_BODY,other);
              if(name&&(std::string(name).rfind("piece",0)==0||
                        (std::string(name).rfind("toggle_",0)==0&&std::string(name).find("_mount")==std::string::npos)))
                protected_body=other;
            }
          }
        }
        require(found_allowed&&protected_body>=0,"no wall pose exercised Pin, Cup or Toggle start leeway");
        const auto* before=sim.data()->xpos+3*protected_body;
        const std::array<double,3> initial_position{before[0],before[1],before[2]};
        const auto* initial_q=sim.data()->xquat+4*protected_body;
        const std::array<double,4> initial_quat{initial_q[0],initial_q[1],initial_q[2],initial_q[3]};
        for(int tick=0;tick<100;++tick)sim.step({});
        const auto* after=sim.data()->xpos+3*protected_body;
        const auto* after_q=sim.data()->xquat+4*protected_body;
        const double orientation=std::abs(initial_quat[0]*after_q[0]+initial_quat[1]*after_q[1]+
                                          initial_quat[2]*after_q[2]+initial_quat[3]*after_q[3]);
        std::cout<<"  Protected start contact "<<mj_id2name(sim.model(),mjOBJ_BODY,protected_body)
                 <<": horizontal drift "<<std::hypot(after[0]-initial_position[0],after[1]-initial_position[1])
                 <<" m, orientation dot "<<orientation<<", grace "<<sim.start_contact_grace_count()<<'\n';
        require(std::hypot(after[0]-initial_position[0],after[1]-initial_position[1])<.005&&orientation>std::cos(.5*pi/180),
                "starting contact knocked down or displaced a protected field object");
        const double yaw=protected_pose.heading_deg*pi/180;
        const double away_x=protected_pose.x_m-initial_position[0],away_y=protected_pose.y_m-initial_position[1];
        Command escape;escape.strafe=away_x*std::cos(yaw)+away_y*std::sin(yaw);
        escape.forward=-away_x*std::sin(yaw)+away_y*std::cos(yaw);
        const double scale=std::max({std::abs(escape.strafe),std::abs(escape.forward),1e-9});
        escape.strafe=.7*escape.strafe/scale;escape.forward=.7*escape.forward/scale;
        for(int tick=0;tick<500&&sim.start_contact_grace_count();++tick)sim.step(escape);
        require(!sim.start_contact_grace_count(),"normal contact physics did not resume after the robot cleared the start object");
        const auto& goal=c.field.structures.front();
        sim.place_robot(goal.position_m[0],goal.position_m[1],0);
        require(!sim.start_contact_violation().empty(),"a fixed Goal was incorrectly given start-contact leeway");
        c.field.skills_alliance="blue";
        require(allowed_skills_quadrant(c,StartQuadrant::B1)&&
          !allowed_skills_quadrant(c,StartQuadrant::R1),"blue Skills start must be beside the blue station");
      }
    }
    std::cout<<"PASS: projected footprint touches each chosen wall, stays in its quadrant and places in physics\n";
    return 0;
  }catch(const std::exception& e){std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}
}
