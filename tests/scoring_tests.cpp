#include "vexsim/simulation.hpp"
#include <json.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>
using namespace vexsim;
static void require(bool b,const char* why){if(!b)throw std::runtime_error(why);}
int main(int argc,char**argv){try{
  require(argc==2,"expected actual robot profile");
  const auto source=std::filesystem::path(argv[1]);
  struct Temp{std::filesystem::path path;~Temp(){std::error_code e;std::filesystem::remove(path,e);}}
    temp{std::filesystem::temp_directory_path()/("vex-score-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count())+".json")};
  nlohmann::json j;{std::ifstream f(source);f>>j;}
  j["visual_meshes"]=nlohmann::json::array();j["model_cache"]=false;j.erase("field_file");
  {std::ofstream f(temp.path);f<<j;}
  auto base=load_config(temp.path);base.has_field=true;base.field=load_field(source.parent_path()/"field.json");
  base.field.pieces.clear();base.field.structures.clear();base.field.toggles.clear();base.field.zones.clear();
  base.start_x_m=0;base.start_y_m=-.65;base.start_heading_deg=0;
  int failures=0;
  for(double goal_height:{.0825,.1465,.2227})for(int payload:{0,1,2})
    for(double target_offset:(goal_height==.0825&&payload==0?std::vector<double>{0.,.015,.025,.035,.04}:
      goal_height==.0825?std::vector<double>{0.,.025}:std::vector<double>{0.}))try{
    auto c=base;Structure goal;goal.name="goal";goal.shape="override_goal";goal.size_m={.1425,.1425,goal_height};c.field.structures.push_back(goal);
    double mouth_y=0;int rollers=0;
    for(const auto&r:c.rollers)if(r.parent=="claw"&&r.command=="gripper"){mouth_y+=r.position_m[1];++rollers;}
    mouth_y/=rollers;
    const double seat=c.claw.aperture_frame.position_m[2]-.1645/2-.005;
    const double x=c.start_x_m+c.claw.grip_position_m[0];
    const double y=c.start_y_m+c.lift.position_m[1]+c.claw.position_m[1]+c.claw.reach_extension_m+seat;
    const double z=c.wheel_radius_m+c.lift.position_m[2]+c.claw.position_m[2]-mouth_y;
    PieceInstance first;first.type=payload==0?"pin":"cup";first.position_m={x,y,z-(payload==0?.04015:.0401)};first.roll_deg=90;
    c.field.pieces.push_back(first);
    if(payload==2){auto pin=first;pin.type="pin";pin.position_m={x,y-.09,z-.04015};c.field.pieces.push_back(pin);}
    Simulation sim(c);sim.set_brake(true);Command in;in.intake=1;
    for(int i=0;i<100;++i)sim.step(in);
    require(sim.state().mechanisms.held==c.field.pieces.size(),"entire requested payload captured");
    // The physical wrist now rests 37 mm lower; raise the carriage by the
    // same amount for the established lip-clearance approach at each Goal.
    const double lowered_rest_offset=.037;
    const double lift_height=(goal_height==.0825&&payload==0)?0.:
      (payload==0?std::max(0.,goal_height-.12):std::max(.02,goal_height+.03))+lowered_rest_offset;
    for(int i=0;i<1000;++i){in.lift=sim.state().mechanisms.lift_height_m<lift_height?1:0;sim.step(in);}
    in.lift=0;in.wrist_pose=WristPose::Parallel;
    for(int i=0;i<800;++i)sim.step(in);
    const int claw_body=mj_name2id(sim.model(),mjOBJ_BODY,"claw");
    const auto* wrist_axis=sim.data()->xmat+9*claw_body;
    for(size_t piece=0;piece<c.field.pieces.size();++piece){
      const int carried=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(piece)).c_str());
      const auto* axis=sim.data()->xmat+9*carried;
      const double aligned=std::abs(axis[2]*wrist_axis[2]+axis[5]*wrist_axis[5]+axis[8]*wrist_axis[8]);
      require(aligned>.995,"held Pin and Cup settle straight along the claw axis before scoring");
    }
    const int bottom=mj_name2id(sim.model(),mjOBJ_BODY,payload==2?"piece1":"piece0");
    for(int i=0;i<3500;++i){
      const auto* at=sim.data()->xpos+3*bottom;
      in.forward=std::clamp(-at[1]*2.,-.25,.25);in.strafe=std::clamp((target_offset-at[0])*2.,-.1,.1);sim.step(in);
    }
    in.forward=in.strafe=0;for(int i=0;i<300;++i)sim.step(in);
    const auto* at=sim.data()->xpos+3*bottom;
    {const auto& f=sim.state().field;
     std::cout<<"Goal "<<goal_height<<" payload "<<payload<<" release xy="<<at[0]<<","<<at[1]<<" z="<<at[2]
       <<" offset="<<f.nearest_goal_offset_m<<" clearance="<<f.nearest_goal_clearance_m
       <<" occupied="<<f.nearest_goal_occupied<<" blocked="<<f.goal_release_blocked
       <<" aligned="<<f.goal_aligned<<" claw="<<sim.state().mechanisms.claw_angle_deg<<"\n";}
    require(sim.state().mechanisms.held==c.field.pieces.size(),"payload remains carried through Goal approach");
    require(std::abs(at[0]-target_offset)<.008&&std::abs(at[1])<.008,"drivetrain can place payload at the intended Goal offset");
    if(target_offset>.038){
      require(!sim.state().field.goal_aligned,
        "driver cue refuses a Pin offset that can perch on the Goal rim rather than enter the socket");
      continue;
    }
    require(sim.state().field.goal_aligned&&sim.state().field.nearest_goal_offset_m<target_offset+.008&&
      sim.state().field.nearest_goal_clearance_m>=.003,
      "driver snapshot reports a centered held payload as ready to score");
    const int goal_body=mj_name2id(sim.model(),mjOBJ_BODY,"goal");double support=0;
    in.intake=-1;for(int i=0;i<1500;++i){sim.step(in);
      for(int k=0;k<sim.data()->ncon;++k){const auto&ct=sim.data()->contact[k];
        const int b1=sim.model()->geom_bodyid[ct.geom[0]],b2=sim.model()->geom_bodyid[ct.geom[1]];
        if(b1==goal_body||b2==goal_body){const int other=b1==goal_body?b2:b1;const char*name=mj_id2name(sim.model(),mjOBJ_BODY,other);
          if(name&&std::string(name).starts_with("piece")){mjtNum force[6];mj_contactForce(sim.model(),sim.data(),k,force);support=std::max(support,double(force[0]));}}}
    }
    require(sim.state().mechanisms.held==0,"B releases the entire payload");
    require(!sim.state().field.goal_aligned&&sim.state().field.nearest_goal_offset_m<0,
      "Goal alignment cue clears after release");
    for(size_t piece=0;piece<c.field.pieces.size();++piece){
      const int body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(piece)).c_str());const auto* p=sim.data()->xpos+3*body;
      std::cout<<"  settled piece "<<piece<<" xy="<<p[0]<<","<<p[1]<<" z="<<p[2]<<"\n";
      require(std::hypot(p[0],p[1])<.025,"released payload stays centered on Goal");
      require(p[2]>goal_height+.003,"released payload is supported by Goal instead of floor");
      if(payload==0)require(p[2]<goal_height+.025,"single Pin tip seats in the socket instead of balancing on its rim");
      require(std::abs(sim.data()->xmat[9*body+8])>.95,"released payload settles upright");
    }
    require(support>.02,"real Goal contacts support the released payload");
    require(sim.data()->warning[mjWARN_BADQACC].number==0,"Goal placement has no solver divergence");
    sim.reset();require(sim.state().mechanisms.held==0&&sim.ticks()==0,"reset clears nested grip");
    std::cout<<"PASS motor-driven Goal placement\n";
  }catch(const std::exception&e){++failures;std::cerr<<"FAIL Goal "<<goal_height<<" payload "<<payload<<" offset "<<target_offset<<": "<<e.what()<<"\n";}
  try {
    // Exercise the entire floor-Pin path rather than placing a pre-seated
    // payload at the claw. The physical release must settle on the Goal.
    auto c=base;Structure goal;goal.name="goal";goal.shape="override_goal";goal.size_m={.1425,.1425,.0825};
    c.field.structures.push_back(goal);
    PieceInstance pin;pin.type="pin";pin.position_m={c.start_x_m,c.start_y_m+.29*c.claw.floor_intake_direction,0};pin.roll_deg=90;
    c.field.pieces.push_back(pin);
    Simulation sim(c);sim.set_brake(true);Command in;in.intake=1;in.wrist_pose=WristPose::Perpendicular;
    bool grabbed=false;
    for(int i=0;i<1500;++i){sim.step(in);if(sim.held_pin()==0){grabbed=true;break;}}
    require(grabbed,"floor Pin enters the claw end-first through its intake path");
    for(int i=0;i<1000;++i){in.lift=sim.state().mechanisms.lift_height_m<.12?1:0;sim.step(in);}
    require(sim.held_pin()==0,"floor Pin stays held while lift clears the chassis");
    in.lift=0;in.wrist_pose=WristPose::Parallel;
    for(int i=0;i<800;++i)sim.step(in);
    const int body=mj_name2id(sim.model(),mjOBJ_BODY,"piece0");
    for(int i=0;i<3500;++i){const auto* at=sim.data()->xpos+3*body;
      in.forward=std::clamp(-at[1]*2.,-.25,.25);in.strafe=std::clamp(-at[0]*2.,-.1,.1);sim.step(in);}
    in.forward=in.strafe=0;for(int i=0;i<300;++i)sim.step(in);
    std::cout<<"Floor Pin release cue: offset="<<sim.state().field.nearest_goal_offset_m
      <<" clearance="<<sim.state().field.nearest_goal_clearance_m
      <<" ready="<<sim.state().field.goal_aligned<<'\n';
    require(sim.held_pin()==0&&sim.state().field.goal_aligned&&sim.state().field.nearest_goal_offset_m<.025,
      "floor-fed Pin reaches a scoring-ready Goal position");
    in.intake=-1;for(int i=0;i<1500;++i)sim.step(in);
    in.intake=0;for(int i=0;i<1500;++i)sim.step(in);
    const auto* settled=sim.data()->xpos+3*body;
    const int dof=sim.model()->jnt_dofadr[sim.model()->body_jntadr[body]];
    require(sim.held_pin()<0&&std::hypot(settled[0],settled[1])<.025&&
      settled[2]>.0855&&settled[2]<.13&&std::abs(sim.data()->qvel[dof+2])<.05,
      "floor-fed Pin settles supported in the low Goal");
    std::cout<<"PASS floor Pin pickup to physical Goal placement at z="<<settled[2]<<"\n";
  }catch(const std::exception&e){++failures;std::cerr<<"FAIL floor Pin pickup to Goal: "<<e.what()<<"\n";}
  try {
    // An exterior floor Cup reaches the same Goal axis, but its wide rim is
    // above the horizontal claw plate. B cannot make it fall through the
    // smaller opening; the HUD must not call this pose READY.
    auto c=base;Structure goal;goal.name="goal";goal.shape="override_goal";goal.size_m={.1425,.1425,.0825};
    c.field.structures.push_back(goal);
    PieceInstance cup;cup.type="cup";cup.roll_deg=90;
    const double seat=c.claw.aperture_frame.position_m[2]+.1645/2+.005;
    cup.position_m={c.start_x_m,c.start_y_m+c.lift.position_m[1]+c.claw.position_m[1]+c.claw.reach_extension_m+seat,0};
    c.field.pieces.push_back(cup);
    Simulation sim(c);sim.set_brake(true);Command in;in.intake=1;in.wrist_pose=WristPose::Perpendicular;
    bool grabbed=false;for(int i=0;i<1500;++i){sim.step(in);if(sim.held_cup()==0){grabbed=true;break;}}
    require(grabbed,"outer-face floor Cup is captured");
    for(int i=0;i<1000;++i){in.lift=sim.state().mechanisms.lift_height_m<.12?1:0;sim.step(in);}
    in.lift=0;in.wrist_pose=WristPose::Parallel;for(int i=0;i<800;++i)sim.step(in);
    const int body=mj_name2id(sim.model(),mjOBJ_BODY,"piece0");
    for(int i=0;i<3500;++i){const auto* at=sim.data()->xpos+3*body;
      in.forward=std::clamp(-at[1]*2.,-.25,.25);in.strafe=std::clamp(-at[0]*2.,-.1,.1);sim.step(in);}
    in.forward=in.strafe=0;for(int i=0;i<300;++i)sim.step(in);
    const auto& field=sim.state().field;
    require(sim.held_cup()==0&&field.nearest_goal_offset_m<.025&&field.nearest_goal_clearance_m>.003,
      "outer-face Cup reaches the same centered and raised Goal pose");
    require(field.goal_release_blocked&&!field.goal_aligned,
      "outer-face Cup blocked by claw plate cannot report READY");
    std::cout<<"PASS outer-face Cup scoring warning\n";
  }catch(const std::exception&e){++failures;std::cerr<<"FAIL outer-face Cup warning: "<<e.what()<<"\n";}
  return failures?1:0;
}catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 1;}}
