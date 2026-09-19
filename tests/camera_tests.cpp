#include "vexsim/chase_camera.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace vexsim;
void require(bool condition,const char* why){if(!condition)throw std::runtime_error(why);}
int main(int argc,char** argv){
  try{
    if(argc!=2)throw std::runtime_error("expected robot profile path");
    Simulation sim(load_config(argv[1]));
    struct Scene {mjvScene value{};Scene(const mjModel* m){mjv_defaultScene(&value);mjv_makeScene(m,&value,5000);}~Scene(){mjv_freeScene(&value);}} scene(sim.model());
    mjvOption options;mjv_defaultOption(&options);
    auto station=driver_station_camera(sim.config().field_side_m);
    mjv_updateScene(sim.model(),sim.render_data(),&options,nullptr,&station,mjCAT_ALL,&scene.value);
    const auto* station_eye=scene.value.camera[0].pos;
    require(std::abs(station_eye[0])<.05&&station_eye[1]<-sim.config().field_side_m/2-.4&&
      std::abs(station_eye[2]-1.35)<.001,"driver eye is centered outside the near perimeter");
    require(station.elevation>-30&&station.elevation<-15&&station.distance<3.5,"driver view has a low angle and nearby distance");
    CameraConfig settings;
    ChaseCamera chase(settings);State robot;robot.z_m=.11;chase.recenter(robot);
    auto frame=[&]{auto view=chase.view();mjv_updateScene(sim.model(),sim.render_data(),&options,nullptr,&view,mjCAT_ALL,&scene.value);};
    frame();const auto* eye=scene.value.camera[0].pos;const auto* forward=scene.value.camera[0].forward;
    require(eye[1]<robot.y_m && eye[2]>robot.z_m && forward[1]>.8,"default camera must be above and behind the robot, looking forward");
    require(chase.view().elevation>-30,"default camera must be a low third-person view");
    robot.heading_rad=pi/2;robot.x_m=.5;chase.recenter(robot);
    frame();
    require(eye[0]>robot.x_m && forward[0]<-.8,"camera follows rotated heading");
    robot.heading_rad=radians(179);chase.recenter(robot);const double yaw=chase.view().azimuth;
    robot.heading_rad=radians(-179);chase.update(robot,.1);
    require(std::abs(chase.view().azimuth-yaw)<2.1,"camera takes short path across yaw wrap");
    ChaseCamera sixty(settings),fast(settings);State start;sixty.recenter(start);fast.recenter(start);
    State target;target.x_m=1;target.y_m=2;target.heading_rad=.7;
    for(int i=0;i<60;++i)sixty.update(target,1.0/60);
    for(int i=0;i<144;++i)fast.update(target,1.0/144);
    require(std::abs(sixty.view().lookat[0]-fast.view().lookat[0])<1e-10 &&
      std::abs(sixty.view().azimuth-fast.view().azimuth)<1e-10,"camera smoothing independent of frame count for a fixed target");
    chase.orbit(200,20);chase.update(robot,1);chase.recenter(robot);
    require(std::abs(std::remainder(chase.view().azimuth-robot.heading_rad*180/pi-90,360))<1e-8,"recenter clears orbit yaw offset");
    chase.zoom(-100);require(chase.view().distance>.0,"existing view remains valid before update");
    chase.update(robot,.1);require(chase.view().distance>=.4,"zoom has near bound");
    std::cout<<"PASS: third-person framing, heading follow, yaw wrap, smoothing, orbit/recenter and zoom\n";
  }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
