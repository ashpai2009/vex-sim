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
    // The first field orbit stands on the robot's side of the field, so the robot is
    // in the near half of the frame and not under the top-left panels.
    {
      const double side=sim.config().field_side_m;
      for(const auto& [x,y]:{std::pair{-1.2,1.5},{1.4,-.3},{.3,-1.5},{-1.5,.2},{0.,0.}}){
        auto orbit=field_orbit_camera(side,x,y);
        mjv_updateScene(sim.model(),sim.render_data(),&options,nullptr,&orbit,mjCAT_ALL,&scene.value);
        const auto* eye=scene.value.camera[0].pos;
        require(std::max(std::abs(eye[0]),std::abs(eye[1]))>side/2,"orbit eye is outside the perimeter");
        if(std::hypot(x,y)>.25)require(eye[0]*x+eye[1]*y>0,"orbit eye stands on the robot's side of the field");
        else require(eye[1]<-side/2,"a robot near the middle keeps the south view");
        require(std::abs(std::remainder(orbit.azimuth,90.))<1e-9,"orbit stays square to the field");
        // With the imported-mechanism panel (410 points wide down the left) and the
        // footer (82 points), at 3:2, 16:9, 4:3 and the 760x560 minimum: every
        // perimeter corner lands in the window, right of the panel and above the
        // footer. Projected through MuJoCo's own camera, not the framing's model.
        for(const auto& [w,h]:{std::pair{1200,800},{1600,900},{1024,768},{760,560}}){
          OrbitLayout layout;layout.aspect=double(w)/h;layout.left=410./w;layout.bottom=82./h;
          layout.fovy_deg=sim.model()->vis.global.fovy;layout.wall_height_m=sim.config().wall_height_m;
          auto framed=field_orbit_camera(side,x,y,layout);
          mjv_updateScene(sim.model(),sim.render_data(),&options,nullptr,&framed,mjCAT_ALL,&scene.value);
          const auto& cam=scene.value.camera[0];
          const double f[3]{cam.forward[0],cam.forward[1],cam.forward[2]},up[3]{cam.up[0],cam.up[1],cam.up[2]};
          const double right[3]{f[1]*up[2]-f[2]*up[1],f[2]*up[0]-f[0]*up[2],f[0]*up[1]-f[1]*up[0]};
          const double fovy=layout.fovy_deg*pi/180;
          for(double cx:{-side/2,side/2})for(double cy:{-side/2,side/2})for(double cz:{0.,sim.config().wall_height_m}){
            const double d[3]{cx-cam.pos[0],cy-cam.pos[1],cz-cam.pos[2]};
            const double depth=d[0]*f[0]+d[1]*f[1]+d[2]*f[2];
            const double u_=(d[0]*right[0]+d[1]*right[1]+d[2]*right[2])/depth/std::tan(fovy/2)/layout.aspect;
            const double v_=(d[0]*up[0]+d[1]*up[1]+d[2]*up[2])/depth/std::tan(fovy/2);
            const double px=(u_+1)/2,py=(1-v_)/2;   // 0..1 from the top-left
            require(depth>0&&px>0&&px<1&&py>0&&py<1,"every field corner is inside the window");
            require(px>=layout.left,"no field corner is under the mechanism panel");
            require(py<=1-layout.bottom,"no field corner is under the footer");
          }
        }
      }
    }

    mjv_updateScene(sim.model(),sim.render_data(),&options,nullptr,&station,mjCAT_ALL,&scene.value);
    const auto* station_eye=scene.value.camera[0].pos;
    require(std::abs(station_eye[0])<.05&&station_eye[1]<-sim.config().field_side_m/2-.4&&
      std::abs(station_eye[2]-1.35)<.001,"driver eye is centered outside the near perimeter");
    require(station.elevation>-30&&station.elevation<-15&&station.distance<3.5,"driver view has a low angle and nearby distance");
    // The driver stands still and turns their head, so the eye must not move when
    // the aim follows the robot, and the aim must actually reach it.
    {
      const double side=sim.config().field_side_m;
      double eye_expected[3];driver_station_eye(side,eye_expected);
      DriverStationCamera following(side);
      State away;away.x_m=1.2;away.y_m=0.9;away.z_m=.11;
      for(int frame=0;frame<240;++frame)following.aim(away,1.0/60);
      auto aimed=following.view();
      mjv_updateScene(sim.model(),sim.render_data(),&options,nullptr,&aimed,mjCAT_ALL,&scene.value);
      const double aimed_eye[3]{scene.value.camera[0].pos[0],scene.value.camera[0].pos[1],scene.value.camera[0].pos[2]};
      // Compared against the centred aim rather than against the nominal eye,
      // because MuJoCo reconstructs the eye from azimuth/elevation/distance and
      // that round trip is not bit-exact. What matters is that following the robot
      // does not move it.
      DriverStationCamera centred(side);
      auto middle=centred.view();
      mjv_updateScene(sim.model(),sim.render_data(),&options,nullptr,&middle,mjCAT_ALL,&scene.value);
      const double centred_eye[3]{scene.value.camera[0].pos[0],scene.value.camera[0].pos[1],scene.value.camera[0].pos[2]};
      std::cout<<"  Driver eye "<<centred_eye[0]<<", "<<centred_eye[1]<<", "<<centred_eye[2]
               <<" aimed at the middle; "<<aimed_eye[0]<<", "<<aimed_eye[1]<<", "<<aimed_eye[2]
               <<" aimed at the robot at "<<following.target()[0]<<", "<<following.target()[1]
               <<"; nominal "<<eye_expected[0]<<", "<<eye_expected[1]<<", "<<eye_expected[2]<<"\n";
      for(int axis=0;axis<3;++axis)
        require(std::abs(aimed_eye[axis]-centred_eye[axis])<.05,"the driver's eye does not move when the aim follows the robot");
      require(std::abs(centred_eye[2]-eye_expected[2])<.02,"the driver's eye stays at standing height");
      require(centred_eye[1]<-side/2-.4,"the driver stands outside the near perimeter");
      require(std::abs(following.target()[0]-away.x_m)<.01&&std::abs(following.target()[1]-away.y_m)<.01,
              "the aim reaches the robot");
      // Frame-rate independence, the same property the chase camera has.
      DriverStationCamera sixty_hz(side),fast_hz(side);
      sixty_hz.aim(State{},0);fast_hz.aim(State{},0);
      for(int frame=0;frame<60;++frame)sixty_hz.aim(away,1.0/60);
      for(int frame=0;frame<144;++frame)fast_hz.aim(away,1.0/144);
      require(std::abs(sixty_hz.target()[0]-fast_hz.target()[0])<1e-10,"driver aim smoothing follows elapsed time, not frame count");
      // Recentring drops the follow, so the next aim snaps rather than easing.
      DriverStationCamera reset(side);
      for(int frame=0;frame<240;++frame)reset.aim(away,1.0/60);
      reset.recentre();
      require(std::abs(reset.target()[0])<1e-12&&std::abs(reset.target()[1])<1e-12,"recentring returns the aim to the field centre");
      reset.aim(away,1.0/60);
      require(std::abs(reset.target()[0]-away.x_m)<1e-12,"the first aim after recentring snaps to the robot");
    }
    CameraConfig settings;
    require(!settings.avoid_obstructions,"follow view must not zoom in at a wall by default");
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
    chase.reset_framing(robot);
    require(std::abs(chase.view().distance-settings.distance_m)<1e-12,
            "new practice session restores the profile camera distance");
    // Obstruction response: driven into the corner with the camera looking out
    // through the perimeter, the eye has to come in rather than sit outside the
    // field. Opting out has to restore the resting distance exactly.
    {
      const double side=sim.config().field_side_m/2;
      CameraConfig near_wall;near_wall.avoid_obstructions=true;State cornered;
      cornered.x_m=side-.15;cornered.y_m=side-.15;cornered.heading_rad=radians(45);
      ChaseCamera avoiding(near_wall);avoiding.recenter(cornered);
      avoiding.avoid_obstructions(sim.model(),sim.render_data());
      const double pulled=avoiding.view().distance;
      CameraConfig ignoring=near_wall;ignoring.avoid_obstructions=false;
      ChaseCamera through(ignoring);through.recenter(cornered);
      through.avoid_obstructions(sim.model(),sim.render_data());
      std::cout<<"  Cornered chase distance "<<pulled<<" m against a resting "
               <<near_wall.distance_m<<" m; opted out "<<through.view().distance<<" m\n";
      require(std::abs(through.view().distance-ignoring.distance_m)<1e-12,"opting out leaves the resting distance alone");
      require(pulled<=near_wall.distance_m+1e-12,"the obstruction response never pushes the eye further out");
      require(pulled>=near_wall.min_distance_m-1e-12,"the eye never goes closer than the floor");
      require(pulled<near_wall.distance_m,"a robot in the corner pulls the eye in off the perimeter");
      require(avoiding.obstructed(),"the camera reports that it was obstructed");
      // Out in the open there is nothing to hit, so nothing should change. The
      // middle of the field is not open on the Override preset: the centre Goal
      // stands there, and the chase target would sit inside it.
      State open;open.z_m=.11;open.x_m=.30;open.y_m=.30;
      ChaseCamera clear(near_wall);clear.recenter(open);
      clear.avoid_obstructions(sim.model(),sim.render_data());
      require(std::abs(clear.view().distance-near_wall.distance_m)<1e-12,"an unobstructed view keeps its resting distance");
      require(!clear.obstructed(),"an unobstructed view does not claim to be obstructed");
      // Pulling in is immediate; easing back out is smoothed, so the eye must
      // still be short of its resting distance one frame after the wall clears.
      ChaseCamera easing(near_wall);easing.recenter(cornered);
      easing.avoid_obstructions(sim.model(),sim.render_data(),1.0/60);
      const double tight=easing.view().distance;
      easing.recenter(open);easing.update(open,1.0/60);
      easing.avoid_obstructions(sim.model(),sim.render_data(),1.0/60);
      const double one_frame=easing.view().distance;
      std::cout<<"  Easing out: "<<tight<<" m obstructed, "<<one_frame<<" m one frame later\n";
      require(one_frame>tight,"the eye starts moving back out once the view clears");
      require(one_frame<near_wall.distance_m,"it does not snap back in a single frame");
      for(int frame=0;frame<120;++frame)easing.avoid_obstructions(sim.model(),sim.render_data(),1.0/60);
      require(std::abs(easing.view().distance-near_wall.distance_m)<1e-6,"it settles back at the resting distance");
    }
    std::cout<<"PASS: third-person framing, heading follow, yaw wrap, smoothing, orbit/recenter, zoom and obstruction response\n";
  }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
