#include "vexsim/simulation.hpp"
#include "vexsim/chase_camera.hpp"
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
struct App {
  vexsim::Simulation& sim;
  mjvCamera camera{};
  mjvOption options{};
  vexsim::ChaseCamera chase;
  bool paused{}, single_step{}, reset_requested{}, third_person{true}, collision_shapes{};
  double mouse_x{}, mouse_y{}, accumulator{}, lag_s{}, fps{};
  explicit App(vexsim::Simulation& simulation) : sim(simulation), chase(simulation.config().camera) {
    paused=sim.config().cad_preview;
    mjv_defaultCamera(&camera); mjv_defaultOption(&options); chase.recenter(sim.state());camera=chase.view();options.geomgroup[3]=0;
  }
  void orbit() { camera.type=mjCAMERA_FREE; camera.lookat[0]=camera.lookat[1]=0;camera.lookat[2]=0;
    camera.distance=sim.config().field_side_m*1.75;camera.azimuth=90;camera.elevation=-55;third_person=false; }
  void key(int key) {
    if(sim.config().cad_preview && (key==GLFW_KEY_P || key==GLFW_KEY_SPACE || key==GLFW_KEY_N || key==GLFW_KEY_B || key==GLFW_KEY_V))return;
    if(key==GLFW_KEY_P || key==GLFW_KEY_SPACE){paused=!paused;accumulator=0;}
    if(key==GLFW_KEY_N && paused)single_step=true;
    if(key==GLFW_KEY_R)reset_requested=true;
    if(key==GLFW_KEY_B)sim.set_brake(!sim.brake());
    if(key==GLFW_KEY_C)orbit();
    if(key==GLFW_KEY_O){orbit();camera.elevation=-90;camera.distance=sim.config().field_side_m*1.5;}
    if(key==GLFW_KEY_F){third_person=true;chase.recenter(sim.state());camera=chase.view();}
    if(key==GLFW_KEY_V){collision_shapes=!collision_shapes;options.geomgroup[3]=collision_shapes;}
  }
  vexsim::Command input(GLFWwindow* window) const {
    auto held=[&](size_t i){return glfwGetKey(window,sim.config().drive_keys[i])==GLFW_PRESS ? 1.0 : 0.0;};
    const double scale=sim.config().input_scale;
    return {(held(0)-held(1))*scale,(held(2)-held(3))*scale,(held(4)-held(5))*scale};
  }
};
App& app(GLFWwindow* w){return *static_cast<App*>(glfwGetWindowUserPointer(w));}
void key_callback(GLFWwindow* w,int key,int,int action,int){
  if(action!=GLFW_PRESS)return;
  if(key==GLFW_KEY_ESCAPE)glfwSetWindowShouldClose(w,1);else app(w).key(key);
}
void cursor_callback(GLFWwindow* w,double x,double y){
  auto& a=app(w);int width,height;glfwGetWindowSize(w,&width,&height);
  const double dx=x-a.mouse_x,dy=y-a.mouse_y;a.mouse_x=x;a.mouse_y=y;
  if(height<=0 || width<=0)return;
  const bool left=glfwGetMouseButton(w,GLFW_MOUSE_BUTTON_LEFT)==GLFW_PRESS;
  const bool right=glfwGetMouseButton(w,GLFW_MOUSE_BUTTON_RIGHT)==GLFW_PRESS;
  const bool middle=glfwGetMouseButton(w,GLFW_MOUSE_BUTTON_MIDDLE)==GLFW_PRESS;
  if(!left&&!right&&!middle)return;
  const int action=right?mjMOUSE_MOVE_V:middle?mjMOUSE_ZOOM:mjMOUSE_ROTATE_V;
  // Camera rotation/panning in explicit world units.
  if(action==mjMOUSE_ROTATE_V){if(a.third_person)a.chase.orbit(dx,dy);else {a.camera.azimuth-=dx*.3;a.camera.elevation=std::clamp(a.camera.elevation-dy*.3,-89.9,-5.0);}}
  else if(action==mjMOUSE_ZOOM){if(a.third_person)a.chase.zoom(dy*.01);else a.camera.distance=std::clamp(a.camera.distance*std::exp(dy*.01),.5,20.0);}
  else {a.third_person=false;a.camera.lookat[0]-=dx/height*a.camera.distance;a.camera.lookat[1]+=dy/height*a.camera.distance;}
}
void scroll_callback(GLFWwindow* w,double,double y){auto& a=app(w);if(a.third_person)a.chase.zoom(-y*.1);else a.camera.distance=std::clamp(a.camera.distance*std::exp(-y*.1),.5,20.0);}
// A framebuffer artifact for the app's own smoke run; no desktop capture.
void save_frame(const mjrContext& context,int width,int height,const char* path){
  std::vector<unsigned char> rgb(static_cast<size_t>(width)*height*3);
  mjr_readPixels(rgb.data(),nullptr,{0,0,width,height},&context);
  std::ofstream out(path,std::ios::binary);out<<"P6\n"<<width<<' '<<height<<"\n255\n";
  for(int y=height-1;y>=0;--y)out.write(reinterpret_cast<const char*>(rgb.data()+static_cast<size_t>(y)*width*3),width*3);
  if(!out)throw std::runtime_error("Framebuffer capture failed");
}
struct Resources {
  GLFWwindow* window{};mjvScene scene{};mjrContext context{};
  Resources(){mjv_defaultScene(&scene);mjr_defaultContext(&context);}
  ~Resources(){mjr_freeContext(&context);mjv_freeScene(&scene);if(window)glfwDestroyWindow(window);glfwTerminate();}
};
}
int main(int argc,char** argv){
  try {
    if(argc<2 || argc>3)throw std::runtime_error("Usage: vex-sim PROFILE [--smoke]");
    const bool smoke=argc==3 && std::string(argv[2])=="--smoke";
    if(argc==3&&!smoke)throw std::runtime_error("Unknown option");
    vexsim::Simulation sim(vexsim::load_config(argv[1]));App a(sim);Resources r;
    glfwSetErrorCallback([](int code,const char* message){std::cerr<<"GLFW "<<code<<": "<<message<<'\n';});
    if(!glfwInit())throw std::runtime_error("GLFW initialization failed; run from a macOS desktop session");
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR,2);glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR,1);
    glfwWindowHint(GLFW_SAMPLES,4);
    const auto title="VEX V5 Simulator — "+sim.config().name;
    r.window=glfwCreateWindow(1200,800,title.c_str(),nullptr,nullptr);
    if(!r.window)throw std::runtime_error("Could not create OpenGL window");
    glfwMakeContextCurrent(r.window);glfwSwapInterval(1);glfwSetWindowUserPointer(r.window,&a);
    glfwSetKeyCallback(r.window,key_callback);glfwSetCursorPosCallback(r.window,cursor_callback);glfwSetScrollCallback(r.window,scroll_callback);
    mjv_makeScene(sim.model(),&r.scene,5000);mjr_makeContext(sim.model(),&r.context,mjFONTSCALE_150);
    std::cout<<"INFO: MuJoCo "<<mj_versionString()<<" | "<<sim.config().name<<'\n';
    if(sim.config().cad_preview)std::cout<<"Static CAD preview; physics disabled. Left drag orbit, scroll zoom, F recenter, C field orbit, O overhead, Esc quit\n";
    else std::cout<<"Drive keys from profile; P/Space pause, N step, R reset, B coast/brake, O overhead, C orbit, F third-person/recenter, V support shapes, Esc quit\n";
    double previous=glfwGetTime(),fps_start=previous;const double smoke_start=previous;int frames=0;bool smoke_checked=false;
    while(!glfwWindowShouldClose(r.window)){
      const double now=glfwGetTime(),elapsed=now-previous;previous=now;glfwPollEvents();
      if(a.reset_requested){sim.reset();a.reset_requested=false;a.accumulator=0;a.lag_s=0;a.chase.recenter(sim.state());}
      vexsim::Command command=a.input(r.window);
      if(smoke)command=sim.state().time_s>.25?vexsim::Command{.4,.15,.05}:vexsim::Command{};
      if(!a.paused)a.accumulator+=elapsed;
      if(a.single_step){sim.step(command);a.single_step=false;}
      int catchup=0;
      while(!a.paused&&a.accumulator>=sim.config().timestep_s&&catchup<100){sim.step(command);a.accumulator-=sim.config().timestep_s;++catchup;}
      a.lag_s=a.accumulator;
      const auto s=sim.state();
      if(a.third_person){a.chase.update(s,elapsed);a.camera=a.chase.view();}
      int width,height;glfwGetFramebufferSize(r.window,&width,&height);
      if(width>0&&height>0){
        mjv_updateScene(sim.model(),sim.render_data(),&a.options,nullptr,&a.camera,mjCAT_ALL,&r.scene);
        mjrRect viewport{0,0,width,height};mjr_render(viewport,&r.scene,&r.context);
        char telemetry[1024],motors[1024],footer[512];
        std::snprintf(telemetry,sizeof(telemetry),"GROUND TRUTH\nX       % .3f m\nY       % .3f m\nHeading % .1f deg\nSpeed    %.3f m/s\nYaw rate % .1f deg/s\nTime     %.3f s\n%s | %s\nPROVISIONAL PROFILE",s.x_m,s.y_m,s.heading_rad*180/vexsim::pi,
          std::hypot(s.vx_m_s,s.vy_m_s),s.yaw_rate_rad_s*180/vexsim::pi,s.time_s,a.paused?"PAUSED":"RUNNING",sim.brake()?"BRAKE":"COAST");
        if(sim.config().cad_preview)std::snprintf(telemetry,sizeof(telemetry),"%s\nCAD VISUAL PREVIEW\nPhysics disabled\nMass / joints / drivetrain unmapped",sim.config().name.c_str());
        mjr_overlay(mjFONT_NORMAL,mjGRID_TOPRIGHT,viewport,telemetry,nullptr,&r.context);
        std::snprintf(motors,sizeof(motors),"WHEELS   RPM      V     N\nFL %7.1f %6.2f %5.1f\nFR %7.1f %6.2f %5.1f\nRL %7.1f %6.2f %5.1f\nRR %7.1f %6.2f %5.1f",s.wheels[0].speed_rad_s*60/(2*vexsim::pi),s.wheels[0].voltage_v,s.wheels[0].load_n,
          s.wheels[1].speed_rad_s*60/(2*vexsim::pi),s.wheels[1].voltage_v,s.wheels[1].load_n,s.wheels[2].speed_rad_s*60/(2*vexsim::pi),s.wheels[2].voltage_v,s.wheels[2].load_n,
          s.wheels[3].speed_rad_s*60/(2*vexsim::pi),s.wheels[3].voltage_v,s.wheels[3].load_n);
        if(!sim.config().cad_preview)mjr_overlay(mjFONT_NORMAL,mjGRID_TOPLEFT,viewport,motors,nullptr,&r.context);
        std::snprintf(footer,sizeof(footer),"Drive: %c/%c forward  %c/%c strafe  %c/%c turn\nP pause | N step | R reset | B brake | O overhead | C orbit | F third person | V supports\nCamera %s | Physics %.0f Hz | control %.0f Hz | FPS %.0f | backlog %.3f s",sim.config().drive_keys[0],sim.config().drive_keys[1],sim.config().drive_keys[2],sim.config().drive_keys[3],sim.config().drive_keys[4],sim.config().drive_keys[5],a.third_person?"THIRD PERSON":"FREE",1/sim.config().timestep_s,1/sim.config().control_period_s,a.fps,a.lag_s);
        if(sim.config().cad_preview)std::snprintf(footer,sizeof(footer),"Left drag: orbit robot | Scroll: zoom | F: third person / recenter | C: field orbit | Esc: quit\nCamera %s | FPS %.0f | Static CAD assembly",a.third_person?"THIRD PERSON":"FREE",a.fps);
        mjr_overlay(mjFONT_NORMAL,mjGRID_BOTTOMLEFT,viewport,footer,nullptr,&r.context);
        if(smoke&&sim.config().cad_preview&&now-smoke_start>=2){
          save_frame(r.context,width,height,"/private/tmp/vex-sim-smoke.ppm");
          a.key(GLFW_KEY_P);a.key(GLFW_KEY_N);
          if(!a.paused||a.single_step||sim.ticks()!=0)throw std::runtime_error("CAD preview must remain static");
          smoke_checked=true;glfwSetWindowShouldClose(r.window,1);
        }
        if(smoke&&!sim.config().cad_preview&&s.time_s>=2){
          save_frame(r.context,width,height,"/private/tmp/vex-sim-smoke.ppm");
          const double time=s.time_s;a.key(GLFW_KEY_P);a.key(GLFW_KEY_N);
          if(!a.paused||!a.single_step)throw std::runtime_error("pause/step smoke failure");
          sim.step({});a.single_step=false;
          if(std::abs(sim.state().time_s-time-sim.config().timestep_s)>1e-9)throw std::runtime_error("step clock failure");
          a.key(GLFW_KEY_R);sim.reset();a.reset_requested=false;
          if(sim.ticks()!=0)throw std::runtime_error("reset smoke failure");
          smoke_checked=true;glfwSetWindowShouldClose(r.window,1);
        }
        glfwSwapBuffers(r.window);
      }
      ++frames;if(now-fps_start>=.5){a.fps=frames/(now-fps_start);frames=0;fps_start=now;}
      if(width==0||height==0)glfwWaitEventsTimeout(.01);
    }
    if(smoke&&!smoke_checked)throw std::runtime_error("Smoke window closed before completion");
    if(smoke)std::cout<<(sim.config().cad_preview?"PASS: CAD preview render; physics controls disabled":"PASS: window/render, force-driven motion, pause/single-step/reset")<<"; framebuffer /private/tmp/vex-sim-smoke.ppm\n";
  }catch(const std::exception& e){std::cerr<<"ERROR: "<<e.what()<<'\n';return 1;}
}
