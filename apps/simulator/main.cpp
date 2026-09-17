#include "vexsim/simulation.hpp"
#include "vexsim/chase_camera.hpp"
#include "vexsim/driver.hpp"
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <chrono>
#include <future>
#include <memory>
#include <iostream>
#include <stdexcept>
#include <string>
#include <array>
#include <vector>

namespace {
int gamepad_axis(const std::string& name){
  if(name=="left_x")return GLFW_GAMEPAD_AXIS_LEFT_X;
  if(name=="left_y")return GLFW_GAMEPAD_AXIS_LEFT_Y;
  if(name=="right_x")return GLFW_GAMEPAD_AXIS_RIGHT_X;
  if(name=="right_y")return GLFW_GAMEPAD_AXIS_RIGHT_Y;
  if(name=="trigger_l")return GLFW_GAMEPAD_AXIS_LEFT_TRIGGER;
  if(name=="trigger_r")return GLFW_GAMEPAD_AXIS_RIGHT_TRIGGER;
  return -1;
}
int gamepad_button(const std::string& name){
  if(name=="a")return GLFW_GAMEPAD_BUTTON_A;
  if(name=="b")return GLFW_GAMEPAD_BUTTON_B;
  if(name=="x")return GLFW_GAMEPAD_BUTTON_X;
  if(name=="y")return GLFW_GAMEPAD_BUTTON_Y;
  if(name=="l1")return GLFW_GAMEPAD_BUTTON_LEFT_BUMPER;
  if(name=="r1")return GLFW_GAMEPAD_BUTTON_RIGHT_BUMPER;
  if(name=="l2")return GLFW_GAMEPAD_BUTTON_LEFT_THUMB;
  if(name=="r2")return GLFW_GAMEPAD_BUTTON_RIGHT_THUMB;
  if(name=="start")return GLFW_GAMEPAD_BUTTON_START;
  if(name=="back")return GLFW_GAMEPAD_BUTTON_BACK;
  if(name=="up")return GLFW_GAMEPAD_BUTTON_DPAD_UP;
  if(name=="down")return GLFW_GAMEPAD_BUTTON_DPAD_DOWN;
  if(name=="left")return GLFW_GAMEPAD_BUTTON_DPAD_LEFT;
  if(name=="right")return GLFW_GAMEPAD_BUTTON_DPAD_RIGHT;
  return -1;
}
struct App {
  vexsim::Simulation& sim;
  mjvCamera camera{};
  mjvOption options{};
  vexsim::ChaseCamera chase;
  enum class View { Follow, Overhead, Orbit };
  View view{View::Follow};
  bool effects{}; // F3 restores expensive shadows/reflections without changing CAD or physics.
  bool keyboard_only{}, load_cups{}, flipped_load{};
  bool paused{}, single_step{}, reset_requested{}, third_person{true}, collision_shapes{};
  // Driver skills: the clock starts on the first driver input and stops the robot at zero.
  bool skills{}, skills_running{}, skills_done{};
  double skills_remaining_s{}, best_score{};
  double mouse_x{}, mouse_y{}, accumulator{}, lag_s{}, fps{};
  vexsim::DriverInput driver;
  explicit App(vexsim::Simulation& simulation)
    : sim(simulation), chase(simulation.config().camera), driver(simulation.config()) {
    paused=sim.config().cad_preview;keyboard_only=sim.config().controls.device=="keyboard";
    mjv_defaultCamera(&camera); mjv_defaultOption(&options); chase.recenter(sim.state());camera=chase.view();options.geomgroup[3]=0;
  }
  void orbit() { camera.type=mjCAMERA_FREE; camera.lookat[0]=camera.lookat[1]=0;camera.lookat[2]=0;
    camera.distance=sim.config().field_side_m*1.75;camera.azimuth=90;camera.elevation=-55;third_person=false;view=View::Orbit; }
  void key(int key) {
    if(key>=GLFW_KEY_1&&key<=GLFW_KEY_4){
      const int loader=key-GLFW_KEY_1;
      sim.introduce_match_load(loader,load_cups,flipped_load);return;
    }
    if(key>=GLFW_KEY_5&&key<=GLFW_KEY_8){sim.toggle_loader(key-GLFW_KEY_5);return;}
    if(key==GLFW_KEY_M){load_cups=!load_cups;return;}
    if(key==GLFW_KEY_COMMA){flipped_load=!flipped_load;return;}
    if(key==GLFW_KEY_F3){effects=!effects;return;}
    if(key==GLFW_KEY_F2){keyboard_only=!keyboard_only;pad=-1;previous_pad={};return;}
    if(sim.config().cad_preview && (key==GLFW_KEY_P || key==GLFW_KEY_SPACE || key==GLFW_KEY_N || key==GLFW_KEY_B || key==GLFW_KEY_V))return;
    if(key==GLFW_KEY_P || key==GLFW_KEY_SPACE){paused=!paused;accumulator=0;}
    if(key==GLFW_KEY_N && paused)single_step=true;
    if(key==GLFW_KEY_R){reset_requested=true;skills_running=false;skills_done=false;
      skills_remaining_s=sim.config().has_field?sim.config().field.skills_duration_s:60;}
    if(key==GLFW_KEY_B)sim.set_brake(!sim.brake());
    if(key==GLFW_KEY_C)orbit();
    if(key==GLFW_KEY_O){
      if(view==View::Follow){orbit();view=View::Overhead;camera.elevation=-90;camera.distance=sim.config().field_side_m*1.5;}
      else if(view==View::Overhead)orbit();
      else this->key(GLFW_KEY_F);
    }
    if(key==GLFW_KEY_F){view=View::Follow;third_person=true;chase.recenter(sim.state());camera=chase.view();}
    if(key==GLFW_KEY_V){collision_shapes=!collision_shapes;options.geomgroup[3]=collision_shapes;}
  }
  int pad{-1};                       // Active gamepad slot, or -1 for keyboard.
  GLFWgamepadstate previous_pad{};
  bool find_pad(){
    if(keyboard_only){pad=-1;return false;}
    for(int id=GLFW_JOYSTICK_1;id<=GLFW_JOYSTICK_LAST;++id)
      if(glfwJoystickIsGamepad(id)){pad=id;return true;}
    pad=-1;return false;
  }
  // Keyboard keys are full-travel axes, then shaped by the same driver model as
  // a stick so keyboard and gamepad practice behave the same way.
  std::array<double,3> keyboard_axes(GLFWwindow* window) const {
    auto held=[&](size_t i){return glfwGetKey(window,sim.config().drive_keys[i])==GLFW_PRESS ? 1.0 : 0.0;};
    return {held(0)-held(1),held(2)-held(3),held(4)-held(5)};
  }
  std::array<double,3> keyboard_mechanisms(GLFWwindow* window) const {
    auto held=[&](size_t i){return glfwGetKey(window,sim.config().mechanism_keys[i])==GLFW_PRESS ? 1.0 : 0.0;};
    return {held(0)-held(1),held(2)-held(3),held(4)-held(5)};
  }
  vexsim::Command input(GLFWwindow* window,double dt){
    if(pad>=0&&!glfwJoystickIsGamepad(pad))pad=-1;
    if(pad<0&&!keyboard_only)find_pad();
    std::array<double,3> axes=keyboard_axes(window);
    std::array<double,3> mechanisms=keyboard_mechanisms(window);
    if(pad>=0){
      GLFWgamepadstate state{};
      if(glfwGetGamepadState(pad,&state)){
        const auto& controls=sim.config().controls;
        auto read=[&](const vexsim::AxisBinding& binding){
          const int index=gamepad_axis(binding.axis);
          if(index<0)return 0.0;
          return std::clamp(state.axes[index]*(binding.invert?-1.0:1.0),-1.0,1.0);
        };
        auto pressed=[&](const std::string& name){
          const int index=gamepad_button(name);
          return index>=0&&state.buttons[index]==GLFW_PRESS&&previous_pad.buttons[index]!=GLFW_PRESS;
        };
        if(pressed(controls.brake))key(GLFW_KEY_B);
        if(pressed(controls.reset))key(GLFW_KEY_R);
        if(pressed(controls.pause))key(GLFW_KEY_P);
        if(pressed(controls.recenter))key(GLFW_KEY_F);
        previous_pad=state;
        axes=vexsim::select_driver_axes(axes,{read(controls.forward),read(controls.strafe),read(controls.turn)});
        auto down=[&](const std::string& name){
          const int index=gamepad_button(name);
          return index>=0&&state.buttons[index]==GLFW_PRESS ? 1.0 : 0.0;
        };
        mechanisms=vexsim::select_driver_axes(mechanisms,{down(controls.lift_up)-down(controls.lift_down),
                    down(controls.claw_up)-down(controls.claw_down),
                    down(controls.intake)-down(controls.eject)});
      } else pad=-1;
    }
    auto command=driver.shape(axes[0],axes[1],axes[2],sim.state(),dt);
    command.toggle_roller=(glfwGetKey(window,GLFW_KEY_T)==GLFW_PRESS?1.:0.)-(glfwGetKey(window,GLFW_KEY_Y)==GLFW_PRESS?1.:0.);
    command.lift=mechanisms[0];command.claw=mechanisms[1];command.intake=mechanisms[2];
    return command;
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
  else {a.view=App::View::Orbit;a.third_person=false;a.camera.lookat[0]-=dx/height*a.camera.distance;a.camera.lookat[1]+=dy/height*a.camera.distance;}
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
  ~Resources(){mjcb_time=nullptr;mjr_freeContext(&context);mjv_freeScene(&scene);if(window)glfwDestroyWindow(window);glfwTerminate();}
};
}
int main(int argc,char** argv){
  try {
    if(argc<2)throw std::runtime_error("Usage: vex-sim PROFILE [--smoke|--smoke-field|--skills] [--high-quality] [--serial-physics]");
    bool smoke_field=false,smoke=false,skills_mode=false,high_quality=false,serial_physics=false;
    for(int i=2;i<argc;++i){const std::string arg=argv[i];
      if(arg=="--smoke")smoke=true;
      else if(arg=="--smoke-field"){smoke=true;smoke_field=true;}
      else if(arg=="--skills")skills_mode=true;
      else if(arg=="--high-quality")high_quality=true;
      else if(arg=="--serial-physics")serial_physics=true;
      else throw std::runtime_error("Unknown option: "+arg);
    }
    vexsim::Simulation sim(vexsim::load_config(argv[1]));App a(sim);Resources r;a.effects=high_quality;
    glfwSetErrorCallback([](int code,const char* message){std::cerr<<"GLFW "<<code<<": "<<message<<'\n';});
    if(!glfwInit())throw std::runtime_error("GLFW initialization failed; run from a macOS desktop session");
    mjcb_time=glfwGetTime;
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR,2);glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR,1);
    // Balanced mode keeps every CAD component, but avoids quadrupling pixels on Retina.
    glfwWindowHint(GLFW_SAMPLES,high_quality?4:0);
#ifdef __APPLE__
    glfwWindowHint(GLFW_COCOA_RETINA_FRAMEBUFFER,high_quality?GLFW_TRUE:GLFW_FALSE);
#endif
    const auto title="VEX V5 Simulator — "+sim.config().name;
    r.window=glfwCreateWindow(1200,800,title.c_str(),nullptr,nullptr);
    if(!r.window)throw std::runtime_error("Could not create OpenGL window");
    glfwFocusWindow(r.window);glfwMakeContextCurrent(r.window);glfwSwapInterval(1);glfwSetWindowUserPointer(r.window,&a);
    glfwSetKeyCallback(r.window,key_callback);glfwSetCursorPosCallback(r.window,cursor_callback);glfwSetScrollCallback(r.window,scroll_callback);
    mjv_makeScene(sim.model(),&r.scene,5000);mjr_makeContext(sim.model(),&r.context,mjFONTSCALE_150);
    std::cout<<"INFO: MuJoCo "<<mj_versionString()<<" | "<<sim.config().name<<'\n';
    if(sim.config().has_field){
      const auto unconfirmed=sim.config().field.unconfirmed();
      std::cout<<"Field '"<<sim.config().field.game<<"': "<<sim.config().field.pieces.size()<<" game pieces, "
        <<sim.config().field.zones.size()<<" scoring zones\n";
      if(!unconfirmed.empty()){
        std::cout<<"WARNING: "<<unconfirmed.size()<<" field element(s) remain provisional in geometry, physics or rules:\n  ";
        for(size_t i=0;i<unconfirmed.size();++i)std::cout<<(i?", ":"")<<unconfirmed[i];
        std::cout<<"\n  Practice zone counts are not official scoring. See drawing sources and physics assumptions in docs/OVERRIDE_IMPLEMENTATION.md. See the field file's notes.\n";
      }
    }
    if(sim.config().cad_preview)std::cout<<"Static CAD preview; physics disabled. Left drag orbit, scroll zoom, F recenter, C field orbit, O cycle POV, Esc quit\n";
    else std::cout<<"Drive keys from profile; P/Space pause, N step, R reset, B coast/brake, O cycle POV, C orbit, F third-person/recenter, V support shapes, Esc quit\n";
    // Keep the accuracy status visible; the profile lists the unmeasured parameters.
    std::string provisional="UNCALIBRATED PHYSICS";
    if(smoke_field){a.orbit();a.camera.elevation=-75;a.camera.distance=sim.config().field_side_m*1.3;}
    a.skills=skills_mode;
    a.skills_remaining_s=sim.config().has_field?sim.config().field.skills_duration_s:60;
    if(skills_mode){
      if(!sim.config().has_field)throw std::runtime_error("--skills needs a profile with a field_file");
      if(sim.config().cad_preview)throw std::runtime_error("--skills needs a driveable profile, not a CAD preview");
      if(sim.config().field.game=="Override")std::cout<<"Practice timer only: official Override Skills preset/scoring is not implemented.\n";
      std::cout<<"Driver skills: "<<a.skills_remaining_s<<" s for the "<<sim.config().field.skills_alliance
        <<" alliance. The clock starts on your first input; R resets the run.\n";
    }
    // Data ownership while a physics task is outstanding: the task is the only
    // writer of live mjData and of Simulation's own step state. The main thread
    // reads only the snapshot plus the State copied before the launch, and the
    // few live members step() never writes (brake, piece_active). Everything that
    // mutates the simulation - key callbacks, reset, Loader insertion, single
    // step - runs after finish_physics(), so at most one task exists at a time.
    std::unique_ptr<mjData,decltype(&mj_deleteData)> render_snapshot(mj_makeData(sim.model()),mj_deleteData);
    if(!render_snapshot)throw std::runtime_error("Could not allocate render snapshot");
    struct PhysicsFrame {double remainder,seconds;};
    double physics_total=0,render_total=0,swap_total=0,copy_total=0;int measured_frames=0;
    double previous=glfwGetTime(),fps_start=previous;const double smoke_start=previous;int frames=0;bool smoke_checked=false;
    while(!glfwWindowShouldClose(r.window)){
      const double now=glfwGetTime(),elapsed=now-previous;previous=now;glfwPollEvents();
      if(a.reset_requested){sim.reset();a.reset_requested=false;a.accumulator=0;a.lag_s=0;a.chase.recenter(sim.state());a.driver.reset(sim.state());}
      // Driver shaping runs on render time, like a 20 ms V5 opcontrol loop does.
      vexsim::Command command=a.input(r.window,std::clamp(elapsed,1e-4,.1));
      if(smoke)command=sim.state().time_s>.25?vexsim::Command{.4,.15,.05}:vexsim::Command{};
      if(a.skills){
        const bool moving=std::abs(command.forward)>.02||std::abs(command.strafe)>.02||std::abs(command.turn)>.02
          ||std::abs(command.lift)>0||std::abs(command.claw)>0||std::abs(command.intake)>0;
        if(!a.skills_running&&!a.skills_done&&moving)a.skills_running=true;
        if(a.skills_running&&!a.paused){
          a.skills_remaining_s-=elapsed;
          if(a.skills_remaining_s<=0){
            a.skills_remaining_s=0;a.skills_running=false;a.skills_done=true;
            const auto final_state=sim.state();
            const double total=sim.config().field.skills_alliance=="blue"?final_state.field.points_blue:final_state.field.points_red;
            a.best_score=std::max(a.best_score,total);
            std::cout<<"Skills run over: "<<total<<" points for the "<<sim.config().field.skills_alliance
              <<" alliance, "<<final_state.field.scored<<" piece(s) scored. Best this session: "<<a.best_score<<"\n";
          }
        }
        if(a.skills_done)command={};   // The robot is dead at the buzzer.
      }
      if(!a.paused)a.accumulator+=elapsed;
      const auto s=sim.state();
      // The snapshot costs a full mjData copy every frame and is charged separately,
      // so the overlap is never credited with time it actually spends copying.
      const double copy_start=glfwGetTime();
      mj_copyData(render_snapshot.get(),sim.model(),sim.data());
      copy_total+=glfwGetTime()-copy_start;
      const bool paused=a.paused,single=a.single_step;a.single_step=false;
      const double remaining=a.accumulator;
      // Timing uses steady_clock rather than glfwGetTime: GLFW's clock is shared
      // mutable state, and this runs off the main thread.
      auto physics=std::async(serial_physics?std::launch::deferred:std::launch::async,
        [&sim,command,paused,single,remaining]{
          const auto start=std::chrono::steady_clock::now();double rest=remaining;
          if(single)sim.step(command);
          int catchup=0;
          while(!paused&&rest>=sim.config().timestep_s&&catchup<100){
            sim.step(command);rest-=sim.config().timestep_s;++catchup;
          }
          return PhysicsFrame{rest,std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count()};
        });
      // Joins the task, publishes its leftover accumulator and charges its time.
      // Safe to call more than once per frame; the second call is a no-op.
      auto finish_physics=[&]{
        if(!physics.valid())return;
        const auto result=physics.get();
        a.accumulator=result.remainder;a.lag_s=result.remainder;physics_total+=result.seconds;
      };
      // Serial comparison mode keeps the same snapshot cost and the same one-frame
      // render latency, so a measurement isolates overlap rather than both changes.
      if(serial_physics)finish_physics();
      if(a.third_person){a.chase.update(s,elapsed);a.camera=a.chase.view();}
      int width,height;glfwGetFramebufferSize(r.window,&width,&height);
      if(width>0&&height>0){
        const double render_start=glfwGetTime();
        r.scene.flags[mjRND_SHADOW]=a.effects;r.scene.flags[mjRND_REFLECTION]=a.effects;
        mjv_updateScene(sim.model(),render_snapshot.get(),&a.options,nullptr,&a.camera,mjCAT_ALL,&r.scene);
        mjrRect viewport{0,0,width,height};mjr_render(viewport,&r.scene,&r.context);
        char telemetry[1024],motors[1024],footer[512];
        std::snprintf(telemetry,sizeof(telemetry),"GROUND TRUTH\nX       % .3f m\nY       % .3f m\nHeading % .1f deg\nSpeed    %.3f m/s\nYaw rate % .1f deg/s\nTime     %.3f s\n%s | %s\n%s",s.x_m,s.y_m,s.heading_rad*180/vexsim::pi,
          std::hypot(s.vx_m_s,s.vy_m_s),s.yaw_rate_rad_s*180/vexsim::pi,s.time_s,a.paused?"PAUSED":"RUNNING",sim.brake()?"BRAKE":"COAST",provisional.c_str());
        if(sim.config().cad_preview)std::snprintf(telemetry,sizeof(telemetry),"%s\nCAD VISUAL PREVIEW\nPhysics disabled\nMass / joints / drivetrain unmapped",sim.config().name.c_str());
        mjr_overlay(mjFONT_NORMAL,mjGRID_TOPRIGHT,viewport,telemetry,nullptr,&r.context);
        std::snprintf(motors,sizeof(motors),"WHEELS   RPM      V     N\nFL %7.1f %6.2f %5.1f\nFR %7.1f %6.2f %5.1f\nRL %7.1f %6.2f %5.1f\nRR %7.1f %6.2f %5.1f",s.wheels[0].speed_rad_s*60/(2*vexsim::pi),s.wheels[0].voltage_v,s.wheels[0].load_n,
          s.wheels[1].speed_rad_s*60/(2*vexsim::pi),s.wheels[1].voltage_v,s.wheels[1].load_n,s.wheels[2].speed_rad_s*60/(2*vexsim::pi),s.wheels[2].voltage_v,s.wheels[2].load_n,
          s.wheels[3].speed_rad_s*60/(2*vexsim::pi),s.wheels[3].voltage_v,s.wheels[3].load_n);
        if(!sim.config().cad_preview)mjr_overlay(mjFONT_NORMAL,mjGRID_TOPLEFT,viewport,motors,nullptr,&r.context);
        if(!sim.config().cad_preview&&(sim.config().lift.enabled||sim.config().has_field)){
          char mechanisms[512];
          const auto& m=s.mechanisms;
          std::snprintf(mechanisms,sizeof(mechanisms),
            "MECHANISMS\nLift    %5.3f m  %5.2f V\nClaw   %6.1f deg\nPin rollers %6s  %s\nT/Y: rear Toggle wheels\n\nPRACTICE ZONES\nRed  %5.0f\nBlue %5.0f\nObjects in zones %d / %d",
            m.lift_height_m,m.lift_voltage_v,m.claw_angle_deg,
            m.intake_command>0?"IN":m.intake_command<0?"OUT":"off",m.held?"HOLDING":"empty",
            s.field.points_red,s.field.points_blue,s.field.scored,s.field.pieces);
          mjr_overlay(mjFONT_NORMAL,mjGRID_BOTTOMRIGHT,viewport,mechanisms,nullptr,&r.context);
        }
        std::snprintf(footer,sizeof(footer),"Drive: %c/%c forward  %c/%c strafe  %c/%c turn\nP pause | N step | R reset | B brake | O cycle POV | C orbit | F third person | V supports\nCamera %s | Physics %.0f Hz | control %.0f Hz | FPS %.0f | backlog %.3f s",sim.config().drive_keys[0],sim.config().drive_keys[1],sim.config().drive_keys[2],sim.config().drive_keys[3],sim.config().drive_keys[4],sim.config().drive_keys[5],a.third_person?"THIRD PERSON":a.view==App::View::Overhead?"OVERHEAD":"ORBIT",1/sim.config().timestep_s,1/sim.config().control_period_s,a.fps,a.lag_s);
        if(sim.config().cad_preview)std::snprintf(footer,sizeof(footer),"Left drag: orbit robot | Scroll: zoom | F: third person / recenter | C: field orbit | Esc: quit\nCamera %s | FPS %.0f | Static CAD assembly",a.third_person?"THIRD PERSON":a.view==App::View::Overhead?"OVERHEAD":"ORBIT",a.fps);
        mjr_overlay(mjFONT_NORMAL,mjGRID_BOTTOMLEFT,viewport,footer,nullptr,&r.context);
        char input_status[512];
        std::snprintf(input_status,sizeof(input_status),"INPUT: %s | F2 input | F3 effects\nWindow %s | command F %.2f S %.2f T %.2f%s",
          a.pad>=0?"gamepad + keyboard override":"keyboard",glfwGetWindowAttrib(r.window,GLFW_FOCUSED)?"focused":"unfocused (click here)",
          command.forward,command.strafe,command.turn,a.paused?" | press P to resume":a.effects?" | effects ON":" | balanced");
        mjr_overlay(mjFONT_NORMAL,mjGRID_TOP,viewport,input_status,nullptr,&r.context);
        if(sim.config().has_field&&sim.config().field.game=="Override"){
          char loading[256];std::snprintf(loading,sizeof(loading),"PRACTICE MATCH LOADS | M: %s | comma: %s\n1/2 red Loaders | 3/4 blue | 5-8 raise/lower\nStock red %d pins / %d cups | blue %d pins / %d cups",
            a.load_cups?"CUP":"PIN",a.flipped_load?"flipped":"upright",sim.match_stock(0,false),sim.match_stock(0,true),sim.match_stock(2,false),sim.match_stock(2,true));
          mjr_overlay(mjFONT_NORMAL,mjGRID_BOTTOM,viewport,loading,nullptr,&r.context);
        }
        if(a.skills){
          char clock[256];
          const double total=sim.config().field.skills_alliance=="blue"?s.field.points_blue:s.field.points_red;
          std::snprintf(clock,sizeof(clock),"DRIVER SKILLS  %s\n%5.1f s   score %.0f%s",
            sim.config().field.skills_alliance.c_str(),a.skills_remaining_s,total,
            a.skills_done?"   RUN OVER (R to reset)":a.skills_running?"":"   waiting for first input");
          mjr_overlay(mjFONT_BIG,mjGRID_TOP,viewport,clock,nullptr,&r.context);
        }
        render_total+=glfwGetTime()-render_start;++measured_frames;
        // Every smoke assertion below reads live simulation state or drives the
        // keyboard, so the physics task is joined before any of them run.
        if(smoke&&(s.time_s>=6||sim.config().cad_preview))finish_physics();
        if(smoke&&sim.config().cad_preview&&now-smoke_start>=2){
          save_frame(r.context,width,height,"/private/tmp/vex-sim-smoke.ppm");
          a.key(GLFW_KEY_P);a.key(GLFW_KEY_N);
          if(!a.paused||a.single_step||sim.ticks()!=0)throw std::runtime_error("CAD preview must remain static");
          smoke_checked=true;glfwSetWindowShouldClose(r.window,1);
        }
        if(smoke&&!sim.config().cad_preview&&s.time_s>=6){
          if(std::hypot(s.x_m-sim.config().start_x_m,s.y_m-sim.config().start_y_m)<.05)throw std::runtime_error("drive smoke failure: robot did not move");
          save_frame(r.context,width,height,"/private/tmp/vex-sim-smoke.ppm");
          std::cout<<"Smoke displacement="<<std::hypot(s.x_m-sim.config().start_x_m,s.y_m-sim.config().start_y_m)<<"m FPS="<<a.fps<<" backlog="<<a.lag_s<<"s\n";
    if(smoke){for(int timer:{mjTIMER_STEP,mjTIMER_POSITION,mjTIMER_VELOCITY,mjTIMER_CONSTRAINT,mjTIMER_POS_COLLISION,mjTIMER_POS_MAKE}){
      const auto& t=sim.data()->timer[timer];if(t.number)std::cout<<"MuJoCo timer "<<timer<<" avg="<<t.duration*1000/t.number<<"ms\n";
    }}
          const bool before_effects=a.effects;a.key(GLFW_KEY_F3);
          if(a.effects==before_effects)throw std::runtime_error("F3 effects toggle failure");
          a.key(GLFW_KEY_F3);
          const auto camera_ticks=sim.ticks();a.key(GLFW_KEY_F);
          for(int cycle=0;cycle<3;++cycle){
            a.key(GLFW_KEY_O);
            if(a.view!=App::View::Overhead||a.third_person||a.camera.elevation!=-90)throw std::runtime_error("overhead camera cycle failure");
            a.key(GLFW_KEY_O);
            if(a.view!=App::View::Orbit||a.third_person)throw std::runtime_error("orbit camera cycle failure");
            a.key(GLFW_KEY_O);
            if(a.view!=App::View::Follow||!a.third_person)throw std::runtime_error("follow camera cycle failure");
          }
          if(sim.ticks()!=camera_ticks)throw std::runtime_error("camera changed physics clock");
          const bool before_input_mode=a.keyboard_only;a.key(GLFW_KEY_F2);
          if(a.keyboard_only==before_input_mode)throw std::runtime_error("F2 input-mode smoke failure");
          a.key(GLFW_KEY_F2);
          const double time=sim.state().time_s;a.key(GLFW_KEY_P);a.key(GLFW_KEY_N);
          if(!a.paused||!a.single_step)throw std::runtime_error("pause/step smoke failure");
          sim.step({});a.single_step=false;
          if(std::abs(sim.state().time_s-time-sim.config().timestep_s)>1e-9)throw std::runtime_error("step clock failure");
          a.key(GLFW_KEY_R);sim.reset();a.reset_requested=false;
          if(sim.ticks()!=0)throw std::runtime_error("reset smoke failure");
          smoke_checked=true;glfwSetWindowShouldClose(r.window,1);
        }
        const double swap_start=glfwGetTime();glfwSwapBuffers(r.window);swap_total+=glfwGetTime()-swap_start;
      }
      finish_physics();
      ++frames;if(now-fps_start>=.5){a.fps=frames/(now-fps_start);frames=0;fps_start=now;}
      if(width==0||height==0)glfwWaitEventsTimeout(.01);
    }
    if(smoke&&!smoke_checked)throw std::runtime_error("Smoke window closed before completion");
    if(smoke&&measured_frames)std::cout<<"Frame timing (CPU + graphics submission/swap): physics="<<physics_total*1000/measured_frames
      <<"ms render="<<render_total*1000/measured_frames<<"ms swap="<<swap_total*1000/measured_frames<<"ms frames="<<measured_frames
      <<" copy="<<copy_total*1000/measured_frames<<"ms quality="<<(high_quality?"high":"balanced")
      <<" physics="<<(serial_physics?"serial":"overlapped")<<"\n";
    if(smoke)std::cout<<(sim.config().cad_preview?"PASS: CAD preview render; physics controls disabled":"PASS: window/render, force-driven motion, pause/single-step/reset")<<"; framebuffer /private/tmp/vex-sim-smoke.ppm\n";
  }catch(const std::exception& e){std::cerr<<"ERROR: "<<e.what()<<'\n';return 1;}
}
