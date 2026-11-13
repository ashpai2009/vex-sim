#include "vexsim/simulation.hpp"
#include "vexsim/frame_worker.hpp"
#include "vexsim/chase_camera.hpp"
#include "vexsim/autonomous.hpp"
#include "vexsim/external_auton.hpp"
#include "vexsim/saved_autons.hpp"
#include "vexsim/driver.hpp"
#include "vexsim/v5_input.hpp"
#include "vexsim/v5_usb.hpp"
#include "vexsim/start_placement.hpp"
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#define GLFW_EXPOSE_NATIVE_COCOA
#include <GLFW/glfw3native.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include "ui_paint.hpp"
#include "code_panel.hpp"
#include "vexsim/code_workspace.hpp"
#include <ctime>
#include <cctype>
#include <sstream>
#include <string_view>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <algorithm>
#include <chrono>
#include <future>
#include <memory>
#include <optional>
#include <iostream>
#include <stdexcept>
#include <string>
#include <array>
#include <filesystem>
#include <tuple>
#include <vector>
#include <utility>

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
  enum class View { Follow, Driver, Overhead, Orbit };
  View view{View::Follow};
  bool low_latency{true}; // Step before preparing the displayed scene.
  bool native_resolution{}; // F5 renders the scene at the window's full pixel count.
  int lighting{1}; // F3 cycles fast, studio shadows, and studio reflections.
  bool keyboard_only{}, flipped_load{}, intake_forward{};
  // What the Loaders dispense: a bare Pin, a bare Cup, or a Pin already seated in a
  // Cup as one object, which is the third thing a real Loader can drop.
  enum class LoadType { Pin, Cup, Pair };
  LoadType load_type{LoadType::Pin};
  bool load_cups_selected() const { return load_type==LoadType::Cup; }
  const char* load_type_name() const {
    return load_type==LoadType::Pin?"PIN":load_type==LoadType::Cup?"CUP":"CUP+PIN";
  }
  bool paused{}, ready_screen{}, single_step{}, reset_requested{}, third_person{true}, collision_shapes{};
  bool mode_rebuild_requested{}, mode_start_pending{};
  enum class SessionMode { Practice, Skills, Auton };
  SessionMode session_mode{SessionMode::Practice};
  enum class SetupStage { Mode, Quadrant, Position, Heading };
  SetupStage setup_stage{SetupStage::Mode};
  vexsim::StartQuadrant start_quadrant{vexsim::StartQuadrant::R1};
  vexsim::StartWall start_wall{vexsim::StartWall::West};
  double start_fraction{.5},start_heading_deg{};
  // Driver skills: the clock starts on the first driver input and stops the robot at zero.
  bool skills{}, skills_running{}, skills_done{}, show_help{}, show_telemetry{};
  int help_page{};
  double skills_remaining_s{}, best_score{};
  double mouse_x{}, mouse_y{}, accumulator{}, lag_s{}, fps{};
  double notice_until{};
  std::string notice;
  vexsim::DriverInput driver;
  std::unique_ptr<vexsim::V5SerialInput> v5;
  std::unique_ptr<vexsim::V5UsbInput> v5_usb;
  vexsim::V5Frame v5_frame,previous_v5;
  explicit App(vexsim::Simulation& simulation,const std::string& v5_port="")
    : sim(simulation), chase(simulation.config().camera), driver(simulation.config()) {
    if(!v5_port.empty())v5=std::make_unique<vexsim::V5SerialInput>(v5_port);
    else {v5_usb=std::make_unique<vexsim::V5UsbInput>();if(!v5_usb->error().empty())std::cerr<<v5_usb->error()<<"; keyboard/gamepad remain available. See docs/V5_CONTROLLER.md\n";}
    paused=sim.config().cad_preview;keyboard_only=sim.config().controls.device=="keyboard";
    mjv_defaultCamera(&camera); mjv_defaultOption(&options); chase.recenter(sim.state());camera=chase.view();options.geomgroup[3]=0;
  }
  // Orbit framing is remembered. A driver who has set up a view of one corner
  // expects to come back to it after looking through the station camera, so the
  // defaults are only applied the first time, and whatever they leave behind is
  // saved on the way out.
  mjvCamera orbit_saved{};
  bool orbit_framed{};
  // The automatic orbit framing is kept up to date as the window is resized until
  // the driver moves the camera; then their view is theirs.
  bool orbit_auto{};
  double orbit_robot[2]{};
  int ui_w{1200},ui_h{800};
  void save_orbit(){ if(view==View::Orbit){orbit_saved=camera;orbit_framed=true;} }
  // The window fractions the HUD covers: the imported-mechanism panel (410 points
  // wide, drawn when the profile has bodies) and the footer (18 + 56 points tall).
  vexsim::OrbitLayout orbit_layout() const {
    vexsim::OrbitLayout layout;
    layout.aspect=double(ui_w)/std::max(1,ui_h);
    layout.left=sim.config().bodies.empty()?0.:410./std::max(1,ui_w);
    layout.bottom=(18.+56.+8.)/std::max(1,ui_h);
    layout.fovy_deg=sim.model()->vis.global.fovy;
    layout.wall_height_m=sim.config().wall_height_m;
    return layout;
  }
  void frame_orbit(){
    camera=vexsim::field_orbit_camera(sim.config().field_side_m,orbit_robot[0],orbit_robot[1],orbit_layout());
  }
  void orbit() {
    save_orbit();
    camera.type=mjCAMERA_FREE;
    if(orbit_framed)camera=orbit_saved;
    else {
      const auto state=sim.state();
      orbit_robot[0]=state.x_m;orbit_robot[1]=state.y_m;
      frame_orbit();orbit_auto=true;
    }
    camera.type=mjCAMERA_FREE;third_person=false;view=View::Orbit;
  }
  const char* view_name() const {
    return view==View::Follow?"FOLLOW":view==View::Driver?"DRIVER":view==View::Overhead?"OVERHEAD":"ORBIT";
  }
  // The driver stands still and turns their head to follow the robot, so the eye
  // stays at the station and only the aim moves. It used to be a fixed view of the
  // field centre, which meant the robot left the frame as soon as it drove away.
  vexsim::DriverStationCamera station{sim.config().field_side_m};
  // A loaded autonomous routine, run with A. It drives through the same Command
  // path a human does, so it cannot do anything a driver could not.
  std::unique_ptr<vexsim::AutonProgram> auton_program;
  std::unique_ptr<vexsim::AutonRunner> auton;
  double auton_last_time_s{};
  std::unique_ptr<vexsim::ExternalAuton> external_auton;
  bool plugin_selected{true},plugin_running{};
  // Driver code: the selected program runs opcontrol() instead of autonomous(),
  // fed by this window's controller each control tick.
  bool plugin_driver{}, saved_driver_request{};
  std::optional<vexsim_controller_input> scripted_controller; // smoke tests only
  double plugin_last_time_s{};
  // Team code advances once per control tick inside the physics loop, exactly
  // as the headless runner does, so a run does not depend on the frame rate.
  vexsim::Command plugin_command;
  std::uint64_t plugin_start_ticks{};
  bool auton_finished{};
  bool auton_editor_open{};
  vexsim::AutonProgram auton_draft;
  size_t auton_selected{};
  std::filesystem::path auton_draft_file;
  // Saved Autons: the team's own PROS/VEXcode code or routines, picked from a
  // list (L, or the button in Auton Sim). Each run starts from the chosen pose.
  std::vector<vexsim::SavedAuton> saved_autons;
  std::filesystem::path profile_path, repo_root;
  vexsim::AutonBuild saved_build;
  bool saved_open{}, saved_was_paused{};
  std::vector<vexsim::AutonFreshness> saved_fresh; // cached when the list opens: checking walks the source tree
  size_t saved_cursor{};
  int saved_active{-1}, saved_pending{-1}, saved_failed{-1};
  // The last build's outcome stays on screen until dismissed or replaced.
  std::string saved_build_title, saved_build_text;
  double saved_selected_at{}, saved_build_done_at{};
  bool saved_building() const { return saved_pending>=0&&saved_build.status()==vexsim::AutonBuild::Status::Building; }
  // Step 10 code panel (code_panel.hpp, docs/CODE_WORKSPACE.md): edit, build, run
  // and trace one Saved Auton without leaving the window.
  codeui::Panel code;
  bool code_build_only{};            // the pending build came from Cmd+B: do not run it
  bool code_tracing{};               // the running program was started by the panel
  bool code_skip_char{};             // the key that opened the panel also types a character
  std::uint64_t code_trace_ticks{};  // sim.ticks() when that run started
  double code_trace_start_s{};       // and its simulated time
  int code_routine_step{-1};
  double code_time() const { return double(sim.ticks()-code_trace_ticks)*sim.config().timestep_s; }
  std::string pose_text(std::optional<vexsim::State> at={}) const {
    const auto s=at?*at:sim.state();char text[96];
    std::snprintf(text,sizeof text,"x %.3f m, y %.3f m, heading %.1f deg",s.x_m,s.y_m,s.heading_rad*180/vexsim::pi);
    return text;
  }
  void open_code(int index){
    const double now=glfwGetTime();
    try{saved_autons=vexsim::load_saved_autons(profile_path,repo_root);}
    catch(const std::exception& e){notice=e.what();notice_until=now+6;return;}
    if(saved_open)close_saved();
    if(saved_autons.empty()){
      code.open=true;code.auton_index=-1;code.files.clear();code.buffer.load("");
      code.say("No Saved Autons yet. Cmd+N creates a routine; ./sim save-auton NAME SOURCE adds team code",now,30);
      return;
    }
    index=std::clamp(index,0,int(saved_autons.size())-1);
    saved_cursor=size_t(index);
    if(code.open&&code.auton_index==index)return;
    if(code.buffer.dirty())code.save(now,true);
    code.open_auton(saved_autons[size_t(index)],index,now);
  }
  void code_request(codeui::Request request){
    const double now=glfwGetTime();
    switch(request){
      case codeui::Request::None:return;
      case codeui::Request::Close:code.open=false;return;
      case codeui::Request::Build:code_build(false);return;
      case codeui::Request::Run:code_build(true);return;
      case codeui::Request::Stop:code_stop();return;
      case codeui::Request::NewRoutine:code_new_routine();return;
      case codeui::Request::ExportTrace:{
        if(code.trace.entries().empty()){code.say("The trace is empty; run something first",now);return;}
        std::string name=code.auton_index>=0?saved_autons[size_t(code.auton_index)].name:"trace";
        for(auto& ch:name)if(!std::isalnum(static_cast<unsigned char>(ch)))ch='-';
        char stamp[32];const std::time_t t=std::time(nullptr);std::strftime(stamp,sizeof stamp,"%Y%m%d-%H%M%S",std::localtime(&t));
        const auto path=repo_root/"build/traces"/(name+"-"+stamp+".csv");
        std::error_code ignored;std::filesystem::create_directories(path.parent_path(),ignored);
        std::ofstream out(path);out<<code.trace.csv();
        code.say(out?"Trace written to "+path.string():"Could not write "+path.string(),now,8);
        return;
      }
    }
  }
  // Cmd+B checks or builds; Cmd+R does that and then runs. A routine's build is
  // its JSON and robot check; team code goes through the same cached builder as
  // the Saved Autons list, with the panel's edit copy laid over the mirror.
  void code_build(bool run){
    const double now=glfwGetTime();
    if(code.auton_index<0||size_t(code.auton_index)>=saved_autons.size()){
      code.say("Nothing open to build. Cmd+N creates a routine",now);return;
    }
    if(code.buffer.dirty()&&!code.save(now,true))return;
    const auto& entry=saved_autons[size_t(code.auton_index)];
    if(run){code.trace.clear();code_tracing=false;}
    if(!entry.code()){
      std::string text;
      try{text=code.workspace.read(code.current());}catch(const std::exception& e){code.say(e.what(),now,8);return;}
      auto found=vexsim::check_routine_text(text,code.current().generic_string());
      if(found.empty())try{
        const auto program=vexsim::load_auton(entry.source);
        vexsim::AutonRunner checked(program,sim.state(),&sim.config());(void)checked;
      }catch(const std::exception& e){
        found.push_back({code.current().generic_string(),0,0,"error",std::string("does not fit this robot: ")+e.what()});
      }
      code.set_diagnostics(found);
      code.trace.event(0,"build",found.empty()?"routine checked against this robot: no problems":"routine check failed: "+found[0].text());
      code.phase=found.empty()?codeui::Phase::Built:codeui::Phase::BuildFailed;
      if(!found.empty()){code.say(std::to_string(found.size())+" problem(s); Cmd+E goes to the first",now);return;}
      if(run)code_run();else code.say("Routine checked: no problems",now);
      return;
    }
    if(saved_building()){code.say("A build is already running; Cmd+. cancels it",now);return;}
    code.set_diagnostics({});
    code.phase=codeui::Phase::Building;
    code.trace.event(0,"build","building "+entry.name+" with "+std::to_string(code.workspace.edited_files().size())+" edited file(s)");
    if(run){code_build_only=false;code_run();return;} // builds first when anything changed
    code_build_only=true;
    saved_build.start(entry,profile_path,repo_root);saved_pending=code.auton_index;saved_failed=-1;
    saved_build_title.clear();
  }
  // Every panel run starts from a fresh field: Auton Sim's chosen pose, else the
  // profile's start, so two runs of the same text give the same trace.
  void code_run(){
    if(session_mode!=SessionMode::Auton){sim.reset();accumulator=0;chase.recenter(sim.state());driver.reset(sim.state());}
    plugin_running=false;auton.reset();code_tracing=false;saved_driver_request=false;
    launch_saved(size_t(code.auton_index));
  }
  // Called by launch_saved once it has tried to start the panel's program.
  void code_started(const vexsim::SavedAuton& entry){
    const double now=glfwGetTime();
    if(plugin_running||auton){
      code_tracing=true;code_trace_ticks=sim.ticks();code_trace_start_s=sim.state().time_s;code_routine_step=-1;code.phase=codeui::Phase::Running;
      code.trace.event(0,"start",std::string(entry.code()?"autonomous() started":"routine started")+" at "+pose_text());
      code.trace.sample(0,sim.state(),vexsim::Command{});
    }else{
      code.phase=codeui::Phase::Failed;
      code.trace.event(0,"error","did not start: "+notice);
      code.diagnostics.push_back({"",0,0,"error","run: "+notice});
      code.say("Run did not start: "+notice,now,8);
    }
  }
  // `at`, when given, is the state at the tick the program ended.
  void code_finished(bool failed,const std::string& why,std::optional<vexsim::State> at={}){
    if(!code_tracing)return;
    code_tracing=false;
    const double t=at?at->time_s-code_trace_start_s:code_time();
    if(failed){
      code.phase=codeui::Phase::Failed;code.trace.event(t,"error",why+"; robot at "+pose_text(at));
      code.diagnostics.push_back({"",0,0,"error","run at "+std::to_string(t).substr(0,5)+" s: "+why});
      code.diagnostic=code.diagnostics.size()-1;code.show_trace=true;
    }else{code.phase=codeui::Phase::Finished;code.trace.event(t,"finish",why+"; robot at "+pose_text(at));}
  }
  void code_stop(){
    const double now=glfwGetTime();
    if(saved_building()&&code.phase==codeui::Phase::Building){saved_build.cancel();code.say("Build cancelled",now);return;}
    if(!code_tracing){code.say("Nothing from this panel is running",now,3);return;}
    plugin_running=false;auton.reset();
    code_tracing=false;code.phase=codeui::Phase::Stopped;
    code.trace.event(code_time(),"stop","stopped from the panel at "+pose_text());
  }
  void code_new_routine(){
    const double now=glfwGetTime();
    try{saved_autons=vexsim::load_saved_autons(profile_path,repo_root);}catch(const std::exception& e){code.say(e.what(),now,8);return;}
    for(int n=1;n<1000;++n){
      const std::string name=n==1?"New routine":"New routine "+std::to_string(n);
      if(std::any_of(saved_autons.begin(),saved_autons.end(),[&](const auto& e){return e.name==name;}))continue;
      try{
        const auto made=vexsim::create_routine_auton(profile_path,repo_root,name);
        saved_autons=vexsim::load_saved_autons(profile_path,repo_root);
        for(size_t i=0;i<saved_autons.size();++i)if(saved_autons[i].name==made.name){
          if(code.buffer.dirty())code.save(now,true);
          code.open_auton(saved_autons[i],int(i),now);saved_cursor=i;
          code.say("Created "+made.source.filename().string()+" and added it to Saved Autons",now,6);
        }
      }catch(const std::exception& e){code.say(e.what(),now,8);}
      return;
    }
  }
  std::string auton_value_label(const vexsim::AutonStep& step) const {
    if(step.action=="wait"||step.action=="score")return "--";
    if(step.action=="load")return step.pair?"Cup+Pin":step.cups?"Cup":"Pin";
    if(step.action=="collect")return step.value>0?"claw end":"intake end";
    if(step.action=="intake"||step.action=="motor")return std::to_string(int(std::lround(step.value*100)))+"%";
    if(step.action=="turn"||step.action=="claw")return std::to_string(int(std::lround(step.value)))+" deg";
    if(step.action=="joint"){
      const auto body=std::find_if(sim.config().bodies.begin(),sim.config().bodies.end(),
        [&](const vexsim::BodySpec& item){return item.command==step.joint;});
      if(body!=sim.config().bodies.end()&&body->joint=="hinge")
        return std::to_string(int(std::lround(step.value)))+" deg";
    }
    char value[24];std::snprintf(value,sizeof(value),"%+.2f m",step.value);
    return value;
  }
  void edit_auton(int key){
    auto say=[&](std::string message){notice=std::move(message);notice_until=glfwGetTime()+4;};
    if(key==GLFW_KEY_F7||key==GLFW_KEY_ESCAPE){auton_editor_open=false;return;}
    if(key==GLFW_KEY_UP){if(auton_selected>0)--auton_selected;return;}
    if(key==GLFW_KEY_DOWN){if(auton_selected+1<auton_draft.steps.size())++auton_selected;return;}
    if(key==GLFW_KEY_INSERT||key==GLFW_KEY_I){
      if(auton_draft.steps.size()>=64){say("Draft is full: routines support at most 64 steps");return;}
      auto at=auton_draft.steps.begin()+std::min(auton_selected+1,auton_draft.steps.size());
      vexsim::AutonStep added;added.action="drive";added.value=.5;
      const auto inserted=auton_draft.steps.insert(at,added);
      auton_selected=static_cast<size_t>(std::distance(auton_draft.steps.begin(),inserted));
      return;
    }
    if(key==GLFW_KEY_DELETE||key==GLFW_KEY_BACKSPACE){
      if(auton_draft.steps.size()>1){auton_draft.steps.erase(auton_draft.steps.begin()+auton_selected);
        auton_selected=std::min(auton_selected,auton_draft.steps.size()-1);}
      else say("A routine needs at least one step");
      return;
    }
    if(key==GLFW_KEY_PAGE_UP||key==GLFW_KEY_PAGE_DOWN){
      const auto next=key==GLFW_KEY_PAGE_UP?int(auton_selected)-1:int(auton_selected)+1;
      if(next>=0&&next<int(auton_draft.steps.size())){
        std::swap(auton_draft.steps[auton_selected],auton_draft.steps[next]);auton_selected=next;}
      return;
    }
    if(key==GLFW_KEY_H){const auto state=sim.state();auton_draft.start={true,state.x_m,state.y_m,state.heading_rad*180/vexsim::pi};
      say("Start pose captured from the robot");return;}
    if(key==GLFW_KEY_K){auton_draft.start={};say("Start pose cleared: use the robot profile start");return;}
    if(key==GLFW_KEY_S||key==GLFW_KEY_Y){
      try{
        auton_draft.validate();
        vexsim::AutonRunner checked(auton_draft,sim.state(),&sim.config());
        (void)checked;
        if(key==GLFW_KEY_S){vexsim::save_auton(auton_draft,auton_draft_file);
          say("Saved "+auton_draft_file.string());}
        else {auton_program=std::make_unique<vexsim::AutonProgram>(auton_draft);
          plugin_selected=false;auton_editor_open=false;begin_driving();this->key(GLFW_KEY_Y);}
      }catch(const std::exception& e){say(std::string("Routine needs a fix: ")+e.what());}
      return;
    }
    struct Choice {std::string action,joint;double value;};
    std::vector<Choice> actions{{"drive","",.5},{"strafe","",.3},{"turn","",90}};
    if(sim.config().lift.enabled)actions.push_back({"lift","",.3});
    if(sim.config().claw.enabled)actions.push_back({"claw","",-90});
    if(!sim.config().rollers.empty())actions.push_back({"intake","",1});
    if(sim.config().has_field&&sim.config().field.game=="Override"){
      actions.push_back({"load","",0});
      if(sim.config().claw.enabled){actions.push_back({"collect","",-1});actions.push_back({"score","",0});}
    }
    for(const auto& body:sim.config().bodies)if(!body.command.empty()){
      const auto already=[&](const char* action){return std::any_of(actions.begin(),actions.end(),
        [&](const Choice& choice){return choice.action==action&&choice.joint==body.command;});};
      if(already("joint")||already("motor"))continue;
      bool pose=true,motor=true;double low=body.min,high=body.max;
      const vexsim::BodySpec* pneumatic=nullptr;
      for(const auto& peer:sim.config().bodies)if(peer.command==body.command){
        low=std::max(low,peer.min);high=std::min(high,peer.max);
        if(peer.joint!=body.joint||(!peer.hold&&peer.actuator!="pneumatic"))pose=false;
        if(peer.actuator!="motor")motor=false;
        if(peer.actuator=="pneumatic"){
          if(pneumatic&&(peer.min!=pneumatic->min||peer.max!=pneumatic->max))pose=false;
          pneumatic=&peer;
        }
      }
      if(low>high)pose=false;
      if(pneumatic&&(pneumatic->min<low||pneumatic->max>high))pose=false;
      if(pose)actions.push_back({"joint",body.command,
        pneumatic?pneumatic->min:std::clamp(body.start,low,high)});
      if(motor)actions.push_back({"motor",body.command,1});
    }
    actions.push_back({"wait","",0});
    auto& step=auton_draft.steps[auton_selected];
    if(key==GLFW_KEY_LEFT_BRACKET||key==GLFW_KEY_RIGHT_BRACKET){
      auto found=std::find_if(actions.begin(),actions.end(),[&](const Choice& choice){
        return step.action==choice.action&&step.joint==choice.joint;});
      const int index=found==actions.end()?0:int(found-actions.begin());
      const int size=int(actions.size());
      const int next=(index+(key==GLFW_KEY_RIGHT_BRACKET?1:size-1))%size;
      const double timeout=step.timeout_s;step={};step.action=actions[next].action;
      step.joint=actions[next].joint;step.value=actions[next].value;step.timeout_s=timeout;
      return;
    }
    if(key==GLFW_KEY_T||key==GLFW_KEY_U){step.timeout_s=std::clamp(step.timeout_s+(key==GLFW_KEY_T?.5:-.5),.5,30.);return;}
    if(key==GLFW_KEY_G||key==GLFW_KEY_J){
      if(step.action=="drive"||step.action=="strafe"||step.action=="turn"||
         step.action=="collect"||step.action=="score")
        step.power=std::clamp(step.power+(key==GLFW_KEY_G?.1:-.1),.1,1.);
      else say("This action uses its target value, not the Power setting");
      return;
    }
    if(key==GLFW_KEY_L&&step.action=="load"){step.loader=step.loader>=3?-1:step.loader+1;return;}
    if(key==GLFW_KEY_C&&step.action=="load"){
      if(step.pair){step.pair=false;step.cups=false;}
      else if(step.cups){step.cups=false;step.pair=true;}
      else step.cups=true;
      return;
    }
    if(key==GLFW_KEY_LEFT||key==GLFW_KEY_RIGHT){
      const int direction=key==GLFW_KEY_RIGHT?1:-1;
      if(step.action=="load"||step.action=="score"||step.action=="wait")return;
      if(step.action=="collect")step.value=direction;
      else {
        const auto body=std::find_if(sim.config().bodies.begin(),sim.config().bodies.end(),
          [&](const vexsim::BodySpec& item){return item.command==step.joint;});
        const double increment=step.action=="turn"||step.action=="claw"?5.:
          step.action=="motor"||step.action=="intake"?.25:
          step.action=="joint"&&body!=sim.config().bodies.end()&&body->joint=="hinge"?5.:
          step.action=="joint"||step.action=="lift"?.025:.05;
        step.value+=direction*increment;
        if(step.action=="lift")step.value=std::clamp(step.value,0.,1.5);
        if(step.action=="intake"||step.action=="motor")step.value=std::clamp(step.value,-1.,1.);
        if(step.action=="joint"&&body!=sim.config().bodies.end()){
          double low=body->min,high=body->max;
          const vexsim::BodySpec* pneumatic=nullptr;
          for(const auto& peer:sim.config().bodies)if(peer.command==step.joint){
            low=std::max(low,peer.min);high=std::min(high,peer.max);
            if(peer.actuator=="pneumatic")pneumatic=&peer;
          }
          step.value=pneumatic?(direction>0?pneumatic->max:pneumatic->min):
            std::clamp(step.value,low,high);
        }
      }
    }
  }
  void driver_view(){
    third_person=false;view=View::Driver;
    station.recentre();station.aim(sim.state(),0);
    camera=station.view();
  }
  void toggle_drive_front(){
    intake_forward=!intake_forward;
    notice=intake_forward?"Drive front: intake":"Drive front: claw";
    notice_until=glfwGetTime()+3;
  }
  int nearest_loader() const {
    const auto state=sim.state();double best=1e9;int nearest=-1,index=0;
    for(const auto& structure:sim.config().field.structures)if(structure.shape=="override_loader"){
      const double distance=std::hypot(structure.position_m[0]-state.x_m,structure.position_m[1]-state.y_m);
      if((!skills||index<2)&&distance<best){best=distance;nearest=index;}
      ++index;
    }
    return nearest;
  }
  void load(int loader) {
    if(loader<0){notice="No Match Loaders on this field";notice_until=glfwGetTime()+3;return;}
    if(skills&&loader>=2){
      notice="Loader "+std::to_string(loader+1)+": Skills uses red Loaders only (RSC2)";
      notice_until=glfwGetTime()+3;return;
    }
    const bool pair=load_type==LoadType::Pair;
    const int stock=pair?sim.match_pair_stock(loader):sim.match_stock(loader,load_cups_selected());
    const bool loaded=pair?sim.introduce_match_pair(loader)
                          :sim.introduce_match_load(loader,load_cups_selected(),flipped_load);
    notice="Loader "+std::to_string(loader+1)+": ";
    if(loaded)notice+=std::string(load_type_name())+" introduced";
    else if(stock==0)notice+=std::string(load_type_name())+" stock depleted";
    else notice+="blocked - clear the chute and bottom opening";
    notice_until=glfwGetTime()+3;
  }
  vexsim::WallStartPose selected_start() const {
    return vexsim::place_on_start_wall(sim.config(),start_quadrant,start_wall,
                                       start_fraction,start_heading_deg);
  }
  void begin_driving(){
    ready_screen=false;paused=false;accumulator=0;driver.reset(sim.state());
    view=View::Follow;third_person=true;chase.reset_framing(sim.state());camera=chase.view();
  }
  void choose_mode(SessionMode mode){
    if(mode==SessionMode::Skills&&!sim.config().has_field){
      notice="Skills needs a field in this robot profile";notice_until=glfwGetTime()+4;return;
    }
    session_mode=mode;skills=mode==SessionMode::Skills;
    mode_rebuild_requested=true;
    skills_running=false;skills_done=false;
    skills_remaining_s=sim.config().has_field?sim.config().field.skills_duration_s:60;
    setup_stage=SetupStage::Quadrant;
    view=View::Overhead;third_person=false;camera.type=mjCAMERA_FREE;
    camera.lookat[0]=camera.lookat[1]=camera.lookat[2]=0;
    camera.azimuth=90;camera.elevation=-90;
    camera.distance=sim.config().field_side_m*1.5;
  }
  void choose_quadrant(vexsim::StartQuadrant quadrant){
    if(session_mode==SessionMode::Skills&&!vexsim::allowed_skills_quadrant(sim.config(),quadrant)){
      notice="Skills must start beside the red Alliance Station";
      notice_until=glfwGetTime()+4;return;
    }
    start_quadrant=quadrant;
    sim.select_preload(quadrant==vexsim::StartQuadrant::R1||quadrant==vexsim::StartQuadrant::R2?"red":"blue");
    start_wall=quadrant==vexsim::StartQuadrant::R1?vexsim::StartWall::West:
      quadrant==vexsim::StartQuadrant::R2?vexsim::StartWall::South:
      quadrant==vexsim::StartQuadrant::B1?vexsim::StartWall::East:vexsim::StartWall::North;
    start_fraction=.1;
    start_heading_deg=start_wall==vexsim::StartWall::West?-90:
      start_wall==vexsim::StartWall::East?90:
      start_wall==vexsim::StartWall::North?180:0;
    setup_stage=SetupStage::Position;
  }
  void choose_wall_position(vexsim::StartWall wall,double fraction){
    try{
      (void)vexsim::place_on_start_wall(sim.config(),start_quadrant,wall,fraction,start_heading_deg);
      start_wall=wall;start_fraction=fraction;setup_stage=SetupStage::Heading;
    }catch(const std::exception& e){notice=e.what();notice_until=glfwGetTime()+4;}
  }
  void choose_heading(double degrees){
    try{
      (void)vexsim::place_on_start_wall(sim.config(),start_quadrant,start_wall,start_fraction,degrees);
      start_heading_deg=degrees;
    }catch(const std::exception& e){notice=e.what();notice_until=glfwGetTime()+4;}
  }
  void back_setup(){
    if(setup_stage==SetupStage::Heading)setup_stage=SetupStage::Position;
    else if(setup_stage==SetupStage::Position)setup_stage=SetupStage::Quadrant;
    else setup_stage=SetupStage::Mode;
  }
  void confirm_start(){
    if(mode_rebuild_requested){mode_start_pending=true;return;}
    try{
      const auto pose=selected_start();
      sim.reset();
      sim.select_preload(start_quadrant==vexsim::StartQuadrant::R1||
        start_quadrant==vexsim::StartQuadrant::R2?"red":"blue");
      const auto previous=sim.state();
      sim.place_robot(pose.x_m,pose.y_m,pose.heading_deg);
      const auto conflict=sim.start_contact_violation();
      if(!conflict.empty()){
        sim.place_robot(previous.x_m,previous.y_m,previous.heading_rad*180/vexsim::pi);
        throw std::runtime_error("robot touches "+conflict+"; choose another wall point or heading");
      }
      if(session_mode==SessionMode::Auton){
        if(external_auton&&plugin_selected&&saved_active>=0){launch_saved(size_t(saved_active));}
        else if(external_auton&&plugin_selected){
          begin_driving();key(GLFW_KEY_Y);
        }else{
          key(GLFW_KEY_F7);
          auton_draft.start={true,pose.x_m,pose.y_m,pose.heading_deg};
          notice="Routine will start at the selected wall pose";notice_until=glfwGetTime()+4;
        }
      }else begin_driving();
    }catch(const std::exception& e){notice=std::string("Start blocked: ")+e.what();notice_until=glfwGetTime()+5;}
  }
  // Every Auton Sim run starts on a fresh field with the robot at the start pose
  // picked in setup, not wherever the previous run left it.
  bool reset_to_start(){
    try{
      const auto pose=selected_start();
      sim.reset();
      sim.select_preload(start_quadrant==vexsim::StartQuadrant::R1||
        start_quadrant==vexsim::StartQuadrant::R2?"red":"blue");
      sim.place_robot(pose.x_m,pose.y_m,pose.heading_deg);
      const auto conflict=sim.start_contact_violation();
      if(!conflict.empty())throw std::runtime_error("robot touches "+conflict+"; choose another start pose");
      intake_forward=false;accumulator=0;driver.reset(sim.state());chase.recenter(sim.state());
      return true;
    }catch(const std::exception& e){notice=std::string("Start blocked: ")+e.what();notice_until=glfwGetTime()+5;return false;}
  }
  void open_saved(){
    try{saved_autons=vexsim::load_saved_autons(profile_path,repo_root);}
    catch(const std::exception& e){notice=e.what();notice_until=glfwGetTime()+6;return;}
    if(saved_autons.empty()){
      notice="No saved autons yet. Add one: ./sim save-auton NAME GITHUB_URL";notice_until=glfwGetTime()+6;return;
    }
    saved_fresh.clear();
    for(const auto& entry:saved_autons)saved_fresh.push_back(vexsim::saved_auton_freshness(entry,profile_path,repo_root));
    saved_cursor=std::min(saved_cursor,saved_autons.size()-1);
    saved_was_paused=paused;saved_open=true;paused=true;accumulator=0;
  }
  void close_saved(){saved_open=false;paused=saved_was_paused;accumulator=0;}
  std::string saved_status(size_t index) const {
    const auto& entry=saved_autons[index];
    if(saved_pending==int(index)){
      if(saved_build.status()!=vexsim::AutonBuild::Status::Building)return "STARTING";
      const auto progress=saved_build.progress();
      return progress.stage=="compile"&&progress.total>0?
        "BUILD "+std::to_string(progress.done)+"/"+std::to_string(progress.total):"BUILDING";
    }
    if(!entry.code())return "ROUTINE";
    if(saved_failed==int(index))return "FAILED";
    if(index>=saved_fresh.size())return "READY";
    return saved_fresh[index]==vexsim::AutonFreshness::Stale?"NEEDS BUILD":
           saved_fresh[index]==vexsim::AutonFreshness::CheckDevices?"CHECK PORTS":"READY";
  }
  // Select an entry, building its code first when the source has changed.
  // just_built skips the freshness check: the program was built a moment ago,
  // and a file dated in the future must not make it rebuild forever.
  void launch_saved(size_t index,bool just_built=false){
    if(index>=saved_autons.size())return;
    saved_open=false;
    const auto& entry=saved_autons[index];
    if(!just_built&&saved_pending!=int(index))saved_selected_at=glfwGetTime();
    if(saved_build.status()==vexsim::AutonBuild::Status::Building&&saved_pending!=int(index)){
      notice="Still building "+saved_autons[size_t(saved_pending)].name+"; Esc cancels it";
      notice_until=glfwGetTime()+4;return;
    }
    if(mode_rebuild_requested||saved_build.status()==vexsim::AutonBuild::Status::Building){
      saved_pending=int(index);return;
    }
    if(entry.code()&&!just_built){
      const double checked_at=glfwGetTime();
      const auto fresh=vexsim::saved_auton_freshness(entry,profile_path,repo_root);
      std::cout<<"Saved auton '"<<entry.name<<"': freshness check "<<int((glfwGetTime()-checked_at)*1000)<<" ms, "
               <<(fresh==vexsim::AutonFreshness::Ready?"program is current":
                  fresh==vexsim::AutonFreshness::CheckDevices?"profile changed, checking port map":"building")<<"\n";
      if(fresh!=vexsim::AutonFreshness::Ready&&saved_pending!=int(index)){
        saved_build.start(entry,profile_path,repo_root);saved_pending=int(index);saved_failed=-1;
        saved_build_title=(fresh==vexsim::AutonFreshness::Stale?"Building ":"Checking ")+entry.name;
        saved_build_text.clear();notice_until=0;return;
      }
    }
    saved_build_title.clear();
    try{
      if(entry.code()){
        if(!external_auton)
          external_auton=std::make_unique<vexsim::ExternalAuton>(repo_root/"build/pros/bridge.dylib",sim.config());
        setenv("VEXSIM_PROS_EXECUTABLE",entry.executable.c_str(),1);
        plugin_selected=true;plugin_driver=saved_driver_request;
      }else{
        if(saved_driver_request){notice=entry.name+" is a routine; only team code has driver control";
          notice_until=glfwGetTime()+5;saved_driver_request=false;return;}
        plugin_driver=false;
        auton_program=std::make_unique<vexsim::AutonProgram>(vexsim::load_auton(entry.source));
        plugin_selected=false;
      }
    }catch(const std::exception& e){notice=entry.name+": "+e.what();notice_until=glfwGetTime()+6;return;}
    // A saved start pose replaces the one picked in setup, so the auton always
    // begins where the team lines the robot up for it.
    if(entry.has_start){
      const std::array<const char*,4> quadrants{"R1","R2","B1","B2"},walls{"north","east","south","west"};
      for(size_t q=0;q<quadrants.size();++q)if(entry.start_quadrant==quadrants[q])start_quadrant=vexsim::StartQuadrant(q);
      for(size_t w=0;w<walls.size();++w)if(entry.start_wall==walls[w])start_wall=vexsim::StartWall(w);
      start_fraction=entry.start_fraction;start_heading_deg=entry.start_heading_deg;
    }
    saved_active=int(index);
    plugin_running=false;auton.reset();
    const double starting_at=glfwGetTime();
    begin_driving();
    key(GLFW_KEY_Y); // starts from the chosen pose
    if(code.open&&code.auton_index==int(index)&&!code_tracing)code_started(entry);
    const double now=glfwGetTime();
    std::cout<<"Saved auton '"<<entry.name<<"': "<<(plugin_running||auton?"running":"not running")
             <<" after startup "<<int((now-starting_at)*1000)<<" ms";
    if(saved_build_done_at>0)std::cout<<", "<<int((now-saved_build_done_at)*1000)<<" ms after the build ended";
    std::cout<<", "<<int((now-saved_selected_at)*1000)<<" ms after selection\n";
    saved_build_done_at=0;
  }
  void poll_saved(){
    if(saved_pending<0||mode_rebuild_requested)return;
    const auto status=saved_build.status();
    if(status==vexsim::AutonBuild::Status::Building)return;
    const int index=saved_pending;
    // Selected while the field was rebuilding: nothing was built yet.
    if(status==vexsim::AutonBuild::Status::Idle){saved_pending=-1;launch_saved(size_t(index));return;}
    const auto progress=saved_build.progress();
    saved_build_done_at=glfwGetTime();
    const bool panel=code.open&&code.auton_index==index&&index<int(saved_autons.size());
    std::vector<vexsim::BuildDiagnostic> found;
    if(panel){
      std::ifstream log(saved_build.log());std::stringstream text;text<<log.rdbuf();
      found=vexsim::parse_build_diagnostics(text.str(),saved_autons[size_t(index)].cache()/"mirror");
      code.build_status.clear();
    }
    if(status==vexsim::AutonBuild::Status::Failed&&panel){
      // The panel shows the problems at file:line instead of the overlay.
      if(std::none_of(found.begin(),found.end(),[](const auto& d){return d.severity=="error"||d.severity=="fatal error";}))
        found.insert(found.begin(),{"",0,0,"error",saved_build.failure()});
      int errors=0;for(const auto& d:found)errors+=d.severity!="warning"&&d.severity!="note";
      code.set_diagnostics(found);code.phase=codeui::Phase::BuildFailed;code.show_trace=false;
      code.trace.event(0,"build","build failed after "+std::to_string(int(progress.elapsed_s))+" s: "+std::to_string(errors)+" error(s); log "+saved_build.log().string());
      code.say(std::to_string(errors)+" error(s). Cmd+E goes to the first",glfwGetTime(),8);
      std::cout<<"Code panel build failed:\n";for(const auto& d:found)std::cout<<"  "<<d.text()<<"\n";
      saved_failed=index;saved_pending=-1;saved_build_done_at=0;saved_build.acknowledge();saved_build_title.clear();code_build_only=false;
      return;
    }
    if(status==vexsim::AutonBuild::Status::Failed){
      saved_failed=index;
      saved_build_title="Build failed after "+std::to_string(int(progress.elapsed_s))+" s: "+
        (index<int(saved_autons.size())?saved_autons[size_t(index)].name:std::string("auton"));
      saved_build_text=saved_build.failure()+"\nLog: "+saved_build.log().string()+"\nEnter or Esc dismisses";
      std::cout<<saved_build_title<<"\n"<<saved_build_text<<"\n";
      saved_pending=-1;saved_build_done_at=0;saved_build.acknowledge();return;
    }
    std::cout<<"Saved auton build finished in "<<progress.elapsed_s<<" s (log: "<<saved_build.log().string()<<")\n";
    saved_pending=-1;saved_build.acknowledge();saved_build_title.clear();
    if(index<int(saved_fresh.size()))saved_fresh[size_t(index)]=vexsim::AutonFreshness::Ready;
    if(panel){
      code.set_diagnostics(found);code.phase=codeui::Phase::Built;
      code.trace.event(0,"build","built in "+std::to_string(progress.elapsed_s).substr(0,4)+" s, "+std::to_string(found.size())+" warning(s)/note(s)");
    }
    if(panel&&code_build_only){code_build_only=false;code.say("Build succeeded",glfwGetTime(),4);return;}
    launch_saved(size_t(index),true);
  }
  void begin_selected(){
    if(ready_screen){
      if(setup_stage==SetupStage::Mode){choose_mode(session_mode);return;}
      if(setup_stage==SetupStage::Quadrant){
        choose_quadrant(session_mode==SessionMode::Skills?
          (sim.config().field.skills_alliance=="blue"?vexsim::StartQuadrant::B1:vexsim::StartQuadrant::R1):start_quadrant);return;
      }
      if(setup_stage==SetupStage::Position){setup_stage=SetupStage::Heading;return;}
      confirm_start();return;
    }
    begin_driving();
  }
  void key(int key) {
    if(key==GLFW_KEY_F7&&!auton_editor_open){
      if(auton){auton.reset();notice="Stopped previous autonomous run for editing";notice_until=glfwGetTime()+3;}
      if(auton_program)auton_draft=*auton_program;
      else if(std::filesystem::exists(auton_draft_file)){
        try{auton_draft=vexsim::load_auton(auton_draft_file);}
        catch(const std::exception& e){notice=e.what();notice_until=glfwGetTime()+5;
          auton_draft={};auton_draft.name="Draft autonomous";
          vexsim::AutonStep first;first.action="wait";first.timeout_s=.5;auton_draft.steps={first};}
      }else {auton_draft={};auton_draft.name="Draft autonomous";
        vexsim::AutonStep first;first.action="wait";first.timeout_s=.5;auton_draft.steps={first};}
      auton_selected=0;auton_editor_open=true;paused=true;accumulator=0;return;
    }
    if(auton_editor_open){edit_auton(key);return;}
    // A build in progress: Esc cancels it. A failure report stays up until dismissed.
    if(saved_building()&&key==GLFW_KEY_ESCAPE){saved_build.cancel();return;}
    if(!saved_building()&&saved_failed>=0&&!saved_build_title.empty()&&
       (key==GLFW_KEY_ESCAPE||key==GLFW_KEY_ENTER||key==GLFW_KEY_KP_ENTER)){saved_build_title.clear();return;}
    if(saved_open){
      if(key==GLFW_KEY_ESCAPE||key==GLFW_KEY_L)close_saved();
      else if(key==GLFW_KEY_UP&&saved_cursor>0)--saved_cursor;
      else if(key==GLFW_KEY_DOWN&&saved_cursor+1<saved_autons.size())++saved_cursor;
      else if(key==GLFW_KEY_ENTER||key==GLFW_KEY_KP_ENTER){saved_driver_request=false;launch_saved(saved_cursor);}
      else if(key==GLFW_KEY_D){saved_driver_request=true;launch_saved(saved_cursor);}
      else if(key==GLFW_KEY_E){open_code(int(saved_cursor));code_skip_char=true;}
      return;
    }
    if(key==GLFW_KEY_L){open_saved();return;}
    if(ready_screen&&setup_stage!=SetupStage::Mode){
      if(key==GLFW_KEY_ESCAPE){back_setup();return;}
      if(key==GLFW_KEY_ENTER||key==GLFW_KEY_KP_ENTER||key==GLFW_KEY_P||key==GLFW_KEY_SPACE){
        begin_selected();return;
      }
      if(setup_stage==SetupStage::Quadrant&&key>=GLFW_KEY_1&&key<=GLFW_KEY_4){
        choose_quadrant(std::array<vexsim::StartQuadrant,4>{vexsim::StartQuadrant::R1,
          vexsim::StartQuadrant::R2,vexsim::StartQuadrant::B1,
          vexsim::StartQuadrant::B2}[key-GLFW_KEY_1]);return;
      }
      if(setup_stage==SetupStage::Position){
        if(key==GLFW_KEY_LEFT||key==GLFW_KEY_RIGHT)
          start_fraction=std::clamp(start_fraction+(key==GLFW_KEY_RIGHT?.05:-.05),0.,1.);
        return;
      }
      if(setup_stage==SetupStage::Heading){
        if(key==GLFW_KEY_LEFT||key==GLFW_KEY_RIGHT)
          choose_heading(start_heading_deg+(key==GLFW_KEY_RIGHT?15:-15));
        return;
      }
      return;
    }
    if(ready_screen&&key>=GLFW_KEY_1&&key<=GLFW_KEY_3){
      choose_mode(key==GLFW_KEY_1?SessionMode::Practice:key==GLFW_KEY_2?SessionMode::Skills:SessionMode::Auton);return;
    }
    if((key==GLFW_KEY_ENTER||key==GLFW_KEY_KP_ENTER)&&paused&&!sim.config().cad_preview){begin_selected();return;}
    if(ready_screen&&(key==GLFW_KEY_P||key==GLFW_KEY_SPACE)){begin_selected();return;}
    if(ready_screen&&((key>=GLFW_KEY_1&&key<=GLFW_KEY_8)||key==GLFW_KEY_UP||key==GLFW_KEY_LEFT||key==GLFW_KEY_RIGHT||key==GLFW_KEY_M||key==GLFW_KEY_COMMA||key==GLFW_KEY_R||key==GLFW_KEY_B))return;
    if(key>=GLFW_KEY_1&&key<=GLFW_KEY_4){load(key-GLFW_KEY_1);return;}
    if(key==GLFW_KEY_UP){load(nearest_loader());return;}
    if(key==GLFW_KEY_LEFT){
      const int loader=nearest_loader();sim.toggle_loader(loader);
      notice=loader<0?"No Match Loaders on this field":"Loader "+std::to_string(loader+1)+": height toggled";
      notice_until=glfwGetTime()+3;return;
    }
    if(key==GLFW_KEY_RIGHT){this->key(GLFW_KEY_M);return;}
    if(key>=GLFW_KEY_5&&key<=GLFW_KEY_8){sim.toggle_loader(key-GLFW_KEY_5);return;}
    if(key==GLFW_KEY_M){
      load_type=load_type==LoadType::Pin?LoadType::Cup:
                load_type==LoadType::Cup?LoadType::Pair:LoadType::Pin;
      return;
    }
    if(key==GLFW_KEY_COMMA){flipped_load=!flipped_load;return;}
    if(key==GLFW_KEY_F1){show_help=!show_help;show_telemetry=false;return;}
    if(key==GLFW_KEY_F4){show_telemetry=!show_telemetry;show_help=false;return;}
    if(key==GLFW_KEY_TAB && show_help){help_page=(help_page+1)%3;return;}
    if(key==GLFW_KEY_F3){lighting=(lighting+1)%3;return;}
    if(key==GLFW_KEY_F6){low_latency=!low_latency;return;}
    if(key==GLFW_KEY_T){save_orbit();driver_view();return;}
    if(key==GLFW_KEY_F5){native_resolution=!native_resolution;return;}
    if(key==GLFW_KEY_F2){keyboard_only=!keyboard_only;pad=-1;previous_pad={};return;}
    if(key==GLFW_KEY_DOWN){toggle_drive_front();return;}
    if(sim.config().cad_preview && (key==GLFW_KEY_P || key==GLFW_KEY_SPACE || key==GLFW_KEY_N || key==GLFW_KEY_B || key==GLFW_KEY_V))return;
    if(key==GLFW_KEY_P || key==GLFW_KEY_SPACE){paused=!paused;accumulator=0;}
    if(key==GLFW_KEY_N && paused)single_step=true;
    if(key==GLFW_KEY_R){reset_requested=true;skills_running=false;skills_done=false;intake_forward=false;plugin_running=false;
      auton.reset();auton_finished=false;auton_last_time_s=0;
      skills_remaining_s=sim.config().has_field?sim.config().field.skills_duration_s:60;}
    if(key==GLFW_KEY_B)sim.set_brake(!sim.brake());
    if(key==GLFW_KEY_C)orbit();
    if(key==GLFW_KEY_O){
      // Follow -> Driver -> Overhead -> Orbit -> Follow, from wherever the view
      // currently is, including one a mouse drag put into Orbit.
      if(view==View::Follow)driver_view();
      else if(view==View::Driver){
        view=View::Overhead;third_person=false;camera.type=mjCAMERA_FREE;
        camera.lookat[0]=camera.lookat[1]=camera.lookat[2]=0;camera.azimuth=90;
        camera.elevation=-90;camera.distance=sim.config().field_side_m*1.5;
      }
      else if(view==View::Overhead)orbit();
      else this->key(GLFW_KEY_F);
    }
    if(key==GLFW_KEY_F){save_orbit();view=View::Follow;third_person=true;chase.recenter(sim.state());camera=chase.view();}
    if(key==GLFW_KEY_V){collision_shapes=!collision_shapes;options.geomgroup[3]=collision_shapes;}
    if(key==GLFW_KEY_Y){
      if(external_auton&&plugin_selected){
        if(plugin_running){plugin_running=false;notice=plugin_driver?"Driver code stopped":"Autonomous plug-in stopped";}
        else try{
          // Driver code starts wherever the robot is; autonomous from the start pose.
          if(session_mode==SessionMode::Auton&&!plugin_driver&&!reset_to_start())return;
          external_auton->reset(sim.state(),plugin_driver);plugin_last_time_s=sim.state().time_s;
          plugin_start_ticks=sim.ticks();plugin_command={};
          plugin_running=true;auton.reset();
          notice=plugin_driver?"Driver code running: your controller drives opcontrol()   Y stops":
                               "Autonomous plug-in running";
        }catch(const std::exception& e){notice=std::string("Plug-in could not start: ")+e.what();}
        notice_until=glfwGetTime()+4;return;
      }
      if(!auton_program){
        notice="No autonomous routine loaded; start with --auton routines/NAME.json";
        notice_until=glfwGetTime()+3;return;
      }
      if(auton){auton.reset();notice="Autonomous stopped";}
      else {
        try{
          vexsim::AutonRunner checked(*auton_program,sim.state(),&sim.config());
          (void)checked;
        }catch(const std::exception& e){
          notice=std::string("Routine does not fit this robot: ")+e.what();
          notice_until=glfwGetTime()+5;return;
        }
        if(session_mode==SessionMode::Auton&&!reset_to_start())return;
        // A routine with a start block is placed before its first step here too,
        // so pressing Y gives the same run the headless mode does instead of one
        // that silently begins from wherever the robot was left standing.
        if(auton_program->start.set){
          try{
            sim.place_robot(auton_program->start.x_m,auton_program->start.y_m,
                            auton_program->start.heading_deg);
          }catch(const std::exception& e){
            notice=std::string("Start pose rejected: ")+e.what();
            notice_until=glfwGetTime()+5;return;
          }
        }
        try{
          auton=std::make_unique<vexsim::AutonRunner>(*auton_program,sim.state(),&sim.config());
          auton_last_time_s=sim.state().time_s;
          auton_finished=false;notice="Autonomous running: "+auton_program->name;
        }catch(const std::exception& e){
          notice=std::string("Routine does not fit this robot: ")+e.what();
          notice_until=glfwGetTime()+5;return;
        }
      }
      notice_until=glfwGetTime()+3;
    }
  }
  int pad{-1};                       // Active gamepad slot, or -1 for keyboard.
  GLFWgamepadstate previous_pad{};
  bool find_pad(){
    if(keyboard_only||v5||(v5_usb&&v5_usb->device_present())){pad=-1;return false;}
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
  std::array<double,4> keyboard_mechanisms(GLFWwindow* window) const {
    auto held=[&](size_t i){return glfwGetKey(window,sim.config().mechanism_keys[i])==GLFW_PRESS ? 1.0 : 0.0;};
    return {held(0)-held(1),held(2)-held(3),held(4)-held(5),held(6)-held(7)};
  }
  const char* input_source() const {
    if(keyboard_only)return "Keyboard";
    if(v5)return v5_frame.connected?"V5 Brain bridge":"V5 Brain waiting";
    if(v5_usb&&v5_usb->device_present())return v5_frame.connected?"V5 USB connected":"V5 USB waiting";
    if(pad>=0)return "Gamepad";
    return v5_usb&&!v5_usb->error().empty()?"Keyboard / V5 USB unavailable":"Keyboard";
  }
  // An unfocused window gets no key events from the OS, so whatever was held
  // when focus was lost would otherwise stay held forever and the robot would
  // drive away by itself. Neutral is the only safe reading, and the edge state
  // is dropped with it so the first press after the window comes back is not
  // eaten by a stale "already pressed".
  bool had_focus_{true};
  vexsim::Command neutral(){
    previous_pad={};previous_v5={};v5_frame={};
    driver.reset(sim.state());
    return vexsim::Command{};
  }
  // The V5 Controller that driver code reads, from whichever input this window
  // uses. A V5 Controller (Brain bridge or USB) is passed through and reports
  // its own dropouts. A gamepad maps by position names (bumpers L1/R1, triggers
  // L2/R2). The keyboard drives the left stick (forward, strafe) and right X
  // (turn), and its mechanism keys press the V5 buttons the profile binds to
  // them. Keyboard and gamepad count as a connected controller; an unfocused
  // window reads neutral, like a driver letting go.
  vexsim_controller_input driver_controller(GLFWwindow* window){
    if(scripted_controller)return *scripted_controller;
    vexsim_controller_input out{};
    if(code.open){out.connected=1;return out;} // typing in the panel never drives
    if(v5||(v5_usb&&v5_usb->device_present())){
      out.connected=v5_frame.connected;
      if(out.connected){for(int i=0;i<4;++i)out.analog[i]=v5_frame.sticks[i];out.buttons=v5_frame.buttons;}
      return out;
    }
    out.connected=1;
    if(!glfwGetWindowAttrib(window,GLFW_FOCUSED))return out;
    static const std::array<const char*,VEXSIM_CONTROLLER_BUTTONS> names{
      "l1","l2","r1","r2","y","b","x","a","up","down","left","right"};
    auto press=[&](const std::string& name){
      for(size_t i=0;i<names.size();++i)if(name==names[i])out.buttons|=1u<<i;
    };
    double stick[4]{};
    const auto keys=keyboard_axes(window);
    stick[1]=keys[0];stick[0]=keys[1];stick[2]=-keys[2]; // V5 right X is clockwise-positive
    const auto& controls=sim.config().controls;
    const std::array<const std::string*,8> slots{&controls.lift_up,&controls.lift_down,&controls.claw_up,
      &controls.claw_down,&controls.intake,&controls.eject,&controls.grip,&controls.release};
    for(size_t i=0;i<slots.size();++i)
      if(glfwGetKey(window,sim.config().mechanism_keys[i])==GLFW_PRESS)press(*slots[i]);
    for(const auto& binding:controls.actions)
      if(binding.key&&glfwGetKey(window,binding.key)==GLFW_PRESS)for(const auto& name:binding.buttons)press(name);
    GLFWgamepadstate state{};
    if(pad>=0&&glfwGetGamepadState(pad,&state)){
      const int axes[4]{GLFW_GAMEPAD_AXIS_LEFT_X,GLFW_GAMEPAD_AXIS_LEFT_Y,GLFW_GAMEPAD_AXIS_RIGHT_X,GLFW_GAMEPAD_AXIS_RIGHT_Y};
      for(int i=0;i<4;++i){
        const double value=state.axes[axes[i]]*(i%2?-1:1); // GLFW Y is down-positive
        if(std::abs(value)>std::abs(stick[i]))stick[i]=value;
      }
      for(const char* name:{"a","b","x","y","l1","r1","up","down","left","right"}){
        const int index=gamepad_button(name);
        if(index>=0&&state.buttons[index]==GLFW_PRESS)press(name);
      }
      if(state.axes[GLFW_GAMEPAD_AXIS_LEFT_TRIGGER]>.3)press("l2");
      if(state.axes[GLFW_GAMEPAD_AXIS_RIGHT_TRIGGER]>.3)press("r2");
    }
    for(int i=0;i<4;++i)out.analog[i]=int(std::lround(std::clamp(stick[i],-1.,1.)*127));
    return out;
  }
  vexsim::Command input(GLFWwindow* window,double dt){
    if(auton_editor_open||code.open)return neutral();
    const bool focused=glfwGetWindowAttrib(window,GLFW_FOCUSED)!=0;
    if(!focused){had_focus_=false;return neutral();}
    if(!had_focus_){had_focus_=true;return neutral();}
    if(v5_usb){v5_frame=v5_usb->poll();if(v5_usb->device_present())pad=-1;}
    else if(v5)v5_frame=v5->poll(glfwGetTime());
    // A controller unplugged mid-drive leaves its last button states behind in
    // previous_pad, so clear them with the slot rather than after reconnecting.
    if(pad>=0&&!glfwJoystickIsGamepad(pad)){pad=-1;previous_pad={};return neutral();}
    if(pad<0&&!keyboard_only)find_pad();
    std::array<double,3> axes=keyboard_axes(window);
    // Imported mechanisms are driven by name, so what the resolver needs is the
    // set of buttons actually down this tick rather than eight fixed slots.
    std::vector<std::string> held_buttons;
    std::vector<int> held_keys;
    std::vector<std::pair<std::string,double>> action_axes;
    for(const auto& binding:sim.config().controls.actions)
      if(binding.key&&glfwGetKey(window,binding.key)==GLFW_PRESS)held_keys.push_back(binding.key);
    std::array<bool,8> buttons{};
    for(size_t i=0;i<buttons.size();++i) buttons[i]=glfwGetKey(window,sim.config().mechanism_keys[i])==GLFW_PRESS;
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
        if(pressed(controls.recenter))key(paused&&!sim.config().cad_preview?GLFW_KEY_ENTER:GLFW_KEY_F);
        if(pressed("down"))key(GLFW_KEY_DOWN);
        if(pressed("up"))key(GLFW_KEY_UP);
        if(pressed("left"))key(GLFW_KEY_LEFT);
        if(pressed("right"))key(GLFW_KEY_RIGHT);
        previous_pad=state;
        axes=vexsim::select_driver_axes(axes,{read(controls.forward),read(controls.strafe),read(controls.turn)});
        auto down=[&](const std::string& name){
          if(name=="l2")return state.axes[GLFW_GAMEPAD_AXIS_LEFT_TRIGGER]>.3;
          if(name=="r2")return state.axes[GLFW_GAMEPAD_AXIS_RIGHT_TRIGGER]>.3;
          const int index=gamepad_button(name);
          return index>=0&&state.buttons[index]==GLFW_PRESS;
        };
        const std::array<bool,8> pad_buttons{down(controls.lift_up),down(controls.lift_down),
          down(controls.claw_up),down(controls.claw_down),down(controls.intake),down(controls.eject),
          down(controls.grip),down(controls.release)};
        for(size_t i=0;i<buttons.size();i+=2)
          if(!buttons[i]&&!buttons[i+1]){buttons[i]=pad_buttons[i];buttons[i+1]=pad_buttons[i+1];}
        for(const char* name:{"a","b","x","y","l1","r1","l2","r2","start","back","up","down","left","right"})
          if(down(name))held_buttons.push_back(name);
        for(const char* name:{"left_x","left_y","right_x","right_y","trigger_l","trigger_r"}){
          const int index=gamepad_axis(name);
          if(index>=0)action_axes.emplace_back(name,std::clamp<double>(state.axes[index],-1.,1.));
        }
      } else {pad=-1;previous_pad={};}
    }
    if(v5 || (v5_usb&&v5_usb->device_present())) {
      if(!keyboard_only) {
        const auto& c=sim.config().controls;
        auto pressed=[&](const std::string& name){return previous_v5.connected && vexsim::v5_button(v5_frame,name)&&!vexsim::v5_button(previous_v5,name);};
        if(pressed(c.brake))key(GLFW_KEY_B);
        if(pressed(c.reset))key(GLFW_KEY_R);
        if(pressed(c.pause))key(GLFW_KEY_P);
        if(pressed(c.recenter))key(paused&&!sim.config().cad_preview?GLFW_KEY_ENTER:GLFW_KEY_F);
        if(pressed("down"))key(GLFW_KEY_DOWN);
        if(pressed("up"))key(GLFW_KEY_UP);
        if(pressed("left"))key(GLFW_KEY_LEFT);
        if(pressed("right"))key(GLFW_KEY_RIGHT);
        axes=vexsim::select_driver_axes(axes,{vexsim::v5_axis(v5_frame,c.forward),vexsim::v5_axis(v5_frame,c.strafe),vexsim::v5_axis(v5_frame,c.turn)});
        const auto b=vexsim::v5_mechanisms(v5_frame,c);
        const std::array<bool,8> hardware{b.lift_up,b.lift_down,b.claw_up,b.claw_down,b.intake,b.eject,b.grip,b.release};
        for(size_t i=0;i<buttons.size();i+=2)
          if(!buttons[i]&&!buttons[i+1]){buttons[i]=hardware[i];buttons[i+1]=hardware[i+1];}
        if(held_buttons.empty())
          for(const char* name:{"a","b","x","y","l1","r1","l2","r2","start","back","up","down","left","right"})
            if(vexsim::v5_button(v5_frame,name))held_buttons.push_back(name);
        if(action_axes.empty())
          for(const char* name:{"left_x","left_y","right_x","right_y"})
            action_axes.emplace_back(name,vexsim::v5_axis(v5_frame,{name,false}));
      }
    }
    previous_v5=v5_frame;
    axes=vexsim::orient_drive_axes(axes,intake_forward);
    auto command=driver.shape(axes[0],axes[1],axes[2],sim.state(),dt);
    const auto m=vexsim::mechanism_command(sim.config().controls,{buttons[0],buttons[1],buttons[2],buttons[3],
      buttons[4],buttons[5],buttons[6],buttons[7]});
    command.lift=m.lift;command.claw=m.claw;command.wrist_pose=m.wrist_pose;
    command.intake=m.intake;command.gripper=m.gripper;command.toggle_roller=m.toggle_roller;
    command.actions=vexsim::resolve_actions(sim.config().controls,held_buttons,held_keys,action_axes);
    return command;
  }
};
App& app(GLFWwindow* w){return *static_cast<App*>(glfwGetWindowUserPointer(w));}
mjrRect menu_panel_bounds(int width,int height){
  const int w=std::min(width-48,620),h=470;return {(width-w)/2,(height-h)/2,w,h};
}
mjrRect setup_panel_bounds(int width,int height){
  const int w=std::min(width-40,800),h=std::min(height-32,620);
  return {(width-w)/2,(height-h)/2,w,h};
}
mjrRect setup_map_bounds(mjrRect panel){
  const int size=std::min(panel.height-184,panel.width-308);
  return {panel.left+24,panel.bottom+94,size,size};
}
mjrRect saved_panel_bounds(int width,int height,size_t rows){
  const int w=std::min(width-48,580),h=std::min(height-48,118+int(std::max<size_t>(rows,1))*50);
  return {(width-w)/2,(height-h)/2,w,h};
}
size_t saved_visible_rows(mjrRect panel,size_t rows){return std::min(rows,size_t(std::max(0,(panel.height-118)/50)));}
mjrRect saved_row_bounds(mjrRect panel,size_t row){
  return {panel.left+20,panel.bottom+panel.height-104-int(row)*50,panel.width-40,44};
}
// The Saved Autons button takes the start-requirements slot in Auton Sim setup.
mjrRect saved_button_bounds(mjrRect setup,mjrRect map){
  const int side=map.left+map.width+22;
  return {side,map.bottom+map.height-178,setup.left+setup.width-side-24,44};
}
void key_callback(GLFWwindow* w,int key,int,int action,int mods){
  auto& a=app(w);
  if(a.code.open&&!a.auton_editor_open){
    if(action==GLFW_RELEASE)return;
    if(key==GLFW_KEY_F8&&action==GLFW_PRESS){a.code_request(a.code.key(GLFW_KEY_ESCAPE,0,glfwGetTime()));return;}
    a.code_request(a.code.key(key,mods,glfwGetTime()));return;
  }
  if(action!=GLFW_PRESS)return;
  if(key==GLFW_KEY_F8&&!a.auton_editor_open){a.open_code(a.saved_active>=0?a.saved_active:int(a.saved_cursor));return;}
  if(key==GLFW_KEY_ESCAPE&&!app(w).auton_editor_open&&!app(w).saved_open&&app(w).saved_build_title.empty()&&
     !(app(w).ready_screen&&app(w).setup_stage!=App::SetupStage::Mode))
    glfwSetWindowShouldClose(w,1);
  else app(w).key(key);
}
void char_callback(GLFWwindow* w,unsigned int codepoint){
  auto& a=app(w);
  if(a.code_skip_char){a.code_skip_char=false;return;}
  if(a.code.open&&!a.auton_editor_open)a.code.character(codepoint);
}
void menu_click_callback(GLFWwindow* window,int button,int action,int){
  if(button!=GLFW_MOUSE_BUTTON_LEFT||action!=GLFW_PRESS)return;
  auto& a=app(window);
  if(a.code.open){
    int width,height;glfwGetWindowSize(window,&width,&height);
    double x,y;glfwGetCursorPos(window,&x,&y);
    if(codeui::click(a.code,width,height,x,height-y,glfwGetTime()))return;
  }if(!a.paused||a.show_help||a.show_telemetry||a.auton_editor_open||a.sim.config().cad_preview)return;
  int width,height;glfwGetWindowSize(window,&width,&height);
  double x,y;glfwGetCursorPos(window,&x,&y);y=height-y;
  const auto panel=menu_panel_bounds(width,height);
  const auto inside=[&](mjrRect r){return x>=r.left&&x<=r.left+r.width&&y>=r.bottom&&y<=r.bottom+r.height;};
  if(a.saved_open){
    const auto list=saved_panel_bounds(width,height,a.saved_autons.size());
    for(size_t i=0;i<saved_visible_rows(list,a.saved_autons.size());++i)
      if(inside(saved_row_bounds(list,i))){a.saved_cursor=i;a.saved_driver_request=false;a.launch_saved(i);return;}
    if(!inside(list))a.close_saved();
    return;
  }
  if(a.ready_screen&&a.setup_stage!=App::SetupStage::Mode){
    const auto setup=setup_panel_bounds(width,height),map=setup_map_bounds(setup);
    if(a.session_mode==App::SessionMode::Auton&&inside(saved_button_bounds(setup,map))){a.open_saved();return;}
    if(inside({setup.left+24,setup.bottom+20,146,48})){a.back_setup();return;}
    if(inside({setup.left+setup.width-254,setup.bottom+20,230,48})){a.begin_selected();return;}
    if(!inside(map))return;
    const double u=std::clamp((x-map.left)/map.width,0.,1.);
    const double v=std::clamp((y-map.bottom)/map.height,0.,1.);
    if(a.setup_stage==App::SetupStage::Quadrant){
      const double dx=u-.5,dy=v-.5;
      if(std::abs(dx)+std::abs(dy)<.16){
        a.notice="Midfield is between the four start quadrants";
        a.notice_until=glfwGetTime()+3;return;
      }
      a.choose_quadrant(std::abs(dx)>std::abs(dy)?
        (dx>0?vexsim::StartQuadrant::R2:vexsim::StartQuadrant::B2):
        (dy>0?vexsim::StartQuadrant::B1:vexsim::StartQuadrant::R1));
    }else if(a.setup_stage==App::SetupStage::Position){
      const bool horizontal=a.start_wall==vexsim::StartWall::West||a.start_wall==vexsim::StartWall::East;
      a.choose_wall_position(a.start_wall,std::clamp(horizontal?1-u:v,0.,1.));
    }else if(a.setup_stage==App::SetupStage::Heading){
      const auto pose=a.selected_start();
      const double half=a.sim.config().field_side_m/2;
      const double robot_x=map.left+(-pose.y_m/half+1)*map.width/2;
      const double robot_y=map.bottom+(pose.x_m/half+1)*map.height/2;
      if(std::hypot(x-robot_x,y-robot_y)>12)
        a.choose_heading(std::atan2(-(y-robot_y),-(x-robot_x))*180/vexsim::pi);
    }
    return;
  }
  const int half=(panel.width-60)/2, third=(panel.width-64)/3;
  if(a.ready_screen&&inside({panel.left+24,panel.bottom+250,third,54}))a.choose_mode(App::SessionMode::Practice);
  else if(a.ready_screen&&inside({panel.left+24+third+8,panel.bottom+250,third,54}))a.choose_mode(App::SessionMode::Skills);
  else if(a.ready_screen&&inside({panel.left+24+2*(third+8),panel.bottom+250,third,54}))a.choose_mode(App::SessionMode::Auton);
  else if(inside({panel.left+24,panel.bottom+26,panel.width-48,54}))a.key(GLFW_KEY_ENTER);
  else if(inside({panel.left+24,panel.bottom+105,half,40}))a.key(GLFW_KEY_F1);
  else if(inside({panel.left+panel.width-24-half,panel.bottom+105,half,40}))a.key(GLFW_KEY_T);
}
void cursor_callback(GLFWwindow* w,double x,double y){
  auto& a=app(w);int width,height;glfwGetWindowSize(w,&width,&height);
  const double dx=x-a.mouse_x,dy=y-a.mouse_y;a.mouse_x=x;a.mouse_y=y;
  if(height<=0 || width<=0)return;
  if(a.code.open&&codeui::inside(codeui::layout(width,height).panel,x,height-y))return;
  const bool left=glfwGetMouseButton(w,GLFW_MOUSE_BUTTON_LEFT)==GLFW_PRESS;
  const bool right=glfwGetMouseButton(w,GLFW_MOUSE_BUTTON_RIGHT)==GLFW_PRESS;
  const bool middle=glfwGetMouseButton(w,GLFW_MOUSE_BUTTON_MIDDLE)==GLFW_PRESS;
  if(a.paused)return;
  if(!left&&!right&&!middle)return;
  const int action=right?mjMOUSE_MOVE_V:middle?mjMOUSE_ZOOM:mjMOUSE_ROTATE_V;
  // Rotating or panning the station view enters free orbit; T restores the fixed
  // eye. A middle-drag zoom is not a look-around, so it stays in the station view.
  if(a.view==App::View::Driver&&action!=mjMOUSE_ZOOM)a.view=App::View::Orbit;
  // Camera rotation/panning in explicit world units.
  if(!a.third_person)a.orbit_auto=false;
  if(action==mjMOUSE_ROTATE_V){if(a.third_person)a.chase.orbit(dx,dy);else {a.camera.azimuth-=dx*.3;a.camera.elevation=std::clamp(a.camera.elevation-dy*.3,-89.9,-5.0);}}
  else if(action==mjMOUSE_ZOOM){if(a.third_person)a.chase.zoom(dy*.01);else a.camera.distance=std::clamp(a.camera.distance*std::exp(dy*.01),.5,20.0);}
  else {a.view=App::View::Orbit;a.third_person=false;a.camera.lookat[0]-=dx/height*a.camera.distance;a.camera.lookat[1]+=dy/height*a.camera.distance;}
}
void scroll_callback(GLFWwindow* w,double,double y){auto& a=app(w);
  if(a.code.open){int width,height;glfwGetWindowSize(w,&width,&height);
    if(codeui::scroll(a.code,width,height,a.mouse_x,height-a.mouse_y,y))return;}if(!a.third_person)a.orbit_auto=false;if(a.third_person)a.chase.zoom(-y*.1);else a.camera.distance=std::clamp(a.camera.distance*std::exp(-y*.1),.5,20.0);}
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
    if(argc<2)throw std::runtime_error("Usage: vex-sim PROFILE [--auton=routines/NAME.json|--auton-plugin=LIBRARY] [--smoke|--skills] [--driver-view] [--overlap-render] [--high-quality|--fast-lighting]");
    std::string v5_port,audit_dir;
    std::string auton_path,auton_plugin_path;
    bool driver_plugin=false,smoke_driver=false;
    int window_w=0,window_h=0;
    bool smoke_saved=false,smoke_code=false,no_vsync=false,smoke_mode_switch=false,smoke_fullscreen=false;std::filesystem::path smoke_code_dir;
    bool smoke_field=false,smoke=false,smoke_menu=false,smoke_plugin=false,smoke_resize=false,skills_mode=false,high_quality=false,fast_lighting=false,serial_physics=false,show_smoke=false,controls_open=false,telemetry_open=false,native_resolution=false,large_window=false,uncapped=false,station_view=false,overlap_render=false;
    for(int i=2;i<argc;++i){const std::string arg=argv[i];
      if(arg=="--v5-port"){
        if(++i>=argc)throw std::runtime_error("--v5-port requires the Brain user serial tty; see docs/V5_CONTROLLER.md");
        v5_port=argv[i];
      }
      else if(arg=="--audit-poses"){
        if(++i>=argc)throw std::runtime_error("--audit-poses requires an output directory");
        audit_dir=argv[i];
      }
      else if(arg=="--smoke")smoke=true;
      else if(arg=="--smoke-menu"){smoke=true;smoke_menu=true;}
      else if(arg=="--smoke-field"){smoke=true;smoke_field=true;}
      else if(arg=="--smoke-resize"){smoke=true;smoke_resize=true;}
      else if(arg=="--smoke-fullscreen"){smoke=true;smoke_resize=true;smoke_fullscreen=true;}
      else if(arg=="--controls")controls_open=true;
      else if(arg=="--telemetry")telemetry_open=true;
      else if(arg=="--skills")skills_mode=true;
      else if(arg=="--high-quality")high_quality=true;
      else if(arg=="--fast-lighting")fast_lighting=true;
      else if(arg=="--serial-physics")serial_physics=true;
      else if(arg=="--show-smoke")show_smoke=true;
      else if(arg=="--native-resolution")native_resolution=true;
      else if(arg=="--large-window")large_window=true;
      else if(arg.rfind("--window=",0)==0){
        // Window size in points, for layout checks at a chosen aspect: --window=1600x900.
        if(std::sscanf(arg.c_str()+9,"%dx%d",&window_w,&window_h)!=2||window_w<760||window_h<560||window_w>3840||window_h>2400)
          throw std::runtime_error("--window takes WIDTHxHEIGHT in points, at least 760x560");
      }
      else if(arg=="--driver-view")station_view=true;
      else if(arg=="--overlap-render")overlap_render=true;
      else if(arg=="--uncapped")uncapped=true;
      else if(arg=="--no-vsync")no_vsync=true;
      else if(arg=="--bitmap-text")ui::bitmap_text()=true; // comparison: MuJoCo glBitmap text // diagnostic: frame cost without waiting for the display
      else if(arg.rfind("--auton=",0)==0)auton_path=arg.substr(8);
      else if(arg.rfind("--auton-plugin=",0)==0)auton_plugin_path=arg.substr(15);
      else if(arg.rfind("--driver-plugin=",0)==0){auton_plugin_path=arg.substr(16);driver_plugin=true;}
      else if(arg=="--smoke-driver"){smoke=true;smoke_driver=true;}
      else if(arg=="--smoke-plugin"){smoke=true;smoke_plugin=true;}
      else if(arg=="--smoke-plugin-menu"){smoke=true;smoke_plugin=true;smoke_menu=true;}
      else if(arg=="--smoke-saved"){smoke=true;smoke_saved=true;}
      else if(arg=="--smoke-mode-switch"){smoke=true;smoke_mode_switch=true;}
      else if(arg.rfind("--smoke-code=",0)==0){smoke=true;smoke_code=true;smoke_code_dir=arg.substr(13);}
      else throw std::runtime_error("Unknown option: "+arg);
    }
    if(high_quality&&fast_lighting)throw std::runtime_error("Choose either --high-quality or --fast-lighting");
    if(!auton_path.empty()&&!auton_plugin_path.empty())
      throw std::runtime_error("Choose either --auton=ROUTINE or --auton-plugin=LIBRARY");
    // Unthrottled frames into a multisampled window stall the AMD driver for seconds per
    // frame (found while profiling Step 12); --no-vsync is a single-sample diagnostic.
    if(no_vsync&&(high_quality||native_resolution))throw std::runtime_error("--no-vsync is a diagnostic for the balanced single-sample window; drop --high-quality/--native-resolution");
    if(smoke_plugin&&auton_plugin_path.empty())throw std::runtime_error("--smoke-plugin needs --auton-plugin=LIBRARY");
    if(smoke_driver&&!driver_plugin)throw std::runtime_error("--smoke-driver needs --driver-plugin=LIBRARY");
    auto config=vexsim::load_config(argv[1]);
    config.shadow_map_size=high_quality?2048:1024;
    if(config.has_field&&config.claw.enabled)
      vexsim::add_override_preloads(config.field);
    // Keep the practice field intact. The startup picker can switch between it
    // and the actual RSC4 Skills inventory without changing the robot profile.
    const auto practice_config=config;
    if(skills_mode&&config.has_field){
      config.field=vexsim::override_skills_field(std::move(config.field));
      if(config.claw.enabled)vexsim::add_override_preloads(config.field);
    }
    vexsim::Simulation sim(std::move(config));
    sim.select_preload(skills_mode?sim.config().field.skills_alliance:"red");
    App a(sim,v5_port);Resources r;a.lighting=fast_lighting?0:high_quality?2:1;a.low_latency=!overlap_render;if(station_view)a.driver_view();a.native_resolution=high_quality||native_resolution;a.show_help=controls_open&&!telemetry_open;a.show_telemetry=telemetry_open;
    a.auton_draft_file=std::filesystem::current_path()/"routines/draft-auton.json";
    a.repo_root=std::filesystem::current_path();
    a.profile_path=std::filesystem::absolute(argv[1]);
    a.ready_screen=(!smoke||smoke_menu||smoke_saved||smoke_mode_switch)&&audit_dir.empty()&&!sim.config().cad_preview;
    if(a.ready_screen)a.paused=true;
    glfwSetErrorCallback([](int code,const char* message){std::cerr<<"GLFW "<<code<<": "<<message<<'\n';});
    if(!glfwInit())throw std::runtime_error("GLFW initialization failed; run from a macOS desktop session");
    mjcb_time=glfwGetTime;
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR,2);glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR,1);
    // Balanced mode keeps the CAD and limits Retina pixel cost; native/HQ modes
    // can use window MSAA because they never scale an offscreen scene into it.
    // The balanced renderer blits a smaller, single-sample scene into the
    // window when it grows past 1.2 MP. OpenGL cannot blit from that buffer to
    // a multisampled default framebuffer: on macOS the blit silently fails and
    // leaves MuJoCo's bright-red clear color across the field. Keep both sides
    // single-sample; native/high-quality modes render directly to their MSAA
    // windows and do not use the scaling blit.
    glfwWindowHint(GLFW_SAMPLES,high_quality?4:native_resolution?2:0);
    // Smoke and benchmark runs are automated checks, not something to watch. They
    // render offscreen so they never steal focus from whatever you are doing, and
    // still read back their framebuffer. --show-smoke opens the window to watch one.
    glfwWindowHint(GLFW_VISIBLE,((smoke&&!show_smoke)||!audit_dir.empty())?GLFW_FALSE:GLFW_TRUE);
#ifdef __APPLE__
    // Text and controls draw at the display's real pixel density. The balanced
    // renderer below still caps the 3D scene at the window's point area, so a
    // Retina window costs the scene nothing extra.
    glfwWindowHint(GLFW_COCOA_RETINA_FRAMEBUFFER,GLFW_TRUE);
#endif
    const auto title="VEX V5 Simulator — "+sim.config().name;
    r.window=glfwCreateWindow(1200,800,title.c_str(),nullptr,nullptr);
    if(!r.window)throw std::runtime_error("Could not create OpenGL window");
    glfwSetWindowSizeLimits(r.window,760,560,GLFW_DONT_CARE,GLFW_DONT_CARE);
    if(large_window)glfwSetWindowSize(r.window,1600,1000);
    if(window_w)glfwSetWindowSize(r.window,window_w,window_h);
    if(smoke&&(controls_open||smoke_menu)&&!large_window&&!window_w)glfwSetWindowSize(r.window,760,560);
    const bool smoke_visible=show_smoke||!smoke;
    if(audit_dir.empty()&&(!smoke||show_smoke))glfwFocusWindow(r.window);
    glfwMakeContextCurrent(r.window);glfwSwapInterval(no_vsync?0:1);
    if(smoke)std::cout<<"GL renderer: "<<reinterpret_cast<const char*>(glGetString(GL_RENDERER))<<"\n";glfwSetWindowUserPointer(r.window,&a);
    glfwSetKeyCallback(r.window,key_callback);glfwSetMouseButtonCallback(r.window,menu_click_callback);glfwSetCursorPosCallback(r.window,cursor_callback);glfwSetScrollCallback(r.window,scroll_callback);glfwSetCharCallback(r.window,char_callback);
    mjv_makeScene(sim.model(),&r.scene,5000);mjr_makeContext(sim.model(),&r.context,high_quality?mjFONTSCALE_200:mjFONTSCALE_100);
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
    if(!audit_dir.empty() && !sim.config().bodies.empty()) {
      // Pose audit for an imported robot. The 1516X audit below drives its own lift
      // and wrist by name; this one knows nothing about the mechanism and drives
      // whatever the profile declared, to rest, halfway, both stops and a combined
      // pose where neighbouring joints go opposite ways. Each pose is checked for
      // settling, for every body still being somewhere sane, and for the bodies that
      // should have moved having actually moved -- a body left welded to the chassis
      // renders perfectly at rest and is wrong everywhere else.
      if(sim.config().cad_preview)throw std::runtime_error("Pose audit needs a driveable profile, not a CAD preview");
      std::filesystem::create_directories(audit_dir);
      const auto& bodies=sim.config().bodies;
      std::vector<int> ids;
      for(const auto& body:bodies){
        const int id=mj_name2id(sim.model(),mjOBJ_BODY,body.name.c_str());
        if(id<0)throw std::runtime_error("imported body missing from the model: "+body.name);
        ids.push_back(id);
      }
      const auto where=[&](size_t i){
        const auto* p=sim.data()->xpos+3*ids[i];
        return std::array<double,3>{p[0],p[1],p[2]};
      };
      const std::array<const char*,5> names{"rest","halfway","at-minimum","at-maximum","combined"};
      std::vector<std::array<double,3>> rest_pose,max_pose;
      std::vector<std::array<double,9>> rest_rotations,max_rotations;
      const double floor_z=-.01;
      for(size_t pose=0;pose<names.size();++pose){
        vexsim::Command command;
        for(size_t i=0;i<bodies.size();++i){
          const auto& body=bodies[i];
          if(body.command.empty())continue;
          // A joint with hold off has no pose to ask for -- a roller spins, it does not
          // sit at an angle -- so it is jogged and judged on having turned at all.
          if(!body.hold){
            command.actions.push_back({body.command,pose==2?-1.0:1.0,false,0});
            continue;
          }
          const double target=pose==0?body.start
                             :pose==1?(body.min+body.max)/2
                             :pose==2?body.min
                             :pose==3?body.max
                             :(i%2?body.min:body.max);
          command.actions.push_back({body.command,0,true,target});
        }
        // Long enough for the slowest joint in the profile to cross its whole travel
        // at free speed, four times over, which is the same budget the headless
        // mechanisms sweep uses.
        double budget=2;
        for(const auto& body:bodies){
          if(body.command.empty())continue;
          const double rate=body.cartridge_rpm/60*std::abs(body.output_per_motor_rev)*(body.joint=="slide"?1:360);
          budget=std::max(budget,std::min(30.,4*(body.max-body.min)/rate));
        }
        for(int tick=0;tick<int(budget/sim.config().timestep_s);++tick)sim.step(command);
        const auto state=sim.state();
        for(size_t i=0;i<bodies.size();++i){
          const auto& body=bodies[i];
          const auto point=where(i);
          for(double v:point)if(!std::isfinite(v))
            throw std::runtime_error("pose "+std::string(names[pose])+": "+body.name+" has no finite position");
          if(point[2]<floor_z)
            throw std::runtime_error("pose "+std::string(names[pose])+": "+body.name+" is below the tiles");
          if(std::hypot(point[0]-state.x_m,point[1]-state.y_m)>1.)
            throw std::runtime_error("pose "+std::string(names[pose])+": "+body.name+" is more than a metre from the robot");
          if(body.command.empty()||!body.hold)continue;
          const double target=pose==0?body.start
                             :pose==1?(body.min+body.max)/2
                             :pose==2?body.min
                             :pose==3?body.max
                             :(i%2?body.min:body.max);
          const double reached=state.joints[i].position;
          const double tolerance=.05*(body.max-body.min);
          // A piston has two poses, not a range: it is judged on reaching the end the
          // request selects, which for halfway is either one.
          if(body.actuator=="pneumatic"){
            const bool extended=target>(body.min+body.max)/2;
            if(std::abs(reached-(extended?body.max:body.min))>tolerance&&
               !(pose==1&&std::min(std::abs(reached-body.min),std::abs(reached-body.max))<=tolerance))
              throw std::runtime_error("pose "+std::string(names[pose])+": piston "+body.name+" settled at "
                +std::to_string(reached)+", at neither requested end");
            continue;
          }
          if(std::abs(reached-target)>tolerance)
            throw std::runtime_error("pose "+std::string(names[pose])+": "+body.name+" settled at "
              +std::to_string(reached)+" against a requested "+std::to_string(target));
        }
        std::vector<std::array<double,3>> here;
        std::vector<std::array<double,9>> orientations;
        for(size_t i=0;i<bodies.size();++i){
          here.push_back(where(i));
          std::array<double,9> matrix{};
          for(int k=0;k<9;++k)matrix[k]=sim.data()->xmat[9*ids[i]+k];
          orientations.push_back(matrix);
        }
        if(pose==0){rest_pose=here;rest_rotations=orientations;}
        if(pose==3){max_pose=here;max_rotations=orientations;}
        a.third_person=false;a.camera.type=mjCAMERA_FREE;
        a.camera.lookat[0]=state.x_m;a.camera.lookat[1]=state.y_m;a.camera.lookat[2]=.3;
        a.camera.azimuth=35;a.camera.elevation=-17;a.camera.distance=1.65;
        glfwPollEvents();
        int width,height;glfwGetFramebufferSize(r.window,&width,&height);
        r.scene.flags[mjRND_SHADOW]=0;r.scene.flags[mjRND_REFLECTION]=0;
        mjv_updateScene(sim.model(),sim.render_data(),&a.options,nullptr,&a.camera,mjCAT_ALL,&r.scene);
        mjr_render({0,0,width,height},&r.scene,&r.context);
        const auto path=(std::filesystem::path(audit_dir)/(std::string(names[pose])+".ppm")).string();
        save_frame(r.context,width,height,path.c_str());glfwSwapBuffers(r.window);
        // The same pose from behind and from the side: a part left on the wrong body
        // can hide behind the mechanism from any single viewpoint.
        for(const auto& [suffix,azimuth,elevation,distance,target_z]:{std::tuple{"-back",215.,-17.,1.65,.3},
                                                                     std::tuple{"-side",125.,-8.,1.65,.3},
                                                                     std::tuple{"-close",300.,-25.,.75,.15}}){
          a.camera.azimuth=azimuth;a.camera.elevation=elevation;a.camera.distance=distance;a.camera.lookat[2]=target_z;
          mjv_updateScene(sim.model(),sim.render_data(),&a.options,nullptr,&a.camera,mjCAT_ALL,&r.scene);
          mjr_render({0,0,width,height},&r.scene,&r.context);
          const auto view=(std::filesystem::path(audit_dir)/(std::string(names[pose])+suffix+".ppm")).string();
          save_frame(r.context,width,height,view.c_str());glfwSwapBuffers(r.window);
        }
        std::cout<<"PASS pose "<<names[pose]<<": ";
        for(size_t i=0;i<bodies.size();++i)
          std::cout<<bodies[i].name<<'='<<state.joints[i].position<<(bodies[i].joint=="slide"?"m ":"deg ");
        std::cout<<path<<'\n';
      }
      // A driven body has to be in a different pose at its maximum than at rest.
      // Position alone is not the test: a hinge's body origin sits on its own pivot
      // and never translates, so a turret welded to the chassis would pass. A hinge
      // is judged on its orientation and a slide on its position, which is what each
      // one actually changes. This is the check that catches geometry the mapper
      // assigned to a moving body but the model left on the frame.
      for(size_t i=0;i<bodies.size();++i){
        if(bodies[i].command.empty())continue;
        double change=0;const char* units;
        if(bodies[i].joint=="slide"){
          change=1000*std::hypot(std::hypot(max_pose[i][0]-rest_pose[i][0],
                                            max_pose[i][1]-rest_pose[i][1]),
                                 max_pose[i][2]-rest_pose[i][2]);
          units="mm of travel";
          if(change<1)throw std::runtime_error("body "+bodies[i].name+" does not move between rest and its maximum");
        }else{
          // Angle between the two orientations, from the trace of R_rest^T R_max.
          double trace=0;
          for(int r=0;r<3;++r)for(int c=0;c<3;++c)trace+=rest_rotations[i][3*r+c]*max_rotations[i][3*r+c];
          change=180/vexsim::pi*std::acos(std::clamp((trace-1)/2,-1.,1.));
          units="degrees of rotation";
          // A roller whose travel is a whole number of turns ends where it started, by
          // design; the mechanisms proof checks that it actually spins.
          const double turns=std::abs(bodies[i].max-bodies[i].start)/360;
          if(turns>=.99&&std::abs(turns-std::round(turns))<.01){
            std::cout<<"     "<<bodies[i].name<<" spins whole turns; its rest and maximum poses match by design\n";
            continue;
          }
          if(change<1)throw std::runtime_error("body "+bodies[i].name+" does not turn between rest and its maximum");
        }
        std::cout<<"     "<<bodies[i].name<<" changed by "<<change<<' '<<units<<" between rest and maximum\n";
      }
      return 0;
    }
    if(!audit_dir.empty()) {
      if(!sim.config().lift.enabled||!sim.config().claw.enabled||sim.config().cad_preview)
        throw std::runtime_error("Pose audit requires an articulated robot");
      std::filesystem::create_directories(audit_dir);
      const int stage=mj_name2id(sim.model(),mjOBJ_JOINT,"lift_stage1_slide");
      const std::array<const char*,5> names{"lowered","mid-lift","raised-parallel","raised-match-loading","lowered-again"};
      const double travel=sim.config().lift.travel_m;
      const std::array<double,5> heights{0,travel/2,travel,travel,0};
      const std::array<vexsim::WristPose,5> poses{vexsim::WristPose::Perpendicular,vexsim::WristPose::Perpendicular,
        vexsim::WristPose::Parallel,vexsim::WristPose::MatchLoading,vexsim::WristPose::Perpendicular};
      const std::array<double,5> angles{-90,-90,0,10,-90};
      for(size_t i=0;i<names.size();++i) {
        for(int tick=0;tick<int(8/sim.config().timestep_s);++tick) {
          vexsim::Command cmd;cmd.wrist_pose=poses[i];
          const double error=heights[i]-sim.state().mechanisms.lift_height_m;
          cmd.lift=error>.003?1:error<-.003?-1:0;sim.step(cmd);
        }
        const auto state=sim.state();
        if(std::abs(state.mechanisms.lift_height_m-heights[i])>.015||std::abs(state.mechanisms.claw_angle_deg-angles[i])>2)
          throw std::runtime_error(std::string("Motor-driven pose did not settle: ")+names[i]);
        if(stage>=0&&std::abs(sim.data()->qpos[sim.model()->jnt_qposadr[stage]]-state.mechanisms.lift_height_m/2)>.002)
          throw std::runtime_error("Cascade intermediate stage lost its 1:2 deployment");
        a.third_person=false;a.camera.type=mjCAMERA_FREE;
        a.camera.lookat[0]=state.x_m;a.camera.lookat[1]=state.y_m;a.camera.lookat[2]=.35+heights[i]/2;
        a.camera.azimuth=35;a.camera.elevation=-17;a.camera.distance=1.65;
        glfwPollEvents();
        int width,height;glfwGetFramebufferSize(r.window,&width,&height);
        r.scene.flags[mjRND_SHADOW]=0;r.scene.flags[mjRND_REFLECTION]=0;
        mjv_updateScene(sim.model(),sim.render_data(),&a.options,nullptr,&a.camera,mjCAT_ALL,&r.scene);
        mjr_render({0,0,width,height},&r.scene,&r.context);
        const auto path=(std::filesystem::path(audit_dir)/(std::string(names[i])+".ppm")).string();
        save_frame(r.context,width,height,path.c_str());glfwSwapBuffers(r.window);
        std::cout<<"PASS pose "<<names[i]<<": lift="<<state.mechanisms.lift_height_m<<"m wrist="<<state.mechanisms.claw_angle_deg<<"deg "<<path<<'\n';
      }
      return 0;
    }
    // Keep the accuracy status visible; the profile lists the unmeasured parameters.
    if(!auton_path.empty()){
      a.auton_program=std::make_unique<vexsim::AutonProgram>(vexsim::load_auton(auton_path));
      std::cout<<"Autonomous routine loaded: "<<a.auton_program->name<<" ("
               <<a.auton_program->steps.size()<<" steps). Press Y to run it.\n";
      if(a.auton_program->start.set)
        std::cout<<"  it places the robot at "<<a.auton_program->start.x_m<<", "
                 <<a.auton_program->start.y_m<<" m facing "<<a.auton_program->start.heading_deg
                 <<" deg when it starts.\n";
    }
    if(!auton_plugin_path.empty()){
      a.external_auton=std::make_unique<vexsim::ExternalAuton>(auton_plugin_path,sim.config());
      a.plugin_selected=true;a.plugin_driver=driver_plugin;
      if(driver_plugin&&!a.external_auton->supports_driver())
        throw std::runtime_error(auton_plugin_path+" has no driver-control extension");
      if(driver_plugin)std::cout<<"Driver code loaded: "<<auton_plugin_path
               <<". Start driving, then press Y to run opcontrol() from your controller.\n";
      else std::cout<<"Desktop autonomous plug-in loaded: "<<auton_plugin_path
               <<". Choose Auton Simulator or press Y to run it.\n";
      if(smoke_plugin&&!smoke_menu)a.key(GLFW_KEY_Y);
    }
    if(smoke_field)a.orbit();
    a.skills=skills_mode;
    a.session_mode=skills_mode?App::SessionMode::Skills:App::SessionMode::Practice;
    a.skills_remaining_s=sim.config().has_field?sim.config().field.skills_duration_s:60;
    if(skills_mode){
      if(!sim.config().has_field)throw std::runtime_error("--skills needs a profile with a field_file");
      if(sim.config().cad_preview)throw std::runtime_error("--skills needs a driveable profile, not a CAD preview");
      if(sim.config().field.game=="Override")std::cout<<"Override v2.0 RSC4 Skills inventory and Loader access; score remains a practice placement diagnostic.\n";
      std::cout<<"Driver skills: "<<a.skills_remaining_s<<" s for the "<<sim.config().field.skills_alliance
        <<" alliance. The clock starts on your first input; R resets the run.\n";
    }
    // Data ownership while a physics task is outstanding: the task is the only
    // writer of live mjData and of Simulation's own step state. The main thread
    // reads only the prepared scene plus State copied before the launch, and the
    // few live members step() never writes (brake, piece_active). Everything that
    // mutates the simulation - key callbacks, reset, Loader insertion, single
    // step - runs after finish_physics(), so at most one task exists at a time.
    std::unique_ptr<vexsim::FrameWorker> worker;
    if(!serial_physics)worker=std::make_unique<vexsim::FrameWorker>();
    // Code panel trace samples, taken inside the physics loop at exact ticks so the
    // trace of a run does not depend on the frame rate.
    struct TraceSample {double time_s;vexsim::State state;vexsim::Command command;};
    struct PhysicsFrame {double remainder,seconds,input_age;
      vexsim::Command plugin_command;int plugin_event{};std::string plugin_error;
      vexsim::State plugin_end;std::vector<TraceSample> trace;}; // event: 1 finished (state at that tick), 2 failed
    // Per-frame samples, not just running means: a mean hides the stalls a driver
    // actually feels. The first frames are excluded because they carry one-time
    // texture upload, shader compilation and page-in costs.
    struct FrameSample {double frame,physics,render,swap,copy,scene,graphics{},state_age{},input_age{},input_to_present{};};
    std::vector<FrameSample> samples;samples.reserve(4096);
    constexpr int warmup_frames=30;
    double physics_total=0,render_total=0,swap_total=0,copy_total=0,scene_total=0;int measured_frames=0;
    double frame_physics=0,frame_render=0,frame_swap=0,frame_copy=0,frame_scene=0,frame_input_present=0;
    int last_scene_width=0,last_scene_height=0,last_width=0,last_height=0;
    // The setup picker pauses the model. Retain its offscreen 3D image while
    // the UI changes, instead of submitting the full CAD on every menu frame.
    bool setup_scene_cached=false;
    int setup_scene_width=0,setup_scene_height=0,setup_scene_lighting=-1;
    bool setup_scene_collision_shapes=false;
    mjvCamera setup_scene_camera{};
    double previous=glfwGetTime(),fps_start=previous;const double smoke_start=previous;int frames=0;bool smoke_checked=false,resize_requested=false,resize_verified=false,plugin_finished=false,plugin_failed=false;int smoke_editor_state=0,smoke_setup_state=0,smoke_plugin_setup_state=0,smoke_saved_state=0,smoke_code_state=0;bool smoke_saved_building_frame=false;int smoke_driver_state=0;vexsim::State smoke_driver_start;vexsim::State smoke_saved_end,plugin_end;double smoke_saved_frame=0;std::array<bool,3> captured_help{};
    bool model_skills=skills_mode;
    std::future<std::unique_ptr<vexsim::Simulation>> rebuild;bool rebuild_skills{};double rebuild_started{};
    while(!glfwWindowShouldClose(r.window)){
      const double now=glfwGetTime(),elapsed=now-previous;previous=now;glfwPollEvents();
      if(smoke_resize&&!resize_requested&&measured_frames>=30){
        if(smoke_fullscreen){
          // macOS full screen, exactly as the window's green button does it (a Space at
          // the display's Retina resolution), not GLFW's exclusive mode, which switches
          // the display to a non-Retina mode no driver uses.
          id window=glfwGetCocoaWindow(r.window);
          reinterpret_cast<void(*)(id,SEL,id)>(objc_msgSend)(window,sel_registerName("toggleFullScreen:"),nullptr);
          std::cout<<"native full screen requested\n";
        }else glfwSetWindowSize(r.window,1600,1000);
        resize_requested=true;
      }
      if(a.mode_rebuild_requested&&a.skills==model_skills&&!rebuild.valid())a.mode_rebuild_requested=false;
      else if(a.mode_rebuild_requested&&!rebuild.valid()){
        // Build before replacing the live model, so a bad profile leaves the
        // current session usable. The build runs on a worker: compiling a large CAD
        // model takes ~40 s when it is not in the model cache (1516X tank, 2026-11-09),
        // and doing it here froze the window for that long. App and DriverInput
        // reference `sim` itself; moving the new Simulation into it keeps those
        // references valid.
        auto selected=practice_config;
        if(a.skills){
          selected.field=vexsim::override_skills_field(std::move(selected.field));
          if(selected.claw.enabled)vexsim::add_override_preloads(selected.field);
        }
        const std::string preload=a.skills?selected.field.skills_alliance:
          (a.start_quadrant==vexsim::StartQuadrant::R1||a.start_quadrant==vexsim::StartQuadrant::R2?"red":"blue");
        rebuild_skills=a.skills;rebuild_started=now;
        rebuild=std::async(std::launch::async,[selected=std::move(selected),preload]() mutable {
          auto built=std::make_unique<vexsim::Simulation>(std::move(selected));
          built->select_preload(preload);
          return built;
        });
      }else if(rebuild.valid()&&rebuild.wait_for(std::chrono::seconds(0))==std::future_status::ready){
        std::unique_ptr<vexsim::Simulation> replacement;
        try{replacement=rebuild.get();}
        catch(const std::exception& e){
          a.notice=std::string("Could not build the ")+(rebuild_skills?"Skills":"Practice")+" field: "+e.what();a.notice_until=now+8;
          a.skills=model_skills;a.session_mode=model_skills?App::SessionMode::Skills:App::SessionMode::Practice;
          a.mode_rebuild_requested=false;a.mode_start_pending=false;
        }
        if(replacement&&rebuild_skills!=a.skills)replacement.reset(); // the choice changed meanwhile: build again
        if(replacement){
          a.mode_rebuild_requested=false;
          std::cout<<(rebuild_skills?"Skills":"Practice")<<" field built in "<<now-rebuild_started<<" s off the UI thread\n";
          mjr_freeContext(&r.context);mjv_freeScene(&r.scene);
          sim=std::move(*replacement);
          mjv_makeScene(sim.model(),&r.scene,5000);
          mjr_makeContext(sim.model(),&r.context,high_quality?mjFONTSCALE_200:mjFONTSCALE_100);
          setup_scene_cached=false;
          model_skills=a.skills;
          a.accumulator=0;a.lag_s=0;a.driver.reset(sim.state());a.chase.recenter(sim.state());
          std::cout<<(model_skills?"Skills":"Practice")<<" field ready: "
                   <<sim.config().field.pieces.size()<<" scoring objects\n";
        }
      }
      if(a.mode_start_pending){
        a.mode_start_pending=false;a.confirm_start();
        if(smoke_menu&&a.session_mode==App::SessionMode::Practice&&!a.ready_screen){
          if(a.view!=App::View::Follow||!a.third_person||
             std::abs(a.camera.distance-sim.config().camera.distance_m)>1e-9)
            throw std::runtime_error("Free Practice did not restore its follow camera framing");
        }
      }
      a.poll_saved();
      if(a.reset_requested){sim.reset();a.reset_requested=false;a.accumulator=0;a.lag_s=0;a.chase.recenter(sim.state());a.driver.reset(sim.state());}
      // Driver shaping runs on render time, like a 20 ms V5 opcontrol loop does.
      vexsim::Command command=a.input(r.window,std::clamp(elapsed,1e-4,.1));
      // Input age is the delay a driver actually feels: from the moment this
      // frame's input was read to the moment the first physics step consumes it.
      // It is not Controller-to-photons, which needs external instrumentation.
      const auto input_at=std::chrono::steady_clock::now();
      // A running routine takes over the command, so it goes through exactly the
      // same path a driver's input does and cannot do anything a driver could not.
      if(a.auton&&!a.paused){
        const bool loading=a.auton->running()&&a.auton->program().steps[a.auton->step_index()].action=="load";
        int auton_loader=-1;bool auton_cups=false,auton_pair=false;
        // The robot can advance fewer physics steps than wall time when rendering
        // is behind. Keep routine durations tied to the motion it actually made.
        const auto auton_state=sim.state();
        const double auton_dt=std::max(0.0,auton_state.time_s-a.auton_last_time_s);
        a.auton_last_time_s=auton_state.time_s;
        command=a.auton->advance(auton_state,auton_dt,&auton_loader,&auton_cups,&auton_pair);
        if(a.code_tracing&&a.auton->running()&&int(a.auton->step_index())!=a.code_routine_step){
          a.code_routine_step=int(a.auton->step_index());
          const auto& step=a.auton->program().steps[a.auton->step_index()];
          a.code.trace.event(a.code_time(),"step",std::to_string(a.code_routine_step+1)+"/"+std::to_string(a.auton->program().steps.size())+
            " "+step.action+(step.joint.empty()?"":" "+step.joint)+" "+a.auton_value_label(step)+" (limit "+std::to_string(step.timeout_s).substr(0,4)+" s)");
        }
        if(loading){
          if(auton_loader<0)auton_loader=a.nearest_loader();
          if(auton_loader>=0){
            if(auton_pair)sim.introduce_match_pair(auton_loader);
            else sim.introduce_match_load(auton_loader,auton_cups);
          }
        }
        if(!a.auton->running()){
          const auto& outcome=a.auton->result();
          a.notice="Autonomous done: "+std::to_string(outcome.completed)+" step(s), "
                  +std::to_string(outcome.timed_out)+" timed out";
          a.notice_until=now+5;a.auton_finished=true;a.auton.reset();command={};
          a.code_finished(false,"routine done: "+std::to_string(outcome.completed)+" step(s) completed, "+std::to_string(outcome.timed_out)+" timed out");
        }
      }
      if(smoke&&!smoke_plugin&&!smoke_saved&&!smoke_driver&&!smoke_code&&!smoke_mode_switch&&(!smoke_menu||!a.ready_screen))command=sim.state().time_s>.25?
        vexsim::Command{.forward=.4,.strafe=.15,.turn=.05}:vexsim::Command{};
      if(a.ready_screen)command={};
      if(a.skills){
        const bool moving=std::abs(command.forward)>.02||std::abs(command.strafe)>.02||std::abs(command.turn)>.02
          ||std::abs(command.lift)>0||std::abs(command.claw)>0||std::abs(command.intake)>0
          ||command.wrist_pose!=vexsim::WristPose::Keep||!command.actions.empty()||
          std::any_of(command.wheel_effort.begin(),command.wheel_effort.end(),
            [](double effort){return std::abs(effort)>.02;});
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
      auto s=sim.state();int visible_contacts=sim.data()->ncon;
      int width,height;glfwGetFramebufferSize(r.window,&width,&height);
      frame_physics=frame_render=frame_swap=frame_copy=frame_scene=0;
      auto prepare_scene=[&]{
        if(a.third_person){a.chase.update(s,elapsed);a.chase.avoid_obstructions(sim.model(),sim.render_data(),elapsed);a.camera=a.chase.view();}
        else if(a.view==App::View::Driver){a.station.aim(s,elapsed);a.camera=a.station.view();}
        r.scene.flags[mjRND_SHADOW]=a.lighting>=1;r.scene.flags[mjRND_REFLECTION]=a.lighting==2;
        if(width>0&&height>0){const double scene_start=glfwGetTime();
          mjv_updateScene(sim.model(),sim.render_data(),&a.options,nullptr,&a.camera,mjCAT_ALL,&r.scene);
          frame_scene=glfwGetTime()-scene_start;scene_total+=frame_scene;}
      };
      if(!a.low_latency)prepare_scene();

      const bool paused=a.paused,single=a.single_step;a.single_step=false;
      const double remaining=a.accumulator;
      // Timing uses steady_clock rather than glfwGetTime: GLFW's clock is shared
      // mutable state, and this runs off the main thread.
      vexsim::ExternalAuton* plugin=a.external_auton&&a.plugin_running&&!paused?a.external_auton.get():nullptr;
      // Sampled once per rendered frame, like every other input; each control
      // tick in this frame's physics batch reads the same controller state.
      const vexsim_controller_input controller=plugin&&plugin->driver()?a.driver_controller(r.window):vexsim_controller_input{};
      const bool tracing=a.code_tracing;const std::uint64_t trace_start=a.code_trace_ticks;
      const auto trace_every=static_cast<std::uint64_t>(std::max(1L,std::lround(.1/sim.config().timestep_s)));
      auto advance=[&sim,command,paused,single,remaining,input_at,plugin,controller,plugin_command=a.plugin_command,
                    plugin_start=a.plugin_start_ticks,tracing,trace_start,trace_every]() mutable {
          const auto start=std::chrono::steady_clock::now();double rest=remaining;
          const double age=std::chrono::duration<double>(start-input_at).count();
          PhysicsFrame frame{};
          const auto control_ticks=static_cast<std::uint64_t>(sim.config().control_ticks());
          auto step_once=[&]{
            if(plugin&&(sim.ticks()-plugin_start)%control_ticks==0){
              try{
                const auto next=plugin->advance(sim.state(),control_ticks*sim.config().timestep_s,
                                                plugin->driver()?&controller:nullptr);
                if(next){
                  plugin_command=*next;
                  const auto load=plugin->load_request();
                  if(load.kind==3)sim.introduce_match_pair(load.loader);
                  else if(load.kind)sim.introduce_match_load(load.loader,load.kind==2);
                }else{frame.plugin_event=1;frame.plugin_end=sim.state();plugin=nullptr;plugin_command={};}
              }catch(const std::exception& e){frame.plugin_event=2;frame.plugin_error=e.what();frame.plugin_end=sim.state();plugin=nullptr;plugin_command={};}
            }
            const vexsim::Command applied=plugin?plugin_command:frame.plugin_event?vexsim::Command{}:command;
            sim.step(applied);
            // Stop at the tick the program ended, not at the end of this frame's batch,
            // so the trace does not depend on how many steps a frame happens to run.
            if(tracing&&!frame.plugin_event&&(sim.ticks()-trace_start)%trace_every==0)
              frame.trace.push_back({double(sim.ticks()-trace_start)*sim.config().timestep_s,sim.state(),applied});
          };
          if(single)step_once();
          int catchup=0;
          while(!paused&&rest>=sim.config().timestep_s&&catchup<100){
            step_once();rest-=sim.config().timestep_s;++catchup;
          }
          frame.remainder=rest;frame.input_age=age;frame.plugin_command=plugin_command;
          frame.seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
          return frame;
        };
      std::future<PhysicsFrame> physics;
      double frame_input_age=0;
      auto publish_physics=[&](const PhysicsFrame& result){
        a.accumulator=result.remainder;a.lag_s=result.remainder;
        if(a.plugin_running)a.plugin_command=result.plugin_command;
        if(a.code_tracing)for(const auto& t:result.trace)a.code.trace.sample(t.time_s,t.state,t.command);
        if(result.plugin_event==1)a.code_finished(false,a.plugin_driver?"opcontrol() returned":"autonomous() returned",result.plugin_end);
        else if(result.plugin_event==2)a.code_finished(true,result.plugin_error,result.plugin_end);
        if(result.plugin_event==1){a.plugin_running=false;plugin_finished=true;plugin_end=result.plugin_end;
          a.notice=a.plugin_driver?"Driver code returned from opcontrol()":"Autonomous finished";a.notice_until=glfwGetTime()+5;}
        else if(result.plugin_event==2){a.plugin_running=false;plugin_failed=true;
          a.notice=(a.plugin_driver?"Driver code stopped: ":"Autonomous stopped: ")+result.plugin_error;a.notice_until=glfwGetTime()+8;}
        physics_total+=result.seconds;frame_physics+=result.seconds;
        frame_input_age=result.input_age;
      };
      if(single||(!paused&&remaining>=sim.config().timestep_s)){
        // Latest-state mode has to wait before scene construction, so running
        // the batch here avoids a worker wake/future round trip with no useful
        // overlap. F6 keeps the persistent worker for pre-step rendering.
        if(a.low_latency)publish_physics(advance());
        else physics=serial_physics?std::async(std::launch::deferred,advance):worker->submit(advance);
      }
      // Joins the task, publishes its leftover accumulator and charges its time.
      // Safe to call more than once per frame; the second call is a no-op.
      auto finish_physics=[&]{
        if(!physics.valid())return;
        publish_physics(physics.get());
      };
      // The optional overlap mode renders the pre-step scene; response mode joins first.
      if(serial_physics||a.low_latency)finish_physics();
      // Default response mode displays the simulation after this frame's input
      // has advanced it, avoiding the previous one-frame presentation delay.
      if(a.low_latency){s=sim.state();visible_contacts=sim.data()->ncon;prepare_scene();}
      if(width>0&&height>0){
        const double render_start=glfwGetTime();
        mjrRect viewport{0,0,width,height};
        // Bound scene pixel cost in large windows while drawing the interface
        // at full resolution. A 600k-pixel field stretched across a large
        // window softens CAD edges and fine game-piece markings; keep enough
        // pixels for a near-native 1600x1000 field without paying for a full
        // Retina render. Every CAD triangle remains in the scene.
        const double pixels=double(width)*height;
        constexpr double balanced_scene_pixel_budget=1500000.;
        int point_width=width,point_height=height;glfwGetWindowSize(r.window,&point_width,&point_height);
        const double scene_budget=high_quality?balanced_scene_pixel_budget:
          std::min(balanced_scene_pixel_budget,std::max(1.,double(point_width)*point_height));
        const double scale=a.native_resolution?1.:std::min(1.,std::sqrt(scene_budget/pixels));
        const int scene_width=std::max(1,int(width*scale)),scene_height=std::max(1,int(height*scale));
        last_width=width;last_height=height;last_scene_width=width;last_scene_height=height;
        // A single-sample scene can be scaled only into a single-sample window.
        // Fall back to a direct render if a platform supplies a multisampled
        // default framebuffer despite the GLFW hint.
        if((scale<1.||a.ready_screen)&&r.context.offFBO&&r.context.windowSamples==0){
          last_scene_width=scene_width;last_scene_height=scene_height;
          if(r.context.offWidth!=scene_width||r.context.offHeight!=scene_height){
            mjr_resizeOffscreen(scene_width,scene_height,&r.context);
            setup_scene_cached=false;
          }
          mjr_setBuffer(mjFB_OFFSCREEN,&r.context);const mjrRect source{0,0,scene_width,scene_height};
          const bool same_camera=setup_scene_camera.type==a.camera.type&&
            setup_scene_camera.fixedcamid==a.camera.fixedcamid&&
            setup_scene_camera.trackbodyid==a.camera.trackbodyid&&
            setup_scene_camera.azimuth==a.camera.azimuth&&setup_scene_camera.elevation==a.camera.elevation&&
            setup_scene_camera.distance==a.camera.distance&&
            std::equal(std::begin(setup_scene_camera.lookat),std::end(setup_scene_camera.lookat),
                       std::begin(a.camera.lookat));
          const bool reuse_setup=a.ready_screen&&setup_scene_cached&&
            setup_scene_width==scene_width&&setup_scene_height==scene_height&&
            setup_scene_lighting==a.lighting&&
            setup_scene_collision_shapes==a.collision_shapes&&same_camera;
          if(!reuse_setup)mjr_render(source,&r.scene,&r.context);
          if(a.ready_screen){
            setup_scene_cached=true;setup_scene_width=scene_width;setup_scene_height=scene_height;
            setup_scene_lighting=a.lighting;setup_scene_collision_shapes=a.collision_shapes;
            setup_scene_camera=a.camera;
          }else setup_scene_cached=false;
          mjr_blitBuffer(source,viewport,1,0,&r.context);
          mjr_setBuffer(mjFB_WINDOW,&r.context);
        }else{setup_scene_cached=false;mjr_render(viewport,&r.scene,&r.context);}
        int ui_width,ui_height;glfwGetWindowSize(r.window,&ui_width,&ui_height);
        ui_width=std::max(1,ui_width);ui_height=std::max(1,ui_height);
        if(ui_width!=a.ui_w||ui_height!=a.ui_h){
          a.ui_w=ui_width;a.ui_h=ui_height;
          if(a.view==App::View::Orbit&&!a.third_person&&a.orbit_auto)a.frame_orbit();
        }
        const int font_scale=50*std::clamp(int(std::lround(2.*width/ui_width)),2,6);
        if(r.context.fontScale!=font_scale)mjr_changeFont(font_scale,&r.context);
        auto ui_pixels=[&](mjrRect bounds){return mjrRect{bounds.left*width/ui_width,bounds.bottom*height/ui_height,
          bounds.width*width/ui_width,bounds.height*height/ui_height};};
        const double unit=double(width)/ui_width; // framebuffer pixels per window point
        // A translucent rounded card: an accent rail, a bright first line as the
        // title, and the rest in a softer body colour, with no box behind the text.
        auto card=[&](mjrRect bounds,const char* text,std::array<float,3> accent={.12f,.66f,.94f}){
          const auto outer=ui_pixels(bounds);
          {
            ui::Scope paint(width,height);
            ui::rounded_rect(outer.left,outer.bottom,outer.width,outer.height,10*unit,{.045f,.058f,.075f,.86f});
            ui::rounded_outline(outer.left,outer.bottom,outer.width,outer.height,10*unit,unit,{1,1,1,.08f});
            ui::rounded_rect(outer.left+7*unit,outer.bottom+10*unit,3*unit,std::max(0.,outer.height-20*unit),
                             1.5*unit,{accent[0],accent[1],accent[2],1});
          }
          ui::paragraph(r.context,mjFONT_NORMAL,text,outer.left+18*unit,outer.bottom+outer.height-9*unit,
                        {.95f,.97f,.99f,1},{.72f,.78f,.85f,1},width,height);
        };
        if(!a.auton_editor_open){
        const char* view=a.third_person?"Follow":a.view==App::View::Driver?"Driver":a.view==App::View::Overhead?"Overhead":"Orbit";
        const char* source=a.input_source();
        // MuJoCo's bitmap overlay font contains ASCII glyphs only.
        std::string robot_name;
        for(unsigned char ch:sim.config().name)if(ch<128)robot_name+=char(ch);
        // A long name wraps at its parenthetical instead of being cut: the cut fell on
        // "provisional, not calibrated", the one part a driver must not miss. Each line
        // is still capped at 42 characters, which is what the card's width holds.
        int title_lines=1;
        if(robot_name.size()>42){
          const auto open=robot_name.find(" (");
          const auto cap=[](std::string text){return text.size()>42?text.substr(0,39)+"...":text;};
          if(open!=std::string::npos&&open>0){
            robot_name=cap(robot_name.substr(0,open))+"\n"+cap(robot_name.substr(open+1));title_lines=2;
          }else robot_name=cap(robot_name);
        }
        const int title_extra=(title_lines-1)*16;
        char header[384],robot_status[320],footer[512];
        const char* response=a.low_latency?"LIVE":"OVERLAP";
        if(a.skills)std::snprintf(header,sizeof(header),"%s\n%s  |  %s  |  %.1f s %s\n%s view  |  %.0f FPS  |  %s",
          robot_name.c_str(),a.paused?"Paused":"Running",source,a.skills_remaining_s,a.skills_done?"Run complete":"Practice timer",view,a.fps,response);
        else std::snprintf(header,sizeof(header),"%s\n%s  |  %s\n%s view  |  %.0f FPS  |  %s",
          robot_name.c_str(),sim.config().cad_preview?"CAD preview":a.paused?"Paused":"Running",source,view,a.fps,response);
        const bool field_hud=!a.paused&&!a.show_help&&!a.show_telemetry&&!a.auton_editor_open&&!a.code.open;
        if(field_hud)card({18,ui_height-100-title_extra,std::min(320,ui_width-305),82+title_extra},header,
          std::array<float,3>{.15f,.83f,.58f});
        if(field_hud && !sim.config().cad_preview && sim.config().claw.enabled) {
          const auto& m=s.mechanisms;
          const char* held=m.held==2?"Pin + Cup":m.held_pin?"Pin":m.held_cup?"Cup":"Empty";
          char goal_status[64];
          const double ready_window=s.field.nearest_goal_occupied?.015:.030;
          if(s.field.nearest_goal_offset_m<0)std::snprintf(goal_status,sizeof(goal_status),"--");
          else if(s.field.goal_release_blocked && s.field.nearest_goal_offset_m<=.04)
            std::snprintf(goal_status,sizeof(goal_status),"UPPER FACE - BLOCKED");
          else if(s.field.goal_aligned)
            std::snprintf(goal_status,sizeof(goal_status),"READY  %.1f in",s.field.nearest_goal_offset_m/.0254);
          else if(s.field.nearest_goal_offset_m>ready_window){
            const double forward=s.field.nearest_goal_forward_m,side=s.field.nearest_goal_strafe_m;
            const bool sideways=std::abs(side)>std::abs(forward);
            const double remaining=sideways?side:forward;
            std::snprintf(goal_status,sizeof(goal_status),"%s  %.1f in",
              sideways?(remaining>0?"RIGHT":"LEFT"):(remaining>0?"FORWARD":"BACK"),
              std::abs(remaining)/.0254);
          }
          else if(s.field.nearest_goal_clearance_m<.003)
            std::snprintf(goal_status,sizeof(goal_status),"RAISE  %.1f in",(.003-s.field.nearest_goal_clearance_m)/.0254);
          else std::snprintf(goal_status,sizeof(goal_status),"READY  %.1f in",s.field.nearest_goal_offset_m/.0254);
          std::snprintf(robot_status,sizeof(robot_status),"ROBOT STATUS\nFRONT    %s\nLIFT     %.1f in\nWRIST    %+.1f deg\nCLAW     %s\nINTAKE   %s\nGOAL     %s",
            a.intake_forward?"Intake":"Claw",m.lift_height_m/.0254,m.claw_angle_deg,held,m.intake_command>0?"In":m.intake_command<0?"Out":"Off",
            goal_status);
          card({ui_width-270,ui_height-200,252,182},robot_status,s.field.goal_aligned?
            std::array<float,3>{.15f,.83f,.58f}:std::array<float,3>{.80f,.27f,.96f});
        }
        // An imported robot's mechanisms have no fixed place in the 1516X status
        // card, so they get their own: one line per joint, in the units the profile
        // measured them in, which is how a driver tells a jammed joint from a slow one.
        if(field_hud&&!s.joints.empty()){
          // Six lines at most. A driver is looking at the field, not at this, so a
          // robot with a dozen joints gets its six and a count of the rest rather
          // than a panel down the whole side of the window.
          const size_t shown=std::min<size_t>(s.joints.size(),6);
          // Columns are drawn at fixed positions: the UI font is proportional, so
          // padding with spaces (as before) left the numbers ragged, and a 10-character
          // name cut made lift_stage1 and lift_stage2 read the same.
          const auto range=[](double low,double high){
            char text[48];const int digits=std::abs(high-low)<2?1:0;
            std::snprintf(text,sizeof text,"%.*f..%.*f",digits,low,digits,high);return std::string(text);
          };
          std::vector<std::array<std::string,4>> rows{{"MECHANISM","NOW","ASK","RANGE"}};
          for(size_t i=0;i<shown;++i){
            const auto& joint=s.joints[i];
            const bool slide=sim.config().bodies[i].joint=="slide";
            const double scale=slide?1/.0254:1;
            std::string name=(joint.driven?"> ":"  ")+joint.name;
            if(name.size()>16)name=name.substr(0,11)+"~"+name.substr(name.size()-4);
            char now[24],ask[24];
            const auto shown_value=[](double v){return std::abs(v)<.05?0.:v;}; // no "-0.0"
            std::snprintf(now,sizeof now,"%+.1f",shown_value(joint.position*scale));std::snprintf(ask,sizeof ask,"%+.1f",shown_value(joint.target*scale));
            rows.push_back({name,now,ask,range(joint.min*scale,joint.max*scale)+(slide?" in":" deg")});
          }
          // Every line, the "+N more" one included, is drawn here at one pitch and the box
          // is sized from that pitch. The "more" line used to be the card's own text at
          // the card's line spacing inside a box sized at 16 points a line, so it hung on
          // (and at small windows below) the panel's lower edge.
          const bool more=s.joints.size()>shown;
          const int line=ui::line_height(r.context,mjFONT_NORMAL);const double pitch=line*1.18;
          const int table_rows=int(rows.size())+(more?1:0);
          const int box_height=int(std::ceil(9+table_rows*pitch/unit+line*.3/unit+9));
          const mjrRect box{18,ui_height-100-title_extra-box_height,392,box_height};
          card(box," ",{.42f,.72f,.98f});
          const auto outer=ui_pixels(box);
          const double columns[4]{18,160,222,284};
          for(size_t row=0;row<rows.size();++row){
            const double baseline=outer.bottom+outer.height-9*unit-line*.82-row*pitch;
            for(int c=0;c<4;++c)
              ui::text(r.context,mjFONT_NORMAL,rows[row][size_t(c)],outer.left+columns[c]*unit,baseline,
                       row==0?ui::Color{.95f,.97f,.99f,1}:ui::Color{.72f,.78f,.85f,1},width,height);
          }
          if(more){
            char text[48];
            std::snprintf(text,sizeof(text),"+%d more in [F4] DATA",int(s.joints.size()-shown));
            ui::text(r.context,mjFONT_NORMAL,text,outer.left+(columns[0]+8)*unit,
                     outer.bottom+outer.height-9*unit-line*.82-double(rows.size())*pitch,{.72f,.78f,.85f,1},width,height);
          }
        }
        if(field_hud&&!sim.config().cad_preview&&a.nearest_loader()>=0){
          const int loader=a.nearest_loader();char loading[360];
          std::snprintf(loading,sizeof(loading),"NEAREST LOADER %d  /  %s\n%s  |  Height %.0f%%\nStock: %d Pins / %d Cups / %d pairs\n[Up] Add   [Left] Raise/lower\n[Right] Pin / Cup / Cup+Pin",
            loader+1,loader<2?"RED":"BLUE",a.load_type_name(),s.field.loader_height_m[loader]/.2185*100,
            sim.match_stock(loader,false),sim.match_stock(loader,true),sim.match_pair_stock(loader));
          card({ui_width-304,ui_height-344,286,128},loading,{.18f,.55f,.98f});
        }
        const bool focused=glfwGetWindowAttrib(r.window,GLFW_FOCUSED);
        // Override fields show the manual v2.1 SC2-SC6 score (src/override_scoring.cpp);
        // other fields keep the practice placement count.
        std::string placements=sim.config().has_field?
          std::string(a.session_mode==App::SessionMode::Skills?"Skills":
                      a.session_mode==App::SessionMode::Auton?"Auton":"Free practice")+
            " placements "+std::to_string(s.field.scored):"No field loaded";
        if(sim.config().has_field&&s.field.official&&s.field.official_skills_rules){
          char score[120];std::snprintf(score,sizeof score,"Skills %.0f  (manual 2.1 RSC3)  Toggles %c%c%c%c",
            s.field.official_skills,s.field.toggle_set[0],s.field.toggle_set[1],s.field.toggle_set[2],s.field.toggle_set[3]);
          placements=score;
        }else if(sim.config().has_field&&s.field.official){
          char score[120];std::snprintf(score,sizeof score,"Red %.0f  Blue %.0f  (manual 2.1 rules, no Auton Bonus)  Toggles %c%c%c%c",
            s.field.official_red,s.field.official_blue,s.field.toggle_set[0],s.field.toggle_set[1],s.field.toggle_set[2],s.field.toggle_set[3]);
          placements=score;
        }
        std::snprintf(footer,sizeof(footer),"[F1] CONTROLS   [F4] DATA   [F7] ROUTINE   [F8] CODE   [O] CAMERA: %s   [P] PAUSE\n%s  |  %s  |  %s%s%s",
          a.view_name(),
          focused?"Click / drag to look around":"Click simulator window to drive",a.native_resolution?"Native scene resolution":a.lighting==2?"Studio reflections":a.lighting==1?"Studio shadows":"Fast lighting",
          placements.c_str(),
          now<a.notice_until?"\n":"",now<a.notice_until?a.notice.c_str():"");
        if(field_hud)card({18,18,std::min(ui_width-36,820),now<a.notice_until?82:56},footer,{.96f,.69f,.13f});
        if(a.show_help) {
          if(smoke&&controls_open)a.help_page=std::min(2,int(s.time_s/2));
          const auto& drive=sim.config().drive_keys;const auto& keys=sim.config().mechanism_keys;
          char help[600];
          if(!sim.config().bodies.empty()&&a.help_page==0){
            const auto& controls=sim.config().controls;
            std::string content="01 / DRIVE + BINDINGS  [Tab] Next  [F1] Close\n\n";
            content+="DRIVE AXES\nForward "+controls.forward.axis+"  Strafe "+controls.strafe.axis+
                     "  Turn "+controls.turn.axis+"\n";
            char keyboard[96];
            std::snprintf(keyboard,sizeof(keyboard),"Keyboard %c/%c drive  %c/%c strafe  %c/%c turn",
              drive[0],drive[1],drive[2],drive[3],drive[4],drive[5]);
            content+=keyboard;
            content+="\n\nMECHANISM BINDINGS";
            size_t shown=0;
            for(const auto& binding:controls.actions){
              if(shown++>=5)break;
              std::string gesture=binding.axis;
              for(const auto& button:binding.buttons)gesture+=(gesture.empty()?"":"+")+button;
              if(binding.key)gesture+=" / "+std::string(1,char(binding.key));
              content+="\n"+gesture+"  ->  "+binding.action+
                (binding.toggle?" toggle":binding.latch?" pose":binding.value<0?" reverse":" forward");
            }
            if(controls.actions.empty())content+="\nNo mechanism bindings in this profile";
            if(controls.actions.size()>5)content+="\n+more actions in the robot profile";
            std::snprintf(help,sizeof(help),"%s",content.c_str());
          }
          else if(!sim.config().bodies.empty()&&a.help_page==1){
            std::string content="02 / THIS ROBOT  [Tab] Next  [F1] Close\n\n";
            content+="MOVING BODIES / TRAVEL";
            size_t shown=0;
            for(const auto& body:sim.config().bodies){
              if(shown++>=7)break;
              char line[100];
              std::snprintf(line,sizeof(line),"\n%-15.15s %-5.5s %+4.1f to %+4.1f %s",
                body.name.c_str(),body.joint.c_str(),body.min,body.max,
                body.joint=="slide"?"m":"deg");
              content+=line;
            }
            if(sim.config().bodies.size()>7)content+="\n+more bodies in [F4] Data";
            content+="\n\n[F4] Live joints, motor load and estimated values\n";
            content+="[V] Show collision shapes for clearance checks";
            std::snprintf(help,sizeof(help),"%s",content.c_str());
          }
          else if(a.help_page==0)std::snprintf(help,sizeof(help),
            "01 / DRIVE + ROBOT     [Tab] Next     [F1] Close\n\n"
            "KEYBOARD\n"
            "[%c/%c] Drive  [%c/%c] Strafe  [%c/%c] Turn\n"
            "[%c/%c] Lift   [%c/%c] Wrist   [%c/%c] Intake/eject\n"
            "[%c+%c] Match-loading wrist angle\n\n"
            "V5 CONTROLLER / DIRECT USB\n"
            "Left stick: drive   Right stick: turn\n"
            "[R1/R2] Lift   [L1] Parallel   [L2] Perpendicular\n"
            "[L1+L2] Match-load angle   [Y/B] Intake/eject\n\n"
            "[Down] Switch claw-front / intake-front driving",
            drive[0],drive[1],drive[2],drive[3],drive[4],drive[5],
            keys[0],keys[1],keys[2],keys[3],keys[4],keys[5],keys[2],keys[3]);
          else if(a.help_page==1)std::snprintf(help,sizeof(help),
            "02 / PICKUP + LOADING  [Tab] Next     [F1] Close\n\n"
            "PICK UP A PIN\n"
            "Lift down. Wrist perpendicular. Feed end-first.\n"
            "Cups approach the claw side, not the floor belt.\n"
            "Carry one Pin + one Cup. Raise partly before L1.\n\n"
            "MATCH LOAD / D-PAD OR KEYBOARD ARROWS\n"
            "[Up] Add nearest   [Left] Height   [Right] Type\n"
            "[1-4] Choose Loader   [5-8] Raise/lower Loader\n"
            "[M] Pin/Cup   [,] Flip next load\n"
            "Clear the chute before adding another piece.\n"
            "Skills uses red Loaders only. Stock is finite.");
          else if(!sim.config().bodies.empty())std::snprintf(help,sizeof(help),
            "03 / VIEW + SESSION  [Tab] Next  [F1] Close\n\n"
            "[O] Cycle Follow / Driver / Overhead / Orbit\n"
            "[T] Driver POV  [F] Follow  [C] Orbit\n"
            "Drag to look, right-drag to pan, scroll to zoom\n\n"
            "[P/Space] Pause  [N] Step  [R] Reset\n"
            "[B] Brake/coast  [F2] Input source\n"
            "[F3] Lighting: fast mode improves speed  [F5] Resolution\n"
            "[F4] Telemetry  [F7] Routine steps  [F8] Code\n"
            "[Y] Run or stop a loaded routine  [V] Colliders\n\n"
            "Joint masses and contact values may be estimates.");
          else std::snprintf(help,sizeof(help),
            "03 / VIEW + SESSION   [Tab] Next     [F1] Close\n\n"
            "[O] Cycle Follow / Driver / Overhead / Orbit\n"
            "[T] Driver POV   [F] Follow   [C] Orbit\n"
            "Mouse: drag to look, right-drag to pan, scroll zoom\n\n"
            "[P/Space] Pause   [N] Step   [R] Reset\n"
            "[B] Brake/coast   [F2] Input source\n"
            "[F3] Lighting: fast/studio/reflections   [F5] Resolution\n"
            "[F4] Telemetry   [F7] Routine steps   [F8] Code\n"
            "[Y] Run or stop the loaded routine\n"
            "[V] Collision shapes\n\n"
            "Placements are practice diagnostics.\n"
            "Physics calibration pending.");
          if(std::string(help).size()>=500)throw std::runtime_error("Controls page "+std::to_string(a.help_page+1)+
            " exceeds the renderer text limit ("+std::to_string(std::string(help).size())+" characters)");
          {
            // Sized to its text and opaque: a translucent card the full window width
            // left half of it empty and let the field show through behind the keys.
            int widest=0,lines=0;
            for(std::string_view rest=help;;){
              const auto end=rest.find('\n');
              widest=std::max(widest,ui::text_width(r.context,mjFONT_NORMAL,std::string(rest.substr(0,end))));++lines;
              if(end==std::string_view::npos)break;
              rest.remove_prefix(end+1);
            }
            const double pitch=ui::line_height(r.context,mjFONT_NORMAL)*1.18/unit;
            const int w=std::min(ui_width-36,int(widest/unit)+48),h=std::min(ui_height-122,int(lines*pitch)+24);
            const mjrRect box{18,std::max(104,ui_height-18-h),w,h};
            {const auto backing=ui_pixels(box);ui::Scope paint(width,height);
             ui::rounded_rect(backing.left,backing.bottom,backing.width,backing.height,10*unit,{.035f,.045f,.06f,1});}
            card(box,help,a.help_page==1?std::array<float,3>{.18f,.55f,.98f}:std::array<float,3>{.20f,.83f,.67f});
          }
          if(smoke&&controls_open&&s.time_s>=2*a.help_page+1&&!captured_help[a.help_page]){
            const auto path="/private/tmp/vex-sim-help-"+std::to_string(a.help_page+1)+".ppm";
            save_frame(r.context,width,height,path.c_str());captured_help[a.help_page]=true;
          }
        }
        if(a.show_telemetry) {
          char details[600];
          auto wheel=[&](size_t i){return i<s.wheels.size()?s.wheels[i]:vexsim::WheelState{};};
          std::snprintf(details,sizeof(details),
            "TELEMETRY  (F4 closes)\n"
            "Position %+.3f / %+.3f m\n"
            "Heading %.1f deg   Speed %.2f m/s\n"
            "Odometry %+.3f / %+.3f m\n"
            "Error %.3f m   IMU %.1f deg\n"
            "Wheel          RPM       Volts     Load N\n"
            "Front left    %7.1f    %5.2f     %5.1f\n"
            "Front right   %7.1f    %5.2f     %5.1f\n"
            "Rear left     %7.1f    %5.2f     %5.1f\n"
            "Rear right    %7.1f    %5.2f     %5.1f\n"
            "Physics %.0f Hz   Control %.0f Hz\n"
            "Backlog %.3f s   Contacts %d\n"
            "Placements %d / %d objects\n"
            "Calibration pending",
            s.x_m,s.y_m,s.heading_rad*180/vexsim::pi,std::hypot(s.vx_m_s,s.vy_m_s),
            s.odometry.x_m+sim.config().start_x_m,s.odometry.y_m+sim.config().start_y_m,
            s.odometry.error_m,s.imu.rotation_deg,
            wheel(0).encoder_rpm,wheel(0).voltage_v,wheel(0).load_n,
            wheel(1).encoder_rpm,wheel(1).voltage_v,wheel(1).load_n,
            wheel(2).encoder_rpm,wheel(2).voltage_v,wheel(2).load_n,
            wheel(3).encoder_rpm,wheel(3).voltage_v,wheel(3).load_n,
            1/sim.config().timestep_s,1/sim.config().control_period_s,a.lag_s,visible_contacts,s.field.scored,s.field.pieces);
          card({18,104,std::min(ui_width-36,620),ui_height-218},details,{.19f,.82f,.72f});
          // A second card rather than more lines in the first: MuJoCo's overlay
          // truncates a long enough string without saying so, and the mechanism table
          // was landing just past the cut.
          const int side=18+std::min(ui_width-36,620)+12;
          if(ui_width-side>300){
            std::string extra;
            if(!s.joints.empty()){
              extra="MECHANISMS       now /  ask    range     V";
              for(size_t i=0;i<s.joints.size();++i){
                const auto& joint=s.joints[i];
                const bool slide=sim.config().bodies[i].joint=="slide";
                const double scale=slide?1/.0254:1;
                char line[160];
                std::snprintf(line,sizeof(line),"\n%c%-11.11s %+6.1f /%+6.1f %s %+4.0f..%-4.0f %+5.1f",
                  joint.driven?'>':' ',joint.name.c_str(),joint.position*scale,joint.target*scale,
                  slide?"in":"dg",joint.min*scale,joint.max*scale,joint.voltage);
                extra+=line;
              }
            }
            // Which numbers are not measured, named rather than summarised. The
            // headless runner prints them at every run; a driver should not have to
            // read a terminal to find out which of these readings are assumptions.
            if(!sim.config().provisional.empty()){
              char header[72];
              std::snprintf(header,sizeof(header),"%sNOT MEASURED (%d)",
                            extra.empty()?"":"\n\n",int(sim.config().provisional.size()));
              extra+=header;
              std::string line;
              for(const auto& name:sim.config().provisional){
                if(line.size()+name.size()>40){extra+="\n"+line;line.clear();}
                line+=(line.empty()?"":" ")+name;
              }
              if(!line.empty())extra+="\n"+line;
            }
            if(!extra.empty())
              card({side,104,std::min(ui_width-side-18,380),ui_height-218},extra.c_str(),
                   {.96f,.69f,.13f});
          }
        }
        if(a.paused&&!sim.config().cad_preview&&!a.show_help&&!a.show_telemetry&&!a.auton_editor_open){
          // Shared look for the setup and menu screens. Boxes are in window points,
          // like the click targets in menu_click_callback, and drawn in pixels.
          const double hover_x=a.mouse_x,hover_y=ui_height-a.mouse_y;
          const auto hovered=[&](mjrRect box){
            return hover_x>=box.left&&hover_x<=box.left+box.width&&hover_y>=box.bottom&&hover_y<=box.bottom+box.height;
          };
          const auto shape=[&](mjrRect box,double radius,ui::Color fill,ui::Color border={0,0,0,0}){
            const auto p=ui_pixels(box);ui::Scope paint(width,height);
            ui::rounded_rect(p.left,p.bottom,p.width,p.height,radius*unit,fill);
            if(border[3]>0)ui::rounded_outline(p.left,p.bottom,p.width,p.height,radius*unit,std::max(1.,1.2*unit),border);
          };
          const auto words=[&](mjrRect box,int font,const std::string& value,ui::Color color,
                               ui::Align align=ui::Align::Center,double padding=0){
            ui::label(r.context,font,value,ui_pixels(box),color,width,height,align,padding*unit);
          };
          const auto lines=[&](mjrRect box,const std::string& value,ui::Color title,ui::Color body){
            const auto p=ui_pixels(box);
            ui::paragraph(r.context,mjFONT_NORMAL,value,p.left,p.bottom+p.height,title,body,width,height);
          };
          enum class Look { Primary, Secondary, Selected, Disabled, Chip, Red, Blue };
          const auto button=[&](mjrRect box,const std::string& value,Look look,int font=mjFONT_NORMAL){
            const bool hot=hovered(box)&&look!=Look::Disabled&&look!=Look::Chip;
            ui::Color fill{.115f,.14f,.18f,1},border{1,1,1,.08f},ink{.86f,.90f,.95f,1};
            switch(look){
              case Look::Primary:fill={.10f,.60f,.47f,1};border={0,0,0,0};ink={.97f,.99f,.98f,1};break;
              case Look::Selected:fill={.07f,.22f,.19f,1};border={.20f,.86f,.67f,1};ink={.97f,.99f,.99f,1};break;
              case Look::Disabled:fill={.085f,.10f,.12f,1};border={1,1,1,.04f};ink={.42f,.47f,.52f,1};break;
              case Look::Chip:fill={.085f,.105f,.135f,1};border={0,0,0,0};ink={.68f,.76f,.84f,1};break;
              case Look::Red:fill={.50f,.15f,.20f,1};border={1,.55f,.58f,.25f};ink={.99f,.96f,.96f,1};break;
              case Look::Blue:fill={.13f,.29f,.54f,1};border={.55f,.72f,1,.25f};ink={.96f,.98f,1,1};break;
              default:break;
            }
            if(hot)fill=ui::mix(fill,{1,1,1,1},look==Look::Primary?.10f:.07f);
            shape(box,8,fill,border);
            words(box,font,value,ink);
          };
          const ui::Color title_ink{.96f,.97f,.99f,1},body_ink{.72f,.78f,.85f,1},muted_ink{.50f,.57f,.65f,1};
          const ui::Color accent_ink{.36f,.86f,.70f,1};
          if(a.ready_screen&&a.setup_stage!=App::SetupStage::Mode){
            const auto panel=setup_panel_bounds(ui_width,ui_height),map=setup_map_bounds(panel);
            mjr_rectangle({0,0,width,height},.005f,.01f,.021f,.70f);
            shape(panel,16,{.058f,.072f,.095f,.985f},{1,1,1,.07f});
            const int stage=int(a.setup_stage);
            // Step indicator: done, current and upcoming steps, with a progress rail.
            {
              const std::array<const char*,4> steps{"1  Mode","2  Quadrant","3  Wall position","4  Heading"};
              const int track=panel.width-48,step_width=track/4;
              for(int i=0;i<4;++i){
                const mjrRect slot{panel.left+24+i*step_width,panel.bottom+panel.height-44,step_width,24};
                words(slot,mjFONT_NORMAL,steps[i],i==stage?accent_ink:i<stage?body_ink:muted_ink);
                shape({slot.left+6,slot.bottom-5,slot.width-12,3},1.5,
                      i<=stage?ui::Color{.20f,.86f,.67f,i==stage?1.f:.55f}:ui::Color{1,1,1,.08f});
              }
            }
            const char* title=stage==1?"Choose your quadrant":stage==2?"Pick a wall position":"Set your heading";
            words({panel.left+24,panel.bottom+panel.height-88,panel.width-48,36},mjFONT_BIG,title,title_ink);
            const auto mp=ui_pixels(map);
            const auto to_map=[&](double x,double y){
              const double side=sim.config().field_side_m;
              return std::array<double,2>{map.left+(-y/side+.5)*map.width,
                                          map.bottom+(x/side+.5)*map.height};
            };
            const auto fb=[&](std::array<double,2> p){return ui::Point{p[0]*width/ui_width,p[1]*height/ui_height};};
            const double L=mp.left,B=mp.bottom,W=mp.width,H=mp.height,cx=L+W/2,cy=B+H/2;
            // The quadrant under the cursor, using the same rule as a click.
            int hover_quadrant=-1;
            if(stage==1&&hovered(map)){
              const double du=(hover_x-map.left)/map.width-.5,dv=(hover_y-map.bottom)/map.height-.5;
              if(std::abs(du)+std::abs(dv)>=.16)
                hover_quadrant=std::abs(du)>std::abs(dv)?(du>0?1:3):(dv>0?2:0);
            }
            {
              ui::Scope paint(width,height);
              ui::rounded_outline(L-6*unit,B-6*unit,W+12*unit,H+12*unit,8*unit,2*unit,{.30f,.37f,.44f,1});
              // Rotated so the red station is below the map. The diagonals split it
              // into R1 bottom, R2 right, B1 top and B2 left.
              const std::array<std::vector<ui::Point>,4> wedges{{
                {{L,B},{L+W,B},{cx,cy}},{{L+W,B},{L+W,B+H},{cx,cy}},
                {{L+W,B+H},{L,B+H},{cx,cy}},{{L,B+H},{L,B},{cx,cy}}}};
              const std::array<ui::Color,4> tints{{{.24f,.105f,.14f,1},{.25f,.11f,.15f,1},
                                                   {.085f,.16f,.28f,1},{.085f,.15f,.25f,1}}};
              for(int i=0;i<4;++i){
                ui::fill(wedges[i],i==hover_quadrant?ui::mix(tints[i],{1,1,1,1},.12f):tints[i],0);
              }
              for(int tile=1;tile<6;++tile){
                const double offset=W*tile/6;
                ui::line({L+offset,B},{L+offset,B+H},unit,{.62f,.68f,.70f,.14f});
                ui::line({L,B+offset},{L+W,B+offset},unit,{.62f,.68f,.70f,.14f});
              }
              const ui::Color tape{.76f,.80f,.82f,.85f};
              const double gap=3.5*unit;
              ui::line({L+gap*W/H,B},{L+W,B+H-gap},1.6*unit,tape);
              ui::line({L,B+gap},{L+W-gap*W/H,B+H},1.6*unit,tape);
              ui::line({L,B+H},{L+W,B},1.6*unit,tape);
              // The neutral Midfield diamond is not a fifth start area.
              const double d=W*.16;
              const std::vector<ui::Point> diamond{{cx-d,cy},{cx,cy-d},{cx+d,cy},{cx,cy+d}};
              ui::fill(diamond,{.12f,.155f,.175f,1});
              ui::stroke(diamond,1.8*unit,{.72f,.76f,.78f,1});
              for(const auto& piece:sim.config().field.pieces)if(!piece.match_load){
                const auto pos=fb(to_map(piece.position_m[0],piece.position_m[1]));
                const bool pin=piece.type=="pin";
                const auto& color=pin?piece.top_color:piece.alliance;
                const ui::Color tint=color=="red"?ui::Color{.94f,.32f,.35f,1}:
                  color=="blue"?ui::Color{.30f,.61f,.96f,1}:
                  color=="yellow"?ui::Color{.96f,.78f,.28f,1}:ui::Color{.70f,.82f,.91f,1};
                if(pin)ui::circle(pos.x,pos.y,2.3*unit,tint);
                else {ui::circle(pos.x,pos.y,3.8*unit,tint);ui::ring(pos.x,pos.y,3.8*unit,.8*unit,{0,0,0,.35f});}
              }
              for(const auto& structure:sim.config().field.structures){
                if(structure.shape!="override_goal"&&structure.shape!="override_loader")continue;
                const auto pos=fb(to_map(structure.position_m[0],structure.position_m[1]));
                const ui::Color tint{float(structure.rgba[0]),float(structure.rgba[1]),float(structure.rgba[2]),1};
                if(structure.shape=="override_goal"){
                  ui::circle(pos.x,pos.y,6*unit,tint);ui::ring(pos.x,pos.y,6*unit,1.2*unit,{0,0,0,.4f});
                }else ui::rounded_rect(pos.x-4.5*unit,pos.y-4.5*unit,9*unit,9*unit,2*unit,tint);
              }
              for(const auto& toggle:sim.config().field.toggles){
                const auto pos=fb(to_map(toggle.position_m[0],toggle.position_m[1]));
                const bool east_west=std::abs(toggle.position_m[0])>std::abs(toggle.position_m[1]);
                const double w=(east_west?30:6)*unit,h=(east_west?6:30)*unit;
                ui::rounded_rect(pos.x-w/2,pos.y-h/2,w,h,3*unit,{.96f,.70f,.34f,1});
              }
              if(stage>1){
                // Each triangular quadrant reaches one perimeter wall.
                const double t=5*unit;const ui::Color glow{.15f,.90f,.73f,1};
                const auto selected=a.start_quadrant;
                if(selected==vexsim::StartQuadrant::R1)ui::rounded_rect(L,B-t/2,W,t,t/2,glow);
                else if(selected==vexsim::StartQuadrant::R2)ui::rounded_rect(L+W-t/2,B,t,H,t/2,glow);
                else if(selected==vexsim::StartQuadrant::B1)ui::rounded_rect(L,B+H-t/2,W,t,t/2,glow);
                else ui::rounded_rect(L-t/2,B,t,H,t/2,glow);
                try{
                  const auto pose=a.selected_start();
                  const double angle=pose.heading_deg*vexsim::pi/180;
                  const auto point=[&](double local_x,double local_y){
                    const double x=pose.x_m+local_x*std::cos(angle)-local_y*std::sin(angle);
                    const double y=pose.y_m+local_x*std::sin(angle)+local_y*std::cos(angle);
                    return fb(to_map(x,y));
                  };
                  const double half_width=sim.config().width_m/2,half_length=sim.config().length_m/2;
                  const std::vector<ui::Point> outline{point(-half_width,-half_length),point(half_width,-half_length),
                                                       point(half_width,half_length),point(-half_width,half_length)};
                  ui::fill(outline,{1,1,1,.10f});
                  ui::stroke(outline,2*unit,{.99f,.99f,.99f,1});
                  const auto centre=point(0,0),front=point(0,half_length+.10);
                  const auto left=point(-.045,half_length+.04),right=point(.045,half_length+.04);
                  ui::line(centre,point(0,half_length+.05),2.4*unit,{.98f,.72f,.31f,1});
                  ui::fill({left,right,front},{.98f,.72f,.31f,1});
                  ui::circle(centre.x,centre.y,4*unit,{.18f,.91f,.75f,1});
                }catch(const std::exception&){} // The side card reports an invalid choice.
              }
            }
            // The map is turned so the red station is below it, which puts field -x
            // at the bottom; without names a driver reading "Wall West, X -1.60 m"
            // beside it had no way to match the two. Each edge is named through the
            // same to_map that draws the robot, so the labels cannot disagree with it.
            {
              // A label is 100 UI units wide across the North and South edges, so those
              // sit further in than East and West, whose labels run along their edge.
              const double half=sim.config().field_side_m/2,inset=.13*half,side_inset=.34*half;
              const std::array<std::tuple<double,double,const char*>,4> walls{{
                {0,half-side_inset,"North  +y"},{0,-half+side_inset,"South  -y"},
                {half-inset,0,"East  +x"},{-half+inset,0,"West  -x"}}};
              for(const auto& [wx,wy,label]:walls){
                if(stage==1&&wx==0)continue; // the B2 and R2 buttons sit on those edges
                const auto at=to_map(wx,wy);
                words({int(at[0])-50,int(at[1])-9,100,18},mjFONT_NORMAL,label,muted_ink);
              }
            }
            if(stage==1){
              const std::array<std::pair<vexsim::StartQuadrant,const char*>,4> quadrants{{
                {vexsim::StartQuadrant::R1,"1   R1  Red"},
                {vexsim::StartQuadrant::R2,"2   R2  Red"},
                {vexsim::StartQuadrant::B1,"3   B1  Blue"},
                {vexsim::StartQuadrant::B2,"4   B2  Blue"}}};
              const int h=map.width/2;
              for(size_t i=0;i<quadrants.size();++i){
                const int qx=map.left+(i==1?map.width*5/6:i==3?map.width/6:h)-55;
                const int qy=map.bottom+(i==0?map.height/6:i==2?map.height*5/6:h)-14;
                const bool enabled=a.session_mode!=App::SessionMode::Skills||
                  vexsim::allowed_skills_quadrant(sim.config(),quadrants[i].first);
                button({qx,qy,110,28},quadrants[i].second,!enabled?Look::Disabled:i<2?Look::Red:Look::Blue);
              }
            }
            const int side=map.left+map.width+22,side_width=panel.left+panel.width-side-24;
            const char* name=a.session_mode==App::SessionMode::Skills?"Skills":
                             a.session_mode==App::SessionMode::Auton?"Autonomous":"Free Practice";
            button({side,map.bottom+map.height-34,side_width,32},std::string("Session:  ")+name,Look::Chip);
            const char* hint=stage==1?"Select a field quadrant\nThe robot must start against a wall":
              stage==2?"Click along the glowing wall\nThe robot snaps flush to it":
                       "Click inside the map to aim\nThe orange arrow is the front";
            lines({side+4,map.bottom+map.height-110,side_width-8,64},hint,title_ink,body_ink);
            if(a.session_mode==App::SessionMode::Auton)
              button(saved_button_bounds(panel,map),"L   Saved Programs",Look::Selected);
            else lines({side+4,map.bottom+map.height-186,side_width-8,56},
              a.session_mode==App::SessionMode::Skills?
                "Override Skills\nRed station quadrant only":"Practice placement, not SG1\nPins, Cups and Toggles may touch",
              accent_ink,body_ink);
            if(stage>1){
              try{const auto pose=a.selected_start();
                const char* wall=pose.wall==vexsim::StartWall::North?"North":
                  pose.wall==vexsim::StartWall::South?"South":
                  pose.wall==vexsim::StartWall::West?"West":"East";
                char x[32],y[32],heading[32];
                std::snprintf(x,sizeof(x),"%+.2f m",pose.x_m);std::snprintf(y,sizeof(y),"%+.2f m",pose.y_m);
                std::snprintf(heading,sizeof(heading),"%+.0f deg",pose.heading_deg);
                const std::array<std::pair<const char*,std::string>,4> rows{{
                  {"Wall",wall},{"X",x},{"Y",y},{"Heading",heading}}};
                // Fits between the key hint and the Saved Autons / requirements slot.
                const int table_top=map.bottom+std::min(188,map.height-192),table_height=table_top-(map.bottom+70);
                const int pitch=std::max(16,(table_height-12)/4);
                shape({side,map.bottom+70,side_width,table_height},10,{.075f,.093f,.12f,1});
                for(size_t i=0;i<rows.size();++i){
                  const mjrRect row{side+14,table_top-6-pitch*int(i+1),side_width-28,pitch};
                  words(row,mjFONT_NORMAL,rows[i].first,muted_ink,ui::Align::Left);
                  words(row,mjFONT_NORMAL,rows[i].second,title_ink,ui::Align::Right);
                }
              }catch(const std::exception&){}
            }
            button({side,map.bottom+15,side_width,40},
              stage==1?"1-4   Pick a quadrant":stage==2?"Arrows   Adjust along the wall":"Left / Right   Turn 15 deg",
              Look::Chip);
            button({panel.left+24,panel.bottom+20,146,48},"Esc   Back",Look::Secondary);
            button({panel.left+panel.width-254,panel.bottom+20,230,48},
              stage==3?(a.session_mode==App::SessionMode::Auton?
                "Confirm Start":"Start Session"):"Continue   Enter",
              Look::Primary);
            if(now<a.notice_until){
              const mjrRect box{side,map.bottom+212,side_width,54};
              shape(box,10,{.30f,.16f,.11f,.96f},{1,.70f,.40f,.35f});
              lines({box.left+12,box.bottom+box.height-8,box.width-24,box.height-12},a.notice,{1,.86f,.64f,1},{1,.86f,.64f,1});
            }
          }else{
          const auto panel=menu_panel_bounds(ui_width,ui_height);
          mjr_rectangle({0,0,width,height},.005f,.01f,.021f,.60f);
          shape(panel,18,{.058f,.072f,.095f,.985f},{1,1,1,.07f});
          std::string robot_name;
          for(unsigned char ch:sim.config().name){
            if(ch>=128)break; // MuJoCo's label font is ASCII-only.
            robot_name.push_back(char(ch));
          }
          while(!robot_name.empty()&&robot_name.back()==' ')robot_name.pop_back();
          const std::string suffix="  |  Driver Station";
          const int station_limit=ui_pixels({0,0,panel.width-48,1}).width;
          if(robot_name.empty())robot_name="Robot";
          if(ui::text_width(r.context,mjFONT_NORMAL,robot_name+suffix)>station_limit){
            while(robot_name.size()>4&&ui::text_width(r.context,mjFONT_NORMAL,robot_name+"..."+suffix)>station_limit)
              robot_name.pop_back();
            const auto last_word=robot_name.find_last_of(' ');
            if(last_word!=std::string::npos&&last_word>12)robot_name.resize(last_word);
            robot_name+="...";
          }
          const std::string station=robot_name+suffix;
          words({panel.left+24,panel.bottom+420,panel.width-48,28},mjFONT_NORMAL,station,accent_ink);
          words({panel.left+24,panel.bottom+356,panel.width-48,58},mjFONT_BIG,
            a.ready_screen?"Set Up a Session":"Session Paused",title_ink);
          words({panel.left+24,panel.bottom+319,panel.width-48,27},mjFONT_NORMAL,
            a.session_mode==App::SessionMode::Skills?"Driver skills  -  a timed run":
            a.session_mode==App::SessionMode::Auton?
              (a.external_auton&&a.plugin_selected?"Autonomous - run your robot code":
                "Autonomous - build and run a routine"):
            "Free practice  -  drive at your own pace",body_ink);
          const int third=(panel.width-64)/3;
          if(a.ready_screen){
            auto mode_card=[&](int index,App::SessionMode mode,const char* title,bool enabled=true){
              const mjrRect box{panel.left+24+index*(third+8),panel.bottom+250,third,54};
              button(box,title,!enabled?Look::Disabled:a.session_mode==mode?Look::Selected:Look::Secondary);
            };
            mode_card(0,App::SessionMode::Practice,"1   Free Practice");
            mode_card(1,App::SessionMode::Skills,sim.config().has_field?"2   Skills":"2   Skills (no field)",
                      sim.config().has_field);
            mode_card(2,App::SessionMode::Auton,"3   Autonomous");
          }else button({panel.left+24,panel.bottom+250,panel.width-48,54},
            "Session paused  -  press Enter to resume",Look::Chip);
          shape({panel.left+24,panel.bottom+160,panel.width-48,72},10,{.075f,.093f,.12f,1});
          words({panel.left+40,panel.bottom+198,panel.width-80,28},mjFONT_NORMAL,"Input",muted_ink,ui::Align::Left);
          words({panel.left+40,panel.bottom+198,panel.width-80,28},mjFONT_NORMAL,a.input_source(),title_ink,ui::Align::Right);
          words({panel.left+40,panel.bottom+166,panel.width-80,28},mjFONT_NORMAL,"Controls",muted_ink,ui::Align::Left);
          char keyboard_hint[90];const auto& drive_keys=sim.config().drive_keys;
          // A tank cannot strafe, so its hint leaves the strafe keys out.
          if(sim.config().drivetrain_type=="tank")
            std::snprintf(keyboard_hint,sizeof(keyboard_hint),"%c/%c drive   %c/%c turn",
              drive_keys[0],drive_keys[1],drive_keys[4],drive_keys[5]);
          else std::snprintf(keyboard_hint,sizeof(keyboard_hint),"%c/%c drive   %c/%c strafe   %c/%c turn",
            drive_keys[0],drive_keys[1],drive_keys[3],drive_keys[2],drive_keys[4],drive_keys[5]);
          const bool keyboard_input=std::string(a.input_source()).find("Keyboard")!=std::string::npos;
          words({panel.left+40,panel.bottom+166,panel.width-80,28},mjFONT_NORMAL,
            keyboard_input?keyboard_hint:sim.config().bodies.empty()?
              "Sticks drive   R1/R2 lift   Y/B intake":"F1 shows this robot's controls",
            body_ink,ui::Align::Right);
          const int half=(panel.width-60)/2;
          button({panel.left+24,panel.bottom+105,half,40},"F1   Controls",Look::Secondary);
          button({panel.left+panel.width-24-half,panel.bottom+105,half,40},"T   Driver POV",Look::Secondary);
          button({panel.left+24,panel.bottom+26,panel.width-48,54},
            a.ready_screen?"Choose Starting Position":"Resume Driving",
            Look::Primary,mjFONT_BIG);
          if(now<a.notice_until)words({panel.left+24,panel.bottom+5,panel.width-48,20},mjFONT_NORMAL,
            a.notice,{.98f,.72f,.32f,1});
          }
        }
        }
        if(a.saved_open){
          mjr_rectangle({0,0,width,height},.005f,.01f,.021f,.72f);
          const auto list=saved_panel_bounds(ui_width,ui_height,a.saved_autons.size());
          const double hover_x=a.mouse_x,hover_y=ui_height-a.mouse_y;
          const auto lp=ui_pixels(list);
          {
            ui::Scope paint(width,height);
            ui::rounded_rect(lp.left,lp.bottom,lp.width,lp.height,16*unit,{.058f,.072f,.095f,.985f});
            ui::rounded_outline(lp.left,lp.bottom,lp.width,lp.height,16*unit,unit,{1,1,1,.07f});
          }
          const mjrRect heading{list.left+20,list.bottom+list.height-50,list.width-40,34};
          ui::label(r.context,mjFONT_NORMAL,"Saved Programs",ui_pixels(heading),{.96f,.97f,.99f,1},width,height,
                    ui::Align::Left,4*unit);
          ui::label(r.context,mjFONT_NORMAL,"Select a program for this robot",ui_pixels(heading),
                    {.50f,.57f,.65f,1},width,height,ui::Align::Right,4*unit);
          for(size_t i=0;i<saved_visible_rows(list,a.saved_autons.size());++i){
            const auto row=saved_row_bounds(list,i);const bool selected=i==a.saved_cursor;
            const bool hot=hover_x>=row.left&&hover_x<=row.left+row.width&&hover_y>=row.bottom&&hover_y<=row.bottom+row.height;
            std::string status=a.saved_status(i);
            const bool ready=status=="READY"||status=="ROUTINE";
            for(size_t c=1;c<status.size();++c)status[c]=char(std::tolower(static_cast<unsigned char>(status[c])));
            const auto rp=ui_pixels(row);
            const mjrRect pill{row.left+row.width-124,row.bottom+(row.height-24)/2,112,24};
            {
              ui::Scope paint(width,height);
              ui::rounded_rect(rp.left,rp.bottom,rp.width,rp.height,9*unit,
                selected?ui::Color{.07f,.22f,.19f,1}:hot?ui::Color{.13f,.16f,.20f,1}:ui::Color{.085f,.105f,.135f,1});
              if(selected)ui::rounded_outline(rp.left,rp.bottom,rp.width,rp.height,9*unit,1.2*unit,{.20f,.86f,.67f,1});
              const auto pp=ui_pixels(pill);
              ui::rounded_rect(pp.left,pp.bottom,pp.width,pp.height,12*unit,
                ready?ui::Color{.10f,.30f,.24f,1}:ui::Color{.33f,.23f,.08f,1});
            }
            ui::label(r.context,mjFONT_NORMAL,a.saved_autons[i].name,ui_pixels({row.left,row.bottom,row.width-140,row.height}),
                      {.96f,.97f,.99f,1},width,height,ui::Align::Left,16*unit);
            ui::label(r.context,mjFONT_NORMAL,status,ui_pixels(pill),
                      ready?ui::Color{.48f,.92f,.74f,1}:ui::Color{.99f,.79f,.42f,1},width,height);
          }
          ui::label(r.context,mjFONT_NORMAL,"Enter: autonomous    D: driver control    E: edit code    Esc: back",
                    ui_pixels({list.left+20,list.bottom+12,list.width-40,30}),{.50f,.57f,.65f,1},width,height);
        }
        if(rebuild.valid()){
          char text[200];std::snprintf(text,sizeof text,"Preparing the %s field  (%.0f s)\nA robot not in the model cache compiles its CAD once (about 40 s for the tank);\nthe current field keeps running until it is ready.",
            rebuild_skills?"Skills":"Practice",now-rebuild_started);
          const mjrRect box{18,ui_height-110,std::min(ui_width-36,640),92};
          {const auto backing=ui_pixels(box);ui::Scope paint(width,height);
           ui::rounded_rect(backing.left,backing.bottom,backing.width,backing.height,10*unit,{.035f,.045f,.06f,1});}
          card(box,text,{.20f,.86f,.67f});
        }
        if(a.code.open){
          if(a.saved_building()){
            const auto progress=a.saved_build.progress();
            a.code.build_status=progress.stage+(progress.total>0?" "+std::to_string(progress.done)+"/"+std::to_string(progress.total):"")+
              (progress.detail.empty()?"":": "+progress.detail);
          }
          codeui::draw(a.code,{r.context,width,height,ui_width,ui_height,unit},now);
        }
        // Saved auton build: what the builder is doing now and for how long, or
        // why it failed and where the full log is. Drawn above everything else.
        if(!a.saved_build_title.empty()&&!a.code.open){
          std::string text=a.saved_build_title;
          double fraction=-1;
          if(a.saved_building()){
            const auto progress=a.saved_build.progress();
            std::string stage=progress.stage=="scan"?"Reading the profile and source":
              progress.stage=="copy"?"Copying source: "+progress.detail:
              progress.stage=="portmap"?"Port/device map "+progress.detail:
              progress.stage=="compile"?(progress.total>0?"Compiling "+std::to_string(progress.done)+" of "+
                std::to_string(progress.total)+" changed files":"Checking cached objects: "+progress.detail):
              progress.stage=="link"?"Linking: "+progress.detail:
              progress.stage=="done"?"Built; starting the program":"Starting the builder";
            char elapsed[64];std::snprintf(elapsed,sizeof(elapsed),"  (%.0f s)",progress.elapsed_s);
            text+="\n"+stage+elapsed+"\nEsc cancels   |   Build log: "+a.saved_build.log().filename().string();
            if(progress.stage=="compile"&&progress.total>0)fraction=double(progress.done)/progress.total;
          }else text+="\n"+a.saved_build_text;
          // The compiler can return arbitrarily long lines and absolute paths.
          // Keep the overlay inside the window; the terminal retains full text.
          const double line_limit=std::max(140,std::min(ui_width-36,960)-44)*unit;
          std::string visible;
          size_t offset=0;int visible_rows=0;
          while(offset<text.size()&&visible_rows<5){
            const size_t end=text.find('\n',offset);
            std::string row=text.substr(offset,end==std::string::npos?std::string::npos:end-offset);
            if(ui::text_width(r.context,mjFONT_NORMAL,row)>line_limit){
              const bool path=row.rfind("Log: ",0)==0;
              if(path){
                const std::string prefix="Log: ...";
                while(row.size()>5&&ui::text_width(r.context,mjFONT_NORMAL,prefix+row.substr(5))>line_limit)
                  row.erase(5,1);
                row=prefix+row.substr(5);
              }else{
                while(!row.empty()&&ui::text_width(r.context,mjFONT_NORMAL,row+"...")>line_limit)row.pop_back();
                row+="...";
              }
            }
            if(!visible.empty())visible+='\n';visible+=row;++visible_rows;
            if(end==std::string::npos){offset=text.size();break;}
            offset=end+1;
          }
          if(offset<text.size()&&visible_rows==5)visible+="\nFull details are in the build log";
          text=std::move(visible);
          const int rows=int(std::count(text.begin(),text.end(),'\n'))+1;
          const mjrRect box{18,112,std::min(ui_width-36,960),24*rows+(fraction>=0?30:16)};
          {
            // Opaque, so setup buttons underneath never read through the text.
            const auto backing=ui_pixels(box);
            ui::Scope paint(width,height);
            ui::rounded_rect(backing.left,backing.bottom,backing.width,backing.height,10*unit,{.035f,.045f,.06f,1});
          }
          card(box,text.c_str(),a.saved_building()?std::array<float,3>{.20f,.86f,.67f}:std::array<float,3>{.98f,.36f,.30f});
          if(fraction>=0){
            const auto bar=ui_pixels({box.left+18,box.bottom+10,box.width-36,6});
            ui::Scope paint(width,height);
            ui::rounded_rect(bar.left,bar.bottom,bar.width,bar.height,3*unit,{1,1,1,.10f});
            ui::rounded_rect(bar.left,bar.bottom,std::max(double(bar.height),bar.width*fraction),bar.height,3*unit,{.20f,.86f,.67f,1});
          }
        }
        if(a.auton_editor_open){
          mjr_rectangle({0,0,width,height},.008f,.012f,.022f,.94f);
          const int panel_width=std::min(ui_width-36,760);
          // Columns are drawn at fixed positions, as in the mechanism panel: the UI font
          // is proportional, so padding with spaces left TARGET, TIME and POWER drifting
          // from row to row with the width of each action name.
          const size_t first=a.auton_selected>3?a.auton_selected-3:0;
          const size_t last=std::min(a.auton_draft.steps.size(),first+8);
          std::vector<std::array<std::string,5>> table{{"STEP","ACTION","TARGET","TIME","POWER"}};
          for(size_t i=first;i<last;++i){const auto& step=a.auton_draft.steps[i];
            const std::string action=step.joint.empty()?step.action:step.action+" "+step.joint;
            char power[12],number[8],time[16];
            if(step.action=="drive"||step.action=="strafe"||step.action=="turn"||
               step.action=="collect"||step.action=="score")
              std::snprintf(power,sizeof(power),"%.0f%%",step.power*100);
            else std::snprintf(power,sizeof(power),"--");
            std::snprintf(number,sizeof(number),"%c %02d",i==a.auton_selected?'>':' ',int(i+1));
            std::snprintf(time,sizeof(time),"%.1fs",step.timeout_s);
            table.push_back({number,action.size()>22?action.substr(0,22):action,a.auton_value_label(step),time,power});
          }
          const bool more=last<a.auton_draft.steps.size();
          const int rows_height=79+int(last-first)*21+(more?20:0);
          const mjrRect box{18,ui_height-18-rows_height,panel_width,rows_height};
          // The card draws the frame and the title; blank lines keep its height.
          std::string rows="AUTONOMOUS EDITOR  /  "+a.auton_draft.name+std::string(table.size(),'\n');
          if(more)rows+="\n";
          card(box,rows.c_str(),{.19f,.82f,.72f});
          const auto outer=ui_pixels(box);
          const int line=ui::line_height(r.context,mjFONT_NORMAL);const double pitch=line*1.18;
          const double columns[5]{18,70,250,362,430};
          for(size_t row=0;row<=table.size();++row){
            const double baseline=outer.bottom+outer.height-9*unit-line*.82-(row+1)*pitch;
            if(row==table.size()){
              if(more)ui::text(r.context,mjFONT_NORMAL,"... more steps below",outer.left+columns[0]*unit,baseline,
                               {.72f,.78f,.85f,1},width,height);
              continue;
            }
            const bool selected_row=row>0&&first+row-1==a.auton_selected;
            const ui::Color ink=row==0?ui::Color{.95f,.97f,.99f,1}:selected_row?ui::Color{.20f,.86f,.67f,1}:ui::Color{.72f,.78f,.85f,1};
            for(int c=0;c<5;++c)
              ui::text(r.context,mjFONT_NORMAL,table[row][size_t(c)],outer.left+columns[c]*unit,baseline,ink,width,height);
          }
          const auto& selected=a.auton_draft.steps[a.auton_selected];
          const std::string selected_action=selected.joint.empty()?selected.action:selected.action+" "+selected.joint;
          char options[480];std::snprintf(options,sizeof(options),
            "SELECTED %d / %d  |  %s\n"
            "[Up/Down] Select  [PgUp/PgDn] Move  [I] Add  [Delete] Remove\n"
            "Bracket keys: action  [Left/Right] value  [T/U] time  [G/J] power\n"
            "[L] Loader: %s  [C] Payload: %s  [H/K] Set/clear start\n"
            "[S] Save draft  [Y] Run draft  [F7/Esc] Close\n%s",
            int(a.auton_selected+1),int(a.auton_draft.steps.size()),selected_action.c_str(),
            selected.loader<0?"nearest":std::to_string(selected.loader+1).c_str(),
            selected.pair?"Cup+Pin":selected.cups?"Cup":"Pin",
            now<a.notice_until?a.notice.c_str():"Saved to routines/draft-auton.json");
          card({18,30,panel_width,165},options,{.96f,.69f,.13f});
        }
        frame_render=frame_scene+glfwGetTime()-render_start;render_total+=frame_render;++measured_frames;
        // Full screen animates in over about a second; wait for the display-sized buffer.
        const bool fullscreen_pending=smoke_fullscreen&&width<=2400&&measured_frames<900;
        if(smoke_resize&&!resize_verified&&measured_frames>=80&&!fullscreen_pending){
          if(width<1500||height<900||(smoke_fullscreen&&width<=2400))throw std::runtime_error("resize smoke did not enlarge the framebuffer");
          int red=0;
          for(int py=1;py<=3;++py)for(int px=1;px<=3;++px){
            unsigned char rgb[3]{};
            mjr_readPixels(rgb,nullptr,{width*px/4,height*py/4,1,1},&r.context);
            red+=(rgb[0]>245&&rgb[1]<10&&rgb[2]<10);
          }
          if(red>=5)throw std::runtime_error("large framebuffer lost its 3D scene after resize");
          std::cout<<"resized framebuffer "<<width<<"x"<<height<<" verified with the 3D scene present\n";
          resize_verified=true;
        }
        // Every smoke assertion below reads live simulation state or drives the
        // keyboard, so the physics task is joined before any of them run.
        if(smoke&&(s.time_s>=6||sim.config().cad_preview||smoke_code))finish_physics();
        if(smoke_plugin&&smoke_menu&&a.ready_screen&&measured_frames>=30){
          if(smoke_plugin_setup_state==0)a.key(GLFW_KEY_3);
          else if(smoke_plugin_setup_state==1)a.key(GLFW_KEY_1);
          else if(smoke_plugin_setup_state==2)a.key(GLFW_KEY_ENTER);
          else if(smoke_plugin_setup_state==3){
            a.key(GLFW_KEY_ENTER);
            if(!a.mode_start_pending&&(!a.plugin_running||a.ready_screen))
              throw std::runtime_error("plug-in did not start at the selected wall pose");
          }
          ++smoke_plugin_setup_state;
        }
        if(smoke_plugin&&smoke_menu&&smoke_plugin_setup_state>=4&&!a.ready_screen&&
           !a.plugin_running&&!plugin_finished)
          throw std::runtime_error("Auton Simulator did not start the selected desktop plug-in");
        if(smoke_menu&&!smoke_plugin&&a.ready_screen&&measured_frames>=30){
          if(sim.ticks()!=0||!a.paused)throw std::runtime_error("ready screen advanced physics before Start");
          if(smoke_setup_state==0){
            save_frame(r.context,width,height,"/private/tmp/vex-sim-menu.ppm");
            a.key(sim.config().has_field?GLFW_KEY_2:GLFW_KEY_1);
            if(a.skills!=sim.config().has_field||
               a.setup_stage!=App::SetupStage::Quadrant)
              throw std::runtime_error("mode selection did not open the start picker");
          }else if(smoke_setup_state==1){
            if(sim.config().has_field){
              if(sim.config().field.pieces.size()!=82||sim.match_stock(0,false)!=7||
                 sim.match_stock(0,true)!=7||sim.match_stock(2,false)!=0)
                throw std::runtime_error("Skills picker did not build the RSC4 field and reserve stock");
            }
            save_frame(r.context,width,height,"/private/tmp/vex-sim-quadrant.ppm");
            a.key(GLFW_KEY_1);
            if(a.setup_stage!=App::SetupStage::Position||
               a.start_quadrant!=vexsim::StartQuadrant::R1)
              throw std::runtime_error("start picker accepted the wrong quadrant");
          }else if(smoke_setup_state==2){
            save_frame(r.context,width,height,"/private/tmp/vex-sim-wall.ppm");
            a.key(GLFW_KEY_ENTER);
            if(a.setup_stage!=App::SetupStage::Heading)
              throw std::runtime_error("wall selection did not advance to heading");
          }else if(smoke_setup_state==3){
            save_frame(r.context,width,height,"/private/tmp/vex-sim-heading.ppm");
            a.back_setup();a.back_setup();a.back_setup();
            a.key(GLFW_KEY_3);a.key(GLFW_KEY_1);a.key(GLFW_KEY_ENTER);a.key(GLFW_KEY_ENTER);
            if(!a.mode_start_pending||!a.ready_screen)
              throw std::runtime_error("Auton wall start was not queued for its field mode");
          }else if(smoke_setup_state==4){
            if(!a.auton_editor_open||!a.auton_draft.start.set)
              throw std::runtime_error("Auton selection did not carry the wall start into its editor");
            a.key(GLFW_KEY_F7);
            a.back_setup();a.back_setup();a.back_setup();
            a.key(GLFW_KEY_1);a.key(GLFW_KEY_1);a.key(GLFW_KEY_ENTER);
            if(a.skills||a.session_mode!=App::SessionMode::Practice)
              throw std::runtime_error("Free Practice selection did not clear the Skills timer");
            a.key(GLFW_KEY_ENTER);
            if(!a.mode_start_pending||a.setup_stage!=App::SetupStage::Heading)
              throw std::runtime_error("wall start was not queued after changing field modes");
          }
          ++smoke_setup_state;
        }
        if(smoke_menu&&!smoke_plugin&&!a.ready_screen&&smoke_editor_state<2){
          if(smoke_editor_state==0){
            if(sim.config().has_field&&sim.config().field.pieces.size()!=115)
              throw std::runtime_error("practice mode did not restore its full field inventory");
            a.key(GLFW_KEY_F7);smoke_editor_state=1;
          }
          else {save_frame(r.context,width,height,"/private/tmp/vex-sim-auton-editor.ppm");
            a.key(GLFW_KEY_F7);a.key(GLFW_KEY_P);smoke_editor_state=2;}
        }
        if(smoke&&sim.config().cad_preview&&now-smoke_start>=2){
          save_frame(r.context,width,height,"/private/tmp/vex-sim-smoke.ppm");
          a.key(GLFW_KEY_P);a.key(GLFW_KEY_N);
          if(!a.paused||a.single_step||sim.ticks()!=0)throw std::runtime_error("CAD preview must remain static");
          smoke_checked=true;glfwSetWindowShouldClose(r.window,1);
        }
        // Driver code through the window: a scripted controller pushes the left
        // stick forward for one simulated second through opcontrol(), then X,
        // which makes the fixture return. Proves the window's controller reaches
        // the program on the same control ticks as autonomous.
        if(smoke_driver&&measured_frames>=30){
          if(smoke_driver_state==0){
            if(a.ready_screen)a.begin_driving();
            vexsim_controller_input forward{};forward.connected=1;forward.analog[1]=127;
            a.scripted_controller=forward;a.key(GLFW_KEY_Y);
            if(!a.plugin_running||!a.external_auton->driver())throw std::runtime_error("driver code did not start: "+a.notice);
            smoke_driver_start=sim.state();smoke_driver_state=1;
          }else if(smoke_driver_state==1){
            if(plugin_failed)throw std::runtime_error("driver code failed: "+a.notice);
            if(s.time_s-smoke_driver_start.time_s>=1){
              const double moved=std::hypot(s.x_m-smoke_driver_start.x_m,s.y_m-smoke_driver_start.y_m);
              std::cout<<"Driver code drove "<<moved<<" m in "<<s.time_s-smoke_driver_start.time_s<<" s from the left stick\n";
              if(moved<.2)throw std::runtime_error("the forward stick did not drive the robot through opcontrol()");
              vexsim_controller_input exit{};exit.connected=1;exit.buttons=1u<<6; // X
              a.scripted_controller=exit;smoke_driver_state=2;
            }
          }else if(smoke_driver_state==2){
            if(plugin_failed)throw std::runtime_error("driver code failed: "+a.notice);
            if(plugin_finished){
              std::cout<<"PASS: window controller drives original opcontrol(); X returned from it\n";
              smoke_checked=true;glfwSetWindowShouldClose(r.window,1);
            }else if(s.time_s-smoke_driver_start.time_s>4)throw std::runtime_error("opcontrol() did not see the X button");
          }
        }
        // Choosing Skills on the ready screen rebuilds the field off the UI thread: the
        // window must keep presenting frames until the new field is swapped in.
        if(smoke_mode_switch&&measured_frames>=30){
          static int stage=0;static int frames_during=0;static double began=0;
          if(stage==0){a.key(GLFW_KEY_2);began=now;stage=1;
            if(!a.mode_rebuild_requested)throw std::runtime_error("choosing Skills did not request a field rebuild");}
          else if(stage==1){
            if(rebuild.valid()||a.mode_rebuild_requested)++frames_during;
            else{
              std::cout<<"mode switch: Skills field swapped in after "<<now-began<<" s; "<<frames_during<<" frames presented meanwhile\n";
              if(!model_skills||!a.skills)throw std::runtime_error("Skills field was not swapped in");
              if(now-began>1&&frames_during<10)throw std::runtime_error("window stopped presenting frames during the field rebuild");
              std::cout<<"PASS: field rebuild keeps the window responsive\n";
              smoke_checked=true;glfwSetWindowShouldClose(r.window,1);stage=2;
            }
            if(now-began>300)throw std::runtime_error("Skills field rebuild did not finish in 300 s");
          }
        }
        // Step 10 code panel, driven through its own keys as a user would: open the
        // first code auton, type a compile error, build, jump to it, fix it, build,
        // run twice (identical traces), stop a run, crash a run, save to source only
        // on the second press, then create, break, fix and run a routine.
        if(smoke_code&&measured_frames>=30){
          const double t_now=glfwGetTime();
          auto press=[&](int key,int mods=0){a.code_request(a.code.key(key,mods,t_now));};
          auto type=[&](const std::string& text){for(unsigned char ch:text)a.code.character(ch);};
          auto frame=[&](const char* name){save_frame(r.context,width,height,(smoke_code_dir/name).string().c_str());
            std::cout<<"code smoke frame "<<(smoke_code_dir/name).string()<<"\n";};
          auto fail=[&](const std::string& why){throw std::runtime_error("code panel smoke: "+why);};
          auto read=[](const std::filesystem::path& path){std::ifstream in(path);std::stringstream t;t<<in.rdbuf();return t.str();};
          static std::string original_text;static int auton_line=-1;static std::string first_signature;static double state_since=0;
          static int code_index=-1;
          constexpr int cmd=GLFW_MOD_SUPER;
          const auto phase=a.code.phase;
          const bool busy=phase==codeui::Phase::Building||a.saved_building();
          if(t_now-smoke_start>900)fail("timed out in state "+std::to_string(smoke_code_state));
          bool hold=false;
          switch(smoke_code_state){
            case 0:{
              const auto list=vexsim::load_saved_autons(a.profile_path,a.repo_root);
              for(size_t i=0;i<list.size()&&code_index<0;++i)if(list[i].code())code_index=int(i);
              if(code_index<0)fail("the profile's autons.json lists no code auton");
              a.open_code(code_index);
              if(!a.code.open||!a.code.has_file()||a.code.current()!="src/main.cpp")fail("panel did not open src/main.cpp first");
              original_text=read(a.code.workspace.original("src/main.cpp"));
              for(size_t i=0;i<a.code.buffer.lines().size();++i)if(a.code.buffer.lines()[i].find("void autonomous")!=std::string::npos){auton_line=int(i)+1;break;}
              if(auton_line<0)fail("no autonomous() in src/main.cpp");
              a.code.buffer.go_to(auton_line,1);press(GLFW_KEY_RIGHT,cmd);press(GLFW_KEY_ENTER);type("int broken = ;");
              break;
            }
            case 1:frame("code-edit.ppm");press(GLFW_KEY_B,cmd);break;
            case 2:{
              if(busy){hold=true;break;}
              if(phase!=codeui::Phase::BuildFailed)fail("a compile error did not fail the build");
              const auto at=std::find_if(a.code.diagnostics.begin(),a.code.diagnostics.end(),[&](const auto& d){
                return d.file=="src/main.cpp"&&d.line==auton_line+1&&d.severity=="error";});
              if(at==a.code.diagnostics.end()){for(const auto& d:a.code.diagnostics)std::cout<<"  "<<d.text()<<"\n";
                fail("no error at src/main.cpp:"+std::to_string(auton_line+1));}
              std::cout<<"code smoke: build failed at "<<at->text()<<"\n";
              if(read(a.code.workspace.original("src/main.cpp"))!=original_text)fail("the build changed the team checkout");
              if(!a.code.workspace.edited("src/main.cpp"))fail("the edit was not kept in the overlay");
              a.code.buffer.go_to(1,1);press(GLFW_KEY_E,cmd);
              if(a.code.buffer.row()!=auton_line)fail("Cmd+E did not go to the error line");
              frame("code-build-failed.ppm");
              press(GLFW_KEY_RIGHT,cmd);
              for(size_t n=a.code.buffer.lines()[size_t(a.code.buffer.row())].size()+1;n>0;--n)press(GLFW_KEY_BACKSPACE);
              press(GLFW_KEY_B,cmd);break;
            }
            case 3:
              if(busy){hold=true;break;}
              if(phase!=codeui::Phase::Built)fail("the fixed source did not build: "+(a.code.diagnostics.empty()?std::string():a.code.diagnostics[0].text()));
              if(a.code.workspace.edited("src/main.cpp"))fail("text equal to the original still has an overlay copy");
              press(GLFW_KEY_R,cmd);break;
            case 4:case 5:{
              if(busy||phase==codeui::Phase::Running){hold=true;break;}
              if(phase!=codeui::Phase::Finished)fail(std::string("run ended as ")+codeui::phase_name(phase)+": "+(a.code.diagnostics.empty()?a.notice:a.code.diagnostics.back().text()));
              const auto& e=a.code.trace.entries();
              const auto samples=std::count_if(e.begin(),e.end(),[](const auto& x){return x.kind=="sample";});
              if(e.empty()||samples<5||e.back().kind!="finish"||std::none_of(e.begin(),e.end(),[](const auto& x){return x.kind=="start";}))
                fail("trace lacks start, samples or finish");
              std::cout<<"code smoke: run "<<smoke_code_state-3<<" finished at "<<e.back().time_s<<" s with "<<samples<<" samples, signature "<<a.code.trace.signature()<<"\n";
              if(smoke_code_state==4){
                // Show the trace this frame; capture it on the next, once it is drawn.
                if(!a.code.show_trace){first_signature=a.code.trace.signature();a.code.show_trace=true;hold=true;break;}
                frame("code-run.ppm");press(GLFW_KEY_R,cmd);}
              else{if(a.code.trace.signature()!=first_signature)fail("two runs of the same text gave different traces");press(GLFW_KEY_R,cmd);state_since=t_now;}
              break;
            }
            case 6:
              if(phase!=codeui::Phase::Running||a.code_time()<.2){if(phase==codeui::Phase::Finished)fail("run finished before it could be stopped");hold=true;break;}
              press(GLFW_KEY_PERIOD,cmd);
              if(a.code.phase!=codeui::Phase::Stopped||a.code.trace.entries().back().kind!="stop"||a.plugin_running)fail("Cmd+. did not stop the run");
              std::cout<<"code smoke: stopped at "<<a.code.trace.entries().back().time_s<<" s\n";
              a.code.buffer.go_to(auton_line,1);press(GLFW_KEY_RIGHT,cmd);press(GLFW_KEY_ENTER);type("__builtin_trap();");
              press(GLFW_KEY_R,cmd);break;
            case 7:
              if(busy||phase==codeui::Phase::Running){hold=true;break;}
              if(phase!=codeui::Phase::Failed)fail(std::string("a crashing program ended as ")+codeui::phase_name(phase));
              if(a.code.diagnostics.empty()||a.code.diagnostics.back().message.find("crashed")==std::string::npos)fail("the crash is not a problem in the panel");
              std::cout<<"code smoke: failed run reported as "<<a.code.diagnostics.back().text()<<"\n";
              frame("code-run-failed.ppm");
              press(GLFW_KEY_D,cmd);press(GLFW_KEY_D,cmd);
              if(a.code.workspace.edited("src/main.cpp")||a.code.buffer.text()!=original_text)fail("Cmd+D twice did not discard the edit");
              break;
            case 8:{
              press(GLFW_KEY_UP,cmd);type("// edited in the code panel");press(GLFW_KEY_ENTER);press(GLFW_KEY_S,cmd);
              const auto source=a.code.workspace.original("src/main.cpp");
              if(read(source)!=original_text||!a.code.workspace.edited("src/main.cpp"))fail("Cmd+S wrote outside the overlay");
              press(GLFW_KEY_S,cmd|GLFW_MOD_SHIFT);
              if(read(source)!=original_text)fail("one Cmd+Shift+S changed the team checkout");
              press(GLFW_KEY_S,cmd|GLFW_MOD_SHIFT);
              if(read(source).rfind("// edited in the code panel",0)!=0||a.code.workspace.edited("src/main.cpp"))fail("confirmed Save to Source did not write the checkout");
              std::cout<<"code smoke: save to source wrote "<<source.string()<<" only on the second press\n";
              std::ofstream(source)<<original_text;a.code.load_file(t_now);
              press(GLFW_KEY_N,cmd);
              if(!a.code.open||a.code.code()||a.code.files.size()!=1)fail("Cmd+N did not open a new routine");
              press(GLFW_KEY_UP,cmd);type("x");press(GLFW_KEY_B,cmd);
              break;
            }
            case 9:
              if(phase!=codeui::Phase::BuildFailed||a.code.diagnostics.empty()||a.code.diagnostics[0].line!=1)fail("broken routine JSON not reported at line 1");
              std::cout<<"code smoke: routine error "<<a.code.diagnostics[0].text()<<"\n";
              frame("code-routine-error.ppm");
              press(GLFW_KEY_BACKSPACE);press(GLFW_KEY_R,cmd);break;
            case 10:{
              if(phase==codeui::Phase::Running){hold=true;break;}
              if(phase!=codeui::Phase::Finished)fail(std::string("routine run ended as ")+codeui::phase_name(phase));
              const auto& e=a.code.trace.entries();
              if(std::none_of(e.begin(),e.end(),[](const auto& x){return x.kind=="step";}))fail("routine trace has no step events");
              press(GLFW_KEY_ESCAPE);
              if(a.code.open)fail("Esc did not close the panel");
              std::cout<<"PASS: code panel edit, build errors at file:line, run, stop, crash, save to source, routine\n";
              smoke_checked=true;glfwSetWindowShouldClose(r.window,1);
              break;
            }
          }
          (void)state_since;
          if(!hold)++smoke_code_state;
        }
        // Saved Autons, as a team uses it: Auton Sim, a start pose, the list,
        // a run, then a re-run that must start from the same pose and end in
        // the same place.
        if(smoke_saved&&measured_frames>=30){
          bool hold=false;
          if(smoke_saved_state==0)a.key(GLFW_KEY_3);
          else if(smoke_saved_state==1)a.key(GLFW_KEY_1);
          else if(smoke_saved_state==2)a.key(GLFW_KEY_ENTER);
          else if(smoke_saved_state==3){a.open_saved();if(!a.saved_open)throw std::runtime_error("Saved Autons did not open: "+a.notice);}
          else if(smoke_saved_state==4){
            save_frame(r.context,width,height,"/private/tmp/vex-sim-saved.ppm");
            a.launch_saved(0);
            if(a.saved_autons[0].has_start){
              const auto pose=a.selected_start();
              a.view=App::View::Orbit;a.third_person=false;a.camera.type=mjCAMERA_FREE;
              a.camera.lookat[0]=pose.x_m+.3;a.camera.lookat[1]=pose.y_m+.35;a.camera.lookat[2]=.2;
              a.camera.azimuth=90;a.camera.elevation=-60;a.camera.distance=2.2;
            }
          }else if(smoke_saved_state==5){
            if(plugin_failed)throw std::runtime_error("saved auton failed: "+a.notice);
            if(a.saved_building()&&a.saved_build.progress().stage=="compile"&&!smoke_saved_building_frame){
              save_frame(r.context,width,height,"/private/tmp/vex-sim-saved-building.ppm");smoke_saved_building_frame=true;}
            if(!a.saved_building()&&a.saved_failed>=0)throw std::runtime_error("saved auton build failed: "+a.saved_build_text);
            if(a.plugin_running&&s.time_s>=smoke_saved_frame){
              const std::string path="/private/tmp/vex-sim-saved-t"+std::to_string(int(smoke_saved_frame))+".ppm";
              save_frame(r.context,width,height,path.c_str());smoke_saved_frame+=1;
            }
            if(!plugin_finished||(!a.plugin_running&&a.saved_pending>=0))hold=true;
            else{
              smoke_saved_end=plugin_end;plugin_finished=false;
              a.key(GLFW_KEY_Y);
              const auto again=sim.state();const auto pose=a.selected_start();
              if(!a.plugin_running||again.time_s!=0||std::hypot(again.x_m-pose.x_m,again.y_m-pose.y_m)>.02)
                throw std::runtime_error("re-run did not restart from the selected start pose");
            }
          }else if(smoke_saved_state==6){
            if(plugin_failed)throw std::runtime_error("saved auton re-run failed: "+a.notice);
            if(!plugin_finished)hold=true;
            else{
              const auto end=plugin_end;
              save_frame(r.context,width,height,"/private/tmp/vex-sim-saved-run.ppm");
              std::cout<<"Saved auton runs ended at ("<<smoke_saved_end.x_m<<", "<<smoke_saved_end.y_m<<") at "
                       <<smoke_saved_end.time_s<<" s and ("<<end.x_m<<", "<<end.y_m<<") at "<<end.time_s<<" s\n";
              if(end.time_s!=smoke_saved_end.time_s||end.x_m!=smoke_saved_end.x_m||end.y_m!=smoke_saved_end.y_m)
                throw std::runtime_error("re-running the saved auton from its start pose gave a different result");
              std::cout<<"PASS: Saved Autons list, build cache, run from start pose, identical re-run\n";
              smoke_checked=true;glfwSetWindowShouldClose(r.window,1);
            }
          }
          if(!hold)++smoke_saved_state;
        }
        if(smoke&&!smoke_saved&&!smoke_driver&&!smoke_code&&!smoke_mode_switch&&!sim.config().cad_preview&&s.time_s>=6&&(!smoke_resize||resize_verified)){
          if(smoke_plugin&&(!plugin_finished||plugin_failed))
            throw std::runtime_error("graphical autonomous plug-in did not finish cleanly");
          if(std::hypot(s.x_m-sim.config().start_x_m,s.y_m-sim.config().start_y_m)<.05)throw std::runtime_error("drive smoke failure: robot did not move");
          save_frame(r.context,width,height,"/private/tmp/vex-sim-smoke.ppm");
          std::cout<<"Smoke displacement="<<std::hypot(s.x_m-sim.config().start_x_m,s.y_m-sim.config().start_y_m)<<"m FPS="<<a.fps<<" backlog="<<a.lag_s<<"s\n";
          // Named MuJoCo phases, so a physics cost can be attributed rather than
          // guessed at. These are per-step averages over the whole run.
          const std::pair<const char*,int> phases[]{
            {"step",mjTIMER_STEP},{"position",mjTIMER_POSITION},{"velocity",mjTIMER_VELOCITY},
            {"constraint solve",mjTIMER_CONSTRAINT},{"collision",mjTIMER_POS_COLLISION},
            {"broadphase",mjTIMER_COL_BROAD},{"narrowphase",mjTIMER_COL_NARROW},
            {"make constraints",mjTIMER_POS_MAKE},{"project constraints",mjTIMER_POS_PROJECT},
            {"inertia",mjTIMER_POS_INERTIA},{"kinematics",mjTIMER_POS_KINEMATICS},{"advance",mjTIMER_ADVANCE}};
          std::cout<<"MuJoCo per-step phases (ms)\n";
          for(const auto& [label,index]:phases){
            const auto& t=sim.data()->timer[index];
            if(t.number)std::cout<<"  "<<label<<"="<<t.duration*1000/t.number<<"\n";
          }
          std::cout<<"  contacts="<<sim.data()->ncon<<" awake trees="<<sim.data()->ntree_awake
            <<" of "<<sim.model()->ntree<<"\n";
          const bool before_help=a.show_help;a.key(GLFW_KEY_F1);
          if(a.show_help==before_help)throw std::runtime_error("F1 help toggle failure");
          a.key(GLFW_KEY_F1);
          if(a.show_help!=before_help)throw std::runtime_error("F1 help did not close");
          const int before_lighting=a.lighting;
          a.key(GLFW_KEY_F3);
          if(a.lighting!=(before_lighting+1)%3)throw std::runtime_error("F3 lighting cycle failure");
          // Each visual tier must survive a scene rebuild in follow and overhead
          // views, while leaving the physics clock completely untouched.
          {
            const auto lighting_ticks=sim.ticks();
            a.key(GLFW_KEY_F);
            for(int view_case=0;view_case<2;++view_case){
              if(view_case==1){a.key(GLFW_KEY_O);a.key(GLFW_KEY_O);
                if(a.view!=App::View::Overhead)throw std::runtime_error("lighting check did not reach overhead view");}
              for(int tier=0;tier<3;++tier){
                a.lighting=tier;
                r.scene.flags[mjRND_SHADOW]=tier>=1;r.scene.flags[mjRND_REFLECTION]=tier==2;
                mjv_updateScene(sim.model(),sim.render_data(),&a.options,nullptr,&a.camera,mjCAT_ALL,&r.scene);
                if(r.scene.ngeom<=0)throw std::runtime_error("lighting cycle emptied the scene");
                if(r.scene.flags[mjRND_SHADOW]!=(tier>=1)||r.scene.flags[mjRND_REFLECTION]!=(tier==2))
                  throw std::runtime_error("scene did not take the lighting tier");
              }
            }
            if(sim.ticks()!=lighting_ticks)throw std::runtime_error("lighting cycle changed the physics clock");
            a.key(GLFW_KEY_F);
          }
          a.lighting=before_lighting;
          const bool before_resolution=a.native_resolution;a.key(GLFW_KEY_F5);
          if(a.native_resolution==before_resolution)throw std::runtime_error("F5 scene resolution toggle failure");
          a.key(GLFW_KEY_F5);
          const bool response=a.low_latency;a.key(GLFW_KEY_F6);
          if(a.low_latency==response)throw std::runtime_error("F6 response toggle failure");a.key(GLFW_KEY_F6);
          const auto camera_ticks=sim.ticks();a.key(GLFW_KEY_F);
          for(int cycle=0;cycle<3;++cycle){
            a.key(GLFW_KEY_O);
            // A station camera follows a robot across the field: its distance to
            // the target grows, while the driver's eye stays in one place.
            // A wall start near the station makes a real driver look sharply
            // downward; the old -30 degree check only suited the centre spawn.
            if(a.view!=App::View::Driver||a.third_person||a.camera.elevation<-80||
               !std::isfinite(a.camera.distance)||a.camera.distance<.5||
               a.camera.distance>sim.config().field_side_m*2)
              throw std::runtime_error("driver station camera cycle failure");
            a.key(GLFW_KEY_O);
            if(a.view!=App::View::Overhead||a.third_person||a.camera.elevation!=-90)throw std::runtime_error("overhead camera cycle failure");
            a.key(GLFW_KEY_O);
            if(a.view!=App::View::Orbit||a.third_person)throw std::runtime_error("orbit camera cycle failure");
            a.key(GLFW_KEY_O);
            if(a.view!=App::View::Follow||!a.third_person)throw std::runtime_error("follow camera cycle failure");
          }
          // The next press has to be predictable from every entry point, not
          // just from Follow: after a direct F recenter, after a C field orbit,
          // after T, and after a mouse pan that dropped the view into Orbit.
          a.key(GLFW_KEY_F);a.key(GLFW_KEY_O);
          if(a.view!=App::View::Driver)throw std::runtime_error("O after F did not reach the station view");
          a.key(GLFW_KEY_C);
          if(a.view!=App::View::Orbit||a.third_person)throw std::runtime_error("C did not enter field orbit");
          a.key(GLFW_KEY_O);
          if(a.view!=App::View::Follow||!a.third_person)throw std::runtime_error("O after C did not return to follow");
          a.key(GLFW_KEY_T);
          if(a.view!=App::View::Driver)throw std::runtime_error("T did not select the station view");
          a.view=App::View::Orbit;a.third_person=false;   // what a mouse pan leaves behind
          a.key(GLFW_KEY_O);
          if(a.view!=App::View::Follow)throw std::runtime_error("O after a mouse pan did not return to follow");
          // Orbit framing survives a full cycle away and back.
          a.key(GLFW_KEY_C);a.camera.azimuth=33;a.camera.distance=2.5;a.camera.lookat[0]=.75;
          for(int press=0;press<4;++press)a.key(GLFW_KEY_O);   // Follow, Driver, Overhead, Orbit
          if(a.view!=App::View::Orbit)throw std::runtime_error("cycle did not come back to orbit");
          if(std::abs(a.camera.azimuth-33)>1e-9||std::abs(a.camera.distance-2.5)>1e-9||
             std::abs(a.camera.lookat[0]-.75)>1e-9)throw std::runtime_error("orbit framing was not preserved across the cycle");
          a.key(GLFW_KEY_F);
          if(std::string(a.view_name())!="FOLLOW")throw std::runtime_error("the HUD camera name does not follow the view");
          if(sim.ticks()!=camera_ticks)throw std::runtime_error("camera changed physics clock");
          // Focus loss and a controller disappearing both have to read neutral,
          // and both have to drop the edge state they leave behind.
          a.previous_pad.buttons[0]=GLFW_PRESS;a.previous_v5.connected=true;
          const auto stale=a.input(r.window,1.0/60);
          if(!smoke_visible){
            if(stale.forward!=0||stale.strafe!=0||stale.turn!=0||stale.lift!=0||stale.intake!=0)
              throw std::runtime_error("an unfocused window did not read neutral");
            if(a.previous_pad.buttons[0]==GLFW_PRESS||a.previous_v5.connected)
              throw std::runtime_error("stale controller edge state survived focus loss");
          }
          const bool before_input_mode=a.keyboard_only;a.key(GLFW_KEY_F2);
          if(a.keyboard_only==before_input_mode)throw std::runtime_error("F2 input-mode smoke failure");
          a.key(GLFW_KEY_F2);
          a.key(GLFW_KEY_DOWN);
          if(!a.intake_forward)throw std::runtime_error("Down did not select intake-front driving");
          a.key(GLFW_KEY_DOWN);
          if(a.intake_forward)throw std::runtime_error("second Down did not restore claw-front driving");
          const double time=sim.state().time_s;a.key(GLFW_KEY_P);a.key(GLFW_KEY_N);
          if(!a.paused||!a.single_step)throw std::runtime_error("pause/step smoke failure");
          sim.step({});a.single_step=false;
          if(std::abs(sim.state().time_s-time-sim.config().timestep_s)>1e-9)throw std::runtime_error("step clock failure");
          {
            auto prior=std::move(a.auton_program);
            a.auton_program=std::make_unique<vexsim::AutonProgram>();
            a.auton_program->name="Smoke editor";
            vexsim::AutonStep first;first.action="wait";first.timeout_s=.5;
            a.auton_program->steps={first};
            a.key(GLFW_KEY_F7);
            if(!a.auton_editor_open||!a.paused)throw std::runtime_error("F7 did not open a paused routine editor");
            a.key(GLFW_KEY_I);a.key(GLFW_KEY_RIGHT_BRACKET);a.key(GLFW_KEY_RIGHT);
            if(a.auton_draft.steps.size()!=2||a.auton_draft.steps[1].action!="strafe"||a.auton_draft.steps[1].value<=.3)
              throw std::runtime_error("autonomous editor did not add and edit a step");
            if(!sim.config().bodies.empty()){
              const auto found=std::find_if(sim.config().bodies.begin(),sim.config().bodies.end(),
                [](const vexsim::BodySpec& body){return !body.command.empty()&&(body.hold||body.actuator=="pneumatic");});
              if(found!=sim.config().bodies.end()){
                for(int press=0;press<2*int(sim.config().bodies.size())+12&&
                    !(a.auton_draft.steps[1].action=="joint"&&a.auton_draft.steps[1].joint==found->command);++press)
                  a.key(GLFW_KEY_RIGHT_BRACKET);
                if(a.auton_draft.steps[1].action!="joint"||a.auton_draft.steps[1].joint!=found->command)
                  throw std::runtime_error("imported joint is missing from the autonomous editor");
                for(int press=0;press<80;++press)a.key(GLFW_KEY_RIGHT);
                double shared_max=found->max;
                for(const auto& peer:sim.config().bodies)if(peer.command==found->command)
                  shared_max=std::min(shared_max,peer.max);
                if(a.auton_draft.steps[1].value>shared_max+1e-9)
                  throw std::runtime_error("autonomous editor offered a target outside a paired joint's travel");
                vexsim::AutonRunner checked(a.auton_draft,sim.state(),&sim.config());
                (void)checked;
              }
            }
            a.key(GLFW_KEY_F7);
            if(a.auton_editor_open)throw std::runtime_error("F7 did not close the routine editor");
            a.auton_program=std::move(prior);
          }
          const int nearest=a.nearest_loader();
          if(nearest>=0){
          if(a.skills&&nearest>=2)throw std::runtime_error("nearest eligible Loader selection failure");
          // Right cycles Pin -> Cup -> Cup+Pin, so three presses come back round.
          const auto first_mode=a.load_type;a.key(GLFW_KEY_RIGHT);
          if(a.load_type==first_mode)throw std::runtime_error("Right did not switch Match Load type");
          a.key(GLFW_KEY_RIGHT);a.key(GLFW_KEY_RIGHT);
          if(a.load_type!=first_mode)throw std::runtime_error("Match Load type did not cycle back round in three presses");
          a.key(GLFW_KEY_RIGHT);
          const int before_stock=sim.match_stock(nearest,a.load_cups_selected());a.key(GLFW_KEY_UP);
          if(sim.match_stock(nearest,a.load_cups_selected())!=before_stock-1)throw std::runtime_error("Up did not introduce a finite Match Load");
          a.key(GLFW_KEY_UP);
          if(sim.match_stock(nearest,a.load_cups_selected())!=before_stock-1)throw std::runtime_error("occupied chute accepted a duplicate Match Load");
          a.key(GLFW_KEY_LEFT);
          if(a.notice.empty()||a.notice_until<=glfwGetTime())throw std::runtime_error("Loader feedback smoke failure");
          }
          a.key(GLFW_KEY_R);sim.reset();a.reset_requested=false;
          if(sim.ticks()!=0)throw std::runtime_error("reset smoke failure");
          smoke_checked=true;glfwSetWindowShouldClose(r.window,1);
        }
        const double swap_start=glfwGetTime();glfwSwapBuffers(r.window);frame_swap=glfwGetTime()-swap_start;swap_total+=frame_swap;
        // Software input-to-present: from this frame's input read to the return of the
        // buffer swap (with vsync, when the frame is queued for the next refresh). It
        // excludes USB/controller polling, compositor and display latency, so it is not
        // controller-to-photon latency.
        frame_input_present=std::chrono::duration<double>(std::chrono::steady_clock::now()-input_at).count();
      }
      finish_physics();
      // Charged after the join so a frame's physics time is complete, and only
      // once the one-time startup costs are behind us.
      if(measured_frames>warmup_frames)
        samples.push_back({glfwGetTime()-now,frame_physics,frame_render,frame_swap,frame_copy,frame_scene,0,
          sim.state().time_s-s.time_s,frame_input_age,frame_input_present});
      ++frames;if(now-fps_start>=.5){a.fps=frames/(now-fps_start);frames=0;fps_start=now;}
      if(width==0||height==0)glfwWaitEventsTimeout(.01);
      else if(!smoke&&!uncapped){
        // Give the GPU a 60 Hz workload instead of drawing millions of CAD
        // triangles hundreds of times per second. Physics keeps its 500 Hz
        // clock; events wake the wait early, with no worker running here.
        const double wait=1./60-(glfwGetTime()-now);if(wait>0)glfwWaitEventsTimeout(wait);
      }
    }
    if(smoke)std::cout<<"Response mode "<<(a.low_latency?"latest state":"overlapped pre-step state")<<"\n";
    if(smoke)std::cout<<"Scene raster "<<last_scene_width<<"x"<<last_scene_height<<" -> window "<<last_width<<"x"<<last_height
      <<" pixels; window samples="<<r.context.windowSamples<<" offscreen samples="<<r.context.offSamples
      <<" shadow map="<<r.context.shadowSize<<"\n";
    if(smoke_resize&&!resize_verified)throw std::runtime_error("resize smoke ended before the large scene was verified");
    if(smoke&&!smoke_checked)throw std::runtime_error("Smoke window closed before completion");
    if(smoke&&measured_frames)std::cout<<"Frame timing (CPU + graphics submission/swap): physics="<<physics_total*1000/measured_frames
      <<"ms render="<<render_total*1000/measured_frames<<"ms swap="<<swap_total*1000/measured_frames<<"ms frames="<<measured_frames
      <<" scene="<<scene_total*1000/measured_frames<<"ms copy="<<copy_total*1000/measured_frames<<"ms quality="<<(high_quality?"high":"balanced")
      <<" step="<<(a.low_latency?"calling thread":serial_physics?"deferred on calling thread":"worker overlaps scene")<<"\n";
    if(smoke&&!samples.empty()){
      auto quantile=[&](double FrameSample::*field,double fraction){
        std::vector<double> values;values.reserve(samples.size());
        for(const auto& sample:samples)values.push_back(sample.*field*1000);
        const size_t index=std::min(values.size()-1,static_cast<size_t>(fraction*(values.size()-1)+.5));
        std::nth_element(values.begin(),values.begin()+index,values.end());
        return values[index];
      };
      std::cout<<"Scene submitted "<<r.scene.ngeom<<" geoms of "<<r.scene.maxgeom<<" max on the last frame\n";
      std::cout<<"Model: "<<sim.model()->nbody<<" bodies, "<<sim.model()->ngeom<<" geoms, arena "<<sim.model()->narena/1048576.<<" MB, "
               <<sim.data()->ncon<<" contacts now, peak arena use "<<sim.data()->maxuse_arena/1048576.<<" MB\n";
      std::cout<<"Warm frame percentiles over "<<samples.size()<<" frames after "<<warmup_frames<<" warmup frames (ms)\n";
      // Render and swap are reported together as well as apart. The split between
      // them is an artifact of where the driver blocks waiting for the GPU: removing
      // geometry has been seen to move time from swap into render while their sum
      // stays put, so only the sum is a meaningful measure of graphics cost.
      for(auto& sample:samples)sample.graphics=sample.render+sample.swap;
      const std::pair<const char*,double FrameSample::*> fields[]{
        {"frame",&FrameSample::frame},{"physics",&FrameSample::physics},
        {"graphics (render+swap)",&FrameSample::graphics},
        {"  render",&FrameSample::render},{"  of which scene update",&FrameSample::scene},
        {"  swap",&FrameSample::swap},{"copy",&FrameSample::copy},{"simulation state age",&FrameSample::state_age},
        {"input age (read to first step)",&FrameSample::input_age},
        {"input to present (read to swap return)",&FrameSample::input_to_present}};
      for(const auto& [name,field]:fields)
        std::cout<<"  "<<name<<": median="<<quantile(field,.5)<<" p95="<<quantile(field,.95)
          <<" p99="<<quantile(field,.99)<<" max="<<quantile(field,1.)<<"\n";
    }
    if(smoke)std::cout<<(sim.config().cad_preview?"PASS: CAD preview render; physics controls disabled":"PASS: window/render, force-driven motion, pause/single-step/reset")<<"; framebuffer /private/tmp/vex-sim-smoke.ppm\n";
  }catch(const std::exception& e){std::cerr<<"ERROR: "<<e.what()<<'\n';return 1;}
}
