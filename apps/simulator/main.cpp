#include "vexsim/simulation.hpp"
#include "vexsim/frame_worker.hpp"
#include "vexsim/chase_camera.hpp"
#include "vexsim/autonomous.hpp"
#include "vexsim/external_auton.hpp"
#include "vexsim/driver.hpp"
#include "vexsim/v5_input.hpp"
#include "vexsim/v5_usb.hpp"
#include "vexsim/start_placement.hpp"
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <algorithm>
#include <chrono>
#include <future>
#include <memory>
#include <iostream>
#include <stdexcept>
#include <string>
#include <array>
#include <filesystem>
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
  void save_orbit(){ if(view==View::Orbit){orbit_saved=camera;orbit_framed=true;} }
  void orbit() {
    save_orbit();
    camera.type=mjCAMERA_FREE;
    if(orbit_framed)camera=orbit_saved;
    else {camera.lookat[0]=camera.lookat[1]=camera.lookat[2]=0;
      camera.distance=sim.config().field_side_m*1.4;camera.azimuth=90;camera.elevation=-42;}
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
  double plugin_last_time_s{};
  bool auton_finished{};
  bool auton_editor_open{};
  vexsim::AutonProgram auton_draft;
  size_t auton_selected{};
  std::filesystem::path auton_draft_file;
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
    view=View::Follow;third_person=true;chase.recenter(sim.state());camera=chase.view();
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
        if(external_auton&&plugin_selected){
          begin_driving();key(GLFW_KEY_Y);
        }else{
          key(GLFW_KEY_F7);
          auton_draft.start={true,pose.x_m,pose.y_m,pose.heading_deg};
          notice="Routine will start at the selected wall pose";notice_until=glfwGetTime()+4;
        }
      }else begin_driving();
    }catch(const std::exception& e){notice=std::string("Start blocked: ")+e.what();notice_until=glfwGetTime()+5;}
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
        if(plugin_running){plugin_running=false;notice="Autonomous plug-in stopped";}
        else try{
          external_auton->reset(sim.state());plugin_last_time_s=sim.state().time_s;
          plugin_running=true;auton.reset();notice="Autonomous plug-in running";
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
  vexsim::Command input(GLFWwindow* window,double dt){
    if(auton_editor_open)return neutral();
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
void key_callback(GLFWwindow* w,int key,int,int action,int){
  if(action!=GLFW_PRESS)return;
  if(key==GLFW_KEY_ESCAPE&&!app(w).auton_editor_open&&
     !(app(w).ready_screen&&app(w).setup_stage!=App::SetupStage::Mode))
    glfwSetWindowShouldClose(w,1);
  else app(w).key(key);
}
void menu_click_callback(GLFWwindow* window,int button,int action,int){
  if(button!=GLFW_MOUSE_BUTTON_LEFT||action!=GLFW_PRESS)return;
  auto& a=app(window);if(!a.paused||a.show_help||a.show_telemetry||a.auton_editor_open||a.sim.config().cad_preview)return;
  int width,height;glfwGetWindowSize(window,&width,&height);
  double x,y;glfwGetCursorPos(window,&x,&y);y=height-y;
  const auto panel=menu_panel_bounds(width,height);
  const auto inside=[&](mjrRect r){return x>=r.left&&x<=r.left+r.width&&y>=r.bottom&&y<=r.bottom+r.height;};
  if(a.ready_screen&&a.setup_stage!=App::SetupStage::Mode){
    const auto setup=setup_panel_bounds(width,height),map=setup_map_bounds(setup);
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
    if(argc<2)throw std::runtime_error("Usage: vex-sim PROFILE [--auton=routines/NAME.json|--auton-plugin=LIBRARY] [--smoke|--skills] [--driver-view] [--overlap-render] [--high-quality|--fast-lighting]");
    std::string v5_port,audit_dir;
    std::string auton_path,auton_plugin_path;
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
      else if(arg=="--controls")controls_open=true;
      else if(arg=="--telemetry")telemetry_open=true;
      else if(arg=="--skills")skills_mode=true;
      else if(arg=="--high-quality")high_quality=true;
      else if(arg=="--fast-lighting")fast_lighting=true;
      else if(arg=="--serial-physics")serial_physics=true;
      else if(arg=="--show-smoke")show_smoke=true;
      else if(arg=="--native-resolution")native_resolution=true;
      else if(arg=="--large-window")large_window=true;
      else if(arg=="--driver-view")station_view=true;
      else if(arg=="--overlap-render")overlap_render=true;
      else if(arg=="--uncapped")uncapped=true;
      else if(arg.rfind("--auton=",0)==0)auton_path=arg.substr(8);
      else if(arg.rfind("--auton-plugin=",0)==0)auton_plugin_path=arg.substr(15);
      else if(arg=="--smoke-plugin"){smoke=true;smoke_plugin=true;}
      else if(arg=="--smoke-plugin-menu"){smoke=true;smoke_plugin=true;smoke_menu=true;}
      else throw std::runtime_error("Unknown option: "+arg);
    }
    if(high_quality&&fast_lighting)throw std::runtime_error("Choose either --high-quality or --fast-lighting");
    if(!auton_path.empty()&&!auton_plugin_path.empty())
      throw std::runtime_error("Choose either --auton=ROUTINE or --auton-plugin=LIBRARY");
    if(smoke_plugin&&auton_plugin_path.empty())throw std::runtime_error("--smoke-plugin needs --auton-plugin=LIBRARY");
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
    a.ready_screen=(!smoke||smoke_menu)&&audit_dir.empty()&&!sim.config().cad_preview;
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
    glfwWindowHint(GLFW_COCOA_RETINA_FRAMEBUFFER,high_quality?GLFW_TRUE:GLFW_FALSE);
#endif
    const auto title="VEX V5 Simulator — "+sim.config().name;
    r.window=glfwCreateWindow(1200,800,title.c_str(),nullptr,nullptr);
    if(!r.window)throw std::runtime_error("Could not create OpenGL window");
    glfwSetWindowSizeLimits(r.window,760,560,GLFW_DONT_CARE,GLFW_DONT_CARE);
    if(large_window)glfwSetWindowSize(r.window,1600,1000);
    if(smoke&&(controls_open||smoke_menu)&&!large_window)glfwSetWindowSize(r.window,760,560);
    const bool smoke_visible=show_smoke||!smoke;
    if(audit_dir.empty()&&(!smoke||show_smoke))glfwFocusWindow(r.window);
    glfwMakeContextCurrent(r.window);glfwSwapInterval(1);glfwSetWindowUserPointer(r.window,&a);
    glfwSetKeyCallback(r.window,key_callback);glfwSetMouseButtonCallback(r.window,menu_click_callback);glfwSetCursorPosCallback(r.window,cursor_callback);glfwSetScrollCallback(r.window,scroll_callback);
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
      std::cout<<"Desktop autonomous plug-in loaded: "<<auton_plugin_path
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
    struct PhysicsFrame {double remainder,seconds,input_age;};
    // Per-frame samples, not just running means: a mean hides the stalls a driver
    // actually feels. The first frames are excluded because they carry one-time
    // texture upload, shader compilation and page-in costs.
    struct FrameSample {double frame,physics,render,swap,copy,scene,graphics{},state_age{},input_age{};};
    std::vector<FrameSample> samples;samples.reserve(4096);
    constexpr int warmup_frames=30;
    double physics_total=0,render_total=0,swap_total=0,copy_total=0,scene_total=0;int measured_frames=0;
    double frame_physics=0,frame_render=0,frame_swap=0,frame_copy=0,frame_scene=0;
    int last_scene_width=0,last_scene_height=0,last_width=0,last_height=0;
    double previous=glfwGetTime(),fps_start=previous;const double smoke_start=previous;int frames=0;bool smoke_checked=false,resize_requested=false,resize_verified=false,plugin_finished=false,plugin_failed=false;int smoke_editor_state=0,smoke_setup_state=0,smoke_plugin_setup_state=0;std::array<bool,3> captured_help{};
    bool model_skills=skills_mode;
    while(!glfwWindowShouldClose(r.window)){
      const double now=glfwGetTime(),elapsed=now-previous;previous=now;glfwPollEvents();
      if(smoke_resize&&!resize_requested&&measured_frames>=30){
        glfwSetWindowSize(r.window,1600,1000);resize_requested=true;
      }
      if(a.mode_rebuild_requested){
        a.mode_rebuild_requested=false;
        if(a.skills!=model_skills){
          // Build before replacing the live model, so a bad profile leaves the
          // current session usable. App and DriverInput reference `sim` itself;
          // moving a new Simulation into it keeps those references valid.
          auto selected=practice_config;
          if(a.skills){
            selected.field=vexsim::override_skills_field(std::move(selected.field));
            if(selected.claw.enabled)vexsim::add_override_preloads(selected.field);
          }
          vexsim::Simulation replacement(std::move(selected));
          replacement.select_preload(a.skills?replacement.config().field.skills_alliance:
            (a.start_quadrant==vexsim::StartQuadrant::R1||a.start_quadrant==vexsim::StartQuadrant::R2?"red":"blue"));
          mjr_freeContext(&r.context);mjv_freeScene(&r.scene);
          sim=std::move(replacement);
          mjv_makeScene(sim.model(),&r.scene,5000);
          mjr_makeContext(sim.model(),&r.context,high_quality?mjFONTSCALE_200:mjFONTSCALE_100);
          model_skills=a.skills;
          a.accumulator=0;a.lag_s=0;a.driver.reset(sim.state());a.chase.recenter(sim.state());
          std::cout<<(model_skills?"Skills":"Practice")<<" field ready: "
                   <<sim.config().field.pieces.size()<<" scoring objects\n";
        }
      }
      if(a.mode_start_pending){a.mode_start_pending=false;a.confirm_start();}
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
        // Routine time follows simulated motion even when rendering falls behind.
        const auto auton_state=sim.state();
        const double auton_dt=std::max(0.0,auton_state.time_s-a.auton_last_time_s);
        a.auton_last_time_s=auton_state.time_s;
        command=a.auton->advance(auton_state,auton_dt,&auton_loader,&auton_cups,&auton_pair);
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
        }
      }
      if(a.external_auton&&a.plugin_running&&!a.paused){
        try{
          const double sim_time=sim.state().time_s;
          const double dt=std::clamp(sim_time-a.plugin_last_time_s,1e-4,.1);
          a.plugin_last_time_s=sim_time;
          const auto next=a.external_auton->advance(sim.state(),dt);
          if(next){
            command=*next;
            const auto load=a.external_auton->load_request();
            if(load.kind==3)sim.introduce_match_pair(load.loader);
            else if(load.kind)sim.introduce_match_load(load.loader,load.kind==2);
          }
          else{a.plugin_running=false;plugin_finished=true;command={};a.notice="Autonomous plug-in finished";
               a.notice_until=now+5;}
        }catch(const std::exception& e){
          a.plugin_running=false;plugin_failed=true;command={};
          a.notice=std::string("Autonomous plug-in stopped: ")+e.what();a.notice_until=now+6;
        }
      }
      if(smoke&&!smoke_plugin&&(!smoke_menu||!a.ready_screen))command=sim.state().time_s>.25?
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
      auto advance=[&sim,command,paused,single,remaining,input_at]{
          const auto start=std::chrono::steady_clock::now();double rest=remaining;
          const double age=std::chrono::duration<double>(start-input_at).count();
          if(single)sim.step(command);
          int catchup=0;
          while(!paused&&rest>=sim.config().timestep_s&&catchup<100){
            sim.step(command);rest-=sim.config().timestep_s;++catchup;
          }
          return PhysicsFrame{rest,std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count(),age};
        };
      std::future<PhysicsFrame> physics;
      double frame_input_age=0;
      auto publish_physics=[&](const PhysicsFrame& result){
        a.accumulator=result.remainder;a.lag_s=result.remainder;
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
        const double scale=a.native_resolution?1.:std::min(1.,std::sqrt(balanced_scene_pixel_budget/pixels));
        const int scene_width=std::max(1,int(width*scale)),scene_height=std::max(1,int(height*scale));
        last_width=width;last_height=height;last_scene_width=width;last_scene_height=height;
        // A single-sample scene can be scaled only into a single-sample window.
        // Fall back to a direct render if a platform supplies a multisampled
        // default framebuffer despite the GLFW hint.
        if(scale<1.&&r.context.offFBO&&r.context.windowSamples==0){
          last_scene_width=scene_width;last_scene_height=scene_height;
          if(r.context.offWidth!=scene_width||r.context.offHeight!=scene_height)
            mjr_resizeOffscreen(scene_width,scene_height,&r.context);
          mjr_setBuffer(mjFB_OFFSCREEN,&r.context);const mjrRect source{0,0,scene_width,scene_height};
          mjr_render(source,&r.scene,&r.context);mjr_blitBuffer(source,viewport,1,0,&r.context);
          mjr_setBuffer(mjFB_WINDOW,&r.context);
        }else mjr_render(viewport,&r.scene,&r.context);
        int ui_width,ui_height;glfwGetWindowSize(r.window,&ui_width,&ui_height);
        ui_width=std::max(1,ui_width);ui_height=std::max(1,ui_height);
        const int font_scale=50*std::clamp(int(std::lround(2.*width/ui_width)),2,6);
        if(r.context.fontScale!=font_scale)mjr_changeFont(font_scale,&r.context);
        auto ui_pixels=[&](mjrRect bounds){return mjrRect{bounds.left*width/ui_width,bounds.bottom*height/ui_height,
          bounds.width*width/ui_width,bounds.height*height/ui_height};};
        auto card=[&](mjrRect bounds,const char* text,std::array<float,3> accent={.12f,.66f,.94f}){
          const auto outer=ui_pixels(bounds);
          mjr_rectangle(outer,.12f,.135f,.145f,.80f);
          const int rail=std::max(3,4*width/ui_width);
          mjr_rectangle({outer.left,outer.bottom,rail,outer.height},accent[0],accent[1],accent[2],1);
          const int inset=std::max(8,12*width/ui_width);
          mjr_overlay(mjFONT_NORMAL,mjGRID_TOPLEFT,
            {outer.left+inset,outer.bottom+4*height/ui_height,std::max(1,outer.width-inset-6),std::max(1,outer.height-8*height/ui_height)},
            text,nullptr,&r.context);
        };
        if(!a.auton_editor_open){
        const char* view=a.third_person?"Follow":a.view==App::View::Driver?"Driver":a.view==App::View::Overhead?"Overhead":"Orbit";
        const char* source=a.input_source();
        // MuJoCo's bitmap overlay font contains ASCII glyphs only.
        std::string robot_name;
        for(unsigned char ch:sim.config().name)if(ch<128)robot_name+=char(ch);
        if(robot_name.size()>42)robot_name=robot_name.substr(0,39)+"...";
        char header[384],robot_status[320],footer[512];
        const char* response=a.low_latency?"LIVE":"OVERLAP";
        if(a.skills)std::snprintf(header,sizeof(header),"%s\n%s  |  %s  |  %.1f s %s\n%s view  |  %.0f FPS  |  %s",
          robot_name.c_str(),a.paused?"Paused":"Running",source,a.skills_remaining_s,a.skills_done?"Run complete":"Practice timer",view,a.fps,response);
        else std::snprintf(header,sizeof(header),"%s\n%s  |  %s\n%s view  |  %.0f FPS  |  %s",
          robot_name.c_str(),sim.config().cad_preview?"CAD preview":a.paused?"Paused":"Running",source,view,a.fps,response);
        card({18,ui_height-100,std::min(320,ui_width-305),82},header,
          a.paused?std::array<float,3>{.96f,.62f,.16f}:std::array<float,3>{.15f,.83f,.58f});
        if(!sim.config().cad_preview && sim.config().claw.enabled && !a.show_help && !a.show_telemetry) {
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
        if(!a.show_help&&!a.show_telemetry&&!s.joints.empty()){
          // Six lines at most. A driver is looking at the field, not at this, so a
          // robot with a dozen joints gets its six and a count of the rest rather
          // than a panel down the whole side of the window.
          const size_t shown=std::min<size_t>(s.joints.size(),6);
          std::string panel="MECHANISM        NOW /   ASK  RANGE";
          for(size_t i=0;i<shown;++i){
            const auto& joint=s.joints[i];
            const bool slide=sim.config().bodies[i].joint=="slide";
            const double scale=slide?1/.0254:1;
            char line[128];
            // A driven joint is marked, because a joint holding a pose and a joint
            // being driven to one read identically from position alone.
            std::snprintf(line,sizeof(line),"\n%c%-10.10s %+6.1f /%+6.1f %s %.0f..%.0f",
              joint.driven?'>':' ',joint.name.c_str(),joint.position*scale,joint.target*scale,
              slide?"in":"dg",joint.min*scale,joint.max*scale);
            panel+=line;
          }
          if(s.joints.size()>shown){
            char more[48];
            std::snprintf(more,sizeof(more),"\n  +%d more in [F4] DATA",int(s.joints.size()-shown));
            panel+=more;
          }
          const int lines=int(shown)+(s.joints.size()>shown?1:0);
          card({18,ui_height-150-lines*16,318,58+lines*16},panel.c_str(),{.42f,.72f,.98f});
        }
        if(!a.show_help&&!a.show_telemetry&&!sim.config().cad_preview&&a.nearest_loader()>=0){
          const int loader=a.nearest_loader();char loading[360];
          std::snprintf(loading,sizeof(loading),"NEAREST LOADER %d  /  %s\n%s  |  Height %.0f%%\nStock: %d Pins / %d Cups / %d pairs\n[Up] Add   [Left] Raise/lower\n[Right] Pin / Cup / Cup+Pin",
            loader+1,loader<2?"RED":"BLUE",a.load_type_name(),s.field.loader_height_m[loader]/.2185*100,
            sim.match_stock(loader,false),sim.match_stock(loader,true),sim.match_pair_stock(loader));
          card({ui_width-304,ui_height-344,286,128},loading,{.18f,.55f,.98f});
        }
        const bool focused=glfwGetWindowAttrib(r.window,GLFW_FOCUSED);
        const std::string placements=sim.config().has_field?
          std::string(a.session_mode==App::SessionMode::Skills?"Skills":
                      a.session_mode==App::SessionMode::Auton?"Auton":"Free practice")+
            " placements "+std::to_string(s.field.scored):"No field loaded";
        std::snprintf(footer,sizeof(footer),"[F1] CONTROLS   [F4] DATA   [F7] AUTON EDITOR   [O] CAMERA: %s   [P] PAUSE\n%s  |  %s  |  %s%s%s",
          a.view_name(),
          focused?"Click / drag to look around":"Click simulator window to drive",a.native_resolution?"Native scene resolution":a.lighting==2?"Studio reflections":a.lighting==1?"Studio shadows":"Fast lighting",
          placements.c_str(),
          now<a.notice_until?"\n":"",now<a.notice_until?a.notice.c_str():"");
        card({18,18,std::min(ui_width-36,820),now<a.notice_until?82:56},footer,{.96f,.69f,.13f});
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
            "[F4] Telemetry  [F7] Autonomous editor\n"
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
            "[F4] Telemetry   [F7] Autonomous editor\n"
            "[Y] Run or stop the loaded routine\n"
            "[V] Collision shapes\n\n"
            "Placements are practice diagnostics.\n"
            "Physics calibration pending.");
          if(std::string(help).size()>=500)throw std::runtime_error("Controls page "+std::to_string(a.help_page+1)+
            " exceeds the renderer text limit ("+std::to_string(std::string(help).size())+" characters)");
          card({18,104,std::min(ui_width-36,760),ui_height-218},help,
            a.help_page==1?std::array<float,3>{.18f,.55f,.98f}:std::array<float,3>{.20f,.83f,.67f});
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
          if(a.ready_screen&&a.setup_stage!=App::SetupStage::Mode){
            const auto panel=setup_panel_bounds(ui_width,ui_height),map=setup_map_bounds(panel);
            auto rect=[&](mjrRect box,std::array<float,4> color){
              mjr_rectangle(ui_pixels(box),color[0],color[1],color[2],color[3]);
            };
            auto label=[&](mjrRect box,int font,const std::string& value,
                           std::array<float,3> bg,std::array<float,3> fg){
              mjr_label(ui_pixels(box),font,value.c_str(),bg[0],bg[1],bg[2],1,
                fg[0],fg[1],fg[2],&r.context);
            };
            rect({0,0,ui_width,ui_height},{.005f,.01f,.021f,.75f});
            rect(panel,{.018f,.028f,.048f,.985f});
            rect({panel.left,panel.bottom+panel.height-5,panel.width,5},{.18f,.82f,.68f,1});
            const int stage=int(a.setup_stage);
            label({panel.left+24,panel.bottom+panel.height-42,panel.width-48,25},mjFONT_NORMAL,
              "01  MODE    /    02  QUADRANT    /    03  WALL POSITION    /    04  HEADING",
              {.018f,.028f,.048f},{.38f,.85f,.73f});
            const char* title=stage==1?"CHOOSE YOUR QUADRANT":stage==2?"PICK WALL POSITION":"SET YOUR HEADING";
            label({panel.left+24,panel.bottom+panel.height-95,panel.width-48,44},mjFONT_BIG,
              title,{.018f,.028f,.048f},{.96f,.98f,.99f});
            rect({map.left-5,map.bottom-5,map.width+10,map.height+10},{.40f,.49f,.56f,1});
            rect(map,{.10f,.15f,.17f,1});
            const int h=map.width/2;
            // Rotate the official field 90 degrees so the red station is below
            // the map. The diagonals divide it into R1 bottom, R2 right, B1 top
            // and B2 left; square cells falsely implied legal corner starts.
            for(int row=0;row<map.height;++row){
              const double dy=std::abs((row+.5)/double(map.height)-.5);
              const int left=int(std::round((.5-dy)*map.width));
              const int right=int(std::round((.5+dy)*map.width));
              rect({map.left,map.bottom+row,left,1},{.085f,.15f,.25f,1});
              rect({map.left+left,map.bottom+row,right-left,1},
                row<h?std::array<float,4>{.24f,.105f,.14f,1}:
                      std::array<float,4>{.085f,.16f,.28f,1});
              rect({map.left+right,map.bottom+row,map.width-right,1},{.25f,.11f,.15f,1});
            }
            for(int tile=1;tile<6;++tile){
              const int offset=map.width*tile/6;
              rect({map.left+offset,map.bottom,1,map.height},{.55f,.61f,.61f,.15f});
              rect({map.left,map.bottom+offset,map.width,1},{.55f,.61f,.61f,.15f});
            }
            for(int p=0;p<map.width;++p){
              const int rising=int(double(p)*map.height/map.width);
              const int falling=map.height-1-rising;
              rect({map.left+p,map.bottom+rising-4,2,2},{.73f,.77f,.78f,.85f});
              rect({map.left+p,map.bottom+rising+3,2,2},{.73f,.77f,.78f,.85f});
              rect({map.left+p,map.bottom+falling,2,2},{.73f,.77f,.78f,.85f});
            }
            // The diagonal tape stops at the neutral Midfield diamond. Keep
            // it visible as a separate region instead of implying a fifth
            // valid wall-start area.
            const int diamond=int(map.width*.16);
            for(int row=-diamond;row<=diamond;++row){
              const int extent=diamond-std::abs(row),cy=map.bottom+map.height/2+row;
              rect({map.left+h-extent,cy,2*extent+1,1},{.13f,.17f,.19f,1});
              rect({map.left+h-extent-1,cy,3,2},{.72f,.76f,.78f,1});
              rect({map.left+h+extent-1,cy,3,2},{.72f,.76f,.78f,1});
            }
            const auto to_map=[&](double x,double y){
              const double side=sim.config().field_side_m;
              return std::array<double,2>{map.left+(-y/side+.5)*map.width,
                                          map.bottom+(x/side+.5)*map.height};
            };
            for(const auto& piece:sim.config().field.pieces)if(!piece.match_load){
              const auto pos=to_map(piece.position_m[0],piece.position_m[1]);
              const bool pin=piece.type=="pin";
              const auto& color=pin?piece.top_color:piece.alliance;
              const std::array<float,4> tint=color=="red"?std::array<float,4>{.94f,.32f,.35f,1}:
                color=="blue"?std::array<float,4>{.30f,.61f,.96f,1}:
                color=="yellow"?std::array<float,4>{.96f,.78f,.28f,1}:
                                std::array<float,4>{.70f,.82f,.91f,1};
              const int size=pin?4:7;
              rect({int(pos[0])-size/2,int(pos[1])-size/2,size,size},tint);
            }
            for(const auto& structure:sim.config().field.structures){
              if(structure.shape!="override_goal"&&structure.shape!="override_loader")continue;
              const auto pos=to_map(structure.position_m[0],structure.position_m[1]);
              const bool goal=structure.shape=="override_goal";
              const int size=goal?12:8;
              const std::array<float,4> tint{float(structure.rgba[0]),float(structure.rgba[1]),
                                             float(structure.rgba[2]),1};
              rect({int(pos[0])-size/2,int(pos[1])-size/2,size,size},tint);
            }
            for(const auto& toggle:sim.config().field.toggles){
              const auto pos=to_map(toggle.position_m[0],toggle.position_m[1]);
              const bool east_west=std::abs(toggle.position_m[0])>std::abs(toggle.position_m[1]);
              rect({int(pos[0])-(east_west?15:3),int(pos[1])-(east_west?3:15),
                    east_west?30:6,east_west?6:30},{.96f,.70f,.34f,1});
            }
            const auto selected=a.start_quadrant;
            if(stage==1){
              const std::array<std::pair<vexsim::StartQuadrant,const char*>,4> quadrants{{
                {vexsim::StartQuadrant::R1,"1  R1  RED"},
                {vexsim::StartQuadrant::R2,"2  R2  RED"},
                {vexsim::StartQuadrant::B1,"3  B1  BLUE"},
                {vexsim::StartQuadrant::B2,"4  B2  BLUE"}}};
              for(size_t i=0;i<quadrants.size();++i){
                const int qx=map.left+(i==1?map.width*5/6:i==3?map.width/6:h)-55;
                const int qy=map.bottom+(i==0?map.height/6:i==2?map.height*5/6:h)-14;
                const bool enabled=a.session_mode!=App::SessionMode::Skills||
                  vexsim::allowed_skills_quadrant(sim.config(),quadrants[i].first);
                label({qx,qy,110,28},mjFONT_NORMAL,quadrants[i].second,
                  enabled?(i<2?std::array<float,3>{.39f,.13f,.18f}:
                                 std::array<float,3>{.11f,.23f,.43f}):std::array<float,3>{.20f,.22f,.24f},
                  enabled?std::array<float,3>{.97f,.98f,.98f}:std::array<float,3>{.55f,.59f,.63f});
              }
            }else{
              // Each triangular quadrant reaches one perimeter wall.
              if(selected==vexsim::StartQuadrant::R1)
                rect({map.left,map.bottom,map.width,5},{.15f,.90f,.73f,1});
              else if(selected==vexsim::StartQuadrant::R2)
                rect({map.left+map.width-5,map.bottom,5,map.height},{.15f,.90f,.73f,1});
              else if(selected==vexsim::StartQuadrant::B1)
                rect({map.left,map.bottom+map.height-5,map.width,5},{.15f,.90f,.73f,1});
              else rect({map.left,map.bottom,5,map.height},{.15f,.90f,.73f,1});
              try{
                const auto pose=a.selected_start();
                const double angle=pose.heading_deg*vexsim::pi/180;
                const auto point=[&](double local_x,double local_y){
                  const double x=pose.x_m+local_x*std::cos(angle)-local_y*std::sin(angle);
                  const double y=pose.y_m+local_x*std::sin(angle)+local_y*std::cos(angle);
                  return to_map(x,y);
                };
                const auto draw_line=[&](std::array<double,2> from,std::array<double,2> to,
                                         std::array<float,4> color){
                  for(int i=0;i<=28;++i){const double t=i/28.;
                    rect({int(from[0]+(to[0]-from[0])*t)-2,int(from[1]+(to[1]-from[1])*t)-2,4,4},color);}
                };
                const double half_width=sim.config().width_m/2,half_length=sim.config().length_m/2;
                const auto c0=point(-half_width,-half_length),c1=point(half_width,-half_length);
                const auto c2=point(half_width,half_length),c3=point(-half_width,half_length);
                draw_line(c0,c1,{.99f,.99f,.99f,1});draw_line(c1,c2,{.99f,.99f,.99f,1});
                draw_line(c2,c3,{.99f,.99f,.99f,1});draw_line(c3,c0,{.99f,.99f,.99f,1});
                const auto centre=point(0,0),front=point(0,half_length+.10);
                draw_line(centre,front,{.98f,.72f,.31f,1});
                rect({int(centre[0])-5,int(centre[1])-5,10,10},{.18f,.91f,.75f,1});
              }catch(const std::exception&){} // The side card reports an invalid choice.
            }
            const int side=map.left+map.width+22,side_width=panel.left+panel.width-side-24;
            const char* name=a.session_mode==App::SessionMode::Skills?"SKILLS":
                             a.session_mode==App::SessionMode::Auton?"AUTON SIM":"FREE PRACTICE";
            label({side,map.bottom+map.height-34,side_width,32},mjFONT_NORMAL,
              std::string("SESSION  /  ")+name,{.063f,.11f,.15f},{.96f,.98f,.99f});
            const char* hint=stage==1?"Select one field quadrant.\nThe robot must start at a wall.":
              stage==2?"Click along the glowing wall.\nThe robot snaps flush to it.":
                       "Click inside the map to aim.\nThe orange line is the front.";
            mjr_overlay(mjFONT_NORMAL,mjGRID_TOPLEFT,ui_pixels({side,map.bottom+map.height-102,
                        side_width,58}),hint,nullptr,&r.context);
            if(stage>1){
              try{const auto pose=a.selected_start();char detail[180];
                const char* wall=pose.wall==vexsim::StartWall::North?"NORTH":
                  pose.wall==vexsim::StartWall::South?"SOUTH":
                  pose.wall==vexsim::StartWall::West?"WEST":"EAST";
                std::snprintf(detail,sizeof(detail),"WALL  %s\nX  %+.2f m\nY  %+.2f m\nHEADING  %+.0f deg",
                  wall,pose.x_m,pose.y_m,pose.heading_deg);
                mjr_overlay(mjFONT_NORMAL,mjGRID_TOPLEFT,ui_pixels({side,map.bottom+74,
                            side_width,110}),detail,nullptr,&r.context);
              }catch(const std::exception&){}
            }
            mjr_overlay(mjFONT_NORMAL,mjGRID_TOPLEFT,ui_pixels({side,map.bottom+map.height-178,
                        side_width,48}),
              a.session_mode==App::SessionMode::Skills?
                "OVERRIDE SKILLS\nRed station quadrant only":"START REQUIREMENTS\nTouch wall, clear field objects",
              nullptr,&r.context);
            label({side,map.bottom+15,side_width,44},mjFONT_NORMAL,
              stage==1?"1-4  PICK QUADRANT":stage==2?"ARROWS  ADJUST WALL":"LEFT/RIGHT  15 DEG",
              {.063f,.11f,.15f},{.75f,.86f,.91f});
            label({panel.left+24,panel.bottom+20,146,48},mjFONT_NORMAL,
              "ESC  /  BACK",{.067f,.10f,.145f},{.86f,.91f,.95f});
            label({panel.left+panel.width-254,panel.bottom+20,230,48},mjFONT_NORMAL,
              stage==3?(a.session_mode==App::SessionMode::Auton?
                (a.external_auton&&a.plugin_selected?"START ROBOT CODE":"OPEN AUTON EDITOR"):
                "START SESSION"):
                "ENTER  /  CONTINUE",
              {.13f,.64f,.51f},{.98f,.99f,.99f});
            if(now<a.notice_until)label({side,map.bottom+212,side_width,54},mjFONT_NORMAL,
              a.notice,{.29f,.15f,.12f},{1,.84f,.61f});
          }else{
          const auto panel=menu_panel_bounds(ui_width,ui_height);
          mjr_rectangle({0,0,width,height},.008f,.012f,.022f,.55f);
          mjr_rectangle(ui_pixels(panel),.018f,.027f,.046f,.97f);
          mjr_rectangle(ui_pixels({panel.left,panel.bottom+panel.height-5,panel.width,5}),.16f,.82f,.62f,1);
          auto label=[&](mjrRect rect,int font,const char* value,std::array<float,3> background,std::array<float,3> foreground){
            mjr_label(ui_pixels(rect),font,value,background[0],background[1],background[2],1,
              foreground[0],foreground[1],foreground[2],&r.context);
          };
          std::string robot_name;
          for(unsigned char ch:sim.config().name){
            if(ch>=128||robot_name.size()>=36)break; // MuJoCo's label font is ASCII-only.
            robot_name.push_back(char(ch));
          }
          while(!robot_name.empty()&&robot_name.back()==' ')robot_name.pop_back();
          const std::string station=(robot_name.empty()?"ROBOT":robot_name)+"  /  DRIVER STATION";
          label({panel.left+24,panel.bottom+420,panel.width-48,28},mjFONT_NORMAL,
            station.c_str(),{.018f,.027f,.046f},{.30f,.84f,.70f});
          label({panel.left+24,panel.bottom+352,panel.width-48,62},mjFONT_BIG,
            a.ready_screen?"READY TO DRIVE":"PAUSED",{.018f,.027f,.046f},{.96f,.97f,.99f});
          label({panel.left+24,panel.bottom+319,panel.width-48,27},mjFONT_NORMAL,
            a.session_mode==App::SessionMode::Skills?"DRIVER SKILLS  /  TIMED RUN":
            a.session_mode==App::SessionMode::Auton?
              (a.external_auton&&a.plugin_selected?"AUTONOMOUS  /  RUN YOUR ROBOT CODE":
                "AUTONOMOUS  /  BUILD AND RUN A ROUTINE"):
            "FREE PRACTICE  /  DRIVE AT YOUR OWN PACE",
            {.018f,.027f,.046f},{.62f,.70f,.82f});
          const int third=(panel.width-64)/3;
          if(a.ready_screen){
            auto mode_card=[&](int index,App::SessionMode mode,const char* title){
              const bool selected=a.session_mode==mode;
              label({panel.left+24+index*(third+8),panel.bottom+250,third,54},mjFONT_NORMAL,
                title,selected?std::array<float,3>{.13f,.40f,.34f}:std::array<float,3>{.06f,.10f,.15f},
                selected?std::array<float,3>{.98f,.99f,.99f}:std::array<float,3>{.72f,.80f,.88f});
            };
            mode_card(0,App::SessionMode::Practice,"1  FREE PRACTICE");
            mode_card(1,App::SessionMode::Skills,sim.config().has_field?"2  SKILLS":"2  NEED FIELD");
            mode_card(2,App::SessionMode::Auton,"3  AUTON SIM");
          }else label({panel.left+24,panel.bottom+250,panel.width-48,54},mjFONT_NORMAL,
            "SESSION PAUSED  /  ENTER TO RESUME",{.06f,.10f,.15f},{.78f,.88f,.94f});
          std::string input_label=std::string("INPUT  /  ")+a.input_source();
          label({panel.left+24,panel.bottom+200,panel.width-48,32},mjFONT_NORMAL,
            input_label.c_str(),{.045f,.066f,.094f},{.88f,.92f,.99f});
          label({panel.left+24,panel.bottom+168,panel.width-48,28},mjFONT_NORMAL,
            sim.config().bodies.empty()?"STICKS DRIVE  /  R1-R2 LIFT  /  Y-B INTAKE":
              "STICKS DRIVE  /  F1 SHOWS THIS ROBOT'S BINDINGS",
            {.045f,.066f,.094f},{.76f,.83f,.92f});
          const int half=(panel.width-60)/2;
          label({panel.left+24,panel.bottom+105,half,40},mjFONT_NORMAL,
            "F1  /  CONTROLS",{.066f,.096f,.137f},{.94f,.96f,.99f});
          label({panel.left+panel.width-24-half,panel.bottom+105,half,40},mjFONT_NORMAL,
            "T  /  DRIVER POV",{.066f,.096f,.137f},{.94f,.96f,.99f});
          label({panel.left+24,panel.bottom+26,panel.width-48,54},mjFONT_BIG,
            a.ready_screen?(a.session_mode==App::SessionMode::Auton?
              (a.external_auton&&a.plugin_selected?"ENTER  START ROBOT CODE":"ENTER  OPEN AUTON EDITOR"):
              "ENTER  START DRIVING"):
              "ENTER  RESUME DRIVING",
            {.13f,.64f,.51f},{.98f,.99f,.99f});
          if(now<a.notice_until)label({panel.left+24,panel.bottom+7,panel.width-48,18},mjFONT_NORMAL,
            a.notice.c_str(),{.018f,.027f,.046f},{.98f,.72f,.32f});
          }
        }
        }
        if(a.auton_editor_open){
          mjr_rectangle({0,0,width,height},.008f,.012f,.022f,.94f);
          const int panel_width=std::min(ui_width-36,760);
          std::string rows="AUTONOMOUS EDITOR  /  "+a.auton_draft.name+
            "\n    STEP  ACTION                  TARGET       TIME  POWER";
          const size_t first=a.auton_selected>3?a.auton_selected-3:0;
          const size_t last=std::min(a.auton_draft.steps.size(),first+8);
          for(size_t i=first;i<last;++i){const auto& step=a.auton_draft.steps[i];char line[120];
            const std::string action=step.joint.empty()?step.action:step.action+" "+step.joint;
            const auto target=a.auton_value_label(step);
            char power[12];
            if(step.action=="drive"||step.action=="strafe"||step.action=="turn"||
               step.action=="collect"||step.action=="score")
              std::snprintf(power,sizeof(power),"%.0f%%",step.power*100);
            else std::snprintf(power,sizeof(power),"--");
            std::snprintf(line,sizeof(line),"\n%c %02d  %-22.22s  %-10.10s  %4.1fs  %5s",
              i==a.auton_selected?'>':' ',int(i+1),action.c_str(),target.c_str(),step.timeout_s,power);
            rows+=line;
          }
          if(last<a.auton_draft.steps.size())rows+="\n... more steps below";
          const int rows_height=79+int(last-first)*21+(last<a.auton_draft.steps.size()?20:0);
          card({18,ui_height-18-rows_height,panel_width,rows_height},rows.c_str(),{.19f,.82f,.72f});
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
        if(smoke_resize&&!resize_verified&&measured_frames>=80){
          if(width<1500||height<900)throw std::runtime_error("resize smoke did not enlarge the framebuffer");
          int red=0;
          for(int py=1;py<=3;++py)for(int px=1;px<=3;++px){
            unsigned char rgb[3]{};
            mjr_readPixels(rgb,nullptr,{width*px/4,height*py/4,1,1},&r.context);
            red+=(rgb[0]>245&&rgb[1]<10&&rgb[2]<10);
          }
          if(red>=5)throw std::runtime_error("large framebuffer lost its 3D scene after resize");
          resize_verified=true;
        }
        // Every smoke assertion below reads live simulation state or drives the
        // keyboard, so the physics task is joined before any of them run.
        if(smoke&&(s.time_s>=6||sim.config().cad_preview))finish_physics();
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
        if(smoke&&!sim.config().cad_preview&&s.time_s>=6){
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
      }
      finish_physics();
      // Charged after the join so a frame's physics time is complete, and only
      // once the one-time startup costs are behind us.
      if(measured_frames>warmup_frames)
        samples.push_back({glfwGetTime()-now,frame_physics,frame_render,frame_swap,frame_copy,frame_scene,0,
          sim.state().time_s-s.time_s,frame_input_age});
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
        {"input age (read to first step)",&FrameSample::input_age}};
      for(const auto& [name,field]:fields)
        std::cout<<"  "<<name<<": median="<<quantile(field,.5)<<" p95="<<quantile(field,.95)
          <<" p99="<<quantile(field,.99)<<" max="<<quantile(field,1.)<<"\n";
    }
    if(smoke)std::cout<<(sim.config().cad_preview?"PASS: CAD preview render; physics controls disabled":"PASS: window/render, force-driven motion, pause/single-step/reset")<<"; framebuffer /private/tmp/vex-sim-smoke.ppm\n";
  }catch(const std::exception& e){std::cerr<<"ERROR: "<<e.what()<<'\n';return 1;}
}
