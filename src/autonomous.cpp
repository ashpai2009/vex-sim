#include "vexsim/autonomous.hpp"
#include <json.hpp>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>

namespace vexsim {
namespace {
const std::set<std::string>& actions() {
  static const std::set<std::string> known{"drive","strafe","turn","lift","claw","intake","load","collect","score","wait","joint","motor"};
  return known;
}
// Defaults chosen so a routine can leave tolerance out and still behave sensibly.
double default_tolerance(const std::string& action) {
  if(action=="drive")return .02;      // 20 mm
  if(action=="strafe")return .02;     // 20 mm
  // The measured socket window is 35 mm; a routine aiming for 20 mm leaves margin
  // for the robot still rocking when it releases.
  if(action=="score")return .02;
  if(action=="turn")return 2.0;       // 2 degrees
  if(action=="lift")return .01;       // 10 mm
  if(action=="claw")return 3.0;       // 3 degrees
  return 0;
}
double wrap_degrees(double value){ return std::remainder(value,360.0); }
}

void AutonProgram::validate() const {
  if(name.empty()||name.size()>80)throw std::runtime_error("routine name must contain 1..80 characters");
  if(steps.empty())throw std::runtime_error("a routine needs at least one step");
  if(steps.size()>64)throw std::runtime_error("a routine supports at most 64 steps");
  double total=0;
  for(size_t i=0;i<steps.size();++i){
    const auto& step=steps[i];
    const auto where=" (step "+std::to_string(i+1)+", "+step.action+")";
    if(!actions().count(step.action))
      throw std::runtime_error("unknown action '"+step.action+"'; use drive, strafe, turn, lift, claw, "
        "intake, load, collect, score, wait, joint or motor");
    if(!std::isfinite(step.value))throw std::runtime_error("value must be finite"+where);
    if(!std::isfinite(step.timeout_s)||step.timeout_s<=0||step.timeout_s>30)
      throw std::runtime_error("timeout_s must be in (0, 30]"+where);
    if(!std::isfinite(step.tolerance)||step.tolerance<0)throw std::runtime_error("tolerance must be finite and not negative"+where);
    if(!std::isfinite(step.power)||step.power<=0||step.power>1)throw std::runtime_error("power must be in (0, 1]"+where);
    if(step.loader<-1||step.loader>3)throw std::runtime_error("loader must be -1 for the nearest, or 0..3"+where);
    if((step.action=="drive"||step.action=="strafe")&&std::abs(step.value)>4)
      throw std::runtime_error("a single "+step.action+" step is limited to 4 m"+where);
    if(step.action=="turn"&&std::abs(step.value)>720)throw std::runtime_error("a single turn step is limited to 720 degrees"+where);
    if(step.action=="lift"&&(step.value<0||step.value>1.5))throw std::runtime_error("lift height must be in [0, 1.5] m"+where);
    if(step.action=="claw"&&std::abs(step.value)>180)throw std::runtime_error("claw angle must be within +/-180 degrees"+where);
    if(step.action=="intake"&&std::abs(step.value)>1)throw std::runtime_error("intake level must be within +/-1"+where);
    if(step.action=="motor"&&std::abs(step.value)>1)throw std::runtime_error("motor level must be within +/-1"+where);
    if(step.action=="joint"||step.action=="motor"){
      if(step.joint.empty()||step.joint.size()>40)
        throw std::runtime_error("joint must name an imported body command (1..40 characters)"+where);
    } else if(!step.joint.empty())throw std::runtime_error("joint only applies to joint or motor steps"+where);
    if(step.action=="collect"&&std::abs(step.value)>1)
      throw std::runtime_error("collect value is a drive direction within +/-1; leave it out for the intake end"+where);
    // score works out its own approach from the field, so a value would be
    // ignored; rejecting it keeps a routine from reading as if it were honoured.
    if(step.pair&&step.cups)
      throw std::runtime_error("a load step is a Pin, a Cup or a nested pair; cups and pair cannot both be set"+where);
    if(step.pair&&step.action!="load")
      throw std::runtime_error("pair only applies to a load step"+where);
    if(step.action=="score"&&step.value!=0)
      throw std::runtime_error("score takes no value; it drives to the nearest Goal on its own"+where);
    if(step.note.size()>120)throw std::runtime_error("note must be at most 120 characters"+where);
    total+=step.timeout_s;
  }
  // A VRC autonomous period is 15 s and a Skills run 60 s. A routine whose own
  // timeouts exceed a minute cannot finish inside either, so it is rejected as a
  // mistake rather than run for two minutes.
  if(total>60)throw std::runtime_error("the routine's timeouts add up to more than 60 seconds");
}

AutonProgram parse_auton(const std::string& text, const std::string& where) {
  try {
    const auto j=nlohmann::json::parse(text);
    if(!j.is_object())throw std::runtime_error("a routine must be a JSON object");
    static const std::set<std::string> understood{"schema_version","name","start","steps"};
    for(const auto& entry:j.items()){
      if(!entry.key().empty()&&entry.key().front()=='_')continue;
      if(!understood.count(entry.key()))
        throw std::runtime_error("unknown routine key '"+entry.key()+"'; prefix a note with _");
    }
    if(!j.contains("schema_version")||!j.at("schema_version").is_number_integer()||j.at("schema_version").get<int>()!=1)
      throw std::runtime_error("unsupported schema_version; expected integer 1");
    AutonProgram program;
    program.name=j.value("name",std::string{});
    if(j.contains("start")){
      const auto& start=j.at("start");
      if(!start.is_object())throw std::runtime_error("start must be an object with x_m, y_m and heading_deg");
      static const std::set<std::string> start_keys{"x_m","y_m","heading_deg"};
      for(const auto& field:start.items()){
        if(!field.key().empty()&&field.key().front()=='_')continue;
        if(!start_keys.count(field.key()))
          throw std::runtime_error("unknown start key '"+field.key()+"'; use x_m, y_m and heading_deg");
      }
      for(const char* key:{"x_m","y_m","heading_deg"})
        if(!start.contains(key)||!start.at(key).is_number())
          throw std::runtime_error("start needs a numeric "+std::string(key));
      program.start.set=true;
      program.start.x_m=start.at("x_m").get<double>();
      program.start.y_m=start.at("y_m").get<double>();
      program.start.heading_deg=start.at("heading_deg").get<double>();
      for(double value:{program.start.x_m,program.start.y_m,program.start.heading_deg})
        if(!std::isfinite(value))throw std::runtime_error("start pose must be finite");
      // The field is 3.6576 m square, so nothing on it is further than 1.83 m from
      // the middle; the robot's own footprint is checked when it is placed.
      if(std::abs(program.start.x_m)>1.83||std::abs(program.start.y_m)>1.83)
        throw std::runtime_error("start x_m and y_m must be within the field, +/-1.83 m");
      if(std::abs(program.start.heading_deg)>360)
        throw std::runtime_error("start heading_deg must be within +/-360");
    }
    if(!j.contains("steps")||!j.at("steps").is_array())throw std::runtime_error("steps must be an array");
    for(const auto& entry:j.at("steps")){
      if(!entry.is_object())throw std::runtime_error("each step must be an object");
      static const std::set<std::string> step_keys{"action","joint","value","timeout_s","tolerance","power","loader","cups","pair","note"};
      for(const auto& field:entry.items()){
        if(!field.key().empty()&&field.key().front()=='_')continue;
        if(!step_keys.count(field.key()))throw std::runtime_error("unknown step key '"+field.key()+"'");
      }
      AutonStep step;
      step.action=entry.value("action",std::string{});
      step.joint=entry.value("joint",std::string{});
      step.value=entry.value("value",0.0);
      step.timeout_s=entry.value("timeout_s",3.0);
      step.tolerance=entry.value("tolerance",0.0);
      step.power=entry.value("power",.5);
      step.loader=entry.value("loader",-1);
      step.cups=entry.value("cups",false);
      step.pair=entry.value("pair",false);
      step.note=entry.value("note",std::string{});
      if(step.tolerance==0)step.tolerance=default_tolerance(step.action);
      program.steps.push_back(step);
    }
    program.validate();
    return program;
  } catch(const std::exception& e) {
    throw std::runtime_error("Autonomous routine '"+where+"': "+e.what());
  }
}

AutonProgram load_auton(const std::filesystem::path& path) {
  std::ifstream stream(path);
  if(!stream)throw std::runtime_error("Autonomous routine '"+path.string()+"': could not open file");
  std::ostringstream text;text<<stream.rdbuf();
  return parse_auton(text.str(),path.string());
}

void save_auton(const AutonProgram& program, const std::filesystem::path& path) {
  program.validate();
  nlohmann::json output={{"schema_version",1},{"name",program.name}};
  if(program.start.set)output["start"]={{"x_m",program.start.x_m},{"y_m",program.start.y_m},
                                      {"heading_deg",program.start.heading_deg}};
  output["steps"]=nlohmann::json::array();
  for(const auto& step:program.steps){
    nlohmann::json item={{"action",step.action},{"value",step.value},{"timeout_s",step.timeout_s},
                         {"power",step.power}};
    if(!step.joint.empty())item["joint"]=step.joint;
    if(step.tolerance>0)item["tolerance"]=step.tolerance;
    if(step.loader>=0)item["loader"]=step.loader;
    if(step.cups)item["cups"]=true;
    if(step.pair)item["pair"]=true;
    if(!step.note.empty())item["note"]=step.note;
    output["steps"].push_back(std::move(item));
  }
  if(path.empty())throw std::runtime_error("Autonomous routine: save path is empty");
  if(!path.parent_path().empty())std::filesystem::create_directories(path.parent_path());
  const auto pending=path.string()+".tmp";
  try{
    {std::ofstream stream(pending,std::ios::trunc);if(!stream)throw std::runtime_error("could not create temporary file");
     stream<<output.dump(2)<<'\n';stream.close();if(!stream)throw std::runtime_error("could not finish temporary file");}
    std::filesystem::rename(pending,path);
  }catch(...){std::error_code ignored;std::filesystem::remove(pending,ignored);throw;}
}

AutonRunner::AutonRunner(const AutonProgram& program, const State& start, const Config* profile)
  : program_(program), profile_(profile) {
  program_.validate();
  body_indices_.resize(program_.steps.size());
  for(size_t i=0;i<program_.steps.size();++i){
    const auto& step=program_.steps[i];
    if(profile_){
      const auto where="step "+std::to_string(i+1)+" ("+step.action+")";
      if(step.action=="strafe"&&profile_->drivetrain_type=="tank"&&std::abs(step.value)>step.tolerance)
        throw std::runtime_error(where+" cannot strafe a tank drivetrain");
      if(step.action=="lift"){
        if(!profile_->lift.enabled)throw std::runtime_error(where+
          " needs the built-in lift; an imported lift uses action 'joint' and its command name");
        if(step.value>profile_->lift.travel_m)throw std::runtime_error(where+" exceeds this lift's measured travel");
      }
      if(step.action=="claw"){
        if(!profile_->claw.enabled)throw std::runtime_error(where+
          " needs the built-in claw; an imported wrist uses action 'joint' and its command name");
        if(step.value<profile_->claw.min_angle_deg||step.value>profile_->claw.max_angle_deg)
          throw std::runtime_error(where+" exceeds this claw's measured travel");
      }
      if(step.action=="intake"&&profile_->rollers.empty())throw std::runtime_error(where+
        " needs the built-in intake; an imported roller uses action 'motor' and its command name");
      if(step.action=="collect"&&!profile_->claw.enabled)throw std::runtime_error(where+
        " needs the built-in claw pickup; imported rollers use contact and a timed motor step");
      if(step.action=="score"&&(!profile_->claw.enabled||!profile_->has_field))
        throw std::runtime_error(where+" needs the built-in claw and a field with Goals");
      if(step.action=="load"){
        const auto loader=std::find_if(profile_->field.structures.begin(),profile_->field.structures.end(),
          [](const auto& structure){return structure.shape=="override_loader";});
        if(!profile_->has_field||loader==profile_->field.structures.end())
          throw std::runtime_error(where+" needs a field with Override Match Loaders");
      }
    }
    if(step.action!="joint"&&step.action!="motor")continue;
    if(!profile_)throw std::runtime_error("step "+std::to_string(i+1)+" needs a robot profile for '"+step.joint+"'");
    std::string unit;
    for(size_t index=0;index<profile_->bodies.size();++index){
      const auto& body=profile_->bodies[index];
      if(body.command!=step.joint)continue;
      body_indices_[i].push_back(index);
      if(step.action=="joint"){
        if(!unit.empty()&&unit!=body.joint)throw std::runtime_error("step "+std::to_string(i+1)+
          " commands both hinge and slide joints as '"+step.joint+"'; one pose has ambiguous units");
        unit=body.joint;
        if(body.actuator=="motor"&&!body.hold)throw std::runtime_error("step "+std::to_string(i+1)+
          " cannot position '"+body.name+"': its motor has hold disabled; use a timed motor step");
        if(step.value<body.min||step.value>body.max)throw std::runtime_error("step "+std::to_string(i+1)+
          " targets '"+body.name+"' outside its measured travel");
        if(body.actuator=="pneumatic"&&step.value!=body.min&&step.value!=body.max)
          throw std::runtime_error("step "+std::to_string(i+1)+" targets pneumatic joint '"+body.name+"' between its end stops");
      } else if(body.actuator!="motor")throw std::runtime_error("step "+std::to_string(i+1)+
        " cannot time-drive pneumatic joint '"+body.name+"'; use a joint end-stop step");
    }
    if(body_indices_[i].empty())throw std::runtime_error("step "+std::to_string(i+1)+
      " names unknown joint command '"+step.joint+"' in this robot profile");
  }
  begin(start);
}

void AutonRunner::begin(const State& now) {
  elapsed_=0;phase_=0;phase_at_=0;
  start_x_=now.x_m;start_y_=now.y_m;start_heading_=now.heading_rad*180/pi;
  begun_=true;
}

Command AutonRunner::advance(const State& now, double dt, int* loader, bool* cups, bool* pairs) {
  if(loader)*loader=-1;
  if(cups)*cups=false;
  if(pairs)*pairs=false;
  Command command{};
  if(!running())return command;
  const auto& step=program_.steps[step_];
  if(!begun_)begin(now);
  elapsed_+=dt;

  double error=0;bool done=false;
  if(step.action=="drive"){
    const double travelled=std::hypot(now.x_m-start_x_,now.y_m-start_y_);
    error=std::abs(step.value)-travelled;
    done=travelled>=std::abs(step.value)-step.tolerance;
    if(!done){
      // Ease off over the last 150 mm so the robot settles instead of overshooting
      // and needing a correction step the routine did not ask for.
      const double taper=std::clamp(error/.15,.25,1.0);
      command.forward=(step.value>=0?1:-1)*step.power*taper;
    }
  } else if(step.action=="strafe"){
    const double travelled=std::hypot(now.x_m-start_x_,now.y_m-start_y_);
    error=std::abs(step.value)-travelled;
    done=travelled>=std::abs(step.value)-step.tolerance;
    if(!done){
      const double taper=std::clamp(error/.15,.25,1.0);
      command.strafe=(step.value>=0?1:-1)*step.power*taper;
    }
  } else if(step.action=="collect"){
    // Drive the intake end onto a game piece and keep pulling until the claw
    // actually holds something. This is the one step whose success is a physical
    // fact rather than a number, so it finishes on `held` and nothing else.
    command.intake=1;
    command.claw=now.mechanisms.claw_angle_deg>-85?-1:0;
    const double direction=step.value!=0?step.value:-1;
    command.forward=direction*step.power;
    done=now.mechanisms.held>0;
    if(done){command.forward=0;error=0;}
    else error=1;
  } else if(step.action=="score"){
    // Four phases, each the thing a driver does in order: present the claw
    // parallel so the Pin hangs vertically, close the lateral offset with the
    // payload safely above the rim, lower into the measured release band, then
    // reverse the intake. Releasing from high up bounces the Pin off the rim, so
    // the lowering phase is not optional politeness - it is what makes it seat.
    const auto& field=now.field;
    // Aim for whichever is tighter: what the routine asked for, or what the
    // socket in front of the robot actually accepts. Stacking onto a Pin already
    // in the socket has a 15 mm window against an empty socket's 35 mm, so a
    // routine written for an empty Goal must not silently release into a full one.
    // Aim at the nearest Goal whose socket is empty, not simply the nearest one.
    // Dropping a second Pin onto a seated one needs the release within 30 mm of
    // the rim and inside 15 mm laterally, and this lift bottoms out about 70 mm
    // up, so an occupied socket is not somewhere a Pin can be put at all.
    const bool open=field.open_goal;
    const double offset=open?field.open_goal_offset_m:field.nearest_goal_offset_m;
    const double forward=open?field.open_goal_forward_m:field.nearest_goal_forward_m;
    const double sideways=open?field.open_goal_strafe_m:field.nearest_goal_strafe_m;
    const double clearance=open?field.open_goal_clearance_m:field.nearest_goal_clearance_m;
    const bool single_pin=now.mechanisms.held_pin&&!now.mechanisms.held_cup;
    const double window=std::min(step.tolerance,single_pin?.008:(open?.020:.010));
    if(field.goal_release_blocked&&phase_<3){
      // The payload is sitting on the claw plate, not hanging through it, so no
      // amount of lining up will drop it. Stop rather than release into a Goal
      // the Pin cannot enter, and let the step report the timeout.
      error=offset;done=false;
    } else if(now.mechanisms.held==0&&phase_<3){
      // Nothing to score. Let the step run out and report honestly rather than
      // driving at a Goal with an empty claw.
      error=0;done=false;
    } else if(phase_==0){
      error=now.mechanisms.claw_angle_deg;
      if(std::abs(error)<=5){phase_=4;phase_at_=elapsed_;} else command.claw=error<0?1:-1;
    } else if(phase_==4){
      // Square up to the Goal face before closing in. The casing is axis-aligned
      // and 142.5 mm across, so a face-on bumper stops 71.25 mm from the socket
      // axis but a corner-on one stops 100.8 mm away - and the claw's overhang is
      // set for the face-on case. Approaching at an angle is why an unsquared
      // route could not bring a Pin over the socket at all.
      const double to_goal=now.heading_rad+std::atan2(forward,sideways);
      const double snapped=std::round(to_goal/(pi/2))*(pi/2);
      error=std::remainder(snapped-pi/2-now.heading_rad,2*pi)*180/pi;
      if(std::abs(error)<=3){phase_=1;phase_at_=elapsed_;}
      else command.turn=std::clamp(error/45.0,-1.0,1.0)*step.power;
    } else if(phase_==1){
      // Lower before closing in, not after. Dropping the carriage swings the
      // payload forward - measured at 47 mm over the last 58 mm of travel - so
      // lowering after aligning throws the alignment away, which is what made an
      // earlier version of this step chase its own tail and never release.
      error=clearance;
      const bool reached=clearance<=(single_pin?.020:.030);
      // Bottomed means the carriage has stopped coming down, not that it reached
      // zero. Carrying with the claw parallel the lift stops against its own
      // hardware around 100 mm, and waiting for zero simply never finishes.
      const bool bottomed=now.mechanisms.lift_height_m<=.003||
        (elapsed_-phase_at_>.4&&now.mechanisms.lift_speed_m_s>-.002);
      if(!reached&&!bottomed)command.lift=-1;
      else {phase_=2;phase_at_=elapsed_;}
    } else if(phase_==2){
      error=offset;
      const double taper=std::clamp(error/.12,.28,1.0);
      command.forward=std::clamp(forward/std::max(error,1e-6),-1.,1.)*step.power*taper;
      command.strafe=std::clamp(sideways/std::max(error,1e-6),-1.,1.)*step.power*taper;
      // Release only once the robot has stopped moving. A Pin let go while the
      // chassis is still rocking leaves the claw carrying that velocity and skates
      // off the rim, which is much of what "it gets stuck coming off the claw"
      // looks like from the driver's seat.
      if(error<=window&&std::hypot(now.vx_m_s,now.vy_m_s)<.05){
        command.forward=command.strafe=0;phase_=3;phase_at_=elapsed_;}
    } else {
      // Keep reversing the intake for the whole exit, not just until the grip
      // lets go. The grip clears on the first tick the button is down, while the
      // Pin is still sitting on the claw plate: its 80.3 mm mid flange does not
      // fit the 63.5 mm plate opening, so gravity alone will not take it off.
      // What moves it is the rollers, and they only push while the command is
      // held. An earlier version of this step finished on `held == 0` and left
      // every Pin balanced on the plate - exactly the complaint it was meant to
      // fix. 0.6 s covers the modelled 0.45 s eject window with margin.
      command.intake=-1;
      error=offset;
      done=elapsed_-phase_at_>=.6;
    }
  } else if(step.action=="turn"){
    const double turned=wrap_degrees(now.heading_rad*180/pi-start_heading_);
    error=wrap_degrees(step.value-turned);
    done=std::abs(error)<=step.tolerance;
    if(!done)command.turn=std::clamp(error/45.0,-1.0,1.0)*step.power*(error>0?1:1);
  } else if(step.action=="lift"){
    error=step.value-now.mechanisms.lift_height_m;
    done=std::abs(error)<=step.tolerance;
    if(!done)command.lift=error>0?1:-1;
  } else if(step.action=="claw"){
    error=step.value-now.mechanisms.claw_angle_deg;
    done=std::abs(error)<=step.tolerance;
    if(!done)command.claw=error>0?1:-1;
  } else if(step.action=="joint"){
    done=true;
    for(const auto index:body_indices_[step_]){
      const auto& body=profile_->bodies[index];
      const auto found=std::find_if(now.joints.begin(),now.joints.end(),
        [&](const JointState& joint){return joint.name==body.name;});
      if(found==now.joints.end())throw std::runtime_error("joint '"+body.name+"' is missing from the robot state");
      const double remaining=step.value-found->position;
      if(std::abs(remaining)>std::abs(error))error=remaining;
      const double tolerance=step.tolerance>0?step.tolerance:(body.joint=="slide"?.01:3.);
      if(std::abs(remaining)>tolerance)done=false;
    }
    if(!done)command.actions.push_back(ActionCommand{.name=step.joint,.latch=true,.target=step.value});
  } else if(step.action=="motor"){
    command.actions.push_back(ActionCommand{.name=step.joint,.value=step.value});
    done=elapsed_>=step.timeout_s;
    error=0;
  } else if(step.action=="intake"){
    command.intake=std::clamp(step.value,-1.0,1.0);
    // An intake step runs for its whole timeout on purpose: it is how a routine
    // says "keep pulling while I drive up to this", so the duration is the point.
    done=elapsed_>=step.timeout_s;
    error=0;
  } else if(step.action=="load"){
    if(loader)*loader=step.loader;
    if(cups)*cups=step.cups;
    if(pairs)*pairs=step.pair;
    done=true;
  } else {   // wait
    done=elapsed_>=step.timeout_s;
  }

  const bool expired=elapsed_>=step.timeout_s;
  if(done||expired){
    AutonStepResult outcome;
    outcome.action=step.joint.empty()?step.action:step.action+":"+step.joint;outcome.note=step.note;
    outcome.seconds=elapsed_;
    outcome.error=(step.action=="drive"||step.action=="strafe")?std::max(0.0,error):std::abs(error);
    // An intake or wait step that runs out its timeout has done its job; every
    // other action reaching its timeout without meeting its tolerance has not.
    outcome.finished=done;
    result_.steps.push_back(outcome);
    if(outcome.finished)++result_.completed;else ++result_.timed_out;
    ++step_;begun_=false;
  }
  return command;
}

AutonResult run_auton(Simulation& sim, const AutonProgram& program) {
  // The start pose is applied before the first step, so a routine's distances are
  // measured from where it says the robot was set down.
  if(program.start.set)sim.place_robot(program.start.x_m,program.start.y_m,program.start.heading_deg);
  AutonRunner runner(program,sim.state(),&sim.config());
  const double dt=sim.config().timestep_s;
  // Every routine is bounded by the sum of its own timeouts, which validate()
  // already caps, so this loop cannot run away.
  double total=0;for(const auto& step:program.steps)total+=step.timeout_s;
  const auto limit=static_cast<std::uint64_t>(std::llround((total+1.0)/dt));
  for(std::uint64_t tick=0;tick<limit&&runner.running();++tick){
    const bool loading=runner.program().steps[runner.step_index()].action=="load";
    int loader=-1;bool cups=false,pairs=false;
    const auto command=runner.advance(sim.state(),dt,&loader,&cups,&pairs);
    if(loading&&loader<0){
      const auto state=sim.state();double nearest=std::numeric_limits<double>::infinity();int index=0;
      for(const auto& structure:sim.config().field.structures)if(structure.shape=="override_loader"){
        const double distance=std::hypot(structure.position_m[0]-state.x_m,structure.position_m[1]-state.y_m);
        if(distance<nearest){nearest=distance;loader=index;}
        ++index;
      }
    }
    if(loading&&loader>=0&&loader<4){
      if(pairs)sim.introduce_match_pair(loader);
      else sim.introduce_match_load(loader,cups);
    }
    sim.step(command);
  }
  auto outcome=runner.result();
  const auto state=sim.state();
  outcome.seconds=state.time_s;
  outcome.points_red=state.field.points_red;
  outcome.points_blue=state.field.points_blue;
  outcome.scored=state.field.scored;
  return outcome;
}
}
