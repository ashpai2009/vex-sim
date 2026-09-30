#include "vexsim/autonomous.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <sstream>
#include <stdexcept>
using namespace vexsim;
void require(bool condition,const std::string& why){if(!condition)throw std::runtime_error(why);}
int main(int argc,char** argv){
  try{
    if(argc!=2)throw std::runtime_error("expected robot profile path");
    int failures=0;
    auto test=[&](const char* name,std::function<void()> body){
      try{body();std::cout<<"PASS "<<name<<'\n';}
      catch(const std::exception& e){++failures;std::cerr<<"FAIL "<<name<<": "<<e.what()<<'\n';}
    };
    const std::string minimal=R"({"schema_version":1,"name":"one step",
      "steps":[{"action":"drive","value":0.2,"timeout_s":3}]})";

    test("a routine parses, defaults its tolerances and keeps its notes",[&]{
      const auto program=parse_auton(minimal,"fixture");
      require(program.name=="one step","the name survives");
      require(program.steps.size()==1,"one step");
      require(std::abs(program.steps[0].tolerance-.02)<1e-12,"a drive step defaults to a 20 mm tolerance");
      require(std::abs(program.steps[0].power-.5)<1e-12,"power defaults to half");
      const auto turning=parse_auton(R"({"schema_version":1,"name":"t","steps":[
        {"action":"turn","value":90,"note":"face the Goal"}]})","fixture");
      require(std::abs(turning.steps[0].tolerance-2.0)<1e-12,"a turn step defaults to 2 degrees");
      require(turning.steps[0].note=="face the Goal","the note is carried through");
    });

    test("an editor-built routine saves and reloads without losing its controls",[&]{
      const auto file=std::filesystem::temp_directory_path()/"vex-sim-auton-editor-roundtrip.json";
      struct Remove{std::filesystem::path path;~Remove(){std::error_code ignored;std::filesystem::remove(path,ignored);}} cleanup{file};
      auto program=parse_auton(R"({"schema_version":1,"name":"Draft autonomous",
        "start":{"x_m":0.25,"y_m":-0.4,"heading_deg":90},
        "steps":[{"action":"drive","value":0.4,"timeout_s":2.5,"power":0.6},
                 {"action":"load","loader":2,"pair":true,"timeout_s":1,"note":"nested payload"},
                 {"action":"score","timeout_s":8}]})","editor fixture");
      save_auton(program,file);const auto loaded=load_auton(file);
      require(loaded.name==program.name&&loaded.start.set&&loaded.start.heading_deg==90,"name and start pose survive saving");
      require(loaded.steps.size()==3&&loaded.steps[0].value==.4&&loaded.steps[0].power==.6,"motion values survive saving");
      require(loaded.steps[1].loader==2&&loaded.steps[1].pair&&loaded.steps[1].note=="nested payload","match load options survive saving");
      auto invalid=program;invalid.steps[0].value=9;bool refused=false;
      try{save_auton(invalid,file);}catch(const std::exception&){refused=true;}
      require(refused&&load_auton(file).steps[0].value==.4,"invalid edit leaves the previous saved file intact");
    });

    test("imported joint and timed motor steps round-trip and drive the selected robot",[&]{
      const auto here=std::filesystem::path(argv[1]).parent_path().parent_path().parent_path();
      auto config=load_config(here/"tests/profiles/arm.json");
      config.visual_meshes.clear();config.has_field=false;config.field={};config.field_side_m=12;
      Simulation sim(config);
      const auto program=parse_auton(R"({"schema_version":1,"name":"generic mechanisms","steps":[
        {"action":"joint","joint":"arm","value":30,"timeout_s":5},
        {"action":"joint","joint":"extension","value":0.1,"timeout_s":5},
        {"action":"motor","joint":"turret","value":0.25,"timeout_s":0.25}]})","generic fixture");
      const auto file=std::filesystem::temp_directory_path()/"vex-sim-generic-auton.json";
      struct Remove{std::filesystem::path path;~Remove(){std::error_code ignored;std::filesystem::remove(path,ignored);}} cleanup{file};
      save_auton(program,file);
      const auto loaded=load_auton(file);
      require(loaded.steps.size()==3&&loaded.steps[0].joint=="arm"&&loaded.steps[1].joint=="extension"&&
              loaded.steps[2].joint=="turret","named commands survive saving");
      const auto result=run_auton(sim,loaded);
      require(result.steps.size()==3&&result.ok(),"all imported steps reached their targets");
      const auto state=sim.state();
      const auto arm=std::find_if(state.joints.begin(),state.joints.end(),[](const JointState& j){return j.name=="arm";});
      const auto extension=std::find_if(state.joints.begin(),state.joints.end(),[](const JointState& j){return j.name=="extension";});
      const auto turret=std::find_if(state.joints.begin(),state.joints.end(),[](const JointState& j){return j.name=="turret";});
      require(arm!=state.joints.end()&&extension!=state.joints.end()&&turret!=state.joints.end(),"profile bodies have state");
      require(std::abs(arm->position-30)<6&&std::abs(extension->position-.1)<.025,"pose commands moved both joints");
      require(turret->position>2,"timed motor command rotated the turret");
      auto invalid=loaded;invalid.steps[0].joint="absent";bool rejected=false;
      try{AutonRunner runner(invalid,sim.state(),&sim.config());(void)runner;}catch(const std::exception&){rejected=true;}
      require(rejected,"profile mismatch is rejected before the routine starts");
      invalid=loaded;invalid.steps[0].value=120;rejected=false;
      try{AutonRunner runner(invalid,sim.state(),&sim.config());(void)runner;}catch(const std::exception&){rejected=true;}
      require(rejected,"out-of-range target is rejected before the routine starts");
    });

    test("one named command waits for every mirrored joint it drives",[&]{
      const auto here=std::filesystem::path(argv[1]).parent_path().parent_path().parent_path();
      auto config=load_config(here/"tests/profiles/arm.json");
      config.bodies[0].command="arm"; // Two hinge bodies deliberately share one control command.
      const auto program=parse_auton(R"({"schema_version":1,"name":"paired arms","steps":[
        {"action":"joint","joint":"arm","value":30,"timeout_s":3}]})","paired fixture");
      State state;
      JointState turret;turret.name="turret";turret.position=30;state.joints.push_back(turret);
      JointState arm;arm.name="arm";arm.position=0;state.joints.push_back(arm);
      AutonRunner runner(program,state,&config);
      const auto command=runner.advance(state,.01,nullptr,nullptr);
      require(runner.running()&&command.actions.size()==1&&command.actions[0].name=="arm"&&
              command.actions[0].target==30,"the first joint reaching target does not finish the shared command");
      state.joints[1].position=30;
      (void)runner.advance(state,.01,nullptr,nullptr);
      require(!runner.running()&&runner.result().ok(),"the step finishes after both bodies reach target");
      config.bodies[2].command="arm"; // A slide cannot use the hinge's degree target.
      bool rejected=false;
      try{AutonRunner bad(program,state,&config);(void)bad;}catch(const std::exception&){rejected=true;}
      require(rejected,"a shared hinge/slide command has ambiguous pose units");
    });

    test("routines reject built-in controls absent from the selected robot",[&]{
      const auto here=std::filesystem::path(argv[1]).parent_path().parent_path().parent_path();
      auto imported=load_config(here/"tests/profiles/arm.json");
      State state;
      auto refuses=[&](const Config& config,const std::string& step,const std::string& reason){
        const auto program=parse_auton("{\"schema_version\":1,\"name\":\"profile check\",\"steps\":["+step+"]}","capability fixture");
        std::string message;
        try{AutonRunner runner(program,state,&config);(void)runner;}
        catch(const std::exception& e){message=e.what();}
        require(message.find(reason)!=std::string::npos,"expected '"+reason+"' but got '"+message+"'");
      };
      refuses(imported,R"({"action":"lift","value":0.1})","built-in lift");
      refuses(imported,R"({"action":"claw","value":0})","built-in claw");
      refuses(imported,R"({"action":"intake","value":1})","built-in intake");
      refuses(imported,R"({"action":"collect"})","built-in claw pickup");
      refuses(imported,R"({"action":"score"})","built-in claw and a field");
      refuses(imported,R"({"action":"load"})","Override Match Loaders");
      imported.drivetrain_type="tank";
      refuses(imported,R"({"action":"strafe","value":0.2})","cannot strafe a tank");
      const auto actual=std::filesystem::path(argv[1]).parent_path().parent_path()/"1516X/robot.json";
      const auto competition=load_config(actual,true);
      refuses(competition,R"({"action":"lift","value":1.0})","exceeds this lift's measured travel");
      refuses(competition,R"({"action":"claw","value":90})","exceeds this claw's measured travel");
    });

    test("a bad routine is refused with the file and the reason",[&]{
      auto rejects=[&](const std::string& text,const std::string& expected){
        std::string error;
        try{(void)parse_auton(text,"fixture.json");}catch(const std::exception& e){error=e.what();}
        if(error.find(expected)==std::string::npos||error.find("fixture.json")==std::string::npos)
          throw std::runtime_error("expected '"+expected+"' with the filename, got '"+error+"'");
      };
      rejects(R"({"name":"x","steps":[]})","schema_version");
      rejects(R"({"schema_version":1,"name":"x","steps":[]})","at least one step");
      rejects(R"({"schema_version":1,"name":"x","steps":[{"action":"fly","value":1}]})","unknown action");
      rejects(R"({"schema_version":1,"name":"x","steps":[{"action":"drive","value":9}]})","limited to 4 m");
      rejects(R"({"schema_version":1,"name":"x","steps":[{"action":"lift","value":-1}]})","lift height");
      rejects(R"({"schema_version":1,"name":"x","steps":[{"action":"drive","value":1,"power":0}]})","power must be");
      rejects(R"({"schema_version":1,"name":"x","steps":[{"action":"drive","value":1,"timeout_s":99}]})","timeout_s");
      rejects(R"({"schema_version":1,"name":"x","steps":[{"action":"drive","value":1,"loader":9}]})","loader must be");
      // A key nothing reads is a silent lie about what the routine does.
      rejects(R"({"schema_version":1,"name":"x","steps":[{"action":"wait","timeuot_s":1}]})","unknown step key");
      rejects(R"({"schema_version":1,"name":"x","stpes":[]})","unknown routine key");
      // Longer than a Skills run cannot finish inside one.
      std::ostringstream many;many<<R"({"schema_version":1,"name":"x","steps":[)";
      for(int i=0;i<25;++i)many<<(i?",":"")<<R"({"action":"wait","timeout_s":3})";
      many<<"]}";
      rejects(many.str(),"more than 60 seconds");
      // Underscore keys are the documented comment escape and must still load.
      (void)parse_auton(R"({"schema_version":1,"_why":"notes","name":"x","steps":[
        {"action":"wait","timeout_s":1,"_why":"settle"}]})","fixture.json");
    });

    test("a drive step measures travel and reports how short it stopped",[&]{
      auto config=load_config(argv[1]);
      config.visual_meshes.clear();config.has_field=false;config.field={};config.field_side_m=12;
      config.start_x_m=config.start_y_m=config.start_heading_deg=0;
      Simulation sim(config);
      const auto program=parse_auton(R"({"schema_version":1,"name":"square-ish","steps":[
        {"action":"drive","value":0.4,"power":0.5,"timeout_s":5},
        {"action":"turn","value":90,"power":0.4,"timeout_s":5},
        {"action":"drive","value":0.3,"power":0.5,"timeout_s":5}]})","fixture");
      const auto outcome=run_auton(sim,program);
      require(outcome.steps.size()==3,"every step reported");
      for(const auto& step:outcome.steps)
        require(step.finished,"a clear floor lets each step finish: "+step.action);
      const auto state=sim.state();
      std::cout<<"  drive/turn/drive ended at "<<state.x_m<<", "<<state.y_m<<" facing "
               <<state.heading_rad*180/pi<<" deg after "<<outcome.seconds<<" s\n";
      // A 90 degree turn then 0.3 m: the second leg has to be roughly across the
      // first, which is the check that turn and drive share one frame of reference.
      require(std::abs(state.x_m)>.2,"the second leg went across the first");
      require(std::abs(std::remainder(state.heading_rad*180/pi-90,360))<6,"the heading ends near the commanded turn");
      require(outcome.ok(),"nothing timed out");
    });

    test("a step that cannot finish is reported as timed out, not as success",[&]{
      auto config=load_config(argv[1]);
      config.visual_meshes.clear();config.has_field=false;config.field={};config.field_side_m=12;
      config.start_x_m=config.start_y_m=config.start_heading_deg=0;
      Simulation sim(config);
      // 3 m in 0.4 s is not possible for this drivetrain, so the step must say so.
      const auto program=parse_auton(R"({"schema_version":1,"name":"impossible","steps":[
        {"action":"drive","value":3.0,"power":1.0,"timeout_s":0.4}]})","fixture");
      const auto outcome=run_auton(sim,program);
      require(outcome.steps.size()==1&&!outcome.steps[0].finished,"the step is marked timed out");
      require(outcome.timed_out==1&&outcome.completed==0,"the tally counts it as a timeout");
      require(!outcome.ok(),"the routine reports itself unsuccessful");
      require(outcome.steps[0].error>1.0,"it reports how far short it stopped");
      std::cout<<"  impossible drive stopped "<<outcome.steps[0].error<<" m short\n";
    });

    test("the same routine on the same profile runs identically",[&]{
      auto config=load_config(argv[1]);
      config.visual_meshes.clear();config.has_field=false;config.field={};config.field_side_m=12;
      config.start_x_m=config.start_y_m=config.start_heading_deg=0;
      const auto program=parse_auton(R"({"schema_version":1,"name":"repeat","steps":[
        {"action":"drive","value":0.3,"timeout_s":4},
        {"action":"turn","value":-45,"timeout_s":4}]})","fixture");
      State first{},second{};
      for(int round=0;round<2;++round){
        Simulation sim(config);
        (void)run_auton(sim,program);
        (round==0?first:second)=sim.state();
      }
      require(std::abs(first.x_m-second.x_m)<1e-12&&std::abs(first.y_m-second.y_m)<1e-12&&
              std::abs(first.heading_rad-second.heading_rad)<1e-12,"a routine is deterministic");
    });

    test("the shipped example routine loads and every step is reachable",[&]{
      const auto here=std::filesystem::path(argv[1]).parent_path().parent_path().parent_path();
      const auto path=here/"routines"/"skills-opener.json";
      require(std::filesystem::exists(path),"routines/skills-opener.json ships with the repository");
      const auto program=load_auton(path);
      require(!program.steps.empty(),"the example has steps");
      double total=0;for(const auto& step:program.steps)total+=step.timeout_s;
      require(total<=60,"the example fits inside a Skills run");
      std::cout<<"  example routine '"<<program.name<<"' has "<<program.steps.size()
               <<" steps totalling at most "<<total<<" s\n";
    });

    test("a start block places the robot before the first step",[&]{
      auto config=load_config(argv[1]);
      config.visual_meshes.clear();config.has_field=false;config.field={};config.field_side_m=12;
      config.start_x_m=config.start_y_m=config.start_heading_deg=0;
      const auto program=parse_auton(R"({"schema_version":1,"name":"placed",
        "start":{"x_m":1.1,"y_m":-0.8,"heading_deg":135},
        "steps":[{"action":"wait","timeout_s":0.2}]})","fixture");
      require(program.start.set,"the start block is parsed");
      Simulation sim(config);
      const auto before=sim.state();
      require(std::hypot(before.x_m,before.y_m)<1e-9,"the profile start pose is the origin here");
      (void)run_auton(sim,program);
      const auto after=sim.state();
      // The robot settles under gravity during the wait, so this is a placement
      // check with a millimetre of slack rather than an exact teleport check.
      require(std::abs(after.x_m-1.1)<.005&&std::abs(after.y_m+0.8)<.005,
        "the robot starts where the routine says");
      require(std::abs(std::remainder(after.heading_rad*180/pi-135,360))<1.0,
        "the robot starts facing where the routine says");
      // Odometry has to agree, because a routine that lies about where it started
      // would make every dead-reckoned distance after it wrong.
      require(std::hypot(after.odometry.x_m-1.1,after.odometry.y_m+0.8)<.02,
        "odometry starts from the placed pose");
    });

    test("a start pose outside the perimeter is rejected rather than clamped",[&]{
      auto config=load_config(argv[1]);
      config.visual_meshes.clear();config.has_field=false;config.field={};config.field_side_m=12;
      const auto program=parse_auton(R"({"schema_version":1,"name":"off field",
        "start":{"x_m":1.8,"y_m":0,"heading_deg":0},
        "steps":[{"action":"wait","timeout_s":0.2}]})","fixture");
      Simulation sim(config);
      bool threw=false;
      try{sim.place_robot(20,0,0);}catch(const std::exception&){threw=true;}
      require(threw,"a pose beyond the wall is refused");
      // Inside a 12 m fixture field the routine's own pose is fine, so the bound
      // that matters is the field's, not a constant in the parser.
      (void)run_auton(sim,program);
    });

    test("nearest Match Loader is usable by an autonomous load step",[&]{
      const auto actual=std::filesystem::path(argv[1]).parent_path().parent_path()/"1516X/robot.json";
      auto config=load_config(actual,true);config.visual_meshes.clear();
      Simulation sim(config);
      int nearest=-1,index=0;double distance=1e9;const auto state=sim.state();
      for(const auto& structure:sim.config().field.structures)if(structure.shape=="override_loader"){
        const double d=std::hypot(structure.position_m[0]-state.x_m,structure.position_m[1]-state.y_m);
        if(d<distance){distance=d;nearest=index;}++index;
      }
      require(nearest>=0&&sim.match_stock(nearest,false)>0,"actual field has a stocked nearest Loader");
      const int before=sim.match_stock(nearest,false);
      const auto program=parse_auton(R"({"schema_version":1,"name":"nearest loader",
        "steps":[{"action":"load","loader":-1,"timeout_s":1}]})","editor fixture");
      (void)run_auton(sim,program);
      require(sim.match_stock(nearest,false)==before-1,"nearest load consumes one Pin from the selected Loader");
    });

    test("score and collect are accepted, and score refuses a value",[&]{
      const auto program=parse_auton(R"({"schema_version":1,"name":"actions","steps":[
        {"action":"collect","power":0.3,"timeout_s":6},
        {"action":"strafe","value":-0.4,"timeout_s":4},
        {"action":"score","timeout_s":10}]})","fixture");
      require(program.steps.size()==3,"the three new actions parse");
      require(program.steps[2].tolerance>0,"score gets a default tolerance");
      bool threw=false;
      try{parse_auton(R"({"schema_version":1,"name":"bad","steps":[
        {"action":"score","value":0.5,"timeout_s":5}]})","fixture");}
      catch(const std::exception&){threw=true;}
      require(threw,"score rejects a value it would ignore");
    });

    if(failures){std::cerr<<failures<<" autonomous test(s) failed\n";return 1;}
    std::cout<<"PASS: autonomous routine parsing, execution, reporting and determinism\n";
  }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
