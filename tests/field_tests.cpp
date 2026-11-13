#include "vexsim/simulation.hpp"
#include "vexsim/override_geometry.hpp"
#include <json.hpp>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
using namespace vexsim;
void require(bool value, const std::string& why) { if (!value) throw std::runtime_error(why); }
namespace {
// A piece parked just in front of the claw, and a scoring zone away from the robot.
std::string field_json(double piece_y, double piece_z) {
  std::ostringstream out;
  out << R"({"schema_version":1,"game":"test","field_side_m":3.6576,
    "piece_types":{"pin":{"radius_m":0.04,"height_m":0.0875,"mass_kg":0.06,"com_fraction":0.35,"confirmed":true},
                   "cup":{"radius_m":0.04,"height_m":0.086,"mass_kg":0.045,"confirmed":true}},
    "pieces":[{"type":"pin","position_m":[0,)" << piece_y << ',' << piece_z << R"(]},
              {"type":"cup","position_m":[1.0,1.0,0]}],
    "scoring_zones":[{"name":"goal","alliance":"red","position_m":[1.0,1.0,0.15],
                      "size_m":[0.4,0.4,0.3],"points":{"cup":2,"pin":3},"confirmed":true}]})";
  return out.str();
}
}
int main(int argc, char** argv) {
  try {
    if (argc != 2) throw std::runtime_error("expected example profile");
    std::ifstream in(argv[1]); std::ostringstream contents; contents << in.rdbuf();
    const auto base = contents.str();
    const auto token = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
    struct Temp { std::filesystem::path root; ~Temp(){ std::error_code e; std::filesystem::remove_all(root,e);} }
      temp{std::filesystem::temp_directory_path()/("vexsim-field-"+token)};
    require(std::filesystem::create_directory(temp.root), "unique fixture directory");
    auto write_profile = [&](const std::string& field, const std::string& extra) {
      { std::ofstream out(temp.root/"field.json"); out << field; }
      const auto path = temp.root/"robot.json";
      std::ofstream out(path);
      // The fixture profile has to agree with the fixture field on the span, and
      // must not reach for the profile's private render meshes: they live beside
      // the real profile, not beside this temporary copy. Both are written last so
      // they override whatever the source profile said.
      const double side = nlohmann::json::parse(field).value("field_side_m", 3.6576);
      out << base.substr(0, base.rfind('}')) << ",\"field_file\":\"field.json\""
          << ",\"field_side_m\":" << side << ",\"visual_meshes\":[],\"model_cache\":false"
          << extra << "}";
      return path;
    };
    const std::string mechanisms =
      R"(,"mechanisms":{"lift":{"enabled":true,"travel_m":0.6,"position_m":[0,-0.02,0.06]},)"
      R"("claw":{"enabled":true,"start_angle_deg":-90,"position_m":[0,0.25,0],"intake_reach_m":0.12,)"
      R"("reach_extension_m":0}})";
    int failures = 0;
    auto test = [&](const char* name, auto body) {
      try { body(); std::cout << "PASS " << name << '\n'; }
      catch (const std::exception& e) { ++failures; std::cerr << "FAIL " << name << ": " << e.what() << '\n'; }
    };

    test("actual Override preset gives every field object its own physical identity", [&] {
      auto c=load_config(argv[1]);c.has_field=true;
      c.field=load_field(std::filesystem::path(argv[1]).parent_path().parent_path()/"1516X/field.json");
      c.field_side_m=c.field.field_side_m;c.start_y_m=-1.2;Simulation sim(c);const auto* m=sim.model();
      require(c.field.pieces.size()==115,"73 starting objects plus 42 finite reserve objects");
      int pins=0,cups=0,active=0;
      for(size_t i=0;i<c.field.pieces.size();++i){const auto& p=c.field.pieces[i];
        const int b=mj_name2id(m,mjOBJ_BODY,("piece"+std::to_string(i)).c_str());
        const int j=mj_name2id(m,mjOBJ_JOINT,("piece"+std::to_string(i)+"_free").c_str());
        require(b>=0&&j>=0&&m->body_jntnum[b]==1&&m->jnt_type[j]==mjJNT_FREE,"every Pin/Cup keeps an independent free joint");
        require(std::abs(m->body_mass[b]-c.field.find_type(p.type)->mass_kg)<1e-9,"individual mass is configured");
        if(!p.match_load){++active;(p.type=="pin"?pins:cups)++;}
      }
      require(active==73&&pins==37&&cups==36,"drawing-based starting inventory is retained");
      for(int e=0;e<m->neq;++e){const char* name=mj_id2name(m,mjOBJ_EQUALITY,e);
        require(!name||!std::string(name).starts_with("assembly_"),"field pieces never receive hidden weld constraints");}
      int goals=0,loaders=0;
      for(const auto& object:c.field.structures){const int b=mj_name2id(m,mjOBJ_BODY,object.name.c_str());
        require(b>=0,"named field structure exists");
        if(object.shape=="override_goal"){++goals;require(m->body_jntnum[b]==0,"Goal is individually anchored");}
        if(object.shape=="override_loader"){++loaders;require(mj_name2id(m,mjOBJ_JOINT,(object.name+"_slide").c_str())>=0,"Loader chute has its own slide");}
      }
      require(goals==9&&loaders==4&&c.field.toggles.size()==4,"nine Goals, four Loaders, four Toggles");
      for(const auto& t:c.field.toggles)require(mj_name2id(m,mjOBJ_JOINT,(t.name+"_hinge").c_str())>=0,"Toggle has independent rotary state");
      require(sim.match_stock(0,false)==11&&sim.match_stock(0,true)==10&&sim.match_stock(2,false)==11&&sim.match_stock(2,true)==10,"finite alliance stock is present");
    });
    test("Override Skills setup uses the RSC4 inventory and empty Goals", [&] {
      auto field=override_skills_field(load_field(std::filesystem::path(argv[1]).parent_path().parent_path()/"1516X/field.json"));
      require(field.pieces.size()==82,"Skills keeps 68 field objects and 14 Match Loads");
      int active=0,reserve_pins=0,reserve_cups=0,red=0,blue=0;
      for(const auto& piece:field.pieces){
        if(!piece.match_load){++active;for(const auto& goal:field.structures)if(goal.shape=="override_goal")
          require(piece.type!="pin"||std::hypot(piece.position_m[0]-goal.position_m[0],piece.position_m[1]-goal.position_m[1])>=.02,
            "Skills Goals start without Placed Pins");
        }else if(piece.type=="cup"){++reserve_cups;require(piece.alliance=="red","Skills Cups route through red Loaders");}
        else {++reserve_pins;red+=piece.top_color=="red";blue+=piece.top_color=="blue";
          require(piece.alliance=="red","Skills Pins route through red Loaders");}
      }
      require(active==68&&reserve_pins==7&&red==3&&blue==4&&reserve_cups==7,
        "RSC4 has 3 red/yellow Pins, 4 blue/yellow Pins and 7 Cups");
    });
    test("full Override preset settles loose pieces without freezing legitimate motion", [&] {
      auto c=load_config(argv[1]);c.has_field=true;
      c.field=load_field(std::filesystem::path(argv[1]).parent_path().parent_path()/"1516X/field.json");
      c.field_side_m=c.field.field_side_m;c.start_y_m=-1.2;Simulation sim(c);
      for(int i=0;i<5000;++i)sim.step({});
      for(size_t i=0;i<c.field.pieces.size();++i){
        const int b=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(i)).c_str());
        require(sim.data()->body_awake[b]==mjS_ASLEEP,"stationary starting objects and reserve stock settle naturally");
      }
    });
    test("Cup and four-Pin starting clusters scatter as five independent objects", [&] {
      auto c=load_config(argv[1]);c.has_field=true;
      c.field=load_field(std::filesystem::path(argv[1]).parent_path().parent_path()/"1516X/field.json");
      c.field_side_m=c.field.field_side_m;c.start_y_m=-1.2;Simulation sim(c);
      // piece53 is the upright Cup at (-1.1961, 1.1961); pieces54..57 are
      // the four radial Pins around it in the official starting layout.
      const int cup=mj_name2id(sim.model(),mjOBJ_BODY,"piece53");
      int body[4],dof[4];
      for(int i=0;i<4;++i){
        body[i]=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(54+i)).c_str());
        const int joint=mj_name2id(sim.model(),mjOBJ_JOINT,("piece"+std::to_string(54+i)+"_free").c_str());
        dof[i]=sim.model()->jnt_dofadr[joint];
      }
      for(int i=0;i<1800;++i)sim.step({});
      double before[5][3]{};
      const int ids[5]{cup,body[0],body[1],body[2],body[3]};
      for(int i=0;i<5;++i)for(int k=0;k<3;++k)before[i][k]=sim.data()->xpos[3*ids[i]+k];
      // Send only the west Pin through the cluster, as a robot impact would.
      sim.render_data()->qvel[dof[0]]=2.0;
      for(int i=0;i<500;++i)sim.step({});
      double travel[5]{};
      for(int i=0;i<5;++i)travel[i]=std::hypot(sim.data()->xpos[3*ids[i]]-before[i][0],sim.data()->xpos[3*ids[i]+1]-before[i][1]);
      std::cout<<"  Cluster travel: cup "<<travel[0]<<" pins "<<travel[1]<<' '<<travel[2]<<' '<<travel[3]<<' '<<travel[4]<<'\n';
      require(travel[0]>.03&&travel[1]>.03&&travel[2]>.03,"the impact transfers through the contacted Pin and Cup");
      require(travel[3]<.005&&travel[4]<.005,"uncontacted Pins stay put instead of moving as one rigid attachment");
    });
    test("fallen Pins and Cups keep rolling after a hard hit", [&] {
      const std::string field=R"({"schema_version":1,"game":"Override","field_side_m":3.6576,
        "piece_types":{"pin":{"shape":"override_pin","radius_m":0.04015,"height_m":0.165,"mass_kg":0.06,"rolling_friction":0.03},
                       "cup":{"shape":"override_cup","radius_m":0.0401,"height_m":0.1645,"mass_kg":0.045,"rolling_friction":0.005}},
        "pieces":[{"type":"pin","position_m":[0.7,0.7,0],"roll_deg":90},
                  {"type":"cup","position_m":[-0.7,0.7,0],"roll_deg":90}]})";
      Simulation sim(load_config(write_profile(field,"")));
      for(int i=0;i<500;++i)sim.step({});
      double travel[2]{};
      for(int i=0;i<2;++i){
        const int body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(i)).c_str());
        const int joint=mj_name2id(sim.model(),mjOBJ_JOINT,("piece"+std::to_string(i)+"_free").c_str());
        const int dof=sim.model()->jnt_dofadr[joint];
        const double x=sim.data()->xpos[3*body];
        sim.render_data()->qvel[dof]=2.0;
        for(int step=0;step<500;++step)sim.step({});
        travel[i]=sim.data()->xpos[3*body]-x;
      }
      std::cout<<"  Fallen-piece travel: Pin "<<travel[0]<<"m Cup "<<travel[1]<<"m\n";
      require(travel[0]>.12&&travel[1]>.12,"hard-hit horizontal pieces roll visibly across the tile");
    });
    test("game pieces load as free bodies and rest on the floor", [&] {
      Simulation sim(load_config(write_profile(field_json(0.6, 0), "")));
      for (int i = 0; i < 500; ++i) sim.step({});
      const auto s = sim.state();
      require(s.field.pieces == 2, "both pieces are present");
      const int body = mj_name2id(sim.model(), mjOBJ_BODY, "piece0");
      require(body >= 0, "piece body exists");
      const double height = sim.data()->xpos[3*body+2];
      require(std::abs(height-0.0875/2) < .005, "a settled pin stands on its base");
      require(sim.model()->body_mass[body] > 0, "a game piece has mass");
    });

    test("a pin tips over when struck and scores where it lands", [&] {
      auto config = load_config(write_profile(field_json(0.45, 0), ""));
      Simulation sim(config);
      const int body = mj_name2id(sim.model(), mjOBJ_BODY, "piece0");
      for (int i = 0; i < 250; ++i) sim.step({});
      const double upright = sim.data()->xmat[9*body+8];   // Local z against world z.
      require(upright > .99, "the pin starts upright");
      for (int i = 0; i < 700; ++i) sim.step({1,0,0});     // Drive into it.
      const double after = sim.data()->xmat[9*body+8];
      const auto* position = sim.data()->xpos+3*body;
      require(after < .8 || std::hypot(position[0], position[1]-0.45) > .1,
              "the pin is knocked over or pushed away, not left untouched");
      require(std::isfinite(position[0]) && std::isfinite(position[2]), "piece state stays finite");
    });

    test("a running intake picks a piece up and carries it", [&] {
      auto config = load_config(write_profile(field_json(0.25, 0), mechanisms));
      Simulation sim(config);
      const int body = mj_name2id(sim.model(), mjOBJ_BODY, "piece0");
      for (int i = 0; i < 250; ++i) sim.step({});
      require(sim.held_piece() < 0, "nothing is held before the intake runs");
      for (int i = 0; i < 400; ++i) sim.step({0,0,0,0,0,1});
      require(sim.held_piece() == 0, "the nearest piece inside the claw's reach is taken");
      require(sim.state().mechanisms.held == 1, "telemetry reports the held piece");
      const double before = sim.data()->xpos[3*body+2];
      for (int i = 0; i < 700; ++i) sim.step({0,0,0,1,0,1});   // Raise the lift while holding.
      const double after = sim.data()->xpos[3*body+2];
      require(after > before+.1, "a held piece rides up with the lift");
      // Only the cup parked in the goal counts; the carried pin must not.
      require(sim.state().field.scored == 1 && std::abs(sim.state().field.points_red-2) < 1e-9,
              "a carried piece is not scored");
      for (int i = 0; i < 200; ++i) sim.step({0,0,0,0,0,-1});  // Reverse the intake.
      require(sim.held_piece() < 0, "reversing the intake releases the piece");
    });

    test("configured wrist frame leaves the Pin passage physically open", [&] {
      auto c=load_config(write_profile(field_json(.8,0),mechanisms));c.claw.start_angle_deg=0;
      c.claw.collision_boxes={{{.01,.08,.003},{-.09,.07,.04}},{{.01,.08,.003},{.09,.07,.04}},
        {{.17,.01,.003},{0,.105,.04}},{{.17,.01,.003},{0,.035,.04}}};
      Simulation sim(c);const int claw=mj_name2id(sim.model(),mjOBJ_BODY,"claw");
      mjtByte groups[6]{0,0,0,1,0,0};mjtNum direction[3]{0,0,-1};int hit=-1;
      const auto* pivot=sim.data()->xpos+3*claw;
      mjtNum origin[3]{pivot[0],pivot[1]+.07,pivot[2]+.2};
      const double open=mj_ray(sim.model(),sim.data(),origin,direction,groups,1,-1,&hit);
      origin[0]+=.09;const double rim=mj_ray(sim.model(),sim.data(),origin,direction,groups,1,-1,&hit);
      require(open>rim+.02,"the centre passes through, while the measured rim remains solid");
      require(mj_name2id(sim.model(),mjOBJ_GEOM,"claw_frame0")>=0,"frame colliders belong to the moving wrist");
    });
    test("round wrist aperture clears the tip and blocks oversized flange corners", [&] {
      auto c=load_config(write_profile(field_json(.8,0),mechanisms));c.claw.start_angle_deg=0;
      c.claw.aperture_radius_m=.03175;c.claw.aperture_frame={{.150,.080,.0016},{0,.08,.04}};
      Simulation sim(c);const int claw=mj_name2id(sim.model(),mjOBJ_BODY,"claw");
      mjtByte groups[6]{0,0,0,1,0,0};mjtNum direction[3]{0,0,-1};const auto* p=sim.data()->xpos+3*claw;
      for(double offset:{.020,.024}){mjtNum origin[3]{p[0]+offset,p[1]+.08+offset,p[2]+.2};int hit=-1;
        mj_ray(sim.model(),sim.data(),origin,direction,groups,1,-1,&hit);
        const bool frame=hit>=0&&sim.model()->geom_bodyid[hit]==claw;
        require(frame==(offset==.024),"the aperture uses circular rather than rectangular diagonal clearance");
      }
      auto invalid=c;invalid.claw.aperture_radius_m=.05;bool rejected=false;
      try{invalid.validate();}catch(...){rejected=true;}require(rejected,"an opening larger than its frame is rejected");
    });
    test("Override floor transfer requires end-first Pin, bottom lift and vertical wrist", [&] {
      const std::string field=R"({"schema_version":1,"game":"Override",
        "piece_types":{"pin":{"shape":"override_pin","radius_m":0.04015,"height_m":0.165,"mass_kg":0.06}},
        "pieces":[{"type":"pin","position_m":[0,0.30,0],"roll_deg":90}]})";
      for(int variant=0;variant<4;++variant) {
        auto c=load_config(write_profile(field,mechanisms));c.controls.coupled_intakes=true;c.claw.position_m[1]=.30;
        c.rollers.push_back({"floor_left","chassis","intake",{-.035,.29,-.07},.0254,.0127,.025,600});
        c.rollers.push_back({"floor_right","chassis","intake",{.035,.29,-.07},.0254,.0127,.025,600,true});
        if(variant==3)c.field.pieces[0].heading_deg=90;
        Simulation sim(c);auto* d=sim.render_data();
        if(variant==1)d->qpos[sim.model()->jnt_qposadr[mj_name2id(sim.model(),mjOBJ_JOINT,"lift_slide")]]=.2;
        if(variant==2)d->qpos[sim.model()->jnt_qposadr[mj_name2id(sim.model(),mjOBJ_JOINT,"claw_hinge")]]=0;
        mj_forward(sim.model(),d);Command command;command.intake=1;
        for(int i=0;i<20;++i)sim.step(command);
        require((sim.held_pin()>=0)==(variant==0),"only aligned floor Pin with lift down and perpendicular wrist transfers, variant "+std::to_string(variant)+" held "+std::to_string(sim.held_pin()));
        const int roller=mj_name2id(sim.model(),mjOBJ_JOINT,"floor_left_hinge");
        require(std::abs(d->qvel[sim.model()->jnt_dofadr[roller]])>.1,"intake keeps spinning even when transfer is blocked");
      }
    });
    test("claw carries one Pin inside one Cup as two interacting bodies", [&] {
      const std::string field=R"({"schema_version":1,"game":"Override",
        "piece_types":{"pin":{"shape":"override_pin","radius_m":0.04015,"height_m":0.165,"mass_kg":0.06},
                       "cup":{"shape":"override_cup","radius_m":0.0401,"height_m":0.1645,"mass_kg":0.045}},
        "pieces":[{"type":"pin","position_m":[0,0.23,0],"roll_deg":90},
                  {"type":"cup","position_m":[1,1,0],"roll_deg":90}]})";
      auto c=load_config(write_profile(field,mechanisms));c.claw.max_angle_deg=10;c.controls.coupled_intakes=true;
      Simulation sim(c);auto* d=sim.render_data();
      const auto* m=sim.model();const int slide=mj_name2id(m,mjOBJ_JOINT,"lift_slide");
      d->qpos[m->jnt_qposadr[slide]]=.3;mj_forward(m,d);
      const int site=mj_name2id(m,mjOBJ_SITE,"claw_grip");
      for(int i=0;i<2;++i){
        const int joint=mj_name2id(m,mjOBJ_JOINT,("piece"+std::to_string(i)+"_free").c_str());
        auto* p=d->qpos+m->jnt_qposadr[joint];
        for(int a=0;a<3;++a)p[a]=d->site_xpos[3*site+a]+(a==1&&i==1?.09:0);
      }
      mj_forward(m,d);Command grab;grab.intake=1;
      for(int i=0;i<5;++i)sim.step(grab);
      require(sim.held_pin()==0&&sim.held_cup()==1&&sim.state().mechanisms.held==2,"nested pair occupies one slot of each type");
      require(m->body_jntnum[mj_name2id(m,mjOBJ_BODY,"piece0")]==1&&m->body_jntnum[mj_name2id(m,mjOBJ_BODY,"piece1")]==1,"Pin and Cup retain independent free joints");
      grab.wrist_pose=WristPose::Parallel;
      for(int i=0;i<1000;++i)sim.step(grab);
      const int pin=mj_name2id(m,mjOBJ_BODY,"piece0");
      require(std::abs(d->xmat[9*pin+8])>.9,"held Pin rotates from horizontal toward vertical with the wrist");
      require(sim.state().mechanisms.held==2,"both pieces remain carried through the wrist sweep");
      Command eject;eject.intake=-1;sim.step(eject);
      require(sim.held_pin()<0&&sim.held_cup()<0,"B releases both members of the pair");
    });
    test("1516X acquires floor pieces across a practical approach window", [&] {
      auto base=load_config(std::filesystem::path(argv[1]).parent_path().parent_path()/"1516X/robot.json",true);
      base.visual_meshes.clear();base.field.pieces.clear();base.field.structures.clear();base.field.toggles.clear();base.field.zones.clear();
      base.start_x_m=base.start_y_m=base.start_heading_deg=0;
      int failures=0;
      for(bool cup:{false,true})for(double offset:{-.035,0.,.035})for(double heading:{-25.,0.,25.}){
        auto c=base;PieceInstance piece;piece.type=cup?"cup":"pin";piece.roll_deg=90;piece.heading_deg=heading;
        // Cups approach the outside claw face. Spawning a Cup beneath the
        // chassis funnel instead tests a jam, not an accessible floor pickup.
        const double seat=c.claw.aperture_frame.position_m[2]+.1645/2+.005;
        const double y=cup?c.lift.position_m[1]+c.claw.position_m[1]+c.claw.reach_extension_m+seat:-.29;
        piece.position_m={offset,y,0};c.field.pieces.push_back(piece);
        Simulation sim(c);double captured=-1;bool retained=false;
        const int body=mj_name2id(sim.model(),mjOBJ_BODY,"piece0");
        for(int i=0;i<1500;++i){Command cmd;
          if(i>=125){cmd.intake=1;cmd.wrist_pose=WristPose::Perpendicular;
            if(captured>=0&&sim.state().time_s-captured>.5&&sim.state().mechanisms.lift_height_m<.13)cmd.lift=1;}
          sim.step(cmd);
          const bool held=cup?sim.held_cup()==0:sim.held_pin()==0;
          if(held&&captured<0)captured=sim.state().time_s;
          retained=held&&sim.data()->xpos[3*body+2]>.14;
        }
        std::cout<<"  Floor "<<(cup?"Cup":"Pin")<<" offset="<<offset<<" heading="<<heading<<" capture="<<captured<<" retained="<<retained<<'\n';
        if(captured<0||captured>2||!retained)++failures;
        for(int i=0;i<mjNWARNING;++i)require(!sim.data()->warning[i].number,"floor pickup has no solver warnings");
      }
      require(failures==0,"all offset/angle floor approaches capture and lift the piece; failures="+std::to_string(failures));
    });
    test("1516X floor Pin handoff respects the robot frame after a quarter turn", [&] {
      auto base=load_config(std::filesystem::path(argv[1]).parent_path().parent_path()/"1516X/robot.json",true);
      base.visual_meshes.clear();base.field.pieces.clear();base.field.structures.clear();base.field.toggles.clear();base.field.zones.clear();
      base.start_x_m=base.start_y_m=0;base.start_heading_deg=90;
      for(const auto& approach:std::array<std::array<double,2>,2>{{{{-.035,25}},{{.035,-25}}}}){
        auto c=base;PieceInstance pin;pin.type="pin";pin.roll_deg=90;
        // Rotate the whole previously tested approach 90 degrees about the
        // chassis. A world-axis centering force would fail this same transfer.
        pin.position_m={.29,approach[0],0};pin.heading_deg=approach[1]+90;
        c.field.pieces.push_back(pin);Simulation sim(c);
        double captured=-1;bool retained=false;
        const int body=mj_name2id(sim.model(),mjOBJ_BODY,"piece0");
        for(int i=0;i<1500;++i){Command cmd;
          if(i>=125){cmd.intake=1;cmd.wrist_pose=WristPose::Perpendicular;
            if(captured>=0&&sim.state().time_s-captured>.5&&sim.state().mechanisms.lift_height_m<.13)cmd.lift=1;}
          sim.step(cmd);
          const bool held=sim.held_pin()==0;
          if(held&&captured<0)captured=sim.state().time_s;
          retained=held&&sim.data()->xpos[3*body+2]>.14;
        }
        require(captured>=0&&captured<2&&retained,"rotated off-centre Pin must reach the raised claw");
        for(int i=0;i<mjNWARNING;++i)require(!sim.data()->warning[i].number,"rotated pickup has no solver warnings");
      }
    });
    test("1516X rigid aperture carries and physically releases Cup payloads", [&] {
      const auto folder=std::filesystem::path(argv[1]).parent_path().parent_path()/"1516X";
      nlohmann::json source;{std::ifstream f(folder/"robot.json");f>>source;}
      source["visual_meshes"]=nlohmann::json::array();source["model_cache"]=false;
      {std::ifstream f(folder/"field.json");std::ofstream out(temp.root/"field.json");out<<f.rdbuf();}
      {std::ofstream out(temp.root/"actual.json");out<<source;}
      const auto base=load_config(temp.root/"actual.json");
      {
        Simulation rails(base);const auto* m=rails.model();
        for(const char* name:{"lift_collision0","lift_collision1","lift_stage1_collision0","lift_stage1_collision1"}){
          const int g=mj_name2id(m,mjOBJ_GEOM,name);require(g>=0,"paired moving rail collision exists");
          require(std::abs(m->geom_pos[3*g])>.10&&m->geom_size[3*g]<.008,"rail contact leaves the central transfer corridor open");
        }
        const int wrist=mj_name2id(m,mjOBJ_BODY,"claw"),carriage=mj_name2id(m,mjOBJ_BODY,"lift");
        require(m->body_parentid[wrist]==carriage&&std::abs(m->body_pos[3*wrist+1]-base.claw.position_m[1]-base.claw.reach_extension_m)<1e-9,"the entire wrist moves forward on its carriage mount");
        const int mount=mj_name2id(m,mjOBJ_BODY,"wrist_mount");
        require(mount>=0&&m->body_parentid[mount]==carriage&&m->body_jntnum[mount]==0,"fixed wrist drive hardware translates with final carriage without rotating");
        require(std::abs(m->body_pos[3*mount+1]-base.claw.reach_extension_m)<1e-9,"fixed drive hardware shares wrist extension");
        for(const auto&r:base.rollers)if(r.parent=="claw"){
          const int b=mj_name2id(m,mjOBJ_BODY,r.name.c_str());
          require(m->body_parentid[b]==wrist&&std::abs(m->body_pos[3*b+1]-r.position_m[1])<1e-9,"all wrist shafts keep their relative positions on the extended mount");}
        for(const char*name:{"wrist_mount_extension-1","wrist_mount_extension1"}){
          const int g=mj_name2id(m,mjOBJ_GEOM,name);require(g>=0&&m->geom_bodyid[g]==carriage,"visible support belongs to final lift stage");
          require(m->geom_pos[3*g+1]-m->geom_size[3*g+1]<=base.claw.position_m[1]-.03&&m->geom_pos[3*g+1]+m->geom_size[3*g+1]>=base.claw.position_m[1]-.03+base.claw.reach_extension_m,"support bridges source mount and new wrist hinge");}
        auto invalid=base;invalid.lift.stage_collision_boxes[0].size_m[1]=-1;bool rejected=false;
        try{invalid.validate();}catch(...){rejected=true;}require(rejected,"negative moving rail extent is rejected");
      }
      {
        auto c=base;int pin=-1;
        for(size_t i=0;i<c.field.pieces.size();++i){auto& p=c.field.pieces[i];
          if(p.type=="pin"&&!p.match_load&&p.roll_deg==90){pin=int(i);break;}}
        require(pin>=0,"existing loose Pin for intake clearance regression");
        auto& p=c.field.pieces[pin];p.position_m={c.start_x_m,c.start_y_m+.29*c.claw.floor_intake_direction,0};
        p.heading_deg=0;p.roll_deg=90;
        Simulation sim(c);const int body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(pin)).c_str());
        int phase=0;double captured=-1,parallel=-1,peak=0;bool upright=false;
        for(int i=0;i<4000;++i){Command input;const auto state=sim.state();
          if(i>=125){input.intake=1;
            if(captured<0){input.wrist_pose=WristPose::Perpendicular;
              if(sim.held_pin()==pin)captured=state.time_s;
            }else if(phase==0){input.lift=1;if(state.mechanisms.lift_height_m>=.095)phase=1;
            }else{input.wrist_pose=WristPose::Parallel;
              if(phase==1&&std::abs(state.mechanisms.claw_angle_deg)<2){phase=2;parallel=state.time_s;}
              if(phase==2){if(state.time_s-parallel<2.2)input.lift=1;else phase=3;}
              if(phase==3)input.intake=-1;
            }}
          sim.step(input);
          if(captured>=0&&phase<3)require(sim.held_pin()==pin,"Pin remains carried while clearing rigid rear channel and tower brace");
          if(sim.held_pin()==pin){peak=std::max(peak,sim.data()->xpos[3*body+2]);
            upright|=std::abs(sim.data()->xmat[9*body+8])>.95;}
        }
        const int site=mj_name2id(sim.model(),mjOBJ_SITE,"claw_grip");
        require(captured>=0&&captured<2&&peak>.8&&upright,"full-field end-first pickup reaches full scoring pose");
        require(sim.held_pin()<0&&mju_dist3(sim.data()->xpos+3*body,sim.data()->site_xpos+3*site)>.2,"floor-fed Pin physically exits after B");
        for(int i=0;i<mjNWARNING;++i)require(!sim.data()->warning[i].number,"intake cycle has no solver warnings");
        std::cout<<"  floor-fed Pin capture="<<captured<<"s peak="<<peak<<"m\n";
      }
      for(bool nested:{false,true}){
        auto c=base;c.claw.start_angle_deg=-90;
        int cup=-1,pin=-1;
        for(size_t i=0;i<c.field.pieces.size();++i){auto& p=c.field.pieces[i];
          if(!p.match_load&&p.type=="cup"&&cup<0)cup=int(i);
          if(!p.match_load&&p.type=="pin"&&pin<0)pin=int(i);}
        const auto& g=c.claw.grip_position_m;
        const double x=c.start_x_m+c.lift.position_m[0]+c.claw.position_m[0]+g[0];
        const double seat=c.claw.aperture_frame.position_m[2]-.1645/2-.005;
        double mouth_y=0;int rollers=0;
        for(const auto& r:c.rollers)if(r.command=="gripper"&&r.parent=="claw"){mouth_y+=r.position_m[1];++rollers;}
        mouth_y/=rollers;
        const double y=c.start_y_m+c.lift.position_m[1]+c.claw.position_m[1]+c.claw.reach_extension_m+seat;
        const double z=c.wheel_radius_m+c.lift.position_m[2]+c.claw.position_m[2]-mouth_y;
        // Staged direct claw loading on its accessible shaft face, not a Cup
        // teleported through the rigid aperture or supplied by floor intake.
        auto& cup_piece=c.field.pieces[cup];cup_piece.position_m={x,y,z-.0401};cup_piece.roll_deg=90;cup_piece.heading_deg=0;
        if(nested){auto& p=c.field.pieces[pin];p.position_m={x,y-.09,z-.04015};p.roll_deg=90;p.heading_deg=0;}
        Simulation sim(c);Command input;input.intake=1;
        for(int i=0;i<20;++i)sim.step(input);
        require(sim.held_cup()==cup,"direct claw capture retains Cup");
        if(nested)require(sim.held_pin()==pin,"nested Pin occupies the other slot");
        const int body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(cup)).c_str());
        const int pin_body=nested?mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(pin)).c_str()):-1;
        auto check_pair=[&] {
          if(!nested)return;
          const auto* cup_at=sim.data()->xpos+3*body;
          const auto* pin_at=sim.data()->xpos+3*pin_body;
          const auto* axis=sim.data()->xmat+9*body;
          mjtNum delta[3];mju_sub3(delta,pin_at,cup_at);
          const double axial=delta[0]*axis[2]+delta[1]*axis[5]+delta[2]*axis[8];
          const double radial=std::sqrt(std::max(0.,mju_dot3(delta,delta)-axial*axial));
          require(radial<.015&&std::abs(std::abs(axial)-.09)<.015,"nested payload retains its coaxial spacing while carried");
          const auto* pin_axis=sim.data()->xmat+9*pin_body;
          require(std::abs(axis[2]*pin_axis[2]+axis[5]*pin_axis[5]+axis[8]*pin_axis[8])>.97,"both carried members share their orientation");
        };
        check_pair();
        const double before=sim.data()->xpos[3*body+2];
        // Clear the fixed upper tower braces before raising a horizontal Cup.
        // Partial lift clears the nested Pin's lower tip during the wrist sweep.
        for(int i=0;i<400;++i){input.lift=sim.state().mechanisms.lift_height_m<.10?1:0;sim.step(input);}
        input.lift=0;input.wrist_pose=WristPose::Parallel;
        for(int i=0;i<800;++i)sim.step(input);
        input.lift=1;
        for(int i=0;i<1200;++i){sim.step(input);if(i%100==99)check_pair();}
        std::cout<<"  full-field nested="<<nested<<" heldCup="<<sim.held_cup()<<" lift="<<sim.state().mechanisms.lift_height_m<<" cupZ="<<sim.data()->xpos[3*body+2]<<" before="<<before<<"\n";
        require(sim.held_cup()==cup&&sim.state().mechanisms.lift_height_m>.60&&sim.data()->xpos[3*body+2]>before+.1,"Cup reaches full carriage travel with render-only meshes omitted");
        input.lift=0;input.wrist_pose=WristPose::MatchLoading;
        for(int i=0;i<500;++i){sim.step(input);if(i%100==99)check_pair();}
        require(sim.held_cup()==cup&&std::abs(sim.data()->xmat[9*body+8])>.9,"Cup stays aligned through match-loading wrist pose");
        if(nested)require(sim.held_pin()==pin,"both members stay carried through the wrist sweep");
        input.intake=-1;input.wrist_pose=WristPose::Parallel;
        for(int i=0;i<1000;++i)sim.step(input);
        const int site=mj_name2id(sim.model(),mjOBJ_SITE,"claw_grip");
        const double separation=mju_dist3(sim.data()->xpos+3*body,sim.data()->site_xpos+3*site);
        std::cout<<"  actual Cup nested="<<nested<<" release separation="<<separation<<"m\n";
        require(sim.held_cup()<0&&sim.held_pin()<0&&separation>.2,"B physically ejects Cup payload instead of trapping it on the plate");
        if(nested){const int pin_body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(pin)).c_str());
          require(mju_dist3(sim.data()->xpos+3*pin_body,sim.data()->site_xpos+3*site)>.2,"released nested Pin also separates from the claw");}
      }
    });
    test("a piece resting in a zone scores its alliance", [&] {
      auto config = load_config(write_profile(field_json(0.6, 0), ""));
      Simulation sim(config);
      for (int i = 0; i < 400; ++i) sim.step({});
      const auto s = sim.state();
      require(s.field.scored == 1, "the piece placed in the goal counts once");
      require(std::abs(s.field.points_red-2) < 1e-9, "a cup in the red goal is worth its points");
      require(std::abs(s.field.points_blue) < 1e-9, "the other alliance scores nothing");
      require(sim.zone_counts().size() == 1 && sim.zone_counts()[0] == 1, "zone occupancy is reported");
    });

    test("field definitions reject impossible elements", [&] {
      auto rejects = [&](const std::string& field, const std::string& expected) {
        std::string error;
        try { (void)load_config(write_profile(field, "")); }
        catch (const std::exception& e) { error = e.what(); }
        require(error.find(expected) != std::string::npos,
                "invalid field must fail with '" + expected + "', got: " + error);
      };
      rejects(R"({"schema_version":2})", "schema_version");
      rejects(R"({"schema_version":1,"piece_types":{"pin":{"radius_m":-1,"height_m":0.1,"mass_kg":0.1}}})", "positive");
      rejects(R"({"schema_version":1,"piece_types":{"pin":{"radius_m":0.04,"height_m":0.09,"mass_kg":99}}})", "heavy");
      rejects(R"({"schema_version":1,"pieces":[{"type":"ghost","position_m":[0,0,0]}]})", "undefined type");
      rejects(R"({"schema_version":1,"piece_types":{"pin":{"radius_m":0.04,"height_m":0.09,"mass_kg":0.1}},
                  "scoring_zones":[{"name":"g","position_m":[0,0,0],"size_m":[1,1,1],"points":{"ghost":1}}]})",
              "undefined piece type");
      rejects(R"({"schema_version":1,"field_side_m":99})", "field_side_m");
      rejects(R"({"schema_version":1,"toggles":[{"name":"t","axis":[0,0,0]}]})", "axis");
    });

    test("unconfirmed elements are reported, not hidden", [&] {
      const std::string mixed = R"({"schema_version":1,
        "piece_types":{"pin":{"radius_m":0.04,"height_m":0.0875,"mass_kg":0.06,"confirmed":true}},
        "structures":[{"name":"loader","position_m":[1,1,0.1],"size_m":[0.3,0.3,0.2]}],
        "scoring_zones":[{"name":"goal","position_m":[1,1,0.15],"size_m":[0.4,0.4,0.3],"points":{"pin":1}}]})";
      const auto config = load_config(write_profile(mixed, ""));
      const auto unconfirmed = config.field.unconfirmed();
      require(unconfirmed.size() == 2, "both unconfirmed elements are listed");
      require(unconfirmed[0].find("loader") != std::string::npos, "the structure is named");
      require(unconfirmed[1].find("goal") != std::string::npos, "the zone is named");
    });

    test("Override sockets remain hollow and pins nest physically", [&] {
      const std::string field=R"({"schema_version":1,"game":"Override","field_side_m":3.6576,
        "piece_types":{"pin":{"shape":"override_pin","radius_m":0.04015,"height_m":0.165,"mass_kg":0.06},
                       "cup":{"shape":"override_cup","radius_m":0.0401,"height_m":0.1645,"mass_kg":0.045}},
        "pieces":[{"type":"pin","position_m":[0.8,0.8,0.04],"top_color":"red","bottom_color":"yellow"},
                  {"type":"cup","position_m":[-0.8,0.8,0]}],
        "structures":[{"name":"socket","shape":"override_goal","position_m":[0.8,0.8,0],"size_m":[0.1425,0.1425,0.0825]}],
        "toggles":[{"name":"bar","rotary":true,"position_m":[0,1.74,0.3353],"size_m":[0.6602,0.06,0.06]}]})";
      Simulation sim(load_config(write_profile(field,"")));
      mjtNum origin[3]{-.8,.8,.3},direction[3]{0,0,-1};int geom_id=-1;
      const double distance=mj_ray(sim.model(),sim.data(),origin,direction,nullptr,1,-1,&geom_id);
      require(distance>.20 && distance<.24,"ray enters the hollow cup and hits its middle web");
      const int joint=mj_name2id(sim.model(),mjOBJ_JOINT,"bar_hinge");
      require(joint>=0 && !sim.model()->jnt_limited[joint],"Toggle rotates instead of hinging as a paddle");
      for(int i=0;i<1200;++i)sim.step({});
      const int pin=mj_name2id(sim.model(),mjOBJ_BODY,"piece0");
      const double height=sim.data()->xpos[3*pin+2];
      require(height>.09 && height<.17,"pin rests nested in Goal socket rather than on a filled top");
      require(std::isfinite(sim.state().x_m),"compound contact stays finite");
    });
    test("flat Override Pin headings rotate about the world vertical", [&] {
      const std::string field=R"({"schema_version":1,"game":"Override","field_side_m":3.6576,
        "piece_types":{"pin":{"shape":"override_pin","radius_m":0.04015,"height_m":0.165,"mass_kg":0.06,"friction":0.72}},
        "pieces":[{"type":"pin","position_m":[0.8,0.8,0],"roll_deg":90,"heading_deg":90}]})";
      Simulation sim(load_config(write_profile(field,"")));
      const int pin=mj_name2id(sim.model(),mjOBJ_BODY,"piece0");
      const auto* rotation=sim.data()->xmat+9*pin;
      require(rotation[2]>.99 && std::abs(rotation[5])<1e-8,"long Pin axis points along world X");
      for(int i=0;i<sim.model()->ngeom;++i)if(sim.model()->geom_bodyid[i]==pin && sim.model()->geom_contype[i])
        require(std::abs(sim.model()->geom_friction[3*i]-.72)<1e-8,"compound contacts honor configured piece friction");
    });
    test("match loads have finite stock, fall through a Loader and reset", [&] {
      const std::string field=R"({"schema_version":1,"game":"Override","field_side_m":3.6576,
        "piece_types":{"pin":{"shape":"override_pin","radius_m":0.04015,"height_m":0.165,"mass_kg":0.06}},
        "pieces":[{"type":"pin","alliance":"red","match_load":true,"position_m":[0,0,0]}],
        "structures":[{"name":"loader","shape":"override_loader","position_m":[-1,-0.8,0],"size_m":[0.095,0.1021,0.365]}]})";
      Simulation sim(load_config(write_profile(field,"")));
      require(sim.match_stock(0,false)==1,"one reserved red Pin");
      const int reserve=mj_name2id(sim.model(),mjOBJ_BODY,"piece0");
      require(sim.model()->opt.enableflags & mjENBL_SLEEP,"Override enables sleeping");
      require(sim.data()->body_awake[reserve]==mjS_ASLEEP,"off-field stock starts asleep");
      require(!sim.introduce_match_load(-1,false),"invalid Loader refused");
      require(sim.introduce_match_load(0,false),"Pin introduced from above");
      require(sim.data()->body_awake[reserve]==mjS_AWAKE,"loading wakes stock before gravity integration");
      require(sim.match_stock(0,false)==0 && !sim.introduce_match_load(0,false),"stock cannot be reused");
      for(int i=0;i<400;++i)sim.step({});
      const int body=mj_name2id(sim.model(),mjOBJ_BODY,"piece0");
      require(sim.data()->xpos[3*body+2]<.25,"load falls rather than teleporting into a robot");
      const int mount=mj_name2id(sim.model(),mjOBJ_BODY,"loader_mount");
      const double mount_z=sim.data()->xpos[3*mount+2];
      sim.toggle_loader(0);
      for(int i=0;i<500;++i)sim.step({});
      const int joint=mj_name2id(sim.model(),mjOBJ_JOINT,"loader_slide");
      require(sim.data()->qpos[sim.model()->jnt_qposadr[joint]]>.18,"Loader physically raises");
      require(sim.state().field.loaders==1&&sim.state().field.loader_height_m[0]>.18,"Loader height reaches copied driver state");
      require(std::abs(sim.data()->xpos[3*mount+2]-mount_z)<1e-9,"Loader bracket stays fixed while chute raises");
      sim.reset();require(sim.match_stock(0,false)==1 && sim.held_piece()==-1 && sim.ticks()==0,"reset restores stock, grip and clock");
    });
    test("a Loader refuses another Match Load while its chute is occupied", [&] {
      const std::string field=R"({"schema_version":1,"game":"Override","field_side_m":3.6576,
        "piece_types":{"pin":{"shape":"override_pin","radius_m":0.04015,"height_m":0.165,"mass_kg":0.06}},
        "pieces":[{"type":"pin","alliance":"red","match_load":true,"position_m":[0,0,0]},
          {"type":"pin","alliance":"red","match_load":true,"position_m":[0,0,0]}],
        "structures":[{"name":"loader","shape":"override_loader","position_m":[-1,-0.8,0],"size_m":[0.095,0.1021,0.365]}]})";
      Simulation sim(load_config(write_profile(field,"")));
      require(sim.introduce_match_load(0,false),"first Pin enters the Loader");
      require(!sim.introduce_match_load(0,false)&&sim.match_stock(0,false)==1,
        "repeat input in the same physics tick cannot overlap a fresh insertion above the chute");
      for(int i=0;i<100;++i)sim.step({});
      require(!sim.introduce_match_load(0,false),"occupied chute rejects overlapping Pin");
      for(int i=0;i<500;++i)sim.step({});
      require(!sim.introduce_match_load(0,false),"Pin beneath the bottom opening still blocks another load");
      const int joint=mj_name2id(sim.model(),mjOBJ_JOINT,"piece0_free");
      sim.render_data()->qpos[sim.model()->jnt_qposadr[joint]]+=.3;mj_forward(sim.model(),sim.render_data());
      require(sim.introduce_match_load(0,false),"next Pin is accepted after the bottom opening clears");
    });
    test("a settled Override Pin sleeps and wakes when the robot strikes it", [&] {
      auto config=load_config(write_profile(R"({"schema_version":1,"game":"Override","field_side_m":3.6576,
        "piece_types":{"pin":{"shape":"override_pin","radius_m":0.04015,"height_m":0.165,"mass_kg":0.06}},
        "pieces":[{"type":"pin","position_m":[0,0.45,0]}]})",""));
      Simulation sim(config);const int pin=mj_name2id(sim.model(),mjOBJ_BODY,"piece0");
      for(int i=0;i<1000;++i)sim.step({});
      require(sim.data()->body_awake[pin]==mjS_ASLEEP,"a settled Pin sleeps");
      bool woke=false;for(int i=0;i<800;++i){sim.step({.65,0,0});woke|=sim.data()->body_awake[pin]==mjS_AWAKE;}
      require(woke && std::hypot(sim.data()->xpos[3*pin],sim.data()->xpos[3*pin+1]-.45)>.03,"robot collision wakes and moves the Pin");
    });
    test("large Override fields can reset repeatedly and keep reserves asleep", [&] {
      auto config=load_config(write_profile(R"({"schema_version":1,"game":"Override","field_side_m":3.6576,
        "piece_types":{"pin":{"shape":"override_pin","radius_m":0.04015,"height_m":0.165,"mass_kg":0.06}},
        "pieces":[{"type":"pin","alliance":"red","match_load":true,"position_m":[0,0,0]}]})",""));
      config.physics_threads=4;
      config.field.pieces.resize(42,config.field.pieces.front());
      Simulation sim(config);
      for(int i=0;i<50;++i)sim.step({});sim.reset();sim.reset();
      require(sim.ticks()==0 && sim.state().field.pieces==0,"large-field reset clears clock and active pieces");
      const int reserve=mj_name2id(sim.model(),mjOBJ_BODY,"piece0");
      require(sim.data()->body_awake[reserve]==mjS_ASLEEP,"reserves remain asleep after reset");
    });
    test("chained Toggle wheels turn a physical Toggle during intake and outtake", [&] {
      const std::string field=R"({"schema_version":1,"game":"Override","field_side_m":3.6576,
        "toggles":[{"name":"bar","rotary":true,"position_m":[0,-0.245,0.356],"size_m":[0.6602,0.06,0.06],"axis":[1,0,0]}]})";
      auto run=[&](double intake){
        auto config=load_config(write_profile(field,""));config.controls.coupled_intakes=true;config.keep_upright=true;config.start_y_m=-.04;
        // Roller body names come from a fixed set, so this fixture replaces the
        // profile's entries of the two names it needs instead of adding duplicates.
        std::erase_if(config.rollers,[](const RollerConfig& r){
          return r.name=="floor_left"||r.name=="toggle_left"||r.linked_to=="floor_left";});
        config.rollers.push_back({"floor_left","chassis","intake",{-.08,-.19,.065},.04,.0133,.025,600});
        auto toggle=RollerConfig{"toggle_left","chassis","toggle",{-.08,-.19,.3052},.0508,.0254,.025,600};
        toggle.linked_to="floor_left";toggle.chain_ratio=1;config.rollers.push_back(toggle);
        Simulation sim(config);const int root=mj_name2id(sim.model(),mjOBJ_BODY,"chassis");double mass=0;
        for(int i=1;i<sim.model()->nbody;++i)if(sim.model()->body_rootid[i]==root)mass+=sim.model()->body_mass[i];
        require(std::abs(mass-config.mass_kg)<1e-9,"rollers belong to total robot mass");
        const int joint=mj_name2id(sim.model(),mjOBJ_JOINT,"bar_hinge");
        const int wheel=mj_name2id(sim.model(),mjOBJ_JOINT,"toggle_left_hinge");
        for(int i=0;i<400;++i){Command spin{};spin.intake=intake;sim.step(spin);}
        require(std::abs(sim.data()->qpos[sim.model()->jnt_qposadr[wheel]])>.1,"chained Toggle flexwheel spins under floor-intake motor torque");
        const double angle=sim.data()->qpos[sim.model()->jnt_qposadr[joint]];
        require(sim.state().field.toggles==1&&std::abs(sim.state().field.toggle_angle_deg[0]-angle*180/pi)<1e-9,
          "Toggle angle reaches copied driver state");
        return angle;
      };
      const double inward=run(1),outward=run(-1);
      std::cout<<"  Toggle angles intake="<<inward<<" outtake="<<outward<<" rad\n";
      require(std::abs(inward)>.03&&std::abs(outward)>.03,"physical contact turns the Toggle in both motor directions");
      require(inward*outward<0,"outtake reverses the Toggle direction");
      const std::string wall_field=R"({"schema_version":1,"game":"Override","field_side_m":3.6576,
        "toggles":[{"name":"wall_bar","rotary":true,"position_m":[0,-1.7838,0.356],"size_m":[0.6602,0.0604,0.0604],"axis":[1,0,0],"mass_kg":0.4,"damping_nm_s":0.004}]})";
      auto wall=load_config(write_profile(wall_field,""));wall.controls.coupled_intakes=true;wall.start_y_m=-1.6238;
      wall.rollers.push_back({"floor_left","chassis","intake",{-.08,-.19,.065},.04,.0133,.025,600});
      auto roller=RollerConfig{"toggle_left","chassis","toggle",{-.08,-.19,.3052},.0508,.0254,.025,600};
      roller.linked_to="floor_left";roller.chain_ratio=1;wall.rollers.push_back(roller);
      Simulation against_wall(wall);double peak_z=against_wall.state().z_m,peak_speed=0,peak_angle=0;
      const int bar=mj_name2id(against_wall.model(),mjOBJ_JOINT,"wall_bar_hinge");
      for(int i=0;i<1000;++i){Command spin{};spin.forward=-.15;spin.intake=-1;against_wall.step(spin);const auto state=against_wall.state();
        peak_z=std::max(peak_z,state.z_m);peak_speed=std::max(peak_speed,std::hypot(state.vx_m_s,state.vy_m_s));
        peak_angle=std::max(peak_angle,std::abs(against_wall.data()->qpos[against_wall.model()->jnt_qposadr[bar]]));}
      const double angle=std::abs(against_wall.data()->qpos[against_wall.model()->jnt_qposadr[bar]]);
      std::cout<<"  Wall Toggle angle="<<angle<<" rad peak="<<peak_angle<<" peak chassis z="<<peak_z<<"m speed="<<peak_speed<<"m/s\n";
      require(peak_angle>.08,"soft Toggle wheel contact still turns a perimeter-mounted bar");
      require(peak_z<wall.start_z_m+.04&&peak_speed<1.5,"spinning against a wall-mounted Toggle does not launch the chassis");
    });
    test("untouched Override Toggles hold their start angle", [&] {
      // The rotary Toggle axes once sat on the perimeter collision face, which
      // buried half of each bar in the wall. The solver relieved that overlap by
      // spinning every Toggle to 30 degrees within half a second of the model
      // loading, so every Toggle reading in a scenario was a spawn artifact
      // before the robot ever reached one.
      auto c=load_config(std::filesystem::path(argv[1]).parent_path().parent_path()/"1516X/robot.json",true);
      c.visual_meshes.clear();
      Simulation sim(c);
      require(sim.state().field.toggles>0,"the practice field defines Toggles");
      for(int i=0;i<1500;++i)sim.step(Command{});
      double worst=0;
      for(int t=0;t<sim.state().field.toggles;++t)
        worst=std::max(worst,std::abs(sim.state().field.toggle_angle_deg[t]-c.field.toggles[t].start_angle_deg));
      std::cout<<"  Untouched Toggle drift: "<<worst<<" deg over 3 s\n";
      require(worst<.5,"a Toggle nobody touches stays at its start angle");
    });
    test("the Override starting layout spawns without interpenetration", [&] {
      // Five Pins were pre-seated 5.4 mm inside their Goal sockets, so the match
      // began with the solver pushing them back out. A scan of every contact at
      // load time catches that class of authoring error wherever it appears.
      auto c=load_config(std::filesystem::path(argv[1]).parent_path().parent_path()/"1516X/robot.json",true);
      c.visual_meshes.clear();
      Simulation sim(c);
      auto deepest=[&]{
        double worst=0;std::string pair;
        for(int i=0;i<sim.data()->ncon;++i){
          if(sim.data()->contact[i].dist>=worst)continue;
          worst=sim.data()->contact[i].dist;
          const char* a=mj_id2name(sim.model(),mjOBJ_BODY,sim.model()->geom_bodyid[sim.data()->contact[i].geom[0]]);
          const char* b=mj_id2name(sim.model(),mjOBJ_BODY,sim.model()->geom_bodyid[sim.data()->contact[i].geom[1]]);
          pair=std::string(a?a:"?")+" <-> "+(b?b:"?");
        }
        return std::pair<double,std::string>{worst,pair};
      };
      const auto spawn=deepest();
      std::cout<<"  Deepest spawn overlap: "<<spawn.first<<" m ("<<spawn.second<<")\n";
      // The Cup rows are laid out rim to rim, exactly one 80.2 mm rim diameter
      // apart, so neighbours are born touching and soft contact reads about
      // 2 mm. The bar sits just above that: it targets authoring errors like the
      // seated Pins, not intended contact.
      require(spawn.first>-.0025,"nothing on the starting field overlaps more than touching neighbours do");
      for(int i=0;i<1500;++i)sim.step(Command{});
      const auto settled=deepest();
      require(settled.first>-.004,"settling does not drive anything deeper than 4 mm");
      double fastest=0;
      for(size_t i=0;i<c.field.pieces.size();++i){
        if(c.field.pieces[i].match_load)continue;
        const int body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(i)).c_str());
        const int dof=sim.model()->jnt_dofadr[sim.model()->body_jntadr[body]];
        fastest=std::max(fastest,std::hypot(sim.data()->qvel[dof],sim.data()->qvel[dof+1]));
      }
      std::cout<<"  Fastest piece after 3 s: "<<fastest<<" m/s\n";
      require(fastest<.01,"the starting field comes to rest instead of creeping");
    });
    test("actual 1516X stays upright under full-pressure Toggle operation", [&] {
      auto c=load_config(std::filesystem::path(argv[1]).parent_path().parent_path()/"1516X/robot.json",true);
      c.visual_meshes.clear();c.field.pieces.clear();c.field.structures.clear();c.field.zones.clear();
      for(int wall=0;wall<4;++wall)for(double direction:{-1.,1.})for(bool raised:{false,true}){
        const double heading=wall*pi/2;
        c.start_x_m=1.48*std::sin(heading);c.start_y_m=-1.48*std::cos(heading);c.start_heading_deg=wall*90;
        // Every Toggle mount now faces the field the same way (src/field.cpp, official
        // colour order), so one drive direction turns every wall's Toggle the same way.
        const double alignment=1;
        Simulation sim(c);double peak_z=0,tilt=1,peak_angle=0,peak_speed=0;
        for(int i=0;i<2500;++i){Command cmd{};cmd.forward=-1;cmd.intake=direction;cmd.lift=raised?1:0;sim.step(cmd);
          const auto st=sim.state();const int root=mj_name2id(sim.model(),mjOBJ_BODY,"chassis");
          peak_z=std::max(peak_z,st.z_m);tilt=std::min(tilt,sim.data()->xmat[9*root+8]);
          peak_angle=std::max(peak_angle,-direction*alignment*st.field.toggle_angle_deg[wall]);
          peak_speed=std::max(peak_speed,std::hypot(st.vx_m_s,st.vy_m_s));

        }
        std::cout<<"  Actual Toggle wall="<<wall<<" direction="<<direction<<" raised="<<raised<<" angle="<<peak_angle<<" z="<<peak_z<<" speed="<<peak_speed<<'\n';
        require(tilt>.999&&peak_z<c.start_z_m+.009,"practice chassis never flips or launches at full wall pressure");
        require(peak_speed<2.0,"wall contact does not add runaway translation");
        require(peak_angle>10,"actual chained flexwheels turn the correct direction at every wall under full pressure");
      }
    });
    test("a carried Pin uses scoped contacts, keeps model immutable and grip bounded", [&] {
      // A Pin held at the grip point sits inside the claw plate and between two
      // rigid flexwheel cylinders. Leaving those contacts on made the solver
      // diverge after several seconds of carrying: the grip spring pulled the
      // Pin in while contact pushed it out, and its speed doubled every few
      // milliseconds until MuJoCo reported a non-finite acceleration.
      const std::string field=R"({"schema_version":1,"game":"Override","field_side_m":3.6576,
        "piece_types":{"pin":{"shape":"override_pin","radius_m":0.04015,"height_m":0.165,"mass_kg":0.06}},
        "pieces":[{"type":"pin","position_m":[0,0.28,0.0835]}]})";
      Simulation sim(load_config(write_profile(field,mechanisms)));
      const int pin=mj_name2id(sim.model(),mjOBJ_BODY,"piece0");
      const int dof=sim.model()->jnt_dofadr[mj_name2id(sim.model(),mjOBJ_JOINT,"piece0_free")];
      auto claw_bit_set=[&]{
        for(int g=sim.model()->body_geomadr[pin];g<sim.model()->body_geomadr[pin]+sim.model()->body_geomnum[pin];++g)
          if(sim.model()->geom_contype[g] && !(sim.model()->geom_conaffinity[g]&8))return false;
        return true;
      };
      require(claw_bit_set(),"a loose Pin collides with the claw");
      Command grab{};grab.intake=1;
      int captured=-1;
      for(int i=0;i<500 && captured<0;++i){sim.step(grab);if(sim.state().mechanisms.held)captured=i;}
      require(captured>=0,"the intake captures the Pin");
      require(claw_bit_set(),"carrying never mutates shared model collision masks");
      // Carry it for four seconds while the claw is driven hard onto its stop,
      // which is the state the divergence appeared in.
      double fastest=0;
      Command carry{};carry.intake=1;carry.claw=-1;carry.lift=1;
      for(int i=0;i<2000;++i){
        sim.step(carry);
        double speed=0;for(int k=0;k<3;++k)speed=std::hypot(speed,sim.data()->qvel[dof+k]);
        fastest=std::max(fastest,speed);
      }
      require(std::isfinite(fastest) && fastest<5,"a carried Pin never gains energy from its own grip");
      require(sim.state().mechanisms.held,"four seconds of carrying does not shake it loose");
      Command drop{};drop.intake=-1;sim.step(drop);
      require(!sim.state().mechanisms.held && claw_bit_set(),"releasing restores the Pin's collision with the claw");
      sim.reset();
      require(claw_bit_set(),"reset restores it even if the run ended mid-carry");
    });
    test("Override Pin inertia integrates its tapered profile and reaches the model", [&] {
      // The drawing profile is 80.3 mm only at the mid flange and tapers to 35.6 mm
      // tips, so a bounding cylinder badly overstates how hard a Pin is to rotate.
      const auto inertia=override_pin_inertia(.06);
      require(std::abs(inertia[0]-.00010068)<1e-8 && std::abs(inertia[1]-inertia[0])<1e-12,
              "transverse inertia integrates the tapered profile");
      require(std::abs(inertia[2]-.00002169)<1e-8,"axial inertia integrates the tapered profile");
      const double cylinder=.06*(3*.04015*.04015+.165*.165)/12;
      require(inertia[0]<.7*cylinder,"the tapered profile is well below its bounding cylinder");
      const std::string field=R"({"schema_version":1,"game":"Override","field_side_m":3.6576,
        "piece_types":{"pin":{"shape":"override_pin","radius_m":0.04015,"height_m":0.165,"mass_kg":0.06}},
        "pieces":[{"type":"pin","position_m":[0.9,0.9,0]}]})";
      const auto profile=write_profile(field,"");
      Simulation sim(load_config(profile));
      const int pin=mj_name2id(sim.model(),mjOBJ_BODY,"piece0");
      require(pin>=0,"pin body exists");
      // The correction is worthless if it never reaches the compiled model.
      for(int axis=0;axis<3;++axis)
        require(std::abs(sim.model()->body_inertia[3*pin+axis]-inertia[axis])<1e-9,
                "the compiled body carries the integrated inertia, not a cylinder estimate");
      require(std::abs(sim.model()->body_mass[pin]-.06)<1e-9,"mass stays independently configured");
      // Tipping resistance must rise with the disturbance and eventually give way.
      // An impulsive spin about the centre loses most of its energy to the resting
      // contact, so these are model responses, not a free-rotation threshold.
      auto max_tilt=[&](double spin){
        Simulation run(load_config(profile));
        const int joint=mj_name2id(run.model(),mjOBJ_JOINT,"piece0_free");
        run.render_data()->qvel[run.model()->jnt_dofadr[joint]+3]=spin;
        double lowest=1;
        for(int i=0;i<1600;++i){run.step({});lowest=std::min(lowest,run.render_data()->xmat[9*pin+8]);}
        return lowest;
      };
      const double gentle=max_tilt(3),firm=max_tilt(8),hard=max_tilt(12);
      require(gentle>.99,"a gentle spin leaves a standing Pin standing");
      require(firm<gentle,"a firmer spin tilts it further");
      require(firm>.9,"a firm spin still recovers");
      require(hard<.5,"a hard spin topples it past horizontal");
      std::cout<<"  Pin max tilt: 3 rad/s "<<std::acos(gentle)*180/pi<<" deg, 8 rad/s "
        <<std::acos(firm)*180/pi<<" deg, 12 rad/s topples\n";
    });
    test("raised Goal has a full pedestal casing instead of open post gaps", [&] {
      const std::string field=R"({"schema_version":1,"game":"Override",
        "structures":[{"name":"middle","shape":"override_goal","position_m":[0.8,0.8,0],"size_m":[0.1425,0.1425,0.2227]}]})";
      Simulation sim(load_config(write_profile(field,"")));mjtNum origin[3]{.8,.6,.07},direction[3]{0,1,0};
      mjtByte groups[6]{0,1,0,0,0,0};int hit=-1;
      const double distance=mj_ray(sim.model(),sim.data(),origin,direction,groups,1,-1,&hit);
      require(hit>=0&&sim.model()->geom_bodyid[hit]==mj_name2id(sim.model(),mjOBJ_BODY,"middle"),"centerline strikes the pedestal wall");
      require(std::abs(distance-(.2-.07125))<1e-6,"pedestal matches the Goal's full 142.5 mm footprint");
    });
    test("four Pin/Cup pairs settle into the middle Goal without welds", [&] {
      std::ostringstream field;
      field<<R"({"schema_version":1,"game":"Override","piece_types":{
        "pin":{"shape":"override_pin","radius_m":0.04015,"height_m":0.165,"mass_kg":0.06,"rolling_friction":0.01},
        "cup":{"shape":"override_cup","radius_m":0.0401,"height_m":0.1645,"mass_kg":0.045,"rolling_friction":0.005}},
        "structures":[{"name":"middle","shape":"override_goal","position_m":[0.8,0.8,0],"size_m":[0.1425,0.1425,0.2227]}],"pieces":[)";
      for(int i=0;i<8;++i){if(i)field<<',';
        const bool cup=i%2;const double half=cup?.08225:.0825;
        const double center=.2227+.008+.0835*i+.003*(i+1);
        field<<"{\"type\":\""<<(cup?"cup":"pin")<<"\",\"position_m\":[0.8,0.8,"<<center-half<<"]}";
      }
      field<<"]}";Simulation sim(load_config(write_profile(field.str(),"")));
      for(int i=0;i<2500;++i)sim.step({});
      double last=.2227,top=0;
      for(int i=0;i<8;++i){const int b=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(i)).c_str());
        const double z=sim.data()->xpos[3*b+2];
        require(i==0?(z>last+.004&&z<last+.025):(z>last+.06&&z<last+.105),"each independent piece seats into the previous object");
        require(sim.data()->xmat[9*b+8]>.95,"a centered stack remains upright under contact alone");
        last=z;top=z+(i%2?.08225:.0825);
      }
      require(top>.85&&top<1.02,"four modeled pairs fit a plausible middle-Goal stack height");
      std::cout<<"  Four-pair modeled stack top="<<top<<"m ("<<top/.0254<<"in); physical seating measurement pending\n";
    });
    test("hard impact collapses a tall Pin and Cup stack", [&] {
      std::ostringstream field;
      field<<R"({"schema_version":1,"game":"Override","piece_types":{
        "pin":{"shape":"override_pin","radius_m":0.04015,"height_m":0.165,"mass_kg":0.06,"rolling_friction":0.01},
        "cup":{"shape":"override_cup","radius_m":0.0401,"height_m":0.1645,"mass_kg":0.045,"rolling_friction":0.005}},
        "structures":[{"name":"middle","shape":"override_goal","position_m":[0.8,0.8,0],"size_m":[0.1425,0.1425,0.2227]}],"pieces":[)";
      for(int i=0;i<8;++i){if(i)field<<',';const bool cup=i%2;
        const double center=.2227+.008+.0835*i+.003*(i+1);
        field<<"{\"type\":\""<<(cup?"cup":"pin")<<"\",\"position_m\":[0.8,0.8,"<<center-(cup?.08225:.0825)<<"]}";
      }
      field<<"]}";Simulation sim(load_config(write_profile(field.str(),"")));
      for(int i=0;i<2500;++i)sim.step({});
      const int struck=mj_name2id(sim.model(),mjOBJ_JOINT,"piece1_free");
      sim.data()->qvel[sim.model()->jnt_dofadr[struck]]=2.0;
      double min_axis[8];std::fill(std::begin(min_axis),std::end(min_axis),1.0);
      for(int tick=0;tick<2000;++tick){sim.step({});
        for(int i=0;i<8;++i){const int body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(i)).c_str());
          min_axis[i]=std::min(min_axis[i],sim.data()->xmat[9*body+8]);}}
      // A hard blow to the lower Cup must release both upper nested pairs and
      // topple their members. The socket-supported base is allowed to remain.
      for(int i=4;i<8;++i)require(min_axis[i]<.5,"upper Pin/Cup pieces topple after a hard base impact");
      for(const char* name:{"nested_3_4","nested_5_6"}){
        const int equality=mj_name2id(sim.model(),mjOBJ_EQUALITY,name);
        require(equality>=0&&sim.data()->eq_active[equality]==0,"fallen nested pairs separate into physical objects");
      }
    });
    test("top-height push topples a free upright Cup", [&] {
      const std::string field=R"({"schema_version":1,"game":"Override","piece_types":{
        "cup":{"shape":"override_cup","radius_m":0.0401,"height_m":0.1645,"mass_kg":0.045}},
        "pieces":[{"type":"cup","position_m":[0.8,0.8,0]}]})";
      const auto profile=write_profile(field,"");
      for(double speed:{.15,.45}){Simulation sim(load_config(profile));
        for(int tick=0;tick<400;++tick)sim.step({});
        const int body=mj_name2id(sim.model(),mjOBJ_BODY,"piece0");
        const int joint=mj_name2id(sim.model(),mjOBJ_JOINT,"piece0_free");
        auto* q=sim.render_data()->qvel+sim.model()->jnt_dofadr[joint];
        q[0]+=speed;q[4]+=speed/.08225;
        mj_forward(sim.model(),sim.render_data());
        double lowest=1;
        for(int tick=0;tick<1500;++tick){sim.step({});lowest=std::min(lowest,sim.data()->xmat[9*body+8]);}
        require(speed<.2?lowest>.95:lowest<.5,"Cup stays put under a nudge and falls under a hard top-height push");
      }
    });
    test("Cup inertia reflects the hollow tapered walls and central web", [&] {
      const auto inertia=override_cup_inertia(.045);
      require(inertia[0]>0&&inertia[2]>0&&std::abs(inertia[0]-inertia[1])<1e-12,"Cup inertia remains symmetric and positive");
      require(inertia[2]>.045*.0401*.0401/2,"hollow walls put more mass away from the long axis than a solid cylinder");
      const std::string field=R"({"schema_version":1,"game":"Override",
        "piece_types":{"cup":{"shape":"override_cup","radius_m":0.0401,"height_m":0.1645,"mass_kg":0.045}},
        "pieces":[{"type":"cup","position_m":[0.8,0.8,0]}]})";
      Simulation sim(load_config(write_profile(field,"")));const int body=mj_name2id(sim.model(),mjOBJ_BODY,"piece0");
      for(int i=0;i<3;++i)require(std::abs(sim.model()->body_inertia[3*body+i]-inertia[i])<1e-9,"the hollow-shell estimate reaches the compiled body");
    });
    test("narrow Pin ends topple beyond their balance angle despite side rolling drag", [&] {
      const std::string field=R"({"schema_version":1,"game":"Override",
        "piece_types":{"pin":{"shape":"override_pin","radius_m":0.04015,"height_m":0.165,"mass_kg":0.06,
          "rolling_friction":0.03,"tip_rolling_friction":0.001}},
        "pieces":[{"type":"pin","position_m":[0.9,0.9,0]}]})";
      // The balance angle is geometry, not a tuned constant: the Pin stands on a
      // 17.8 mm tip with its centre of mass 82.5 mm up. Its collision tip is a
      // twelve-sided hull, and leaning this way it pivots on a flat edge 17.8 cos 15
      // = 17.19 mm out, so it should fall past atan(.01719/.0825) = 11.77 deg
      // (12.18 deg toward a corner). Until Step 8 a resting-posture torque set the
      // threshold at a fixed 12.2 deg instead; contact alone now decides it
      // (docs/PIECE_TRIALS.md), so 11 deg recovers and 12.5 deg falls.
      for(double tilt:{11.,12.5,25.}) {
        Simulation sim(load_config(write_profile(field,"")));auto* d=sim.render_data();const auto* m=sim.model();
        const int pin=mj_name2id(m,mjOBJ_BODY,"piece0"),j=mj_name2id(m,mjOBJ_JOINT,"piece0_free");
        auto* q=d->qpos+m->jnt_qposadr[j];const double a=radians(tilt);
        q[2]=.0825*std::cos(a)+.0178*std::cos(pi/12)*std::sin(a)+.0001;
        q[3]=std::cos(a/2);q[4]=std::sin(a/2);q[5]=q[6]=0;mj_forward(m,d);
        double lowest=1;for(int i=0;i<1500;++i){sim.step({});lowest=std::min(lowest,d->xmat[9*pin+8]);}
        require(tilt==11?lowest>.95:lowest<.5,"a Pin within its balance angle recovers, while one beyond it falls instead of resting tilted");
        if(tilt==11)require(d->xmat[9*pin+8]>.9999,"and stands fully back up rather than sleeping at a lean");
      }
    });
    test("airborne Pin has no artificial self-righting torque", [&] {
      const std::string field=R"({"schema_version":1,"game":"Override",
        "piece_types":{"pin":{"shape":"override_pin","radius_m":0.04015,"height_m":0.165,"mass_kg":0.06}},
        "pieces":[{"type":"pin","position_m":[0.9,0.9,0]}]})";
      Simulation sim(load_config(write_profile(field,"")));
      auto* d=sim.render_data();const auto* m=sim.model();
      const int joint=mj_name2id(m,mjOBJ_JOINT,"piece0_free");
      const int qadr=m->jnt_qposadr[joint],dadr=m->jnt_dofadr[joint];
      auto* q=d->qpos+qadr;
      q[2]=.8;
      q[3]=std::cos(radians(10)/2);q[4]=std::sin(radians(10)/2);q[5]=q[6]=0;
      mju_zero(d->qvel+dadr,6);mj_forward(m,d);
      sim.step({});
      require(mju_norm3(d->qvel+dadr+3)<1e-5,
              "a Pin in free fall rotated without contact or angular momentum");
    });
    test("front intake flexwheels draw a Cup in and the intake off does not", [&] {
      // entry_left/entry_right are a deliberate addition that is not in the source
      // CAD. The robot is pinned in place, so the only force available is the
      // intake: any motion toward the robot is the wheels doing their job, and the
      // intake-off control has to show no motion at all.
      auto c=load_config(std::filesystem::path(argv[1]).parent_path().parent_path()/"1516X/robot.json",true);
      c.visual_meshes.clear();
      int entry=0;for(const auto& roller:c.rollers)if(roller.name.rfind("entry",0)==0)++entry;
      require(entry==2,"the practice profile carries both front intake flexwheels");
      c.field.pieces.clear();c.field.structures.clear();c.field.zones.clear();
      c.field.pieces.push_back({"cup","",false,{0,-0.30,0},0,90});
      c.start_x_m=0;c.start_y_m=0;c.start_heading_deg=0;
      auto run=[&](bool intake){
        Simulation sim(c);
        const int body=mj_name2id(sim.model(),mjOBJ_BODY,"piece0");
        const int joint=mj_name2id(sim.model(),mjOBJ_JOINT,"chassis_free");
        const int qadr=sim.model()->jnt_qposadr[joint],dadr=sim.model()->jnt_dofadr[joint];
        const double hold[3]{sim.render_data()->qpos[qadr],sim.render_data()->qpos[qadr+1],sim.render_data()->qpos[qadr+2]};
        for(int i=0;i<250;++i)sim.step({});
        const double start=sim.data()->xpos[3*body+1];
        for(int i=0;i<3000;++i){
          for(int a=0;a<3;++a){sim.render_data()->qpos[qadr+a]=hold[a];sim.render_data()->qvel[dadr+a]=0;}
          Command drive{};if(intake)drive.intake=1;sim.step(drive);
        }
        return sim.data()->xpos[3*body+1]-start;
      };
      const double drawn=run(true),idle=run(false);
      std::cout<<"  Front flexwheels drew a side-lying Cup "<<drawn<<" m in; intake off moved it "<<idle<<" m\n";
      require(std::abs(idle)<.002,"a Cup in front of a still robot with the intake off does not move");
      require(drawn>.08,"the front flexwheels draw a Cup toward the intake");
      require(drawn<.20,"and they cannot fling it past the intake");
    });
    test("top-height pushes tip a Pin the same way from every side, asleep or awake", [&] {
      // A real push lands on the Pin's upper cone, not at its centre of mass, so
      // the disturbance is applied as a horizontal impulse at the top of the
      // piece. Weak has to leave it standing and strong has to lay it down, and
      // because the Pin is a body of revolution the answer must not depend on
      // which side the push came from. A settled Pin is asleep, so the same push
      // also has to wake it and produce the same outcome.
      const std::string field=R"({"schema_version":1,"game":"Override","field_side_m":3.6576,
        "piece_types":{"pin":{"shape":"override_pin","radius_m":0.04015,"height_m":0.165,"mass_kg":0.06,
          "rolling_friction":0.03,"tip_rolling_friction":0.001}},
        "pieces":[{"type":"pin","position_m":[0.9,0.9,0]}]})";
      const auto profile=write_profile(field,"");
      // Impulse applied at +0.0825 m on the Pin's own axis, so it both pushes and
      // rotates exactly as a contact at the top would.
      auto push=[&](double speed,double heading,bool settle_first){
        Simulation run(load_config(profile));
        const auto* m=run.model();
        const int pin=mj_name2id(m,mjOBJ_BODY,"piece0");
        const int dof=m->jnt_dofadr[mj_name2id(m,mjOBJ_JOINT,"piece0_free")];
        int asleep_before=-1;
        if(settle_first){
          for(int i=0;i<2500;++i)run.step({});
          asleep_before=run.data()->body_awake[pin]==mjS_ASLEEP?1:0;
        }
        const double dx=std::cos(heading),dy=std::sin(heading);
        auto* q=run.render_data()->qvel+dof;
        q[0]+=speed*dx;q[1]+=speed*dy;
        // v = w x r with r = (0,0,0.0825) gives the spin that puts the impulse at
        // the top rather than through the centre.
        q[3]+=-speed*dy/.0825;q[4]+=speed*dx/.0825;
        mj_forward(m,run.render_data());
        double lowest=1;
        for(int i=0;i<2000;++i){run.step({});lowest=std::min(lowest,run.data()->xmat[9*pin+8]);}
        return std::make_pair(lowest,asleep_before);
      };
      double weakest=1,strongest=1,weak_spread=0,strong_spread=0;
      double weak_first=0,strong_first=0;
      for(int side=0;side<4;++side){
        const double heading=side*pi/2;
        const double weak=push(.15,heading,false).first,strong=push(.30,heading,false).first;
        if(side==0){weak_first=weak;strong_first=strong;}
        weak_spread=std::max(weak_spread,std::abs(weak-weak_first));
        strong_spread=std::max(strong_spread,std::abs(strong-strong_first));
        weakest=std::min(weakest,weak);strongest=std::min(strongest,strong);
      }
      std::cout<<"  Top-height push: weak leaves cosine "<<weakest<<" (spread "<<weak_spread
               <<" across four sides), strong leaves "<<strongest<<" (spread "<<strong_spread<<")\n";
      require(weakest>.9,"a weak push at the top leaves the Pin standing");
      require(strongest<.5,"a strong push at the top lays it down");
      require(weak_spread<.05&&strong_spread<.05,"a body of revolution answers the same push from every side");
      const auto slept=push(.30,0,true);
      require(slept.second==1,"a settled Pin is actually asleep before the push");
      std::cout<<"  The same push on a sleeping Pin leaves cosine "<<slept.first<<"\n";
      require(std::abs(slept.first-strong_first)<.1,"waking from sleep does not change the outcome");
      // The threshold is not a tuned number either. A 0.01 m/s sweep puts it
      // between 0.17 and 0.18 m/s at the top of the Pin, and the energy that
      // carries is what it takes to lift the centre of mass over the balance
      // angle: the Pin has to rise 0.0825/cos(12.175 deg) - 0.0825 = 1.9 mm, so
      // m g dh = 1.12 mJ, against 0.5 m v^2 + 0.5 I w^2 = 1.15 mJ delivered at
      // v = 0.175 m/s with w = v/0.0825. Agreement to 3 percent.
      const double threshold=.175,spin=threshold/.0825;
      const double delivered=.5*.06*threshold*threshold+.5*.00010068*spin*spin;
      const double needed=.06*9.81*(.0825/std::cos(std::atan(.0178/.0825))-.0825);
      std::cout<<"  Threshold energy "<<delivered*1e3<<" mJ delivered against "<<needed*1e3
               <<" mJ to clear the balance angle\n";
      require(std::abs(delivered-needed)/needed<.10,"the toppling threshold matches the energy to clear the balance angle");
      require(push(.17,0,false).first>.9&&push(.18,0,false).first<.5,"the threshold sits between 0.17 and 0.18 m/s");
    });
    test("a fallen Pin rides on its mid flange, not on a bounding hull", [&] {
      // The Override Pin is a double cone: 80.3 mm across the mid flange at the
      // centre, 35.6 mm at both ends. Lying down it therefore carries its whole
      // weight on the flange ridge, so its centre rides at the 12-gon flange
      // radius and both ends hang clear of the tiles. A bounding cylinder would
      // instead rest along its full length. It stays horizontal rather than
      // tipping onto one end because the modelled side rolling drag holds the
      // ridge, which is what a real Pin does on compliant foam.
      const std::string field=R"({"schema_version":1,"game":"Override",
        "piece_types":{"pin":{"shape":"override_pin","radius_m":0.04015,"height_m":0.165,"mass_kg":0.06,
          "rolling_friction":0.03,"tip_rolling_friction":0.001}},
        "pieces":[{"type":"pin","position_m":[0.9,0.9,0],"roll_deg":90}]})";
      Simulation sim(load_config(write_profile(field,"")));
      const int pin=mj_name2id(sim.model(),mjOBJ_BODY,"piece0");
      for(int i=0;i<2000;++i)sim.step({});
      // Column 8 of the body frame is the piece axis projected on world up.
      const double off_horizontal=std::asin(std::abs(sim.data()->xmat[9*pin+8]))*180/pi;
      const double height=sim.data()->xpos[3*pin+2],facet=.04015*std::cos(pi/12);
      std::cout<<"  Fallen Pin axis "<<off_horizontal<<" deg off horizontal, centre at "
               <<height<<" m against a "<<facet<<" m flange facet\n";
      require(off_horizontal<1,"side rolling drag holds the flange ridge instead of letting it tip onto an end");
      require(std::abs(height-facet)<.002,"the centre rides at the flange facet radius");
      // Both ends have to be clear of the tiles for the flange to be carrying it.
      const double end_radius=.0178*std::cos(pi/12);
      require(height-end_radius>.015,"the narrow ends hang above the floor");
    });
    test("a Cup stays hollow whichever way up it lies", [&] {
      // Hollowness has to survive rotation, because a Cup knocked over or landed
      // upside down is a normal match state. Each ray is fired down the Cup's own
      // axis: it must pass through the open end, cross the interior and stop on
      // the central web rather than on a filled end cap.
      const std::string field=R"({"schema_version":1,"game":"Override","field_side_m":3.6576,
        "piece_types":{"cup":{"shape":"override_cup","radius_m":0.0401,"height_m":0.1645,"mass_kg":0.045}},
        "pieces":[{"type":"cup","position_m":[0.8,0.8,0]},
                  {"type":"cup","position_m":[-0.8,0.8,0],"roll_deg":180},
                  {"type":"cup","position_m":[0.8,-0.8,0],"roll_deg":90}]})";
      Simulation sim(load_config(write_profile(field,"")));
      for(int i=0;i<1200;++i)sim.step({});
      auto probe=[&](int piece,const std::array<double,3>& from,const std::array<double,3>& towards){
        mjtNum origin[3]{from[0],from[1],from[2]},direction[3]{towards[0],towards[1],towards[2]};
        int hit=-1;
        const double distance=mj_ray(sim.model(),sim.data(),origin,direction,nullptr,1,-1,&hit);
        const int body=hit>=0?sim.model()->geom_bodyid[hit]:-1;
        const int want=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(piece)).c_str());
        std::cout<<"    ray at piece"<<piece<<" travelled "<<distance<<" m and hit "
                 <<(body==want?"the Cup itself":body<0?"nothing":"another body")<<"\n";
        require(body==want,"the axial ray stops inside the Cup it was aimed at");
        return distance;
      };
      // Upright and inverted: 0.3 m above the piece, straight down. The web sits
      // at the Cup centre, one half height above the floor.
      const double upright=probe(0,{.8,.8,.3},{0,0,-1});
      require(upright>.20&&upright<.24,"the upright Cup is open to its middle web");
      const double inverted=probe(1,{-.8,.8,.3},{0,0,-1});
      require(inverted>.20&&inverted<.24,"an inverted Cup is open to its middle web too");
      // On its side the axis is horizontal, so the ray comes in from beside it.
      const double sideways=probe(2,{.8,-.6,.0410},{0,-1,0});
      require(sideways>.15&&sideways<.25,"a Cup on its side is open end to end");
    });
    test("wall-adjacent and edge strikes keep pieces on the field", [&] {
      // The perimeter is the one place where a bad contact shows up as a piece
      // leaving the field entirely, so it gets struck deliberately: a standing
      // Pin, a flat Pin and a tipped Cup, each hit hard straight at the wall.
      const std::string field=R"({"schema_version":1,"game":"Override","field_side_m":3.6576,
        "piece_types":{"pin":{"shape":"override_pin","radius_m":0.04015,"height_m":0.165,"mass_kg":0.06,
                              "rolling_friction":0.03,"tip_rolling_friction":0.001},
                       "cup":{"shape":"override_cup","radius_m":0.0401,"height_m":0.1645,"mass_kg":0.045,
                              "rolling_friction":0.005}},
        "pieces":[{"type":"pin","position_m":[0,-1.70,0]},
                  {"type":"pin","position_m":[0.4,-1.70,0],"roll_deg":90},
                  {"type":"cup","position_m":[0.8,-1.70,0],"roll_deg":90}]})";
      Simulation sim(load_config(write_profile(field,"")));
      const auto* m=sim.model();
      for(int i=0;i<600;++i)sim.step({});
      for(int piece=0;piece<3;++piece){
        const int dof=m->jnt_dofadr[m->body_jntadr[mj_name2id(m,mjOBJ_BODY,("piece"+std::to_string(piece)).c_str())]];
        sim.render_data()->qvel[dof+1]=-3.5;   // straight at the near wall
      }
      double furthest=0,highest=0;
      for(int i=0;i<2500;++i){
        sim.step({});
        for(int piece=0;piece<3;++piece){
          const int body=mj_name2id(m,mjOBJ_BODY,("piece"+std::to_string(piece)).c_str());
          furthest=std::max(furthest,std::max(std::abs(sim.data()->xpos[3*body]),std::abs(sim.data()->xpos[3*body+1])));
          highest=std::max(highest,sim.data()->xpos[3*body+2]);
        }
      }
      std::cout<<"  Wall strike at 3.5 m/s: furthest piece centre "<<furthest
               <<" m from the middle, highest "<<highest<<" m\n";
      // The fixture field is 3.6576 m across, so the wall face is at 1.8288 m and
      // a piece resting against it centres just under that.
      require(furthest<1.8288,"nothing is driven through the perimeter");
      require(highest<.35,"nothing is launched over the wall");
      for(int piece=0;piece<3;++piece){
        const int dof=m->jnt_dofadr[m->body_jntadr[mj_name2id(m,mjOBJ_BODY,("piece"+std::to_string(piece)).c_str())]];
        const double speed=std::hypot(sim.data()->qvel[dof],sim.data()->qvel[dof+1]);
        require(speed<.05,"every struck piece comes to rest against the wall");
      }
    });
    test("Pins and Cups nest, stack and separate on contact alone", [&] {
      // Measured geometry, not tuning: the Pin flange is 80.3 mm across and the
      // Cup rim is 80.2 mm, so a Pin dropped into a Cup sinks until its flange
      // meets the rim and its lower cone reaches the Cup's central web. That puts
      // the Pin centre one Cup half-height above the Cup centre. A second Pin then
      // stacks a full Pin height above the first, and a Cup on a Cup stacks a full
      // Cup height. Nothing here is welded: every number comes from contact.
      const std::string types=R"("piece_types":{
        "pin":{"shape":"override_pin","radius_m":0.04015,"height_m":0.165,"mass_kg":0.06,
               "rolling_friction":0.03,"tip_rolling_friction":0.001},
        "cup":{"shape":"override_cup","radius_m":0.0401,"height_m":0.1645,"mass_kg":0.045,
               "rolling_friction":0.005}})";
      const std::string field=R"({"schema_version":1,"game":"Override","field_side_m":3.6576,)"+types+R"(,
        "pieces":[{"type":"cup","position_m":[0.9,0.9,0]},
                  {"type":"pin","position_m":[0.9,0.9,0.30]},
                  {"type":"pin","position_m":[0.9,0.9,0.55]},
                  {"type":"cup","position_m":[-0.9,0.9,0]},
                  {"type":"cup","position_m":[-0.9,0.9,0.20]},
                  {"type":"cup","position_m":[0.9,-0.9,0],"roll_deg":90}]})";
      Simulation sim(load_config(write_profile(field,"")));
      const auto* m=sim.model();const auto* d=sim.data();
      auto body=[&](int i){return mj_name2id(m,mjOBJ_BODY,("piece"+std::to_string(i)).c_str());};
      for(int i=0;i<3000;++i)sim.step({});
      const double cup_half=.1645/2,pin_height=.165;
      const double seat=d->xpos[3*body(1)+2]-d->xpos[3*body(0)+2];
      const double radial=std::hypot(d->xpos[3*body(1)]-d->xpos[3*body(0)],d->xpos[3*body(1)+1]-d->xpos[3*body(0)+1]);
      const double second=d->xpos[3*body(2)+2]-d->xpos[3*body(1)+2];
      const double cup_stack=d->xpos[3*body(4)+2]-d->xpos[3*body(3)+2];
      const double lying=d->xpos[3*body(5)+2];
      std::cout<<"  Nesting: Pin seats "<<seat<<" m above the Cup centre (Cup half height "<<cup_half
               <<"), radial slip "<<radial<<" m; second Pin "<<second<<" m higher; Cup on Cup "
               <<cup_stack<<" m; Cup on its side rides at "<<lying<<" m\n";
      require(std::abs(seat-cup_half)<.003,"the Pin flange seats on the Cup rim");
      require(radial<.004,"a seated Pin stays on the Cup axis");
      require(std::abs(second-pin_height)<.004,"a second Pin stacks one Pin height above the first");
      require(std::abs(cup_stack-.1645)<.004,"a Cup stacks one Cup height on a Cup");
      require(std::abs(lying-.0401)<.003,"a Cup on its side rides at its rim radius");
      // Every one of those has to be contact, not a constraint: lift the seated
      // Pin straight out and the Cup must stay where it was.
      const int pin=body(1),cup=body(0);
      const double cup_before=d->xpos[3*cup+2];
      const int dof=m->jnt_dofadr[m->body_jntadr[pin]];
      for(int i=0;i<600;++i){sim.render_data()->qvel[dof+2]=.35;sim.step({});}
      const double risen=d->xpos[3*pin+2]-d->xpos[3*cup+2];
      std::cout<<"  Extraction: Pin lifted to "<<risen<<" m above the Cup, Cup moved "
               <<(d->xpos[3*cup+2]-cup_before)<<" m\n";
      require(risen>.15,"the Pin comes out of the Cup");
      require(std::abs(d->xpos[3*cup+2]-cup_before)<.01,"no sticky force carries the Cup along");
    });
    test("rolling friction brings a rolled piece to rest so the field can settle", [&] {
      // Torsional and rolling coefficients only take effect at condim 6. Written
      // against condim 3 they are silently ignored, and a tapered Pin on a rigid
      // plane then rolls forever, holding its whole contact island awake.
      auto spun=[&](double rolling){
        std::ostringstream field;
        field << R"({"schema_version":1,"game":"Override","field_side_m":3.6576,
          "piece_types":{"pin":{"shape":"override_pin","radius_m":0.04015,"height_m":0.165,"mass_kg":0.06,
                                "rolling_friction":)" << rolling << R"(}},
          "pieces":[{"type":"pin","position_m":[0.9,0.9,0],"roll_deg":90}]})";
        Simulation sim(load_config(write_profile(field.str(),"")));
        const int pin=mj_name2id(sim.model(),mjOBJ_BODY,"piece0");
        const int dof=sim.model()->jnt_dofadr[mj_name2id(sim.model(),mjOBJ_JOINT,"piece0_free")];
        for(int i=0;i<300;++i)sim.step({});
        for(int g=0;g<sim.model()->ngeom;++g)
          if(sim.model()->geom_bodyid[g]==pin && sim.model()->geom_contype[g])
            require(sim.model()->geom_condim[g]==6,"piece contacts use condim 6 so rolling friction applies");
        sim.render_data()->qvel[dof+3]=6;
        for(int i=0;i<3000;++i)sim.step({});
        double speed=0;
        for(int k=0;k<3;++k)speed+=std::pow(sim.render_data()->qvel[dof+3+k],2);
        return std::make_pair(std::sqrt(speed),sim.data()->body_awake[pin]==mjS_ASLEEP);
      };
      const auto damped=spun(.03);
      require(damped.first<.01,"the configured side rolling coefficient brings the Pin to rest");
      require(damped.second,"a Pin at rest sleeps instead of holding its island awake");
      const auto free_rolling=spun(0);
      require(free_rolling.first>damped.first,"removing rolling friction leaves the Pin turning");
      require(!free_rolling.second,"a still-rolling Pin does not sleep");
    });
    test("pin intake ignores Cups", [&] {
      auto field=field_json(.25,0);const auto start=field.find("\"type\":\"pin\"");
      field.replace(start,std::string("\"type\":\"pin\"").size(),"\"type\":\"cup\"");
      Simulation sim(load_config(write_profile(field,mechanisms)));
      for(int i=0;i<200;++i){Command cmd{};cmd.intake=1;sim.step(cmd);}
      require(sim.held_piece()==-1,"nearby Cup cannot be captured by pin-only intake");
    });
    if (failures) { std::cerr << failures << " field test(s) failed\n"; return 1; }
    std::cout << "PASS: game piece bodies, tipping, intake capture and release, zone scoring, field validation\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
