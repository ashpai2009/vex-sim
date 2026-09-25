#include "vexsim/simulation.hpp"
#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>
using namespace vexsim;
void require(bool condition, const char* why) { if (!condition) throw std::runtime_error(why); }
int main(int argc,char** argv) {
  try {
    require(argc==2,"expected actual 1516X profile");
    auto c=load_config(argv[1],true);
    c.visual_meshes.clear();c.model_cache=false;
    c.field.pieces.clear();c.field.structures.clear();c.field.toggles.clear();c.field.zones.clear();
    c.start_x_m=c.start_y_m=c.start_heading_deg=0;
    // The stack sits a fixed 58 mm in front of the grip, not at a fixed field
    // coordinate: 0.342 m was measured against a 120 mm claw reach extension, and
    // the claw moves when that is retuned. Anchoring it to the geometry keeps this
    // a test of nesting rather than of whether the claw happens to be long enough.
    const double stack_y=.342+(c.claw.reach_extension_m-.120);
    PieceInstance cup;cup.type="cup";cup.position_m={0,stack_y,0};cup.roll_deg=180;
    PieceInstance pin;pin.type="pin";pin.position_m={0,stack_y,.0835};
    c.field.pieces={cup,pin};
    {
      Simulation sim(c);const auto* m=sim.model();auto* d=sim.render_data();
      const int eq=mj_name2id(m,mjOBJ_EQUALITY,"nested_0_1");
      require(eq>=0&&d->eq_active[eq],"upright Cup+Pin has an active nest bond");
      const int cup_joint=mj_name2id(m,mjOBJ_JOINT,"piece0_free");
      const int pin_joint=mj_name2id(m,mjOBJ_JOINT,"piece1_free");
      require(m->jnt_type[cup_joint]==mjJNT_FREE&&m->jnt_type[pin_joint]==mjJNT_FREE,"each nested piece has its own free joint");
      for(int i=0;i<250;++i)sim.step({});
      std::cout<<"settled: active="<<int(d->eq_active[eq])<<" cup="<<d->xpos[3*mj_name2id(m,mjOBJ_BODY,"piece0")+2]<<" pin="<<d->xpos[3*mj_name2id(m,mjOBJ_BODY,"piece1")+2]<<'\n';
      require(d->eq_active[eq],"upright nest stays bonded after settling");
      // Put a struck stack past its tipping angle. The next physics tick must
      // remove the temporary standing bond without removing either free joint.
      for(const auto& member:{std::pair{cup_joint,235.},std::pair{pin_joint,55.}}){
        auto* pose=d->qpos+m->jnt_qposadr[member.first];
        pose[2]+=.15;
        pose[3]=std::cos(member.second*pi/360);
        pose[4]=std::sin(member.second*pi/360);
        pose[5]=pose[6]=0;
      }
      mj_forward(m,d);
      sim.step({});
      std::cout<<"knock: active="<<int(d->eq_active[eq])<<" tilt="<<d->xmat[9*mj_name2id(m,mjOBJ_BODY,"piece0")+8]<<" awake="<<int(d->body_awake[mj_name2id(m,mjOBJ_BODY,"piece0")])<<'\n';
      require(!d->eq_active[eq],"tipped stack separates into two pieces");
    }
    {
      Simulation sim(c);Command command;command.intake=1;
      int ever_cup=0,ever_pin=0;
      for(int i=0;i<900;++i){sim.step(command);ever_cup|=sim.held_cup()==0;ever_pin|=sim.held_pin()==1;}
      const auto* m=sim.model();const auto* d=sim.data();
      const int grip=mj_name2id(m,mjOBJ_SITE,"claw_grip"),cup_body=mj_name2id(m,mjOBJ_BODY,"piece0"),pin_body=mj_name2id(m,mjOBJ_BODY,"piece1");
      std::cout<<"ever="<<ever_cup<<","<<ever_pin<<" grip="<<d->site_xpos[3*grip+1]<<","<<d->site_xpos[3*grip+2]
               <<" cup="<<d->xpos[3*cup_body+1]<<","<<d->xpos[3*cup_body+2]
               <<" pin="<<d->xpos[3*pin_body+1]<<","<<d->xpos[3*pin_body+2]<<'\n';
      std::cout<<"pickup: cup="<<sim.held_cup()<<" pin="<<sim.held_pin()<<" state="<<sim.state().mechanisms.held<<'\n';
      require(sim.held_cup()==0&&sim.held_pin()==1,"upright stack pickup carries Cup and Pin together");
    }
    {
      // A Loader dispenses three things: a bare Pin, a bare Cup, and a Pin already
      // seated in a Cup as one object. The third has to arrive on the tiles still
      // nested after falling the height of the chute, not as two pieces that
      // happened to start touching.
      auto pair_config=load_config(argv[1],true);
      pair_config.visual_meshes.clear();pair_config.model_cache=false;
      Simulation sim(pair_config);
      require(sim.match_pair_stock(0)>0,"the red Loaders hold nested Cup+Pin stock");
      const int pairs=sim.match_pair_stock(0);
      const int pins=sim.match_stock(0,false),cups=sim.match_stock(0,true);
      for(int i=0;i<250;++i)sim.step({});
      sim.toggle_loader(0);
      for(int i=0;i<400;++i)sim.step({});
      require(sim.introduce_match_pair(0),"a nested pair is dispensed");
      require(sim.match_pair_stock(0)==pairs-1,"a nested load consumes one reserved pair");
      require(sim.match_stock(0,false)==pins-1&&sim.match_stock(0,true)==cups-1,
        "a nested load consumes one Pin and one Cup of stock");
      // A second request while the first is still in the chute must be refused, the
      // same rule a single Pin or Cup obeys.
      require(!sim.introduce_match_pair(0),"an occupied chute refuses a second nested load");
      int cup_body=-1,pin_body=-1;
      for(size_t i=0;i<pair_config.field.pieces.size();++i){
        if(!pair_config.field.pieces[i].match_load)continue;
        const int b=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(i)).c_str());
        if(b<0||sim.data()->xpos[3*b+2]<0)continue;
        if(pair_config.field.pieces[i].type=="cup"&&cup_body<0)cup_body=b;
        if(pair_config.field.pieces[i].type=="pin"&&pin_body<0)pin_body=b;
      }
      require(cup_body>=0&&pin_body>=0,"both members of the pair are on the field");
      for(int i=0;i<1500;++i)sim.step({});
      const auto* c=sim.data()->xpos+3*cup_body;const auto* p=sim.data()->xpos+3*pin_body;
      const double lateral=std::hypot(p[0]-c[0],p[1]-c[1]),seat=p[2]-c[2];
      std::cout<<"nested load: lateral="<<lateral*1e3<<" mm seat="<<seat*1e3
               <<" mm cup_z="<<c[2]<<" upright="<<sim.data()->xmat[9*pin_body+8]<<'\n';
      require(lateral<.02,"the Pin is still inside the Cup after the drop");
      require(std::abs(seat-nested_pin_seat_m)<.01,"the Pin kept its seat depth");
      require(std::abs(sim.data()->xmat[9*cup_body+8])>.9&&std::abs(sim.data()->xmat[9*pin_body+8])>.9,
        "the pair landed upright");
      require(sim.data()->warning[mjWARN_BADQACC].number==0,
        "activating the nested load's weld does not diverge the solver");
    }
    std::cout<<"PASS upright nested pair can be carried and separates when knocked\n";
    std::cout<<"PASS Loaders dispense a nested Cup+Pin as one object\n";
  }catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}
}
