#include "vexsim/simulation.hpp"
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>
#include <algorithm>
int main(int argc, char** argv) {
  try {
    if (argc < 2 || argc > 5) throw std::runtime_error("Usage: vex-sim-headless PROFILE [forward|strafe|turn|coast|brake|idle|lift|claw|intake|pickup|mechanics-cycle|route|score-route] [seconds] [output.csv]");
    const std::string mode = argc > 2 ? argv[2] : "forward";
    // Scoring is headless; omit private render-only CAD meshes so this
    // physical regression also runs on clean checkouts of the tracked repo.
    auto config = vexsim::load_config(argv[1], mode=="score-route");
    if(config.cad_preview)throw std::runtime_error("CAD preview has no verified physics mapping; headless driving is disabled");
    const double seconds = argc > 3 ? std::stod(argv[3]) : 2;
    if (!std::isfinite(seconds) || seconds <= 0 || seconds > 3600) throw std::runtime_error("seconds must be in (0, 3600]");
    vexsim::Command command{};
    const bool cycle=mode=="mechanics-cycle";
    const bool pickup = mode == "pickup"||cycle;
    // The fixed full-field benchmark route: it is the only scenario that touches
    // every mechanism and both field elements a driver actually uses, so timings
    // taken on different revisions are comparable.
    const bool route = mode == "route";
    const bool score_route = mode == "score-route";
    if (mode == "forward" || mode == "coast" || mode == "brake") command.forward = .65;
    else if (mode == "strafe") command.strafe = .65;
    else if (mode == "turn") command.turn = .5;
    else if (mode == "lift") command.lift = 1;
    else if (mode == "claw") command.claw = 1;
    else if (mode == "intake") command.intake = 1;
    else if (mode != "idle" && !pickup && !route && !score_route) throw std::runtime_error("Unknown test mode: " + mode);
    if ((mode == "lift" || mode == "claw" || pickup || route || score_route) && !config.lift.enabled)
      throw std::runtime_error("this profile has no mechanisms; add a mechanisms block first");
    if(config.has_field){
      const auto unconfirmed=config.field.unconfirmed();
      if(!unconfirmed.empty()){
        std::cout << "WARNING: " << unconfirmed.size() << " unconfirmed field element(s); scoring is not official\n";
      }
    }
    if(!config.provisional.empty()){
      std::cout << "provisional parameters:";
      for(const auto& name:config.provisional) std::cout << ' ' << name;
      std::cout << "\n";
    }
    if (route && !config.has_field) throw std::runtime_error("the route needs a field profile; it exercises the Loaders and Toggles");
    if(cycle){
      // Deliberately staged test scene: one existing loose Pin is set end-first
      // at the floor intake. All field structures, stock and other pieces stay.
      auto it=std::find_if(config.field.pieces.begin(),config.field.pieces.end(),[](const auto& p){return p.type=="pin"&&!p.match_load&&p.roll_deg==90;});
      if(it==config.field.pieces.end())throw std::runtime_error("mechanics-cycle needs an existing loose Pin");
      const double a=vexsim::radians(config.start_heading_deg),direction=config.claw.floor_intake_direction;
      it->position_m={config.start_x_m-.29*direction*std::sin(a),config.start_y_m+.29*direction*std::cos(a),0};
      it->roll_deg=90;it->heading_deg=config.start_heading_deg;
    }
    if(score_route){
      if(!config.has_field)throw std::runtime_error("score-route needs an Override field profile");
      config.field=vexsim::override_skills_field(std::move(config.field));
    }
    const auto score_goal=std::find_if(config.field.structures.begin(),config.field.structures.end(),
      [](const auto& structure){return structure.name=="goal_6"&&structure.shape=="override_goal";});
    if(score_route&&score_goal==config.field.structures.end())
      throw std::runtime_error("score-route needs Skills Goal goal_6");
    const std::array<double,3> score_goal_position=score_route?score_goal->position_m:std::array<double,3>{};
    vexsim::Simulation sim(config);
    std::ofstream csv;
    if (argc > 4) { csv.open(argv[4]); if (!csv) throw std::runtime_error("Could not open CSV output"); vexsim::csv_header(csv); vexsim::csv_row(csv, sim.state()); }
    double grabbed_at = -1,carried_height=0,parallel_at=-1;bool presented_upright=false;int carried_pin=-1,pickup_phase=0;
    // Both scripted routes now steer at a Pin instead of driving blind along +Y.
    // The starting layout puts a Cup with a Pin nested in it straight ahead, and a
    // Cup is twice the width of the 86 mm intake throat, so driving straight just
    // shoves it: the robot has to point its intake at a loose Pin, as a driver would.
    const bool seeking = pickup || route || score_route;
    auto nearest_loose_pin = [&](const vexsim::State& now) {
      int best = -1; double closest = 1e9;
      for (size_t i = 0; i < config.field.pieces.size(); ++i) {
        const auto& piece = config.field.pieces[i];
        if (piece.type != "pin" || piece.match_load) continue;
        const int body = mj_name2id(sim.model(), mjOBJ_BODY, ("piece"+std::to_string(i)).c_str());
        if (body < 0) continue;
        const auto* at = sim.data()->xpos + 3*body;
        // A Pin already sitting in a Goal socket rides well above the tiles, and
        // driving at one only jams the robot against the Goal.
        if (at[2] > .10) continue;
        // The floor intake receives a lying Pin end-first. Standing Pins need
        // to be knocked over first; this acceptance route chooses a loose one.
        if(std::abs(sim.data()->xmat[9*body+8])>.35)continue;
        bool nested = false;
        for (size_t j = 0; j < config.field.pieces.size() && !nested; ++j) {
          if (config.field.pieces[j].type != "cup") continue;
          const int cup = mj_name2id(sim.model(), mjOBJ_BODY, ("piece"+std::to_string(j)).c_str());
          if (cup < 0) continue;
          const auto* seat = sim.data()->xpos + 3*cup;
          nested = std::hypot(at[0]-seat[0], at[1]-seat[1]) < .08;
        }
        if (nested) continue;
        // Reject an approach occupied by an anchored Goal. The closest Pin can
        // have its intake approach inside a Goal; choose another loose Pin.
        const auto* rotation=sim.data()->xmat+9*body;
        double ax=rotation[2],ay=rotation[5];
        if(ax*(at[0]-now.x_m)+ay*(at[1]-now.y_m)<0){ax=-ax;ay=-ay;}
        const double approach_x=at[0]-.27*ax,approach_y=at[1]-.27*ay;
        bool blocked=false;
        for(const auto& structure:config.field.structures)if(structure.shape=="override_goal"&&
          std::hypot(approach_x-structure.position_m[0],approach_y-structure.position_m[1])<.36)blocked=true;
        if(blocked)continue;
        const double range = std::hypot(at[0]-now.x_m, at[1]-now.y_m);
        if (range < closest) { closest = range; best = static_cast<int>(i); }
      }
      return best;
    };
    // Point the intake at a target and close on it. Heading 0 faces +Y, so the
    // robot's forward axis is (-sin yaw, cos yaw) and its right axis (cos yaw, sin yaw).
    auto drive_at = [&](const vexsim::State& now, int piece) {
      vexsim::Command out{};
      if(piece<0)return out;
      const int body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(piece)).c_str());
      const auto* at=sim.data()->xpos+3*body;const auto* rotation=sim.data()->xmat+9*body;
      double ax=rotation[2],ay=rotation[5];const double norm=std::hypot(ax,ay);
      if(norm<.8)return out;ax/=norm;ay/=norm;
      if(ax*(at[0]-now.x_m)+ay*(at[1]-now.y_m)<0){ax=-ax;ay=-ay;}
      const double desired=std::atan2(-config.claw.floor_intake_direction*ax,config.claw.floor_intake_direction*ay);
      const double error=std::remainder(desired-now.heading_rad,2*vexsim::pi);
      const double approach_x=at[0]-.27*ax,approach_y=at[1]-.27*ay;
      const double side_error=ay*(now.x_m-at[0])-ax*(now.y_m-at[1]);
      const bool lined_up=std::abs(error)<vexsim::radians(2)&&std::abs(side_error)<.002;
      const double dx=(lined_up?at[0]-.12*ax:approach_x)-now.x_m;
      const double dy=(lined_up?at[1]-.12*ay:approach_y)-now.y_m;
      out.turn=std::clamp(2.5*error,-.5,.5);
      out.strafe=std::clamp(2*(std::cos(now.heading_rad)*dx+std::sin(now.heading_rad)*dy),-.4,.4);
      out.forward=std::clamp(2*(-std::sin(now.heading_rad)*dx+std::cos(now.heading_rad)*dy),-.3,.3);
      // Turn before translating, then align laterally before entering the
      // 86 mm throat: an 80.3 mm flange leaves only 3 mm per side.
      if(std::abs(error)>vexsim::radians(2))out.forward=out.strafe=0;
      else if(std::abs(side_error)>.002&&config.claw.floor_intake_direction*out.forward>0)out.forward=0;
      out.intake=1;out.wrist_pose=vexsim::WristPose::Perpendicular;
      return out;
    };
    int target = -1;double score_heading=0,score_ejected=-1,score_goal_support=0;
    // The Toggle leg backs the rear rollers into the nearest Toggle. Driving a
    // fixed heading only measured whatever the robot happened to be pointing at,
    // and every Toggle read the same spurious angle before the wall standoff was
    // corrected, so the leg now steers at a named element.
    auto back_into_toggle = [&](const vexsim::State& now) {
      vexsim::Command out{};
      out.intake = 1;
      int best = -1; double closest = 1e9;
      for (size_t t = 0; t < config.field.toggles.size(); ++t) {
        const auto& at = config.field.toggles[t].position_m;
        const double range = std::hypot(at[0]-now.x_m, at[1]-now.y_m);
        if (range < closest) { closest = range; best = static_cast<int>(t); }
      }
      if (best < 0) { out.forward = -.4; return out; }
      const auto& at = config.field.toggles[best].position_m;
      const double dx = at[0]-now.x_m, dy = at[1]-now.y_m, range = std::hypot(dx, dy);
      if (range < 1e-6) return out;
      const double ahead = (-std::sin(now.heading_rad)*dx + std::cos(now.heading_rad)*dy)/range;
      const double beside = ( std::cos(now.heading_rad)*dx + std::sin(now.heading_rad)*dy)/range;
      // Reversing flips the sign of the yaw-induced lateral change, so the
      // steering gain is positive here where drive_at's is negative.
      out.turn = std::clamp(2.5*beside, -.5, .5);
      out.forward = ahead < -.9 ? -.5 : ahead < -.5 ? -.25 : 0;
      return out;
    };
    // Route bookkeeping. Every number printed at the end comes from one of these.
    int loaded_pins = 0, stock_before = 0; double loader_raised_at = -1, ejected_at = -1, peak_lift_m = 0;
    std::vector<int> toggle_joint; std::vector<double> toggle_peak_deg;
    if (route) {
      stock_before = sim.match_stock(0, false);
      for (const auto& t : config.field.toggles) {
        toggle_joint.push_back(mj_name2id(sim.model(), mjOBJ_JOINT, (t.name + "_hinge").c_str()));
        toggle_peak_deg.push_back(0);
      }
    }
    const auto start = std::chrono::steady_clock::now();
    const auto steps = static_cast<std::uint64_t>(std::llround(seconds/config.timestep_s));
    for (std::uint64_t i = 0; i < steps; ++i) {
      auto drive = command;
      const double now = static_cast<double>(i)*config.timestep_s;
      if (now < .25) drive = {};
      // A closed-loop approach-intake-lift-present cycle: it drives until the
      // claw actually has a piece, then works from that, rather than on a timer.
      if (pickup) {
        const auto now_state = sim.state();
        drive = {};
        if (now < .25) {
          // Settle.
        } else if (!now_state.mechanisms.held && grabbed_at < 0) {
          if (target < 0) target = nearest_loose_pin(now_state);
          if(cycle){drive.intake=1;drive.wrist_pose=vexsim::WristPose::Perpendicular;}
          else drive = drive_at(now_state, target);
        } else {
          if (grabbed_at < 0) grabbed_at = now;
          // Clear the bottom hardware, rotate before the fixed tower brace,
          // then raise the upright payload. Solid CAD braces remain active.
          drive.intake = 1;
          if(pickup_phase==0){
            drive.lift=1;
            if(now_state.mechanisms.lift_height_m>=.095)pickup_phase=1;
          }else{
            drive.wrist_pose=vexsim::WristPose::Parallel;
            if(pickup_phase==1 && std::abs(now_state.mechanisms.claw_angle_deg)<2){pickup_phase=2;parallel_at=now;}
            if(pickup_phase==2){
              if(now-parallel_at<2.2)drive.lift=1;
              else pickup_phase=3;
            }
            if(pickup_phase==3)drive.intake=-1;
          }
        }
      }
      if (score_route) {
        const auto now_state = sim.state();drive = {};
        if(now >= .25 && grabbed_at < 0 && !now_state.mechanisms.held){
          if(target < 0)target=nearest_loose_pin(now_state);
          drive=drive_at(now_state,target);
        }else if(now >= .25 && (now_state.mechanisms.held || grabbed_at >= 0)){
          if(grabbed_at < 0){grabbed_at=now;score_heading=now_state.heading_rad;}
          drive.intake=1;
          if(now_state.mechanisms.lift_height_m<.10){drive.lift=1;drive.wrist_pose=vexsim::WristPose::Perpendicular;}
          else {
            drive.wrist_pose=vexsim::WristPose::Parallel;
            if(std::abs(now_state.mechanisms.claw_angle_deg)<3){
              if(now_state.mechanisms.lift_height_m<.29)drive.lift=1;
              else if(score_ejected<0){
                const int body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(target)).c_str());
                const auto* pin=sim.data()->xpos+3*body;
                const auto& goal=score_goal_position;
                const double dx=goal[0]-pin[0],dy=goal[1]-pin[1];
                const double heading_error=std::remainder(score_heading-now_state.heading_rad,2*vexsim::pi);
                drive.turn=std::clamp(2*heading_error,-.25,.25);
                drive.strafe=std::clamp(1.5*(std::cos(now_state.heading_rad)*dx+std::sin(now_state.heading_rad)*dy),-.4,.4);
                drive.forward=std::clamp(1.5*(-std::sin(now_state.heading_rad)*dx+std::cos(now_state.heading_rad)*dy),-.4,.4);
                if(std::hypot(dx,dy)<.02 && now_state.field.goal_aligned &&
                  std::hypot(now_state.vx_m_s,now_state.vy_m_s)<.05){
                  drive.forward=drive.strafe=0;drive.intake=-1;score_ejected=now;}
              }
            }
          }
          if(score_ejected>=0)drive.intake=now-score_ejected<.5?-1:0;
        }
      }
      if (route) {
        const auto now_state = sim.state();
        drive = {};
        // A Loader cycle runs on its own clock beside the driving, because that
        // is how a match load happens: the driver never stops to watch it.
        if (now >= .25 && loader_raised_at < 0) { sim.toggle_loader(0); loader_raised_at = now; }
        else if (loader_raised_at > 0 && now - loader_raised_at > .75 && loaded_pins == 0) {
          if (sim.introduce_match_load(0, false)) ++loaded_pins;
        } else if (loaded_pins > 0 && now - loader_raised_at > 1.25 && loader_raised_at > 0) {
          sim.toggle_loader(0); loader_raised_at = -1;
        }
        if (now < .25) {
          // Settle.
        } else if (!now_state.mechanisms.held && grabbed_at < 0 && now < 18) {
          if (target < 0) target = nearest_loose_pin(now_state);
          drive = drive_at(now_state, target);
        } else if (now_state.mechanisms.held || grabbed_at > 0) {
          if (grabbed_at < 0) grabbed_at = now;
          const double since = now - grabbed_at;
          if (since < 2.2) { drive.intake = 1; drive.lift = 1; }
          else if (since < 3.4) { drive.intake = 1; drive.wrist_pose=vexsim::WristPose::Parallel; }
          else if (since < 4.2) { drive.intake = -1; if (ejected_at < 0) ejected_at = now; }
          // Intake off from here, so the ejected Pin stays ejected and the
          // Toggle leg measures the rear rollers rather than a second pickup.
          else { drive = back_into_toggle(now_state); drive.wrist_pose=vexsim::WristPose::Perpendicular; }
        } else {
          // The claw never closed within its window; still drive the Toggle leg
          // so one failure does not silently drop the rest of the route.
          drive = back_into_toggle(now_state);
        }
        peak_lift_m = std::max(peak_lift_m, now_state.mechanisms.lift_height_m);
        for (size_t t = 0; t < toggle_joint.size(); ++t) if (toggle_joint[t] >= 0)
          toggle_peak_deg[t] = std::max(toggle_peak_deg[t],
            std::abs(sim.data()->qpos[sim.model()->jnt_qposadr[toggle_joint[t]]]) * 180 / 3.14159265358979323846);
      }
      if ((mode == "coast" || mode == "brake") && static_cast<double>(i)*config.timestep_s >= 1) {
        drive = {}; sim.set_brake(mode == "brake");
      }
      sim.step(drive);
      if(score_route&&score_ejected>=0&&target>=0){
        const int pin_body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(target)).c_str());
        const int goal_body=mj_name2id(sim.model(),mjOBJ_BODY,"goal_6");
        for(int k=0;k<sim.data()->ncon;++k){const auto& contact=sim.data()->contact[k];
          const int first=sim.model()->geom_bodyid[contact.geom[0]],second=sim.model()->geom_bodyid[contact.geom[1]];
          if((first==pin_body&&second==goal_body)||(first==goal_body&&second==pin_body)){
            mjtNum force[6]{};mj_contactForce(sim.model(),sim.data(),k,force);
            score_goal_support=std::max(score_goal_support,double(force[0]));
          }
        }
      }
      if(cycle&&sim.held_pin()>=0){
        carried_pin=sim.held_pin();
        const int body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(sim.held_pin())).c_str());
        carried_height=std::max(carried_height,sim.data()->xpos[3*body+2]);
        if(std::abs(sim.state().mechanisms.claw_angle_deg)<2&&std::abs(sim.data()->xmat[9*body+8])>.9)presented_upright=true;

      }
      if (csv && sim.ticks()%static_cast<std::uint64_t>(config.control_ticks()) == 0) vexsim::csv_row(csv, sim.state());
    }
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    const auto& profile = sim.step_profile();
    if (profile.steps) {
      const double per = 1000.0/static_cast<double>(profile.steps);
      std::cout << "per-step ms: traction=" << profile.traction_s*per << " grip=" << profile.grip_s*per
        << " score=" << profile.score_s*per << " mechanisms=" << profile.mechanism_s*per
        << " mj_step1=" << profile.collision_s*per << " mj_step2=" << profile.mujoco_s*per << " steps=" << profile.steps << '\n';
      // MuJoCo's own phase timers need an mjcb_time callback whose overhead
      // distorts what it measures: installing one cost 65% of realtime factor on
      // this host and produced inconsistent totals, so it is deliberately absent.
      std::cout << "  contacts=" << sim.data()->ncon << " awake trees=" << sim.data()->ntree_awake
        << " of " << sim.model()->ntree << '\n';
    }
    const auto s = sim.state();
    if(cycle){
      if(grabbed_at<0||carried_height<.4||!presented_upright||sim.held_pin()>=0)
        throw std::runtime_error("mechanics-cycle: capture="+std::to_string(grabbed_at)+" height="+std::to_string(carried_height)+" upright="+std::to_string(presented_upright)+" final-held="+std::to_string(sim.held_pin()));
      const int body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(carried_pin)).c_str());
      const int site=mj_name2id(sim.model(),mjOBJ_SITE,"claw_grip");
      const double separation=mju_dist3(sim.data()->xpos+3*body,sim.data()->site_xpos+3*site);
      if(separation<.2)throw std::runtime_error("mechanics-cycle: released Pin remains trapped at the claw");
      std::cout<<"PASS mechanics-cycle: capture, carry to "<<carried_height<<"m, wrist presentation and physical release; separation "<<separation<<"m\n";
    }
    if(seeking){
      std::cout<<"pickup: target="<<target<<" capture="<<grabbed_at<<"s";
      if(target>=0){
        const int body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(target)).c_str());
        const auto* p=sim.data()->xpos+3*body;const auto* r=sim.data()->xmat+9*body;
        std::cout<<" final Pin="<<p[0]<<','<<p[1]<<','<<p[2]<<" axis="<<r[2]<<','<<r[5]<<','<<r[8];
      }
      std::cout<<'\n';
      if(mode=="pickup"&&grabbed_at<0)throw std::runtime_error("pickup route did not capture an untouched-field Pin");
    }
    if(score_route){
      if(target<0||grabbed_at<0||score_ejected<0||sim.held_pin()>=0)
        throw std::runtime_error("score-route did not capture and physically release a Skills Pin");
      const int body=mj_name2id(sim.model(),mjOBJ_BODY,("piece"+std::to_string(target)).c_str());
      const auto* pin=sim.data()->xpos+3*body;
      const double offset=std::hypot(pin[0]-score_goal_position[0],pin[1]-score_goal_position[1]);
      const double seat_height=pin[2]-score_goal_position[2]-score_goal->size_m[2];
      const int free_dof=sim.model()->jnt_dofadr[sim.model()->body_jntadr[body]];
      if(offset>.025||seat_height<.003||seat_height>.04||
         std::abs(sim.data()->xmat[9*body+8])<.95||
         std::abs(sim.data()->qvel[free_dof+2])>.05||score_goal_support<.02||
         sim.data()->warning[mjWARN_BADQACC].number>0)
        throw std::runtime_error("score-route settlement: offset="+std::to_string(offset)+" height="+std::to_string(pin[2])+" upright="+std::to_string(sim.data()->xmat[9*body+8])+" support="+std::to_string(score_goal_support));
      std::cout<<"PASS score-route: untouched Skills Pin captured at "<<grabbed_at
        <<"s, ejected at "<<score_ejected<<"s, settled on goal_6 at "
        <<pin[0]<<','<<pin[1]<<','<<pin[2]<<"m, offset="<<offset<<"m peak Goal contact="<<score_goal_support<<"N\n";
    }
    if (route) {
      std::cout << "route: match_loads=" << loaded_pins << " loader0_stock " << stock_before << "->"
        << sim.match_stock(0, false) << " capture=" << grabbed_at << "s eject=" << ejected_at
        << "s peak_lift=" << peak_lift_m << "m\n  toggles:";
      for (size_t t = 0; t < toggle_peak_deg.size(); ++t)
        std::cout << ' ' << config.field.toggles[t].name << '=' << toggle_peak_deg[t] << "deg";
      std::cout << '\n';
    }
    if(sim.model()->opt.enableflags & mjENBL_SLEEP)
      std::cout << "awake_trees=" << sim.data()->ntree_awake << " of " << sim.model()->ntree << "\n";
    if (config.lift.enabled)
      std::cout << "lift=" << s.mechanisms.lift_height_m << "m claw=" << s.mechanisms.claw_angle_deg
        << "deg held=" << s.mechanisms.held << '\n';
    if (config.has_field)
      std::cout << "score red=" << s.field.points_red << " blue=" << s.field.points_blue
        << " pieces_scored=" << s.field.scored << " of " << s.field.pieces << '\n';
    std::cout << "time=" << s.time_s << "s x=" << s.x_m << "m y=" << s.y_m << "m yaw=" << s.heading_rad
      << "rad speed=" << std::hypot(s.vx_m_s,s.vy_m_s) << "m/s wall=" << wall << "s realtime_factor=" << s.time_s/wall << '\n';
    if (csv && !csv.good()) throw std::runtime_error("CSV write failed");
  } catch (const std::exception& e) { std::cerr << "ERROR: " << e.what() << '\n'; return 1; }
}
