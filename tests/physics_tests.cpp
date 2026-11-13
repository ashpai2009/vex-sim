#include "vexsim/simulation.hpp"
#include "vexsim/driver.hpp"
#include <algorithm>
#include <cmath>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
using namespace vexsim;
void require(bool condition, const std::string& why) { if (!condition) throw std::runtime_error(why); }
void run(Simulation& sim, Command c, double seconds) {
  const int ticks = static_cast<int>(std::llround(seconds/sim.config().timestep_s));
  for (int i = 0; i < ticks; ++i) sim.step(c);
}
int main(int argc, char** argv) {
  if (argc != 2) return 1;
  try {
    const auto base = load_config(argv[1]);
    int failures = 0;
    auto test = [&](const char* name, std::function<void()> body) {
      try { body(); std::cout << "PASS " << name << '\n'; }
      catch (const std::exception& e) { ++failures; std::cerr << "FAIL " << name << ": " << e.what() << '\n'; }
    };
    test("motor speed, reduction, and coast/brake", [&] {
      require(motor_torque(base,12,0,true) > 1, "finite starting torque");
      const double free = base.free_speed_rpm*2*pi/60;
      require(std::abs(motor_torque(base,12,free,true)) < .03, "free speed back EMF");
      require(std::abs(motor_torque(base,0,10,false)) < std::abs(motor_torque(base,0,10,true)), "coast disconnects braking");
      auto geared = base; geared.external_ratio = 2;
      require(motor_torque(geared,12,0,true) > 1.9*motor_torque(base,12,0,true), "external ratio multiplies torque");
    });
    test("drive_response defaults leave the motor law unchanged and each term acts alone", [&] {
      // The law before calibration existed, written out independently.
      const auto plain = [&](const Config& c, double v, double w, bool brake) {
        if (!brake && v == 0) return -c.bearing_drag_nm_per_rad_s * w;
        const double ms = w * c.external_ratio, free = c.free_speed_rpm * 2 * pi / 60;
        const double t = std::clamp(c.stall_torque_nm * (v / c.nominal_voltage_v - ms / free), -c.max_torque_nm, c.max_torque_nm);
        return t * 1 * c.external_ratio * c.efficiency - c.bearing_drag_nm_per_rad_s * w;
      };
      for (double v : {-12., -3., 0., 6., 12.}) for (double w : {-20., -1., 0., 4., 30.}) for (bool b : {false, true})
        require(motor_torque(base, v, w, b) == plain(base, v, w, b), "default drive_response must be bit-identical");
      auto k = base; k.drive_response.present = true; k.drive_response.source = "test";
      auto with = [&](auto edit) { auto c = k; edit(c.drive_response); return c; };
      const double free = base.free_speed_rpm * 2 * pi / 60 / base.external_ratio;  // wheel rad/s
      const auto half = with([](DriveResponse& d) { d.torque_scale = .5; });
      require(std::abs(motor_torque(half, 12, 0, true) - .5 * motor_torque(base, 12, 0, true)) < 1e-12, "torque_scale scales stall torque");
      const auto slow = with([](DriveResponse& d) { d.free_speed_scale = .8; });
      require(std::abs(motor_torque(slow, 12, .8 * free, true) + base.bearing_drag_nm_per_rad_s * .8 * free) < 1e-9,
              "free_speed_scale moves the zero-torque speed");
      const auto strong = with([](DriveResponse& d) { d.brake_scale = 2; });
      const double brake1 = motor_torque(base, 0, 10, true) + base.bearing_drag_nm_per_rad_s * 10;
      const double brake2 = motor_torque(strong, 0, 10, true) + base.bearing_drag_nm_per_rad_s * 10;
      require(std::abs(brake2 - 2 * brake1) < 1e-9 && brake1 < 0, "brake_scale scales short-circuit braking");
      require(motor_torque(strong, 0, 10, false) == motor_torque(base, 0, 10, false), "brake_scale leaves coast alone");
      require(motor_torque(strong, 6, 10, true) == motor_torque(base, 6, 10, true), "brake_scale leaves a driven motor alone");
      const auto rubbing = with([](DriveResponse& d) { d.friction_torque_nm = .05; d.viscous_drag_nm_per_rad_s = .001; });
      const double ms = 10 * base.external_ratio;
      const double loss = (.05 * std::tanh(ms / drive_friction_smoothing_rad_s) + .001 * ms) * base.external_ratio;
      require(std::abs(motor_torque(rubbing, 0, 10, false) - (motor_torque(base, 0, 10, false) - loss)) < 1e-12,
              "coast feels only the drivetrain losses");
      require(std::abs(motor_torque(rubbing, 12, 10, true) - (motor_torque(base, 12, 10, true) - loss)) < 1e-12,
              "a driven motor loses the same friction");
      require(motor_torque(rubbing, 0, 0, false) == 0, "no loss at rest");
      require(std::abs(motor_torque(base, 12, 0, true, 1, 1.1) - 1.1 * motor_torque(base, 12, 0, true)) < 1e-12,
              "side gain scales stall torque");
    });
    test("drive_response bounds are validated", [&] {
      auto good = base; good.drive_response.present = true; good.drive_response.source = "test";
      good.validate();
      const auto refused = [&](const char* why, auto edit) {
        auto c = good; edit(c.drive_response);
        try { c.validate(); } catch (const std::exception&) { return; }
        throw std::runtime_error(std::string("accepted ") + why);
      };
      refused("torque_scale 0.2", [](DriveResponse& d) { d.torque_scale = .2; });
      refused("torque_scale NaN", [](DriveResponse& d) { d.torque_scale = std::nan(""); });
      refused("free_speed_scale 1.3", [](DriveResponse& d) { d.free_speed_scale = 1.3; });
      refused("negative friction", [](DriveResponse& d) { d.friction_torque_nm = -.01; });
      refused("friction 1 N m (a units slip)", [](DriveResponse& d) { d.friction_torque_nm = 1; });
      refused("viscous 0.1", [](DriveResponse& d) { d.viscous_drag_nm_per_rad_s = .1; });
      refused("brake_scale 4", [](DriveResponse& d) { d.brake_scale = 4; });
      refused("delay 15 ms (in milliseconds?)", [](DriveResponse& d) { d.command_delay_s = 15; });
      refused("delay off the 2 ms grid", [](DriveResponse& d) { d.command_delay_s = .003; });
      refused("side balance on an X-drive", [](DriveResponse& d) { d.side_balance = .05; });
      refused("yaw inertia 0.1", [](DriveResponse& d) { d.yaw_inertia_scale = .1; });
      refused("empty source", [](DriveResponse& d) { d.source.clear(); });
    });
    test("drive_response coast, brake, delay and yaw inertia in the full simulation", [&] {
      auto room = base; room.field_side_m = 12;
      // Drive 1 s at full command, then stop in the given mode; distance after the stop.
      const auto stopping = [&](Config c, Command::Stop mode, double* settle_speed = nullptr) {
        Simulation sim(c); run(sim, {}, .3);
        const size_t n = c.wheels.size();
        Command go; go.wheel_effort = std::vector<double>(n, 1.0);
        for (size_t i = 0; i < n; ++i) go.wheel_effort[i] = mix_drive(c, {1, 0, 0})[i];
        run(sim, go, 1.0);
        const auto at = sim.state();
        Command stop; stop.wheel_effort.assign(n, 0.0); stop.wheel_stop.assign(n, mode);
        run(sim, stop, 1.5);
        const auto end = sim.state();
        if (settle_speed) *settle_speed = std::hypot(end.vx_m_s, end.vy_m_s);
        return std::hypot(end.x_m - at.x_m, end.y_m - at.y_m);
      };
      auto calibrated = room; calibrated.drive_response.present = true; calibrated.drive_response.source = "test";
      const double brake = stopping(room, Command::Stop::Brake), coast = stopping(room, Command::Stop::Coast);
      require(brake < coast, "brake stops sooner than coast");
      auto stronger = calibrated; stronger.drive_response.brake_scale = 2;
      const double brake2 = stopping(stronger, Command::Stop::Brake);
      require(brake2 < .9 * brake, "a larger brake_scale stops sooner");
      require(std::abs(stopping(stronger, Command::Stop::Coast) - coast) < 1e-9, "brake_scale does not change coast");
      auto rubbing = calibrated; rubbing.drive_response.friction_torque_nm = .08;
      double settled = 1;
      const double coast_f = stopping(rubbing, Command::Stop::Coast, &settled);
      require(coast_f < .8 * coast, "drivetrain friction shortens the coast");
      std::cout << "  stop distance brake " << brake << " m, brake x2 " << brake2 << " m, coast " << coast
                << " m, coast with friction " << coast_f << " m\n";
      // Command delay: nothing reaches the wheels until the delay has passed.
      auto late = calibrated; late.drive_response.command_delay_s = .02;
      Simulation sim(late); run(sim, {}, .3);
      const int ticks = static_cast<int>(std::llround(.02 / late.timestep_s));
      for (int i = 0; i < ticks; ++i) {
        sim.step({1, 0, 0});
        require(std::abs(sim.state().wheels[0].voltage_v) < 1e-12, "voltage reached the motor before the delay");
      }
      sim.step({1, 0, 0});
      require(std::abs(sim.state().wheels[0].voltage_v) > 1, "voltage arrives after the delay");
      sim.reset(); sim.step({1, 0, 0});
      require(std::abs(sim.state().wheels[0].voltage_v) < 1e-12, "reset refills the delay with zero commands");
      // Yaw inertia: a heavier chassis in yaw turns up more slowly.
      const auto yaw_after = [&](Config c) { Simulation s(c); run(s, {}, .3); run(s, {0, 0, 1}, .15); return std::abs(s.state().yaw_rate_rad_s); };
      auto heavy = calibrated; heavy.drive_response.yaw_inertia_scale = 2.5;
      require(yaw_after(heavy) < .9 * yaw_after(room), "yaw_inertia_scale slows the turn-up");
    });
    test("wheel mixing signs and combined command limits", [&] {
      const auto f = mix_drive(base, {1,0,0}), s = mix_drive(base,{0,1,0}), t = mix_drive(base,{0,0,1});
      for (double v : f) require(v > 0, "forward wheel signs");
      require(s[0]>0 && s[1]<0 && s[2]<0 && s[3]>0, "strafe wheel signs");
      require(t[0]<0 && t[1]>0 && t[2]<0 && t[3]>0, "turn wheel signs");
      for (double v : mix_drive(base,{1,1,1})) require(std::abs(v)<=1, "combined saturation");
    });
    test("x-drive reaches its geometric top speed", [&] {
      // An X-drive's chassis travels sqrt(2) faster than its wheel surface speed
      // because each 45-degree wheel only has to supply cos(45) of the motion.
      auto config = base;
      config.field_side_m = 12;                    // Room to reach steady state.
      Simulation sim(config);
      run(sim,{},.3);
      run(sim,{1,0,0},4);
      const auto s = sim.state();
      const double speed = std::hypot(s.vx_m_s, s.vy_m_s);
      const double surface = std::abs(s.wheels[0].speed_rad_s)*config.wheel_radius_m;
      require(std::abs(speed/surface - std::sqrt(2.)) < .05, "chassis speed is sqrt(2) times wheel surface speed");
      const double free_wheel = config.free_speed_rpm/config.external_ratio*2*pi/60*config.wheel_radius_m;
      const double ideal = free_wheel*std::sqrt(2.);
      require(speed > .7*ideal, "full command must reach most of the free-speed limit, not cos(45) of it");
      require(speed < ideal, "a loaded drivetrain cannot exceed its free speed");
      for (const auto& w : s.wheels)
        require(std::abs(w.voltage_v) > .95*config.supply_voltage_v, "full command uses the full supply voltage");
      std::cout << "  top speed " << speed << " m/s of " << ideal << " m/s free-speed limit\n";
    });
    test("cascade lift holds, lifts and respects its travel", [&] {
      auto config = base;
      config.lift.enabled = true;
      config.lift.travel_m = .8;
      config.claw.enabled = false;
      Simulation sim(config);
      run(sim,{},1);
      const double resting = sim.state().mechanisms.lift_height_m;
      require(std::abs(resting) < .01, "an idle lift stays at its bottom stop");
      run(sim,{0,0,0,1,0,0},.4);
      const double moving = sim.state().mechanisms.lift_speed_m_s;
      const double leverage = lift_leverage(config.lift);
      const double free_speed = config.lift.cartridge_rpm*2*pi/60/leverage;
      require(moving > .4*free_speed && moving < free_speed,
              "a commanded lift climbs at a large fraction of its free speed");
      run(sim,{0,0,0,1,0,0},4);
      const double top = sim.state().mechanisms.lift_height_m;
      require(std::abs(top-config.lift.travel_m) < .02, "the lift stops at the top of its travel");
      // Gravity feedforward must hold station without a driver command.
      run(sim,{},2);
      const auto held = sim.state();
      require(std::abs(held.mechanisms.lift_height_m-top) < .02, "an unheld lift does not fall");
      require(std::abs(held.mechanisms.lift_speed_m_s) < .05, "the held lift is stationary");
      run(sim,{0,0,0,-1,0,0},3);
      require(sim.state().mechanisms.lift_height_m < .05, "a down command returns the lift to its stop");
      std::cout << "  lift free speed " << free_speed << " m/s, travel " << config.lift.travel_m << " m\n";
    });
    test("structural cascade mass is conserved and holds at half-speed deployment", [&] {
      auto c=base;c.lift.enabled=true;c.lift.channels=2;c.lift.stage_mass_kg=.25;
      c.lift.stage_size_m={.263,.0254,.3683};c.lift.stage_com_offset_m={0,.085,.182};
      c.lift.inertia_size_m={.30,.108,.356};c.lift.com_offset_m={0,.14,.118};
      Simulation sim(c);const auto* m=sim.model();const int stage=mj_name2id(m,mjOBJ_BODY,"lift_stage1");
      require(std::abs(m->body_mass[stage]-.25)<1e-9,"the rail pair has structural mass");
      double mass=0;for(int i=1;i<m->nbody;++i)mass+=m->body_mass[i];
      require(std::abs(mass-c.mass_kg)<1e-9,"rail mass is redistributed, never added to the configured total");
      run(sim,{},.3);run(sim,{0,0,0,1},.7);const double height=sim.state().mechanisms.lift_height_m;
      run(sim,{},2);
      const int joint=mj_name2id(m,mjOBJ_JOINT,"lift_stage1_slide");
      require(std::abs(sim.data()->qpos[m->jnt_qposadr[joint]]-sim.state().mechanisms.lift_height_m/2)<.002,"the intermediate pair remains engaged at half deployment");
      require(std::abs(height-sim.state().mechanisms.lift_height_m)<.02,"gravity compensation holds the actual stage load");
    });
    test("claw rotates between the floor and the far side", [&] {
      auto config = base;
      config.lift.enabled = true;
      config.claw.enabled = true;
      Simulation sim(config);
      run(sim,{},1);
      const double start = sim.state().mechanisms.claw_angle_deg;
      require(std::abs(start-config.claw.start_angle_deg) < 3, "the claw starts stowed at the floor");
      run(sim,{0,0,0,0,1,0},2.5);
      const double raised = sim.state().mechanisms.claw_angle_deg;
      require(std::abs(raised-config.claw.max_angle_deg) < 3, "a positive command points the claw away from the robot");
      run(sim,{},1.5);
      require(std::abs(sim.state().mechanisms.claw_angle_deg-raised) < 3, "the claw holds its angle against gravity");
      run(sim,{0,0,0,0,-1,0},2.5);
      const double lowered = sim.state().mechanisms.claw_angle_deg;
      require(std::abs(lowered-config.claw.min_angle_deg) < 3, "a negative command points the claw at the floor");
      require(std::abs(lowered-raised) > 80, "the claw sweeps its full ninety degrees");
    });
    test("wrist presets reach and retain all three physical poses", [&] {
      auto c=base;c.lift.enabled=true;c.claw.enabled=true;c.claw.max_angle_deg=10;
      Simulation sim(c);Command command;
      for(const auto& [pose,target]:std::array<std::pair<WristPose,double>,4>{{
          {WristPose::Parallel,0},{WristPose::MatchLoading,10},{WristPose::Perpendicular,-90},{WristPose::Parallel,0}}}) {
        command.wrist_pose=pose;run(sim,command,2);
        require(std::abs(sim.state().mechanisms.claw_angle_deg-target)<2,"preset reaches its absolute angle");
        run(sim,{},.4);
        require(std::abs(sim.state().mechanisms.claw_angle_deg-target)<2,"release retains selected angle");
        require(std::abs(sim.state().mechanisms.claw_voltage_v)<=c.supply_voltage_v,"hold obeys voltage limits");
      }
    });
    test("the two claw shafts counter-rotate while each shaft pair turns together", [&] {
      auto c=base;c.lift.enabled=true;c.claw.enabled=true;c.controls.coupled_intakes=true;
      c.rollers={
        {"gripper_left","claw","gripper",{-.035,.038,.013},.0254,.0127,.025,200},
        {"gripper_right","claw","gripper",{.035,.038,.013},.0254,.0127,.025,200},
        {"gripper_lower_left","claw","gripper",{-.035,.139,.013},.0254,.0127,.025,200},
        {"gripper_lower_right","claw","gripper",{.035,.139,.013},.0254,.0127,.025,200}};
      for(int i=1;i<4;++i){c.rollers[i].linked_to="gripper_left";c.rollers[i].chain_ratio=i==1?1:-1;}
      Simulation sim(c);Command cmd;cmd.intake=1;run(sim,cmd,.5);const auto* m=sim.model();
      std::array<double,4> speed{};
      for(int i=0;i<4;++i){const int j=mj_name2id(m,mjOBJ_JOINT,(c.rollers[i].name+"_hinge").c_str());speed[i]=sim.data()->qvel[m->jnt_dofadr[j]];}
      require(speed[0]>1&&speed[2]<-1,"upper and lower shafts feed from opposite sides of the Pin");
      require(std::abs(speed[0]-speed[1])<.5&&std::abs(speed[2]-speed[3])<.5,"each shaft's two wheels remain synchronized");
    });
    test("linked Toggle rollers backdrive the floor motor through the chain", [&] {
      auto c=base;c.controls.coupled_intakes=true;
      c.rollers.push_back({"floor_left","chassis","intake",{-.03,.2,.1},.0254,.0127,.025,600});
      RollerConfig rear{"toggle_left","chassis","toggle",{-.08,-.2,.3},.0508,.0254,.025,600};
      rear.linked_to="floor_left";rear.chain_ratio=2;c.rollers.push_back(rear);
      Simulation sim(c);Command cmd;cmd.intake=1;run(sim,cmd,.3);
      const auto* m=sim.model();const auto* d=sim.data();
      const int front=m->jnt_dofadr[mj_name2id(m,mjOBJ_JOINT,"floor_left_hinge")];
      const int back=m->jnt_dofadr[mj_name2id(m,mjOBJ_JOINT,"toggle_left_hinge")];
      require(std::abs(d->qvel[back]-2*d->qvel[front])<.5,"configured ratio links physical angular speeds");
      require(std::abs(d->qfrc_applied[back])<1e-12,"rear roller has no independent fictional motor torque");
      require(std::abs(d->qvel[front])>1,"Y spins the linked drivetrain");
    });
    test("explicit chassis collision proxies", [&] {
      auto same = base;
      same.collision_boxes = {{{base.width_m, base.length_m, base.height_m}, {0, 0, 0}}};
      Simulation implicit_box(base), explicit_box(same);
      run(implicit_box,{.6,.2,.1},1.2); run(explicit_box,{.6,.2,.1},1.2);
      const auto a = implicit_box.state(), b = explicit_box.state();
      require(std::hypot(a.x_m-b.x_m, a.y_m-b.y_m) < 1e-12 && std::abs(a.z_m-b.z_m) < 1e-12,
              "one explicit box must reproduce the default proxy exactly");
      auto raised = base;
      raised.collision_boxes = {{{base.width_m, base.length_m, base.height_m/2}, {0, 0, base.height_m/4}},
                                {{base.width_m/2, base.length_m/2, base.height_m/2}, {0, 0, base.height_m}}};
      Simulation stacked(raised);
      run(stacked,{.5,0,0},1.2);   // Short of the perimeter, so the wheels stay loaded.
      require(std::abs(stacked.state().y_m) > .15, "a stacked proxy still drives on its wheels");
      double load = 0;
      for (const auto& w : stacked.state().wheels) load += w.load_n;
      require(load > .8*raised.mass_kg*raised.gravity_m_s2, "the wheels still carry the robot's weight");
    });
    test("centre of mass and explicit chassis inertia", [&] {
      auto shifted = base; shifted.com_offset_m = {0, -base.length_m/3, 0};
      Simulation level(base), rear(shifted);
      run(level,{},1.5); run(rear,{},1.5);
      const auto balanced = level.state(), biased = rear.state();
      double front = 0, back = 0;
      for (size_t i = 0; i < 4; ++i) (base.wheels[i].y_m > 0 ? front : back) += biased.wheels[i].load_n;
      require(back > front*1.2, "rearward centre of mass loads the rear wheels");
      double even = 0;
      for (size_t i = 0; i < 4; ++i) even += (base.wheels[i].y_m > 0 ? 1 : -1)*balanced.wheels[i].load_n;
      require(std::abs(even) < .5, "centred mass loads the wheels evenly");
      auto heavy = base; heavy.has_chassis_inertia = true;
      const double mass = base.mass_kg-4*base.wheel_mass_kg;
      const double yaw = mass*(base.width_m*base.width_m+base.length_m*base.length_m)/12;
      heavy.chassis_inertia_kg_m2 = {2*yaw, 2*yaw, 3*yaw};
      Simulation nominal(base), resistant(heavy);
      run(nominal,{},.5); run(resistant,{},.5);
      run(nominal,{0,0,1},.4); run(resistant,{0,0,1},.4);
      require(std::abs(resistant.state().yaw_rate_rad_s) < std::abs(nominal.state().yaw_rate_rad_s),
              "explicit yaw inertia slows the turn response");
    });
    test("gravity and stable resting load", [&] {
      Simulation sim(base); const double z = sim.state().z_m; run(sim,{},.05);
      require(sim.state().z_m < z-.005, "robot falls under gravity");
      run(sim,{},1); const auto s = sim.state(); double load = 0;
      for (auto w : s.wheels) load += w.load_n;
      const double expected = base.wheel_radius_m-base.wheel_offset_z_m;
      require(std::abs(s.z_m-expected)<.004, "stable wheel support height");
      require(std::abs(load-base.mass_kg*base.gravity_m_s2)<2, "normal load supports weight");
      require(std::hypot(s.vx_m_s,s.vy_m_s)<.001, "rest does not drift");
    });
    test("forward, strafe, turn symmetry", [&] {
      for (int mode = 0; mode < 3; ++mode) {
        Simulation sim(base); run(sim,{},.25);
        Command c; if(mode==0)c.forward=.6; if(mode==1)c.strafe=.6; if(mode==2)c.turn=.4;
        run(sim,c,1); const auto s = sim.state();
        std::cout << "  mode=" << mode << " x=" << s.x_m << " y=" << s.y_m << " yaw=" << s.heading_rad << '\n';
        if(mode==0) require(s.y_m>.2 && std::abs(s.x_m)<.02 && std::abs(s.heading_rad)<.02,"forward trajectory");
        if(mode==1) require(s.x_m>.2 && std::abs(s.y_m)<.02 && std::abs(s.heading_rad)<.02,"strafe trajectory");
        if(mode==2) require(s.heading_rad>.2 && std::hypot(s.x_m,s.y_m)<.02,"rotation trajectory");
        require(std::abs(s.wheels[0].position_rad)>.1,"encoder follows wheel");
      }
    });
    test("body-to-world transform", [&] {
      auto c = base; c.start_heading_deg = 90; Simulation sim(c); run(sim,{},.25); run(sim,{.6,0,0},.5);
      require(sim.state().x_m<-.1 && std::abs(sim.state().y_m)<.02,"90-degree forward transforms to -X");
    });
    test("airborne wheels produce no translation", [&] {
      auto c = base; c.start_z_m=1.5; Simulation sim(c); run(sim,{1,0,0},.15); const auto s=sim.state();
      const int body=mj_name2id(sim.model(),mjOBJ_BODY,"chassis");
      const auto* com=sim.data()->subtree_com+3*body;
      require(std::hypot(com[0],com[1])<1e-9,"airborne total COM has no horizontal acceleration");
      require(std::abs(s.wheels[0].speed_rad_s)>1,"airborne motor spins");
      for (auto w:s.wheels) require(w.load_n==0 && w.force_n==0,"no ground force without support");
    });
    test("friction limits acceleration and slip", [&] {
      auto low=base; low.drive_friction=.08;
      Simulation a(base), b(low); run(a,{},.25); run(b,{},.25); run(a,{1,0,0},.15); run(b,{1,0,0},.15);
      const auto high=a.state(), slippery=b.state();
      require(high.vy_m_s>slippery.vy_m_s*1.5,"low traction reduces acceleration");
      require(std::abs(slippery.wheels[0].slip_m_s)>.1,"slip remains visible in encoder/contact telemetry");
      for (auto w:slippery.wheels) require(w.force_n <= (low.drive_friction+low.roller_friction+low.rolling_resistance)*w.load_n+1e-6,"friction bound");
    });
    test("mass affects acceleration", [&] {
      auto heavy=base; heavy.mass_kg=24;
      Simulation a(base), b(heavy); run(a,{},.25); run(b,{},.25); run(a,{.6,0,0},.15); run(b,{.6,0,0},.15);
      require(a.state().vy_m_s>b.state().vy_m_s*1.1,"heavier robot accelerates slower");
    });
    test("brake stops sooner than coast", [&] {
      Simulation coast(base), brake(base);
      for (auto* sim:{&coast,&brake}) {run(*sim,{},.25);run(*sim,{.6,0,0},.5);}
      coast.set_brake(false); brake.set_brake(true);
      const double start=brake.state().y_m; run(coast,{},.5);run(brake,{},.5);
      const double coast_distance=coast.state().y_m-start, brake_distance=brake.state().y_m-start;
      std::cout << "  stopping sample coast=" << coast_distance << "m brake=" << brake_distance << "m\n";
      require(brake_distance<coast_distance*.6,"brake reduces stopping distance");
      require(std::abs(brake.state().vy_m_s)<std::abs(coast.state().vy_m_s)*.5,"brake reduces residual speed");
    });
    test("wall collision contains robot", [&] {
      Simulation sim(base);run(sim,{},.25);run(sim,{1,0,0},5);const auto s=sim.state();
      require(s.y_m<base.field_side_m/2-base.length_m/2+.02,"cannot drive through perimeter");
      require(s.y_m>1,"actually reached wall");require(std::abs(s.vy_m_s)<.1,"wall stops chassis");
    });
    test("determinism and complete reset", [&] {
      Simulation sim(base);run(sim,{},.25);run(sim,{.4,.2,.1},.5);const auto first=sim.state();
      sim.reset();require(sim.ticks()==0 && sim.state().wheels[0].position_rad==0,"reset clock and encoder");
      run(sim,{},.25);run(sim,{.4,.2,.1},.5);const auto second=sim.state();
      require(first.x_m==second.x_m && first.y_m==second.y_m && first.heading_rad==second.heading_rad,"repeat trajectory exactly on same build/platform");
    });
    test("1516X practice response offers fine control and bounded speed", [&] {
      auto c=load_config(std::filesystem::path(argv[1]).parent_path().parent_path()/"1516X/robot.json",true);
      c.visual_meshes.clear();c.has_field=false;c.field={};c.field_side_m=12;
      c.start_x_m=c.start_y_m=c.start_heading_deg=0;
      for(bool strafe:{false,true}){
        double previous=0;
        for(double stick:{.25,.5,1.}){
          Simulation sim(c);DriverInput driver(c);run(sim,{},.3);
          const auto command=driver.shape(strafe?0:stick,strafe?stick:0,0,sim.state(),.01);
          run(sim,command,2.0);const auto before=sim.state();
          const double speed=std::hypot(before.vx_m_s,before.vy_m_s);
          require(speed>previous+.05,"increasing the stick produces increasing usable speed");previous=speed;
          if(stick==.25)require(speed<.25,"quarter stick is precise enough for pickup and Goal approach");
          if(stick==1)require(speed>1.2&&speed<1.85,"full stick keeps moderate physical travel speed");
          run(sim,{},2.0);const auto stopped=sim.state();
          const double stopping=std::hypot(stopped.x_m-before.x_m,stopped.y_m-before.y_m);
          std::cout<<"  1516X "<<(strafe?"strafe":"forward")<<" stick="<<stick<<" speed="<<speed<<" stop distance="<<stopping<<"m residual="<<std::hypot(stopped.vx_m_s,stopped.vy_m_s)<<"m/s\n";
          require(std::hypot(stopped.vx_m_s,stopped.vy_m_s)<.03&&stopping<.7,"release brakes without skating or drift");
        }
      }
      DriverInput driver(c);State state{};
      const auto half=driver.shape(0,0,.5,state,.01),full=driver.shape(0,0,1,state,.01);
      require(half.turn<.3*full.turn&&half.turn>.1*full.turn,"turning offers fine control without a rate-limiter delay");
    });
    test("the drivetrain matches its own motor specification", [&] {
      // Every bound here is computed from the profile's declared hardware, not
      // from a previous run, so this catches a gearing, radius or efficiency
      // change that quietly alters how fast the practice robot is.
      auto c=load_config(std::filesystem::path(argv[1]).parent_path().parent_path()/"1516X/robot.json",true);
      c.visual_meshes.clear();c.has_field=false;c.field={};c.field_side_m=30;
      c.start_x_m=c.start_y_m=c.start_heading_deg=0;
      // external_ratio is motor revs per wheel rev, so it divides the cartridge.
      const double surface=c.free_speed_rpm/c.external_ratio/60*2*pi*c.wheel_radius_m;
      // An X-drive's wheels sit at 45 degrees, so both pairs contribute to a
      // straight run and the chassis bound is the wheel surface speed times sqrt(2).
      const double bound=surface*std::sqrt(2.0);
      auto terminal=[&](bool sideways){
        Simulation sim(c);run(sim,{},.25);
        double peak=0;
        for(int i=0;i<6000;++i){
          Command drive{};if(sideways)drive.strafe=1;else drive.forward=1;
          sim.step(drive);
          peak=std::max(peak,std::hypot(sim.state().vx_m_s,sim.state().vy_m_s));
        }
        return peak;
      };
      const double forward=terminal(false),strafe=terminal(true);
      std::cout<<"  Drivetrain: no-load wheel surface "<<surface<<" m/s, X-drive bound "<<bound
               <<" m/s, measured forward "<<forward<<" ("<<100*forward/bound<<" percent), strafe "<<strafe<<"\n";
      require(forward<bound,"the robot cannot exceed its own no-load bound");
      require(forward>.8*bound,"losses do not cost more than a fifth of the no-load speed");
      require(std::abs(forward-strafe)<.01,"an X-drive with symmetric wheels drives and strafes at the same speed");
      // At zero speed the motor is at stall, so the wheel torque should sit exactly
      // on stall times the gearing and efficiency, with one drive motor per wheel.
      int per_wheel=0;
      for(const auto& motor:c.motors)if(motor.assignment=="wheel0")++per_wheel;
      const double stall=c.stall_torque_nm*per_wheel*c.external_ratio*c.efficiency;
      Simulation sim(c);double peak_torque=0;
      for(int i=0;i<300;++i){Command drive{};drive.forward=1;sim.step(drive);
        for(const auto& w:sim.state().wheels)peak_torque=std::max(peak_torque,std::abs(w.torque_nm));}
      std::cout<<"  Peak wheel torque "<<peak_torque<<" N m against a stall bound of "<<stall<<" N m\n";
      require(std::abs(peak_torque-stall)<1e-6,"starting torque saturates exactly at the stall bound");
      // Combined translation and rotation has to saturate, not add past the bound.
      Simulation combined(c);run(combined,{},.25);
      double combined_peak=0,yaw_peak=0;
      for(int i=0;i<4000;++i){combined.step({1,1,1});
        const auto s=combined.state();
        combined_peak=std::max(combined_peak,std::hypot(s.vx_m_s,s.vy_m_s));
        yaw_peak=std::max(yaw_peak,std::abs(s.yaw_rate_rad_s));}
      std::cout<<"  Full forward+strafe+turn together: "<<combined_peak<<" m/s and "<<yaw_peak<<" rad/s\n";
      require(combined_peak<bound,"asking for everything at once cannot beat the no-load bound");
      require(combined_peak<forward,"spending wheel speed on rotation costs translation");
      require(yaw_peak>.5,"the robot still rotates while translating");
    });
    test("mechanisms stay inside their configured travel under full motor torque", [&] {
      // The end stops used to be soft enough that a motor held against one pushed
      // measurably past it: the claw reached 11.55 deg against a configured 10 deg
      // maximum and -91.43 deg against -90, and the lift reached 642.7 mm against
      // 640 mm of travel and -2.0 mm below zero. Downstream logic reads those
      // numbers against the configured range, so the stops are an order of
      // magnitude stiffer now. They are still compliant, because a real stop does
      // deflect; the point of this test is that the deflection stays small and
      // cannot grow again unnoticed.
      auto c=load_config(std::filesystem::path(argv[1]).parent_path().parent_path()/"1516X/robot.json",true);
      c.visual_meshes.clear();c.has_field=false;c.field={};c.field_side_m=12;
      require(c.lift.enabled&&c.claw.enabled,"the practice profile has both mechanisms");
      double claw_high=-1e9,claw_low=1e9,lift_high=-1e9,lift_low=1e9;
      for(int direction:{1,-1}){
        Simulation sim(c);
        for(int i=0;i<6000;++i){
          Command drive{};drive.lift=direction;drive.claw=direction;sim.step(drive);
          const auto m=sim.state().mechanisms;
          claw_high=std::max(claw_high,m.claw_angle_deg);claw_low=std::min(claw_low,m.claw_angle_deg);
          lift_high=std::max(lift_high,m.lift_height_m);lift_low=std::min(lift_low,m.lift_height_m);
        }
      }
      const double over_claw=claw_high-c.claw.max_angle_deg,under_claw=c.claw.min_angle_deg-claw_low;
      const double over_lift=lift_high-c.lift.travel_m,under_lift=-lift_low;
      std::cout<<"  End-stop deflection: claw +"<<over_claw<<" deg / -"<<under_claw
               <<" deg, lift +"<<over_lift*1e3<<" mm / -"<<under_lift*1e3<<" mm\n";
      require(over_claw<.5&&under_claw<.5,"the claw stays within half a degree of its configured range");
      require(over_lift<.002&&under_lift<.002,"the lift stays within 2 mm of its configured travel");
      // A stop that never yields at all would be the other error, so check the
      // mechanisms actually reach their limits rather than stopping short.
      require(claw_high>c.claw.max_angle_deg-.5,"the claw reaches its maximum");
      require(claw_low<c.claw.min_angle_deg+.5,"the claw reaches its minimum");
      require(lift_high>c.lift.travel_m-.005,"the lift reaches full travel");
    });
    test("timestep convergence at 500/1000/2000 Hz", [&] {
      std::array<State,3> states;
      for(size_t i=0;i<3;++i){auto c=base;c.timestep_s=base.timestep_s/std::pow(2.0,static_cast<double>(i));
        Simulation sim(c);run(sim,{},.25);run(sim,{.4,.2,.1},.6);states[i]=sim.state();}
      for(size_t i=0;i<2;++i){const auto a=states[i],b=states[i+1];
        const double position=std::hypot(a.x_m-b.x_m,a.y_m-b.y_m), heading=std::abs(a.heading_rad-b.heading_rad);
        std::cout << "  dt pair " << i << " position_error=" << position << "m heading_error=" << heading << "rad\n";
        require(position<.015 && heading<.03,"smaller dt materially changes trajectory");}
    });
    return failures ? 1 : 0;
  } catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
