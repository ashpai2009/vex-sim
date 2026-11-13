#include "vexsim/config.hpp"
#include <json.hpp>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <set>
#include <stdexcept>

namespace vexsim {
int Config::control_ticks() const { return static_cast<int>(std::llround(control_period_s / timestep_s)); }
void Config::validate() const {
  auto positive = [](double v, const char* key) {
    if (!std::isfinite(v) || v <= 0) throw std::runtime_error(std::string(key) + " must be finite and positive");
  };
  auto nonnegative = [](double v, const char* key) {
    if (!std::isfinite(v) || v < 0) throw std::runtime_error(std::string(key) + " must be finite and nonnegative");
  };
#define POS(key) positive(key, #key)
  POS(mass_kg); POS(width_m); POS(length_m); POS(height_m); POS(wheel_radius_m); POS(wheel_width_m);
  POS(camera.distance_m); POS(camera.smoothing_s);
  POS(wheel_mass_kg); POS(wheel_axial_inertia_kg_m2); POS(wheel_radial_inertia_kg_m2);
  POS(reflected_inertia_kg_m2);
  POS(timestep_s); POS(control_period_s); POS(contact_time_s); POS(gravity_m_s2);
  POS(field_side_m); POS(wall_height_m); POS(wall_thickness_m);
  POS(nominal_voltage_v); POS(supply_voltage_v); POS(free_speed_rpm); POS(stall_torque_nm);
  POS(max_torque_nm); POS(external_ratio); POS(efficiency); POS(slip_speed_m_s);
  POS(roller_slip_speed_m_s); POS(resistance_speed_m_s); POS(drive_friction);
#undef POS
#define NONNEG(key) nonnegative(key, #key)
  NONNEG(bearing_drag_nm_per_rad_s); NONNEG(roller_friction); NONNEG(rolling_resistance); NONNEG(collision_friction);
  NONNEG(camera.target_height_m); NONNEG(camera.lookahead_m);
#undef NONNEG
  if(camera.distance_m < .4 || camera.distance_m > 8 || !std::isfinite(camera.elevation_deg) ||
    camera.elevation_deg < -65 || camera.elevation_deg > -5 || camera.smoothing_s > 2 ||
    camera.target_height_m > 2 || camera.lookahead_m > 2)
    throw std::runtime_error("camera values out of range: distance .4..8 m, elevation -65..-5 deg, smoothing <=2 s, offsets <=2 m");
  if (efficiency > 1 || input_scale <= 0 || input_scale > 1 || !std::isfinite(input_scale))
    throw std::runtime_error("efficiency and input_scale must be in (0, 1]");
  if (timestep_s > 0.01 || timestep_s < 0.0001 || control_period_s > 0.1)
    throw std::runtime_error("timestep_s must be 0.0001..0.01; control_period_s <= 0.1");
  if(physics_threads<1||physics_threads>8)throw std::runtime_error("physics_threads must be 1..8");
  if(shadow_map_size!=1024&&shadow_map_size!=2048)
    throw std::runtime_error("shadow_map_size must be 1024 or 2048 pixels");
  if(!std::isfinite(sleep_tolerance)||sleep_tolerance<=0||sleep_tolerance>.1)
    throw std::runtime_error("sleep_tolerance must be in (0, 0.1]");
  const double ticks = control_period_s / timestep_s;
  if (ticks < 1 || std::abs(ticks - std::round(ticks)) > 1e-8)
    throw std::runtime_error("control_period_s must be an integer multiple of timestep_s");
  if (contact_time_s < 2 * timestep_s) throw std::runtime_error("contact_time_s must be >= 2*timestep_s");
  if (mass_kg <= double(wheels.size()) * wheel_mass_kg) throw std::runtime_error("mass_kg must exceed total wheel mass");
  if (wheel_axial_inertia_kg_m2 > 2 * wheel_radial_inertia_kg_m2)
    throw std::runtime_error("wheel inertia violates the rigid-body triangle inequality");
  if (width_m >= field_side_m || length_m >= field_side_m) throw std::runtime_error("robot does not fit field");
  for (double v : {start_x_m, start_y_m, start_z_m, start_heading_deg, wheel_offset_z_m})
    if (!std::isfinite(v)) throw std::runtime_error("pose and wheel offset must be finite");
  if (start_z_m <= 0 || std::abs(start_x_m) + width_m / 2 >= field_side_m / 2 ||
      std::abs(start_y_m) + length_m / 2 >= field_side_m / 2)
    throw std::runtime_error("starting pose must be above the floor and inside the field");
  for (const auto& w : wheels) {
    if (!std::isfinite(w.x_m) || !std::isfinite(w.y_m) || !std::isfinite(w.drive_angle_deg))
      throw std::runtime_error("wheel positions and direction must be finite");
    if(w.tread!="omni"&&w.tread!="traction")
      throw std::runtime_error("wheel tread must be omni or traction");
    if (std::abs(w.x_m) >= field_side_m / 2 || std::abs(w.y_m) >= field_side_m / 2)
      throw std::runtime_error("wheel position is outside field bounds");
  }
  if (drivetrain_type != "x_drive" && drivetrain_type != "tank")
    throw std::runtime_error("drivetrain_type must be x_drive or tank");
  if (drivetrain_type == "x_drive" && wheels.size() != 4)
    throw std::runtime_error("an x_drive has exactly four wheels");
  if (wheels.size() < 2 || wheels.size() > 8) throw std::runtime_error("a drivetrain has two to eight wheels");
  for (size_t i = 0; i < wheels.size(); ++i) {
    const int to = wheels[i].coupled_to;
    if (to < -1 || to >= static_cast<int>(wheels.size()) || to == static_cast<int>(i))
      throw std::runtime_error("wheel" + std::to_string(i) + " coupled_to must name another wheel");
    // Follow the chain to a wheel that is not coupled onward; a loop never ends.
    std::set<size_t> seen{i}; int at = to;
    while (at >= 0) { if (!seen.insert(static_cast<size_t>(at)).second) throw std::runtime_error("wheel couplings form a loop");
      at = wheels[static_cast<size_t>(at)].coupled_to; }
    if (to >= 0 && std::abs(std::remainder(wheels[i].drive_angle_deg - wheels[static_cast<size_t>(to)].drive_angle_deg, 360.)) > 1)
      throw std::runtime_error("coupled wheels must drive the same way");
  }
  if (wheel_motors.size() != wheels.size() || wheel_sign.size() != wheels.size())
    throw std::runtime_error("wheel_motors and wheel_sign must list one entry per wheel");
  {
    std::vector<int> driven(wheels.size());
    for (size_t i = 0; i < wheels.size(); ++i) {
      if (wheel_motors[i] < 0) throw std::runtime_error("a wheel cannot have a negative motor count");
      size_t at = i; while (wheels[at].coupled_to >= 0) at = static_cast<size_t>(wheels[at].coupled_to);
      driven[at] += wheel_motors[i];
    }
    for (size_t i = 0; i < wheels.size(); ++i) {
      size_t at = i; while (wheels[at].coupled_to >= 0) at = static_cast<size_t>(wheels[at].coupled_to);
      if (driven[at] < 1) throw std::runtime_error("wheel" + std::to_string(i) + " has no drive motor on it or its chain");
    }
  }
  // The wheel Jacobian must span the motion the base claims: X/Y/yaw for an
  // X-drive, forward and yaw for a tank, whose wheels all drive fore-aft.
  const int span = drivetrain_type == "tank" ? 2 : 3;
  double gram[3][3]{};
  for (const auto& w : wheels) {
    const double angle=w.drive_angle_deg*3.14159265358979323846/180;
    const double dx=std::cos(angle),dy=std::sin(angle);
    if (drivetrain_type == "tank" && std::abs(dx) > .02)
      throw std::runtime_error("a tank wheel must drive fore-aft (drive_angle_deg 90 or -90)");
    const double row[3]{dy,w.x_m*dy-w.y_m*dx,dx};
    for(int i=0;i<span;++i)for(int k=0;k<span;++k)gram[i][k]+=row[i]*row[k];
  }
  const double determinant=span==2?gram[0][0]*gram[1][1]-gram[0][1]*gram[1][0]:
    gram[0][0]*(gram[1][1]*gram[2][2]-gram[1][2]*gram[2][1])
    -gram[0][1]*(gram[1][0]*gram[2][2]-gram[1][2]*gram[2][0])
    +gram[0][2]*(gram[1][0]*gram[2][1]-gram[1][1]*gram[2][0]);
  if(determinant<1e-10)throw std::runtime_error(drivetrain_type=="tank"?
    "tank wheel layout must span forward and turning motion (wheels on both sides)":"x_drive wheel layout must span X/Y/yaw motion");
  for(const auto* curve:{&controls.movement,&controls.rotation}){
    if(!std::isfinite(curve->deadband)||curve->deadband<0||curve->deadband>=.5)
      throw std::runtime_error("drive curve deadband must be in [0, 0.5)");
    if(!std::isfinite(curve->exponent)||curve->exponent<.5||curve->exponent>4)
      throw std::runtime_error("drive curve exponent must be in [0.5, 4]");
    if(!std::isfinite(curve->minimum_output)||curve->minimum_output<0||curve->minimum_output>.5)
      throw std::runtime_error("drive curve minimum_output must be in [0, 0.5]");
  }
  {
    const auto& hold=controls.heading_hold;
    for(double gain:{hold.kp,hold.ki,hold.kd})
      if(!std::isfinite(gain)||gain<0||gain>100)throw std::runtime_error("heading hold gains must be finite and in [0, 100]");
    if(!std::isfinite(hold.max_output_counts)||hold.max_output_counts<=0||hold.max_output_counts>127)
      throw std::runtime_error("heading hold max_output_counts must be in (0, 127]");
    if(!std::isfinite(hold.tolerance_deg)||hold.tolerance_deg<0||hold.tolerance_deg>45)
      throw std::runtime_error("heading hold tolerance_deg must be in [0, 45]");
    if(!std::isfinite(hold.settle_s)||hold.settle_s<0||hold.settle_s>5)
      throw std::runtime_error("heading hold settle_s must be in [0, 5]");
  }
  for(double v:{camera.min_distance_m,camera.clearance_m})
    if(!std::isfinite(v)||v<0||v>5)throw std::runtime_error("camera min_distance_m and clearance_m must be finite and within 0..5 m");
  if(camera.min_distance_m>camera.distance_m)
    throw std::runtime_error("camera.min_distance_m cannot exceed the resting camera.distance_m");
  if(controls.device!="auto"&&controls.device!="keyboard"&&controls.device!="gamepad")
    throw std::runtime_error("controls.device must be auto, keyboard or gamepad");
  for(const auto* binding:{&controls.forward,&controls.strafe,&controls.turn}){
    static const std::set<std::string> axes{"left_x","left_y","right_x","right_y","trigger_l","trigger_r","none"};
    if(!axes.count(binding->axis))throw std::runtime_error("controls axis must be left_x, left_y, right_x, right_y, trigger_l, trigger_r or none: "+binding->axis);
  }
  for(const auto* button:{&controls.brake,&controls.reset,&controls.pause,&controls.recenter,
                          &controls.lift_up,&controls.lift_down,&controls.claw_up,&controls.claw_down,
                          &controls.intake,&controls.eject,&controls.grip,&controls.release}){
    static const std::set<std::string> buttons{"","a","b","x","y","l1","r1","l2","r2","start","back","up","down","left","right"};
    if(!buttons.count(*button))throw std::runtime_error("controls button must be a, b, x, y, l1, r1, l2, r2, start, back or a d-pad direction: "+*button);
  }
  std::set<int> keys;
  for (int key : drive_keys) if (key < 'A' || key > 'Z' || !keys.insert(key).second)
    throw std::runtime_error("driver keys must be unique uppercase A-Z characters");
  for (int key : mechanism_keys) if (key < 'A' || key > 'Z' || !keys.insert(key).second)
    throw std::runtime_error("mechanism keys must be unique uppercase A-Z characters and must not repeat a drive key");
  // T selects the driver station camera and M switches the match-load type, so
  // both belong in this list beside pause, step, reset, brake, the camera keys
  // and the collision-shape toggle. A profile that bound a mechanism to either
  // used to shadow the app control silently.
  // Y starts and stops a loaded autonomous routine. A is deliberately NOT used for
  // that: the shipped profiles bind A to strafe left.
  static constexpr const char* reserved_keys="PNRBCOFVTMY";
  for(int key:drive_keys)if(std::string(reserved_keys).find(static_cast<char>(key))!=std::string::npos)
    throw std::runtime_error("drive_keys conflicts with a reserved app control: P,N,R,B,C,O,F,V,T,M,Y");
  for(int key:mechanism_keys)if(std::string(reserved_keys).find(static_cast<char>(key))!=std::string::npos)
    throw std::runtime_error("mechanism_keys conflicts with a reserved app control: P,N,R,B,C,O,F,V,T,M,Y");
  for(size_t i=0;i<3;++i){
    const double limit=(i==0?width_m:i==1?length_m:height_m);
    if(!std::isfinite(com_offset_m[i])||std::abs(com_offset_m[i])>limit)
      throw std::runtime_error("com_offset_m must be finite and inside the chassis extents");
  }
  if(contact_response.present){
    const auto& k=contact_response;
    if(k.source.empty()||k.source.size()>300)throw std::runtime_error("contact_response.source must contain 1..300 characters");
    // Wide enough for any VEX wheel on foam tiles; outside means a units slip or missing physics.
    const auto bounded=[](const std::optional<double>& value,double lo,double hi,const char* name,const char* unit){
      if(value&&(!std::isfinite(*value)||*value<lo||*value>hi))
        throw std::runtime_error(std::string("contact_response.")+name+" must be in ["+std::to_string(lo).substr(0,6)+", "
                                 +std::to_string(hi).substr(0,6)+"] "+unit);
    };
    bounded(k.drive_friction,.2,1.6,"drive_friction","(dimensionless)");
    bounded(k.roller_friction,.002,.3,"roller_friction","(dimensionless)");
    bounded(k.slip_speed_m_s,.01,.5,"slip_speed_m_s","m/s");
    bounded(k.roller_slip_speed_m_s,.005,.5,"roller_slip_speed_m_s","m/s");
    bounded(k.rolling_resistance,0,.08,"rolling_resistance","(dimensionless)");
    bounded(k.wall_friction,0,1.2,"wall_friction","(dimensionless)");
  }
  if(drive_response.present){
    const auto& d=drive_response;
    if(d.source.empty()||d.source.size()>300)throw std::runtime_error("drive_response.source must contain 1..300 characters");
    // Bounds are wide enough for a real V5 drivetrain and narrow enough that a value
    // outside them means a units mistake or missing physics, not a fit.
    const auto bounded=[](double value,double lo,double hi,const char* name,const char* unit){
      if(!std::isfinite(value)||value<lo||value>hi)
        throw std::runtime_error(std::string("drive_response.")+name+" must be in ["+std::to_string(lo).substr(0,6)+", "
                                 +std::to_string(hi).substr(0,6)+"] "+unit);
    };
    bounded(d.torque_scale,.3,1.5,"torque_scale","(dimensionless)");
    bounded(d.free_speed_scale,.7,1.15,"free_speed_scale","(dimensionless)");
    bounded(d.friction_torque_nm,0,.15,"friction_torque_nm","N m per motor");
    bounded(d.viscous_drag_nm_per_rad_s,0,.01,"viscous_drag_nm_per_rad_s","N m s/rad per motor");
    bounded(d.brake_scale,0,3,"brake_scale","(dimensionless)");
    bounded(d.command_delay_s,0,.1,"command_delay_s","s");
    bounded(d.side_balance,-.2,.2,"side_balance","(dimensionless)");
    bounded(d.yaw_inertia_scale,.5,3,"yaw_inertia_scale","(dimensionless)");
    const double steps=d.command_delay_s/timestep_s;
    if(std::abs(steps-std::round(steps))>1e-6)
      throw std::runtime_error("drive_response.command_delay_s must be a whole number of physics steps ("
                               +std::to_string(timestep_s)+" s)");
    if(d.side_balance!=0&&drivetrain_type!="tank")
      throw std::runtime_error("drive_response.side_balance applies to tank drives only");
  }
  if(has_chassis_inertia){
    const auto& I=chassis_inertia_kg_m2;
    for(double value:I)if(!std::isfinite(value)||value<=0)throw std::runtime_error("chassis_inertia_kg_m2 must be finite and positive");
    if(I[0]+I[1]<I[2]||I[1]+I[2]<I[0]||I[2]+I[0]<I[1])
      throw std::runtime_error("chassis_inertia_kg_m2 violates the rigid-body triangle inequality");
    const double span=std::max({width_m,length_m,height_m});
    const double chassis_mass=mass_kg-double(wheels.size())*wheel_mass_kg;
    for(double value:I)if(value>chassis_mass*span*span)
      throw std::runtime_error("chassis_inertia_kg_m2 exceeds the chassis mass at its largest extent");
  }
  if(imu.enabled){
    if(imu.port<1||imu.port>21)throw std::runtime_error("imu.port must be a V5 smart port 1..21");
    if(!std::isfinite(imu.update_hz)||imu.update_hz<1||imu.update_hz>1000)
      throw std::runtime_error("imu.update_hz must be in [1, 1000]");
    for(double value:{imu.noise_deg,imu.drift_deg_per_s,imu.calibrate_s})
      if(!std::isfinite(value)||value<0)throw std::runtime_error("imu noise, drift and calibration must be finite and nonnegative");
    if(imu.noise_deg>45)throw std::runtime_error("imu.noise_deg above 45 degrees is not a usable sensor");
    if(imu.drift_deg_per_s>90)throw std::runtime_error("imu.drift_deg_per_s above 90 is not a usable sensor");
    if(imu.calibrate_s>10)throw std::runtime_error("imu.calibrate_s must be at most 10 seconds");
  }
  if(lift.enabled){
    if(lift.motors<1||lift.motors>4)throw std::runtime_error("lift.motors must be 1..4");
    for(double value:{lift.gear_ratio,lift.spool_radius_m,lift.stage_multiplier,lift.travel_m,lift.carriage_mass_kg})
      if(!std::isfinite(value)||value<=0)throw std::runtime_error("lift gearing, travel and mass must be finite and positive");
    if(lift.cartridge_rpm!=100&&lift.cartridge_rpm!=200&&lift.cartridge_rpm!=600)
      throw std::runtime_error("lift.cartridge_rpm must be 100, 200 or 600");
    if(lift.efficiency<=0||lift.efficiency>1)throw std::runtime_error("lift.efficiency must be in (0, 1]");
    if(lift.travel_m>2)throw std::runtime_error("lift.travel_m must be at most 2 m");
    if(!std::isfinite(lift.stage_mass_kg)||lift.stage_mass_kg<=0||
       lift.carriage_mass_kg-(claw.enabled?claw.mass_kg:0)-lift.stage_mass_kg*(lift.channels-1)<.05)
      throw std::runtime_error("lift stage mass must leave positive final carriage mass");
    for(const auto& extent:{lift.stage_size_m,lift.inertia_size_m})if(extent!=std::array<double,3>{})
      for(double v:extent)if(!std::isfinite(v)||v<=0||v>1)throw std::runtime_error("lift inertia extents must be positive, finite and at most 1 m");
    for(const auto& center:{lift.stage_com_offset_m,lift.com_offset_m})
      for(double v:center)if(!std::isfinite(v)||std::abs(v)>1)throw std::runtime_error("lift COM offsets must be finite and within +/-1 m");
    for(const auto& boxes:{lift.collision_boxes,lift.stage_collision_boxes}){
      if(boxes.size()>8)throw std::runtime_error("lift collision boxes support at most 8 proxies per body");
      for(const auto& box:boxes)for(int a=0;a<3;++a)
        if(!std::isfinite(box.size_m[a])||box.size_m[a]<=0||box.size_m[a]>1||
           !std::isfinite(box.position_m[a])||std::abs(box.position_m[a])>1)
          throw std::runtime_error("lift collision proxy sizes must be positive and finite, positions within +/-1 m");
    }
    if(lift.channels<1||lift.channels>8)throw std::runtime_error("lift.channels must be 1..8");
    for(double gain:{lift.hold_kp_v_per_m,lift.hold_kd_v_per_m_s})
      if(!std::isfinite(gain)||gain<0||gain>1000)throw std::runtime_error("lift hold gains must be finite and in [0, 1000]");
    if(!std::isfinite(lift.damping_n_s_m)||lift.damping_n_s_m<0)throw std::runtime_error("lift.damping_n_s_m must be finite and nonnegative");
    for(double value:lift.position_m)if(!std::isfinite(value)||std::abs(value)>2)throw std::runtime_error("lift.position_m must be finite and within +/-2 m");
    for(double value:lift.size_m)if(!std::isfinite(value)||value<=0||value>1)throw std::runtime_error("lift.size_m must be in (0, 1] m");
    if(lift.carriage_mass_kg>=mass_kg)throw std::runtime_error("lift carriage mass must be part of the robot mass");
    // The lift must be able to hold itself up, or the profile describes a mechanism that cannot work.
    const double leverage=1/(lift.stage_multiplier*lift.gear_ratio*lift.spool_radius_m);
    const double stall=lift.motors*(lift.cartridge_rpm==100?2.1:lift.cartridge_rpm==200?1.05:.35);
    if(stall*leverage*lift.efficiency < lift.carriage_mass_kg*gravity_m_s2)
      throw std::runtime_error("lift stall force cannot hold its own carriage; check motors, gearing or spool radius");
  }
  if(claw.enabled){
    if(!std::isfinite(claw.reach_extension_m)||claw.reach_extension_m<0||claw.reach_extension_m>.15)
      throw std::runtime_error("claw.reach_extension_m must be finite and in [0, 0.15] m");
    if(claw.motors<1||claw.motors>4)throw std::runtime_error("claw.motors must be 1..4");
    if(claw.cartridge_rpm!=100&&claw.cartridge_rpm!=200&&claw.cartridge_rpm!=600)
      throw std::runtime_error("claw.cartridge_rpm must be 100, 200 or 600");
    if(!std::isfinite(claw.feed_reach_m)||claw.feed_reach_m<0||claw.feed_reach_m>1)
      throw std::runtime_error("claw.feed_reach_m must be finite and in [0, 1] m");
    if(!std::isfinite(claw.feed_speed_m_s)||claw.feed_speed_m_s<=0||claw.feed_speed_m_s>5)
      throw std::runtime_error("claw.feed_speed_m_s must be finite and in (0, 5] m/s");
    if(!std::isfinite(claw.feed_force_n)||claw.feed_force_n<0||claw.feed_force_n>200)
      throw std::runtime_error("claw.feed_force_n must be finite and in [0, 200] N");
    if(claw.feed_reach_m>0&&claw.feed_reach_m<claw.intake_reach_m)
      throw std::runtime_error("claw.feed_reach_m must be at least intake_reach_m; the intake feeds from further out than it grips");
    for(double value:{claw.gear_ratio,claw.mass_kg,claw.length_m,claw.width_m,claw.intake_reach_m,claw.hold_force_n})
      if(!std::isfinite(value)||value<=0)throw std::runtime_error("claw gearing, size and hold force must be finite and positive");
    if(claw.efficiency<=0||claw.efficiency>1)throw std::runtime_error("claw.efficiency must be in (0, 1]");
    if(!std::isfinite(claw.damping_nm_s)||claw.damping_nm_s<0)throw std::runtime_error("claw.damping_nm_s must be finite and nonnegative");
    if(!std::isfinite(claw.min_angle_deg)||!std::isfinite(claw.max_angle_deg)||claw.min_angle_deg>=claw.max_angle_deg)
      throw std::runtime_error("claw angle range must be increasing and finite");
    if(claw.min_angle_deg<-180||claw.max_angle_deg>180)throw std::runtime_error("claw angle range must be within +/-180 degrees");
    if(!std::isfinite(claw.start_angle_deg)||claw.start_angle_deg<claw.min_angle_deg||claw.start_angle_deg>claw.max_angle_deg)
      throw std::runtime_error("claw.start_angle_deg must lie inside the claw angle range");
    for(double value:claw.grip_position_m)if(!std::isfinite(value)||std::abs(value)>.6)throw std::runtime_error("claw.grip_position_m must be finite and within +/-0.6 m");
    if(claw.floor_intake_direction!=1&&claw.floor_intake_direction!=-1)throw std::runtime_error("floor_intake_direction must be +1 or -1");
    if(claw.collision_boxes.size()>16)throw std::runtime_error("claw.collision_boxes supports at most 16 proxies");
    for(const auto& box:claw.collision_boxes)for(size_t axis=0;axis<3;++axis)
      if(!std::isfinite(box.size_m[axis])||box.size_m[axis]<=0||box.size_m[axis]>.6||
         !std::isfinite(box.position_m[axis])||std::abs(box.position_m[axis])>.6)
        throw std::runtime_error("claw collision proxy sizes must be positive and finite, with positions within +/-0.6 m");
    if(!std::isfinite(claw.aperture_radius_m)||claw.aperture_radius_m<0)throw std::runtime_error("claw aperture radius must be finite and nonnegative");
    if(claw.aperture_radius_m>0){
      if(!claw.collision_boxes.empty())throw std::runtime_error("choose claw collision_boxes or collision_aperture, not both");
      for(int a=0;a<3;++a)if(!std::isfinite(claw.aperture_frame.size_m[a])||claw.aperture_frame.size_m[a]<=0||claw.aperture_frame.size_m[a]>.6||
        !std::isfinite(claw.aperture_frame.position_m[a])||std::abs(claw.aperture_frame.position_m[a])>.6)
        throw std::runtime_error("claw aperture frame must have finite positive dimensions and bounded position");
      if(claw.aperture_radius_m>=std::min(claw.aperture_frame.size_m[0],claw.aperture_frame.size_m[1])/2-.001)
        throw std::runtime_error("claw aperture must leave a positive frame around its opening");
    }
    if(claw.capacity<1||claw.capacity>4)throw std::runtime_error("claw.capacity must be 1..4");
    if(claw.length_m>.6||claw.width_m>.6)throw std::runtime_error("claw size must be at most 0.6 m");
    for(double value:claw.position_m)if(!std::isfinite(value)||std::abs(value)>2)throw std::runtime_error("claw.position_m must be finite and within +/-2 m");
    if(!lift.enabled)throw std::runtime_error("wrist requires an enabled lift body");
    if(lift.carriage_mass_kg-claw.mass_kg-lift.stage_mass_kg*(lift.channels-1)<.05)throw std::runtime_error("carriage mass must include wrist and lift stages with positive remaining mass");
    if(claw.mass_kg>=mass_kg)throw std::runtime_error("claw mass must be part of the robot mass");
    // A claw that sweeps below the floor jams against it, quietly holding the
    // robot up and corrupting every mechanism force, so it is rejected outright.
    if(lift.enabled){
      const double resting=wheel_radius_m-wheel_offset_z_m;
      const double pivot=resting+lift.position_m[2]+claw.position_m[2];
      const double lowest=pivot+claw.length_m*std::min({std::sin(claw.min_angle_deg*3.14159265358979323846/180),
                                                        std::sin(claw.max_angle_deg*3.14159265358979323846/180),0.0});
      if(lowest<0)
        throw std::runtime_error("the claw sweeps below the floor at its lowest angle; raise mechanisms.claw.position_m or shorten it");
    }
  }
  // The 1516X profile already declares ten (four drive-side, four wrist, two
  // intake-entry flexwheels), and a fixture that adds one more to drive a Toggle
  // is a legitimate configuration rather than a mistake, so the guard sits above
  // that rather than exactly on it.
  if(rollers.size()>12)throw std::runtime_error("at most twelve mechanism rollers are supported");
  std::set<std::string> roller_names;
  double chassis_roller_mass=0,claw_roller_mass=0;
  for(const auto& roller:rollers){
    if(roller.name.empty()||!roller_names.insert(roller.name).second)throw std::runtime_error("roller names must be unique");
    // entry_left/entry_right are the front intake flexwheels. They are a
    // deliberate addition that is NOT in the source CAD: the owner asked for
    // flexwheels on the first stage of the intake so it draws Cups and Pins in
    // rather than needing the chassis pushed onto them.
    static const std::set<std::string> allowed{"floor_left","floor_right","entry_left","entry_right",
      "gripper_left","gripper_right","gripper_lower_left","gripper_lower_right","toggle_left","toggle_right"};
    if(!allowed.count(roller.name))throw std::runtime_error("unsupported flex roller body name");
    if(roller.parent!="chassis"&&roller.parent!="claw")throw std::runtime_error("roller parent must be chassis or claw");
    if(roller.parent=="claw"&&!claw.enabled)throw std::runtime_error("wrist rollers require a claw");
    if(roller.command!="intake"&&roller.command!="gripper"&&roller.command!="toggle")throw std::runtime_error("roller command must be intake, gripper or toggle");
    for(double v:roller.position_m)if(!std::isfinite(v)||std::abs(v)>1)throw std::runtime_error("roller position must be finite and within +/-1 m");
    for(double v:{roller.radius_m,roller.width_m,roller.mass_kg})if(!std::isfinite(v)||v<=0||v>.2)throw std::runtime_error("roller size and mass must be positive and at most 0.2");
    if(roller.cartridge_rpm!=100&&roller.cartridge_rpm!=200&&roller.cartridge_rpm!=600)throw std::runtime_error("roller RPM must be a V5 cartridge speed");
    if(roller.parent=="chassis")chassis_roller_mass+=roller.mass_kg;else claw_roller_mass+=roller.mass_kg;
  }
  if(claw.enabled && claw.mass_kg-claw_roller_mass<=.01)throw std::runtime_error("rollers must leave positive wrist mass");
  if(mass_kg-double(wheels.size())*wheel_mass_kg-(lift.enabled?lift.carriage_mass_kg:0)-chassis_roller_mass<=.05)
    throw std::runtime_error("wheels, carriage and rollers must leave positive chassis mass");
  if(has_field){
    field.validate();
    if(std::abs(field.field_side_m-field_side_m)>1e-6)
      throw std::runtime_error("field definition side length must match the profile field_side_m");
    // A rotary Toggle spins about its own long axis, so its blades sweep a circle
    // of the bar's half width. An axis placed on the perimeter face buries half
    // that circle in the wall, and the solver relieves the overlap by spinning
    // every Toggle away from its start angle before the match begins.
    const double inner_face=field_side_m/2;
    for(const auto& toggle:field.toggles){
      if(!toggle.rotary)continue;
      const double sweep=std::hypot(toggle.size_m[1],toggle.size_m[2])/2;
      for(int axis=0;axis<2;++axis)
        if(inner_face-std::abs(toggle.position_m[axis])<sweep)
          throw std::runtime_error("rotary toggle blades sweep into the perimeter wall; stand its axis further in");
    }
  }
  if(collision_boxes.size()>64)throw std::runtime_error("collision_boxes supports at most 64 proxies");
  // A proxy reaching below the wheel contact plane would carry the robot on its
  // frame instead of its wheels, so ground contact is checked, never assumed.
  const double contact_plane=wheel_offset_z_m-wheel_radius_m;
  auto check_box=[&](const std::array<double,3>& size,const std::array<double,3>& position){
    for(size_t i=0;i<3;++i){
      if(!std::isfinite(size[i])||size[i]<=0||size[i]>=field_side_m)
        throw std::runtime_error("collision box size must be finite, positive and fit the field");
      if(!std::isfinite(position[i])||std::abs(position[i])>2)
        throw std::runtime_error("collision box position must be finite and within +/-2 m");
    }
    if(position[2]-size[2]/2 < contact_plane-1e-6)  // One micrometre of rounding slack.
      throw std::runtime_error("collision box reaches below the wheel contact plane");
  };
  auto check_heading=[](const CollisionBox& box){
    if(!std::isfinite(box.heading_deg)||std::abs(box.heading_deg)>360)
      throw std::runtime_error("collision box heading_deg must be finite and within +/-360 degrees");
  };
  for(const auto& box:collision_boxes){check_box(box.size_m,box.position_m);check_heading(box);}
  for(const auto& box:lift.collision_boxes)check_heading(box);
  for(const auto& box:lift.stage_collision_boxes)check_heading(box);
  for(const auto& box:claw.collision_boxes)check_heading(box);
  if(collision_boxes.empty())check_box({width_m,length_m,height_m},{0,0,0});
  if(!motors.empty()){
    std::set<int> ports;
    std::set<std::string> names;
    std::vector<int> counts(wheels.size());
    std::vector<int> reversed_count(wheels.size());
    std::map<std::string,int> assigned;
    for(const auto& motor:motors){
      if(motor.name.empty()||motor.name.size()>40)throw std::runtime_error("each motor needs a name of 1..40 characters");
      if(!names.insert(motor.name).second)throw std::runtime_error("motor names must be unique: "+motor.name);
      if(motor.port_assigned){
        if(motor.port<1||motor.port>21)throw std::runtime_error("motor port must be a V5 smart port 1..21: "+motor.name);
        if(!ports.insert(motor.port).second)throw std::runtime_error("two motors share port "+std::to_string(motor.port));
      }else if(motor.assignment.rfind("wheel",0)==0)
        throw std::runtime_error("drive motor "+motor.name+" has no port; only a mechanism motor may be left unassigned");
      if(motor.cartridge_rpm!=100&&motor.cartridge_rpm!=200&&motor.cartridge_rpm!=600)
        throw std::runtime_error("cartridge_rpm must be 100, 200 or 600: "+motor.name);
      if(motor.power_w!=11&&motor.power_w!=5.5)throw std::runtime_error("motor power_w must be 11 or 5.5: "+motor.name);
      // A 5.5 W motor has a fixed 200 rpm gearbox and takes no cartridge.
      if(motor.power_w==5.5&&motor.cartridge_rpm!=200)
        throw std::runtime_error("a 5.5 W motor runs at a fixed 200 rpm; cartridge_rpm must be 200: "+motor.name);
      if(motor.assignment.rfind("wheel",0)==0){
        // The drive law gives every drive motor one torque curve. A 5.5 W motor in
        // that list would silently receive the 11 W curve, so it is refused.
        if(motor.power_w!=11)
          throw std::runtime_error("drive motor "+motor.name+" is 5.5 W; the drive model has one 11 W torque curve for every drive motor");
        const size_t index=motor.assignment.size()==6?static_cast<size_t>(motor.assignment[5]-'0'):99;
        if(index>=wheels.size())throw std::runtime_error("drive assignment must be wheel0..wheel"+std::to_string(wheels.size()-1)+": "+motor.name);
        if(motor.cartridge_rpm!=free_speed_rpm)
          throw std::runtime_error("drive motor cartridge_rpm must match the profile free_speed_rpm: "+motor.name);
        ++counts[index];
        reversed_count[index]+=motor.reversed?1:0;
      } else if(motor.assignment.empty()||motor.assignment.size()>40){
        throw std::runtime_error("motor assignment must be a wheel (wheel0, wheel1, ...) or a mechanism name: "+motor.name);
      } else ++assigned[motor.assignment];
    }
    // Every motor has to power something the simulator actually turns. A typo in
    // an assignment used to read as a motor that exists, draws no current and
    // moves nothing, which is indistinguishable from a mechanism that is simply
    // slow -- exactly the failure this profile format exists to prevent.
    {
      static const std::set<std::string> builtin{"lift","claw","intake","gripper","toggle"};
      for(const auto& entry:assigned){
        const std::string& assignment=entry.first;const int count=entry.second;
        const auto body=std::find_if(bodies.begin(),bodies.end(),[&](const auto& b){return b.name==assignment;});
        if(body!=bodies.end()){
          if(body->command.empty())
            throw std::runtime_error("motors are assigned to body '"+assignment+"', which has no command and so is not driven");
          if(count!=body->motors)
            throw std::runtime_error("body '"+assignment+"' states "+std::to_string(body->motors)+" motors but "
                                     +std::to_string(count)+" are wired to it");
          for(const auto& motor:motors)if(motor.assignment==assignment&&motor.power_w!=body->motor_power_w)
            throw std::runtime_error("motor "+motor.name+" is "+(motor.power_w==5.5?"5.5":"11")+" W but body '"
                                     +assignment+"' models its motors as "+(body->motor_power_w==5.5?"5.5":"11")+" W");
          continue;
        }
        if(builtin.count(assignment))continue;
        if(std::any_of(rollers.begin(),rollers.end(),[&](const auto& r){return r.command==assignment||r.name==assignment;}))continue;
        throw std::runtime_error("motor assignment '"+assignment+"' names no wheel, body, roller or built-in mechanism");
      }
      for(const auto& body:bodies)if(!body.command.empty()&&body.actuator=="motor"&&!assigned.count(body.name))
        throw std::runtime_error("body '"+body.name+"' is driven but no motor in the profile is wired to it");
    }
    if(motors.size()>21)throw std::runtime_error("a V5 brain addresses at most 21 smart ports");
    // A smart port carries one device. The motor list already rejects two motors
    // on one port, but the IMU was checked only for being in range, so a profile
    // could put it on a port a motor already owns and nothing would object.
    if(imu.enabled&&ports.count(imu.port))
      throw std::runtime_error("imu.port "+std::to_string(imu.port)+" is already used by a motor");
    std::set<int> rotation_ports;
    for(const auto& r:rotation_sensors){
      if(r.port<1||r.port>21)throw std::runtime_error("sensors.rotation port must be a V5 smart port 1..21");
      if(ports.count(r.port)||(imu.enabled&&imu.port==r.port)||!rotation_ports.insert(r.port).second)
        throw std::runtime_error("sensors.rotation port "+std::to_string(r.port)+" is already used by another device");
      if(!std::isfinite(r.x_m)||!std::isfinite(r.y_m)||std::abs(r.x_m)>.5||std::abs(r.y_m)>.5)
        throw std::runtime_error("sensors.rotation x_m and y_m must be finite and within 0.5 m of the chassis origin");
      if(!std::isfinite(r.angle_deg))throw std::runtime_error("sensors.rotation angle_deg must be finite");
      if(!std::isfinite(r.diameter_m)||r.diameter_m<.02||r.diameter_m>.2)
        throw std::runtime_error("sensors.rotation diameter_m must be in [0.02, 0.2] m");
    }
    // A coupled chain of wheels shares its motors: a wheel with none is fine as
    // long as something on its chain is driven.
    auto root=[&](size_t i){while(wheels[i].coupled_to>=0)i=static_cast<size_t>(wheels[i].coupled_to);return i;};
    std::vector<int> chain_motors(wheels.size());
    for(size_t i=0;i<wheels.size();++i)chain_motors[root(i)]+=counts[i];
    const bool any_coupling=std::any_of(wheels.begin(),wheels.end(),[](const auto& w){return w.coupled_to>=0;});
    for(size_t i=0;i<wheels.size();++i){
      if(chain_motors[root(i)]<1)throw std::runtime_error("wheel"+std::to_string(i)+" has no drive motor");
      if(!any_coupling&&counts[i]!=counts[0])throw std::runtime_error("every wheel needs the same number of drive motors");
      if(reversed_count[i]!=0&&reversed_count[i]!=counts[i])
        throw std::runtime_error("motors on wheel"+std::to_string(i)+" disagree on reversed; they would fight each other");
    }
  }
  for(const auto& roller:rollers) {
    if(!std::isfinite(roller.chain_ratio)||std::abs(roller.chain_ratio)<.05||std::abs(roller.chain_ratio)>20)
      throw std::runtime_error("roller chain_ratio magnitude must be in [0.05, 20]");
    std::set<std::string> visited{roller.name};const RollerConfig* current=&roller;
    while(!current->linked_to.empty()) {
      const auto source=std::find_if(rollers.begin(),rollers.end(),[&](const auto& r){return r.name==current->linked_to;});
      if(source==rollers.end())throw std::runtime_error("roller linked_to names a missing roller");
      if(!visited.insert(source->name).second)throw std::runtime_error("roller chain contains a cycle");
      current=&*source;
    }
  }
  // --- generic articulated bodies ---------------------------------------------
  {
    std::set<std::string> body_names;
    // "lift" and "claw" are only taken when the built-in mechanisms are enabled.
    // An imported robot that has a lift naturally calls it a lift, and refusing
    // that name on a profile with no built-in lift would be a collision with
    // nothing at all.
    std::set<std::string> reserved{"chassis","field"};
    for(size_t i=0;i<wheels.size();++i)reserved.insert("wheel"+std::to_string(i));
    if(lift.enabled)reserved.insert("lift");
    if(claw.enabled){reserved.insert("claw");reserved.insert("wrist_mount");}
    double body_mass=0;
    for(const auto& body:bodies){
      const std::string where=" (bodies."+body.name+")";
      if(body.name.empty()||body.name.size()>40)throw std::runtime_error("each body needs a name of 1..40 characters");
      if(reserved.count(body.name)||(lift.enabled&&body.name.rfind("lift_stage",0)==0)||roller_names.count(body.name))
        throw std::runtime_error("body name '"+body.name+"' is already a built-in body; choose another");
      if(!body_names.insert(body.name).second)throw std::runtime_error("body names must be unique: "+body.name);
      if(body.joint!="hinge"&&body.joint!="slide"&&body.joint!="fixed")
        throw std::runtime_error("body joint must be hinge, slide or fixed"+where);
      double axis_norm=0;
      for(double v:body.axis){if(!std::isfinite(v))throw std::runtime_error("body axis must be finite"+where);axis_norm+=v*v;}
      if(body.joint!="fixed"&&axis_norm<1e-12)throw std::runtime_error("body axis must have a direction"+where);
      for(double v:body.pivot_m)if(!std::isfinite(v)||std::abs(v)>2)
        throw std::runtime_error("body pivot_m must be finite and within +/-2 m"+where);
      for(double v:body.rest_rotation_deg)if(!std::isfinite(v)||std::abs(v)>360)
        throw std::runtime_error("body rest_rotation_deg must be finite and within +/-360 degrees"+where);
      if(!std::isfinite(body.mass_kg)||body.mass_kg<=0||body.mass_kg>=mass_kg)
        throw std::runtime_error("body mass_kg must be positive and part of the robot mass"+where);
      body_mass+=body.mass_kg;
      for(double v:body.com_offset_m)if(!std::isfinite(v)||std::abs(v)>1)
        throw std::runtime_error("body com_offset_m must be finite and within +/-1 m"+where);
      for(double v:body.inertia_size_m)if(!std::isfinite(v)||v<0||v>1)
        throw std::runtime_error("body inertia_size_m must be finite and at most 1 m"+where);
      if(body.inertia_size_m==std::array<double,3>{})
        throw std::runtime_error("body inertia_size_m must state the extents its mass is spread over"+where);
      if(body.collision_boxes.size()>24)throw std::runtime_error("a body supports at most 24 collision boxes"+where);
      if(body.collision_cylinders.size()>8)throw std::runtime_error("a body supports at most 8 collision cylinders"+where);
      for(const auto& cylinder:body.collision_cylinders){
        double length=0;
        for(int a=0;a<3;++a){
          if(!std::isfinite(cylinder.from_m[a])||!std::isfinite(cylinder.to_m[a])||std::abs(cylinder.from_m[a])>1||std::abs(cylinder.to_m[a])>1)
            throw std::runtime_error("body collision cylinder ends must be finite and within +/-1 m"+where);
          length+=std::pow(cylinder.to_m[a]-cylinder.from_m[a],2);
        }
        if(std::sqrt(length)<.001||std::sqrt(length)>1)throw std::runtime_error("a body collision cylinder must be 1 mm to 1 m long"+where);
        if(!std::isfinite(cylinder.radius_m)||cylinder.radius_m<=.001||cylinder.radius_m>.2)
          throw std::runtime_error("a body collision cylinder radius must be 1 mm to 0.2 m"+where);
      }
      for(const auto& box:body.collision_boxes){
        check_heading(box);
        for(double v:box.rotation_deg)if(!std::isfinite(v)||std::abs(v)>360)
          throw std::runtime_error("body collision box rotation_deg must be finite and within +/-360 degrees"+where);
        if(box.heading_deg!=0&&box.rotation_deg!=std::array<double,3>{})
          throw std::runtime_error("a body collision box takes heading_deg or rotation_deg, not both"+where);
        for(int a=0;a<3;++a)
          if(!std::isfinite(box.size_m[a])||box.size_m[a]<=0||box.size_m[a]>1||
             !std::isfinite(box.position_m[a])||std::abs(box.position_m[a])>1)
            throw std::runtime_error("body collision proxy sizes must be positive and finite, positions within +/-1 m"+where);
      }
      if(body.joint=="fixed"){
        if(!body.command.empty())throw std::runtime_error("a fixed body cannot be driven; give it a hinge or slide joint"+where);
        if(!body.linked_to.empty())throw std::runtime_error("a fixed body has no joint to link"+where);
        continue;
      }
      if(!std::isfinite(body.min)||!std::isfinite(body.max)||body.min>=body.max)
        throw std::runtime_error("body travel must be an increasing finite range; a CAD pivot axis does not state how far it turns"+where);
      if(!std::isfinite(body.start)||body.start<body.min||body.start>body.max)
        throw std::runtime_error("body start must lie inside its measured travel"+where);
      if(body.joint=="hinge"&&(body.min<-360||body.max>360))
        throw std::runtime_error("hinge travel must be within +/-360 degrees"+where);
      if(body.continuous){
        if(body.joint!="hinge")throw std::runtime_error("only a hinge can turn continuously"+where);
        // A shaft with no end stop has no pose to keep.
        if(body.hold)throw std::runtime_error("a continuous hinge has no end stop and no pose to hold; set hold false"+where);
      }
      if(!body.ratchet_from.empty()){
        if(!body.command.empty())throw std::runtime_error("a ratchet body is driven through its clutch and cannot have a command of its own"+where);
        if(!body.linked_to.empty())throw std::runtime_error("a ratchet body cannot also be linked to another joint"+where);
        if(body.hold)throw std::runtime_error("a ratchet body freewheels one way and holds nothing; set hold false"+where);
        if(body.ratchet_backdrive!="locked"&&body.ratchet_backdrive!="free")
          throw std::runtime_error("ratchet_backdrive must be locked (a ratchet's pawl) or free"+where);
        if(body.ratchet_direction!=1&&body.ratchet_direction!=-1)
          throw std::runtime_error("ratchet_direction must be 1 or -1: the sign of the source command that engages the clutch"+where);
        const auto source=std::find_if(bodies.begin(),bodies.end(),[&](const auto& b){return b.name==body.ratchet_from;});
        if(source==bodies.end()||source->command.empty()||source->actuator!="motor")
          throw std::runtime_error("ratchet_from must name a motor-driven body"+where);
        const double output=body.output_per_motor_rev;
        if(!std::isfinite(output)||output==0||(body.joint=="hinge"&&std::abs(output)>20)||(body.joint=="slide"&&std::abs(output)>1))
          throw std::runtime_error("a ratchet body needs a finite, nonzero output_per_motor_rev within the gearbox limits"+where);
      }
      if(body.has_spool){
        const auto& sp=body.spool;
        if(body.joint!="slide"||body.command.empty()||body.actuator!="motor")
          throw std::runtime_error("a spool belongs on a motor-driven slide"+where);
        if(!std::isfinite(sp.radius_m)||sp.radius_m<.001||sp.radius_m>.1)
          throw std::runtime_error("spool radius_m must be 1 mm to 0.1 m"+where);
        if(!std::isfinite(sp.growth_m_per_turn)||sp.growth_m_per_turn<0||sp.growth_m_per_turn>.005)
          throw std::runtime_error("spool growth_m_per_turn must be 0 to 5 mm (one string thickness per layer turn at most)"+where);
        if(!std::isfinite(sp.gear_ratio)||sp.gear_ratio<.05||sp.gear_ratio>50)
          throw std::runtime_error("spool gear_ratio (motor turns per spool turn) must be 0.05 to 50"+where);
        if(!std::isfinite(sp.backlash_deg)||sp.backlash_deg<0||sp.backlash_deg>90)
          throw std::runtime_error("spool backlash_deg must be 0 to 90 degrees of motor rotation"+where);
        if(sp.backlash_deg>0&&body.series_stiffness<=0)
          throw std::runtime_error("spool backlash is slack in the string drive; it needs series_stiffness for the string's stretch"+where);
      }
      if(!std::isfinite(body.series_stiffness)||body.series_stiffness<0)
        throw std::runtime_error("series_stiffness must be finite and not negative"+where);
      if(body.series_stiffness>0&&(body.command.empty()||body.actuator!="motor"||body.continuous))
        throw std::runtime_error("series_stiffness belongs on a motor-driven joint with end stops"+where);
      if(body.series_stiffness>0&&body.reflected_inertia>0)
        throw std::runtime_error("a series-elastic joint carries its rotor inertia on the motor side; remove reflected_inertia"+where);
      if(body.joint=="slide"&&(body.max-body.min)>2)
        throw std::runtime_error("slide travel must be at most 2 m"+where);
      if(!std::isfinite(body.damping)||body.damping<0)throw std::runtime_error("body damping must be finite and nonnegative"+where);
      if(body.actuator!="motor"&&body.actuator!="pneumatic")
        throw std::runtime_error("body actuator must be motor or pneumatic"+where);
      if(!body.adi_port.empty()){
        if(body.actuator!="pneumatic")
          throw std::runtime_error("adi_port names the solenoid of a pneumatic body; this body is driven by a motor"+where);
        if(body.adi_port.size()!=1||body.adi_port[0]<'A'||body.adi_port[0]>'H')
          throw std::runtime_error("adi_port must be one 3-wire port letter, A to H"+where);
        for(const auto& other:bodies)if(&other!=&body&&other.adi_port==body.adi_port)
          throw std::runtime_error("two pistons claim 3-wire port "+body.adi_port+where);
      }
      if(body.actuator=="pneumatic"){
        if(body.command.empty())throw std::runtime_error("a pneumatic body needs a command for its button to fire"+where);
        if(body.joint!="hinge"&&body.joint!="slide")throw std::runtime_error("a pneumatic body needs a hinge or slide joint"+where);
        if(!std::isfinite(body.pneumatic_force)||body.pneumatic_force<0||body.pneumatic_force>2000)
          throw std::runtime_error("body pneumatic_force must be finite and in [0, 2000]"+where);
      }
      if(!body.command.empty()&&body.actuator=="motor"){
        if(body.command.size()>40)throw std::runtime_error("body command must be 1..40 characters"+where);
        if(body.motors<1||body.motors>4)throw std::runtime_error("body motors must be 1..4"+where);
        if(body.cartridge_rpm!=100&&body.cartridge_rpm!=200&&body.cartridge_rpm!=600)
          throw std::runtime_error("body cartridge_rpm must be 100, 200 or 600"+where);
        if(body.efficiency<=0||body.efficiency>1)throw std::runtime_error("body efficiency must be in (0, 1]"+where);
        const double output=body.output_per_motor_rev;
        if(!std::isfinite(output)||output==0)throw std::runtime_error("body output_per_motor_rev must be finite and nonzero"+where);
        if(body.joint=="hinge"&&std::abs(output)>20)
          throw std::runtime_error("body output_per_motor_rev above 20 joint turns per motor turn is not a gearbox"+where);
        if(body.joint=="slide"&&std::abs(output)>1)
          throw std::runtime_error("body output_per_motor_rev above 1 m of travel per motor turn is not a drive"+where);
        if(!std::isfinite(body.reflected_inertia)||body.reflected_inertia<0||body.reflected_inertia>1000)
          throw std::runtime_error("body reflected_inertia must be finite and in [0, 1000]"+where);
        for(double gain:{body.hold_kp,body.hold_kd})
          if(!std::isfinite(gain)||gain<0||gain>10000)throw std::runtime_error("body hold gains must be finite and in [0, 10000]"+where);
        // A mechanism that cannot lift its own weight through its whole travel is a
        // mistyped ratio, not a robot. Checked at the worst case, which for a hinge
        // is horizontal and for a slide is straight up against gravity.
        if(body.motor_power_w!=11&&body.motor_power_w!=5.5)throw std::runtime_error("body motor_power_w must be 11 or 5.5"+where);
        if(body.motor_power_w==5.5&&body.cartridge_rpm!=200)
          throw std::runtime_error("a 5.5 W motor runs at a fixed 200 rpm; body cartridge_rpm must be 200"+where);
        const double stall=body.motors*motor_stall_nm(body.cartridge_rpm,body.motor_power_w)*body.efficiency;
        const double reach=std::max({std::abs(body.com_offset_m[0]),std::abs(body.com_offset_m[1]),std::abs(body.com_offset_m[2])});
        if(body.joint=="hinge"){
          const double available=stall/std::abs(output);
          if(available<body.mass_kg*gravity_m_s2*reach)
            throw std::runtime_error("this joint's stall torque cannot hold its own mass at full reach; check motors, cartridge or output_per_motor_rev"+where);
        }else{
          const double available=stall*2*3.14159265358979323846/std::abs(output);
          if(available<body.mass_kg*gravity_m_s2)
            throw std::runtime_error("this joint's stall force cannot hold its own mass; check motors, cartridge or output_per_motor_rev"+where);
        }
      }
    }
    if(mass_kg-double(wheels.size())*wheel_mass_kg-(lift.enabled?lift.carriage_mass_kg:0)-body_mass<=.05)
      throw std::runtime_error("wheels, carriage and bodies must leave positive chassis mass");
    // Parent chains and joint links are both walked, because either can be made to
    // point at itself and MuJoCo would take a body that is its own parent as a
    // model with no root, which compiles into a robot with no chassis.
    for(const auto& body:bodies){
      std::set<std::string> seen{body.name};
      std::string parent=body.parent;
      while(parent!="chassis"){
        const auto next=std::find_if(bodies.begin(),bodies.end(),[&](const auto& b){return b.name==parent;});
        if(next==bodies.end())throw std::runtime_error("body '"+body.name+"' has parent '"+parent+"', which is neither chassis nor another body");
        if(!seen.insert(parent).second)throw std::runtime_error("body parent chain contains a cycle at '"+parent+"'");
        parent=next->parent;
      }
      if(body.linked_to.empty())continue;
      {
        // Same-kind links (hinge to hinge, slide to slide) are gear ratios. A hinge
        // following a slide, or the reverse, is radians per metre: a 19 mm sprocket
        // turns 52 rad per metre of lift, so that pairing gets a wider range.
        const auto leader=std::find_if(bodies.begin(),bodies.end(),[&](const auto& b){return b.name==body.linked_to;});
        const bool mixed=leader!=bodies.end()&&leader->joint!=body.joint;
        const double low=mixed?.001:.05,high=mixed?1000.:20.;
        if(!body.link_polynomial.empty()){
          if(body.link_polynomial.size()<2||body.link_polynomial.size()>5)
            throw std::runtime_error("body link_polynomial needs 2 to 5 coefficients: "+body.name);
          for(double c:body.link_polynomial)if(!std::isfinite(c)||std::abs(c)>1000)
            throw std::runtime_error("body link_polynomial coefficients must be finite and within +/-1000: "+body.name);
          // The follower must start where the link puts it, or the solver snaps it there.
          if(leader!=bodies.end()){
            const double x=leader->start*(leader->joint=="slide"?1:3.14159265358979323846/180);
            double y=0,power=1;for(double c:body.link_polynomial){y+=c*power;power*=x;}
            const double start=body.start*(body.joint=="slide"?1:3.14159265358979323846/180);
            if(std::abs(y-start)>(body.joint=="slide"?.001:.0175))
              throw std::runtime_error("body start disagrees with its link_polynomial at the leader's start: "+body.name);
          }
        }
        else if(!std::isfinite(body.link_ratio)||std::abs(body.link_ratio)<low||std::abs(body.link_ratio)>high)
          throw std::runtime_error(mixed?"body link_ratio between a hinge and a slide must be in [0.001, 1000] rad per metre: "+body.name
                                        :"body link_ratio magnitude must be in [0.05, 20]: "+body.name);
      }
      std::set<std::string> visited{body.name};
      const BodySpec* current=&body;
      while(!current->linked_to.empty()){
        const auto source=std::find_if(bodies.begin(),bodies.end(),[&](const auto& b){return b.name==current->linked_to;});
        if(source==bodies.end())throw std::runtime_error("body linked_to names a missing body: "+current->linked_to);
        if(source->joint=="fixed")throw std::runtime_error("body '"+body.name+"' links to '"+source->name+"', which has no joint");
        if(!visited.insert(source->name).second)throw std::runtime_error("body joint links contain a cycle at '"+source->name+"'");
        current=&*source;
      }
      if(!body.command.empty())
        throw std::runtime_error("body '"+body.name+"' is both linked to another joint and driven; a linked joint follows, it is not commanded");
    }
    // --- controller bindings ----------------------------------------------------
    std::set<std::string> commanded;
    for(const auto& body:bodies)if(!body.command.empty())commanded.insert(body.command);
    std::set<std::vector<std::string>> chords;
    std::set<int> action_keys;
    for(const auto& binding:controls.actions){
      if(binding.action.empty())throw std::runtime_error("each controls.actions entry must name an action");
      if(!commanded.count(binding.action))
        throw std::runtime_error("controls.actions binds '"+binding.action+"', which no body answers to");
      if(!binding.axis.empty()){
        static const std::set<std::string> axes{"left_x","left_y","right_x","right_y","trigger_l","trigger_r"};
        if(!axes.count(binding.axis))
          throw std::runtime_error("action axis must be left_x, left_y, right_x, right_y, trigger_l or trigger_r: "+binding.axis);
        if(!binding.buttons.empty())
          throw std::runtime_error("action '"+binding.action+"' names both an axis and buttons; a proportional "
            "axis and an on/off button are two different intents for one action, so choose one");
        if(binding.latch)
          throw std::runtime_error("action '"+binding.action+"' is both an axis and a latched pose; an axis is "
            "how hard to run, not where to stop");
        if(!std::isfinite(binding.deadband)||binding.deadband<0||binding.deadband>=1)
          throw std::runtime_error("action deadband must be in [0, 1): "+binding.action);
      }
      if(binding.buttons.empty()&&binding.key==0&&binding.axis.empty())
        throw std::runtime_error("action '"+binding.action+"' has neither a button, a key nor an axis, so nothing can drive it");
      if(binding.buttons.size()>3)throw std::runtime_error("a button chord of more than three buttons is not playable: "+binding.action);
      std::set<std::string> unique;
      for(const auto& button:binding.buttons){
        // The twelve a V5 Controller actually has. Start and Back are deliberately
        // not here even though a desktop gamepad has them and the app's own
        // brake/reset/pause/recenter may use them: a mechanism bound to a button the
        // real controller does not have works in practice and cannot exist on the
        // robot, which is the opposite of what this simulator is for.
        static const std::set<std::string> valid{"a","b","x","y","l1","r1","l2","r2","up","down","left","right"};
        if(!valid.count(button))throw std::runtime_error("action button must be one a V5 Controller has "
          "-- a, b, x, y, l1, r1, l2, r2 or a d-pad direction -- and not '"+button+"'");
        if(!unique.insert(button).second)throw std::runtime_error("an action chord repeats the button '"+button+"'");
      }
      if(!binding.buttons.empty()){
        std::vector<std::string> sorted(unique.begin(),unique.end());
        if(!chords.insert(sorted).second)
          throw std::runtime_error("two actions are bound to the same button combination, so neither could win");
      }
      if(binding.key){
        if(binding.key<'A'||binding.key>'Z')throw std::runtime_error("an action key must be one uppercase A-Z character");
        if(!action_keys.insert(binding.key).second)throw std::runtime_error("two actions share a keyboard key");
        if(std::string("PNRBCOFVTMY").find(static_cast<char>(binding.key))!=std::string::npos)
          throw std::runtime_error("action key conflicts with a reserved app control: P,N,R,B,C,O,F,V,T,M,Y");
        for(int key:drive_keys)if(key==binding.key)throw std::runtime_error("an action key repeats a drive key");
      }
      if(!std::isfinite(binding.value)||binding.value==0||std::abs(binding.value)>1)
        throw std::runtime_error("action value must be finite and in [-1,0) or (0,1]: "+binding.action);
      if(binding.latch){
        const auto driven=std::find_if(bodies.begin(),bodies.end(),
          [&](const auto& b){return b.command==binding.action;});
        if(!std::isfinite(binding.target)||binding.target<driven->min||binding.target>driven->max)
          throw std::runtime_error("latched action target lies outside the joint's measured travel: "+binding.action);
        // A latch asks for a pose and expects it to be kept. A joint with hold off
        // keeps nothing, so the request would be accepted and quietly do nothing --
        // the exact failure this format exists to prevent. A free-spinning roller
        // has no pose to ask for; jog it instead.
        if(!driven->hold)
          throw std::runtime_error("action '"+binding.action+"' is latched to a pose, but body '"
            +driven->name+"' has hold off and cannot keep one; use a jog, or turn hold on");
      }
    }
    // A mechanism the driver cannot reach is the single most common way an import
    // looks finished and is not, so it is refused rather than reported.
    for(const auto& name:commanded)
      if(std::none_of(controls.actions.begin(),controls.actions.end(),
                      [&](const auto& b){return b.action==name;}))
        throw std::runtime_error("body command '"+name+"' has no controls.actions binding, so no driver input reaches it");
  }
  if(odometry.enabled){
    if(!std::isfinite(odometry.update_hz)||odometry.update_hz<=0||odometry.update_hz>1000)
      throw std::runtime_error("sensors.odometry.update_hz must be in (0, 1000]");
    if(odometry.update_hz>1/timestep_s)
      throw std::runtime_error("sensors.odometry.update_hz cannot exceed the physics rate");
    if(odometry.use_imu_heading&&!imu.enabled)
      throw std::runtime_error("sensors.odometry.use_imu_heading needs sensors.imu enabled");
  }
  if(provisional.size()>32)throw std::runtime_error("provisional supports at most 32 named parameters");
  for(const auto& entry:provisional)
    if(entry.empty()||entry.size()>64)throw std::runtime_error("each provisional entry must name a parameter in 1..64 characters");
  if(visual_meshes.size()>96)throw std::runtime_error("visual_meshes supports at most 96 meshes");
  std::uintmax_t total_bytes=0;
  for(const auto& mesh:visual_meshes){
    const bool roller=roller_names.count(mesh.body)!=0;
    const bool imported=std::any_of(bodies.begin(),bodies.end(),[&](const auto& b){return b.name==mesh.body;});
    const bool stage=mesh.body.rfind("lift_stage",0)==0 && mesh.body.size()==11 && mesh.body[10]>='1' && mesh.body[10]<='7';
    if(mesh.body!="chassis" && mesh.body!="field" && mesh.body!="lift" && mesh.body!="claw" && mesh.body!="wrist_mount" && !stage && !roller && !imported &&
       !(mesh.body.size()==6 && mesh.body.rfind("wheel",0)==0 && mesh.body[5]>='0' && static_cast<size_t>(mesh.body[5]-'0')<wheels.size()))
      throw std::runtime_error("visual mesh body '"+mesh.body+"' is not a body of this robot: expected chassis, field, wheel0..wheelN, a name from `bodies`, or the built-in lift, claw, wrist_mount, lift_stage1..7 and roller bodies");
    // These only speak about the built-in mechanism. An imported robot may well
    // have a body of its own called "lift", and once `bodies` declares one the
    // mesh belongs to that body rather than to a mechanism the profile does not have.
    if(!imported){
      if((mesh.body=="lift"||stage) && !lift.enabled)
        throw std::runtime_error("visual mesh names a lift body, but the profile has no lift mechanism");
      if((mesh.body=="claw"||mesh.body=="wrist_mount") && !claw.enabled)
        throw std::runtime_error("visual mesh names the claw, but the profile has no claw mechanism");
      if(stage && static_cast<int>(mesh.body[10]-'0') >= lift.channels)
        throw std::runtime_error("visual mesh names a lift stage beyond mechanisms.lift.channels");
    }
    for(double value:mesh.scale)if(!std::isfinite(value)||value<=0||value>100)throw std::runtime_error("visual mesh scale must be finite and in (0,100]");
    for(double value:mesh.position_m)if(!std::isfinite(value)||std::abs(value)>100)throw std::runtime_error("visual mesh position_m must be finite and within +/-100 m");
    for(double value:mesh.rotation_deg)if(!std::isfinite(value))throw std::runtime_error("visual mesh rotation_deg must be finite");
    for(double value:mesh.rgba)if(!std::isfinite(value)||value<0||value>1)throw std::runtime_error("visual mesh rgba must be within [0,1]");
    if(mesh.material!="aluminum"&&mesh.material!="rubber"&&mesh.material!="polymer"&&mesh.material!="acrylic")
      throw std::runtime_error("visual mesh material must be aluminum, rubber, polymer or acrylic");
    if(asset_root.empty())throw std::runtime_error("visual mesh asset_root must be the profile directory");
    const auto root=std::filesystem::canonical(asset_root);
    const auto candidate=std::filesystem::canonical(mesh.file);
    const auto match=std::mismatch(root.begin(),root.end(),candidate.begin(),candidate.end());
    if(match.first!=root.end())throw std::runtime_error("visual mesh path escapes profile directory: "+mesh.file.string());
    auto extension=candidate.extension().string();
    std::transform(extension.begin(),extension.end(),extension.begin(),[](unsigned char v){return static_cast<char>(std::tolower(v));});
    if(extension!=".obj" && extension!=".stl")throw std::runtime_error("visual mesh must be OBJ or STL; export STEP offline first");
    if(!std::filesystem::is_regular_file(candidate))throw std::runtime_error("visual mesh must be a regular file");
    const auto bytes=std::filesystem::file_size(candidate);total_bytes+=bytes;
    if(bytes==0 || bytes>64*1024*1024 || total_bytes>128*1024*1024)throw std::runtime_error("visual meshes limited to 64 MiB each and 128 MiB total");
  }
}
Config load_config(const std::filesystem::path& path, bool omit_visual_meshes) {
  try {
    std::ifstream stream(path);
    if (!stream) throw std::runtime_error("could not open file");
    const auto j = nlohmann::json::parse(stream);
    if(!j.is_object())throw std::runtime_error("a profile must be a JSON object");
    // A misspelled key used to be ignored in silence, so an author could set a
    // value, see it have no effect, and have no way to tell that nothing had read
    // it. For a project whose whole discipline is knowing which numbers are real,
    // that is the worst possible failure mode, so every top-level key must be one
    // the parser actually reads. Keys beginning with an underscore are the
    // documented exception: they are notes for people, and nothing reads them.
    static const std::set<std::string> understood{
      "bearing_drag_nm_per_rad_s","bodies","brake","cad_preview","camera","chassis_inertia_kg_m2",
      "code_reference","collision_boxes","collision_friction","com_offset_m","contact_response","contact_time_s",
      "control_period_s","controls","drive_friction","drive_keys","drive_response","drivetrain_type","efficiency",
      "external_ratio","field_file","field_side_m","free_speed_rpm","gravity_m_s2","height_m",
      "input_scale","keep_upright","length_m","mass_kg","max_torque_nm","mechanism_keys",
      "mechanisms","model_cache","motors","name","nominal_voltage_v","physics","physics_threads",
      "provisional","reflected_inertia_kg_m2","resistance_speed_m_s","roller_friction",
      "roller_slip_speed_m_s","rollers","rolling_resistance","schema_version","sensors",
      "sleep_tolerance","slip_speed_m_s","stall_torque_nm","start_heading_deg","start_x_m",
      "start_y_m","start_z_m","supply_voltage_v","timestep_s","visual_meshes","wall_height_m",
      "wall_thickness_m","wheel_axial_inertia_kg_m2","wheel_mass_kg","wheel_offset_z_m",
      "wheel_radial_inertia_kg_m2","wheel_radius_m","wheel_width_m","wheels","width_m"};
    for(const auto& entry:j.items()){
      const auto& key=entry.key();
      if(!key.empty()&&key.front()=='_')continue;
      if(!understood.count(key))
        throw std::runtime_error("unknown profile key '"+key+"'; prefix a note with _ or correct the spelling");
    }
    if (!j.at("schema_version").is_number_integer() || j.at("schema_version").get<int>() != 1)
      throw std::runtime_error("unsupported schema_version; expected integer 1");
    Config c;
    c.physics=j.value("physics",c.physics);
    if(c.physics!="detailed"&&c.physics!="standard")throw std::runtime_error("physics must be \"detailed\" or \"standard\"");
    const bool standard=c.physics=="standard";
    // Standard physics owns these: one shared value for every robot, so no
    // profile can quietly tune them. Setting one is an error, not an override.
    if(standard)for(const char* key:{"bearing_drag_nm_per_rad_s","collision_friction","drive_friction","efficiency",
        "max_torque_nm","nominal_voltage_v","reflected_inertia_kg_m2","resistance_speed_m_s","roller_friction",
        "roller_slip_speed_m_s","rolling_resistance","slip_speed_m_s","stall_torque_nm","supply_voltage_v",
        "wheel_axial_inertia_kg_m2","wheel_radial_inertia_kg_m2","timestep_s","control_period_s","contact_time_s",
        "gravity_m_s2"})
      if(j.contains(key))throw std::runtime_error(std::string("physics \"standard\" fixes ")+key+"; remove it from the profile");
    c.drivetrain_type = j.at("drivetrain_type").get<std::string>();
    if (c.drivetrain_type != "x_drive" && c.drivetrain_type != "tank")
      throw std::runtime_error("drivetrain_type must be x_drive or tank");
    c.cad_preview=j.value("cad_preview",false);
    c.asset_root=std::filesystem::canonical(path).parent_path();
    c.name = j.at("name").get<std::string>();
    if(j.contains("camera")) {
      const auto& v=j.at("camera");
      if(!v.is_object())throw std::runtime_error("camera must be an object");
      c.camera.distance_m=v.value("distance_m",c.camera.distance_m);
      c.camera.elevation_deg=v.value("elevation_deg",c.camera.elevation_deg);
      c.camera.target_height_m=v.value("target_height_m",c.camera.target_height_m);
      c.camera.lookahead_m=v.value("lookahead_m",c.camera.lookahead_m);
      c.camera.smoothing_s=v.value("smoothing_s",c.camera.smoothing_s);
      if(v.contains("avoid_obstructions")){
        if(!v.at("avoid_obstructions").is_boolean())throw std::runtime_error("camera.avoid_obstructions must be a boolean");
        c.camera.avoid_obstructions=v.at("avoid_obstructions").get<bool>();
      }
      c.camera.min_distance_m=v.value("min_distance_m",c.camera.min_distance_m);
      c.camera.clearance_m=v.value("clearance_m",c.camera.clearance_m);
    }
    if (c.name.empty() || c.name.size() > 80) throw std::runtime_error("name must contain 1..80 characters");
#define GET(key) c.key = j.at(#key).get<double>()
// Under standard physics a key that is not a property of the robot itself takes
// the shared default; constants rejected above are filled in after parsing.
#define OPT(key,fallback) c.key = standard ? j.value(#key,double(fallback)) : j.at(#key).get<double>()
    GET(mass_kg); GET(width_m); GET(length_m); GET(height_m); GET(wheel_radius_m); GET(wheel_width_m);
    OPT(wheel_mass_kg,.12);
    if(!standard){GET(wheel_axial_inertia_kg_m2); GET(wheel_radial_inertia_kg_m2); GET(reflected_inertia_kg_m2);}
    if(j.contains("physics_threads")&&!j.at("physics_threads").is_number_integer())throw std::runtime_error("physics_threads must be an integer");
    c.physics_threads=j.value("physics_threads",1);
    if(j.contains("model_cache")&&!j.at("model_cache").is_boolean())throw std::runtime_error("model_cache must be a boolean");
    c.model_cache=j.value("model_cache",true);
    c.keep_upright=j.value("keep_upright",false);
    if(j.contains("sleep_tolerance")&&!j.at("sleep_tolerance").is_number())throw std::runtime_error("sleep_tolerance must be a number");
    c.sleep_tolerance=j.value("sleep_tolerance",c.sleep_tolerance);
    GET(wheel_offset_z_m);
    OPT(field_side_m,3.6576); OPT(wall_height_m,.2); OPT(wall_thickness_m,.04);
    if(standard){
      c.timestep_s=.002; c.control_period_s=.01; c.contact_time_s=.01; c.gravity_m_s2=9.81;
      c.collision_friction=.4; c.nominal_voltage_v=c.supply_voltage_v=12;
      c.efficiency=.85; c.bearing_drag_nm_per_rad_s=.001;
      c.drive_friction=.9; c.roller_friction=.035; c.slip_speed_m_s=.12; c.roller_slip_speed_m_s=.06;
      c.rolling_resistance=.012; c.resistance_speed_m_s=.05;
      c.free_speed_rpm=j.value("free_speed_rpm",0.); // Taken from the drive motors below when absent.
    } else {
      GET(timestep_s); GET(control_period_s); GET(contact_time_s); GET(gravity_m_s2); GET(collision_friction);
      GET(nominal_voltage_v); GET(supply_voltage_v); GET(free_speed_rpm); GET(stall_torque_nm);
      GET(max_torque_nm); GET(efficiency); GET(bearing_drag_nm_per_rad_s);
      GET(drive_friction); GET(roller_friction); GET(slip_speed_m_s); GET(roller_slip_speed_m_s);
      GET(rolling_resistance); GET(resistance_speed_m_s);
    }
    GET(external_ratio);
    if(j.contains("drive_response")){
      // Fitted drivetrain response (Step 3). Allowed under standard physics too: it is
      // a calibration with a stated source, not a quiet edit of a shared constant.
      const auto& v=j.at("drive_response");
      if(!v.is_object())throw std::runtime_error("drive_response must be an object");
      static const std::set<std::string> fields{"source","torque_scale","free_speed_scale","friction_torque_nm",
        "viscous_drag_nm_per_rad_s","brake_scale","command_delay_s","side_balance","yaw_inertia_scale"};
      for(const auto& item:v.items()){
        if(!item.key().empty()&&item.key().front()=='_')continue;
        if(!fields.count(item.key()))throw std::runtime_error("unknown drive_response key '"+item.key()+"'");
        if(item.key()!="source"&&!item.value().is_number())
          throw std::runtime_error("drive_response."+item.key()+" must be a number");
      }
      if(!v.contains("source")||!v.at("source").is_string())
        throw std::runtime_error("drive_response.source must say where the values came from (a string)");
      auto& d=c.drive_response;
      d.present=true;
      d.source=v.at("source").get<std::string>();
      d.torque_scale=v.value("torque_scale",d.torque_scale);
      d.free_speed_scale=v.value("free_speed_scale",d.free_speed_scale);
      d.friction_torque_nm=v.value("friction_torque_nm",d.friction_torque_nm);
      d.viscous_drag_nm_per_rad_s=v.value("viscous_drag_nm_per_rad_s",d.viscous_drag_nm_per_rad_s);
      d.brake_scale=v.value("brake_scale",d.brake_scale);
      d.command_delay_s=v.value("command_delay_s",d.command_delay_s);
      d.side_balance=v.value("side_balance",d.side_balance);
      d.yaw_inertia_scale=v.value("yaw_inertia_scale",d.yaw_inertia_scale);
    }
    if(j.contains("contact_response")){
      // Fitted contact calibration (Step 4). Each value present overrides the base
      // value, which stays the uncalibrated reference in the profile file.
      const auto& v=j.at("contact_response");
      if(!v.is_object())throw std::runtime_error("contact_response must be an object");
      static const std::set<std::string> fields{"source","drive_friction","roller_friction","slip_speed_m_s",
        "roller_slip_speed_m_s","rolling_resistance","wall_friction"};
      for(const auto& item:v.items()){
        if(!item.key().empty()&&item.key().front()=='_')continue;
        if(!fields.count(item.key()))throw std::runtime_error("unknown contact_response key '"+item.key()+"'");
        if(item.key()!="source"&&!item.value().is_number())
          throw std::runtime_error("contact_response."+item.key()+" must be a number");
      }
      if(!v.contains("source")||!v.at("source").is_string())
        throw std::runtime_error("contact_response.source must say where the values came from (a string)");
      auto& k=c.contact_response;
      k.present=true;
      k.source=v.at("source").get<std::string>();
      const auto read=[&](const char* key,std::optional<double>& into){if(v.contains(key))into=v.at(key).get<double>();};
      read("drive_friction",k.drive_friction); read("roller_friction",k.roller_friction);
      read("slip_speed_m_s",k.slip_speed_m_s); read("roller_slip_speed_m_s",k.roller_slip_speed_m_s);
      read("rolling_resistance",k.rolling_resistance); read("wall_friction",k.wall_friction);
      if(k.drive_friction)c.drive_friction=*k.drive_friction;
      if(k.roller_friction)c.roller_friction=*k.roller_friction;
      if(k.slip_speed_m_s)c.slip_speed_m_s=*k.slip_speed_m_s;
      if(k.roller_slip_speed_m_s)c.roller_slip_speed_m_s=*k.roller_slip_speed_m_s;
      if(k.rolling_resistance)c.rolling_resistance=*k.rolling_resistance;
    }
    OPT(start_x_m,0); OPT(start_y_m,0); OPT(start_z_m,.14); OPT(start_heading_deg,0); OPT(input_scale,.65);
#undef OPT
#undef GET
    c.brake = standard ? j.value("brake",true) : j.at("brake").get<bool>();
    if(j.contains("field_file")){
      const auto text=j.at("field_file").get<std::string>();
      const std::filesystem::path relative(text);
      if(text.empty()||text.find('\0')!=std::string::npos||relative.is_absolute())
        throw std::runtime_error("field_file must be a relative path beneath the profile directory");
      for(const auto& part:relative)if(part=="..")throw std::runtime_error("field_file cannot use '..'");
      c.field_file=c.asset_root/relative;
      const auto root=std::filesystem::canonical(c.asset_root);
      const auto candidate=std::filesystem::canonical(c.field_file);
      const auto match=std::mismatch(root.begin(),root.end(),candidate.begin(),candidate.end());
      if(match.first!=root.end())throw std::runtime_error("field_file escapes the profile directory");
      c.field=load_field(candidate);c.has_field=true;
    }
    if(j.contains("sensors")){
      const auto& sensors=j.at("sensors");
      if(!sensors.is_object())throw std::runtime_error("sensors must be an object");
      if(sensors.contains("imu")){
        const auto& v=sensors.at("imu");auto& imu=c.imu;
        imu.enabled=v.value("enabled",true);
        imu.port=v.value("port",imu.port);
        imu.update_hz=v.value("update_hz",imu.update_hz);
        imu.noise_deg=v.value("noise_deg",imu.noise_deg);
        imu.drift_deg_per_s=v.value("drift_deg_per_s",imu.drift_deg_per_s);
        imu.calibrate_s=v.value("calibrate_s",imu.calibrate_s);
        imu.seed=v.value("seed",imu.seed);
        imu.mounted_upside_down=v.value("mounted_upside_down",imu.mounted_upside_down);
      }
      if(sensors.contains("rotation")){
        const auto& list=sensors.at("rotation");
        if(!list.is_array())throw std::runtime_error("sensors.rotation must be an array of tracking wheels");
        for(const auto& v:list){
          if(!v.is_object())throw std::runtime_error("each sensors.rotation entry must be an object");
          for(const auto& [key,_]:v.items())
            if(key!="port"&&key!="x_m"&&key!="y_m"&&key!="angle_deg"&&key!="diameter_m"&&key!="_note")
              throw std::runtime_error("unknown sensors.rotation key: "+key);
          for(const char* key:{"port","x_m","y_m","diameter_m"})
            if(!v.contains(key))throw std::runtime_error(std::string("sensors.rotation entry needs ")+key);
          RotationSensorConfig sensor;
          sensor.port=v.at("port").get<int>();sensor.x_m=v.at("x_m").get<double>();sensor.y_m=v.at("y_m").get<double>();
          sensor.angle_deg=v.value("angle_deg",sensor.angle_deg);sensor.diameter_m=v.at("diameter_m").get<double>();
          c.rotation_sensors.push_back(sensor);
        }
      }
      if(sensors.contains("odometry")){
        const auto& v=sensors.at("odometry");auto& odometry=c.odometry;
        odometry.enabled=v.value("enabled",true);
        odometry.update_hz=v.value("update_hz",odometry.update_hz);
        odometry.use_imu_heading=v.value("use_imu_heading",odometry.use_imu_heading);
      }
    }
    if(j.contains("mechanisms")){
      const auto& m=j.at("mechanisms");
      if(!m.is_object())throw std::runtime_error("mechanisms must be an object");
      // Mechanism losses are shared constants under standard physics, like the drive's.
      static const std::pair<const char*,const char*> mechanism_constants[]{
        {"lift","efficiency"},{"lift","damping_n_s_m"},{"claw","efficiency"},{"claw","damping_nm_s"}};
      if(standard)for(const auto& [name,key]:mechanism_constants)if(m.contains(name)&&m.at(name).contains(key))
        throw std::runtime_error(std::string("physics \"standard\" fixes mechanisms.")+name+"."+key+"; remove it from the profile");
      if(m.contains("lift")){
        const auto& v=m.at("lift");auto& lift=c.lift;lift.enabled=v.value("enabled",true);
        lift.motors=v.value("motors",lift.motors);lift.cartridge_rpm=v.value("cartridge_rpm",lift.cartridge_rpm);
        lift.gear_ratio=v.value("gear_ratio",lift.gear_ratio);lift.spool_radius_m=v.value("spool_radius_m",lift.spool_radius_m);
        lift.stage_multiplier=v.value("stage_multiplier",lift.stage_multiplier);lift.travel_m=v.value("travel_m",lift.travel_m);
        lift.stage_mass_kg=v.value("stage_mass_kg",lift.stage_mass_kg);
        if(v.contains("stage_size_m"))lift.stage_size_m=v.at("stage_size_m").get<std::array<double,3>>();
        if(v.contains("stage_com_offset_m"))lift.stage_com_offset_m=v.at("stage_com_offset_m").get<std::array<double,3>>();
        if(v.contains("inertia_size_m"))lift.inertia_size_m=v.at("inertia_size_m").get<std::array<double,3>>();
        if(v.contains("com_offset_m"))lift.com_offset_m=v.at("com_offset_m").get<std::array<double,3>>();
        lift.carriage_mass_kg=v.value("carriage_mass_kg",lift.carriage_mass_kg);lift.efficiency=v.value("efficiency",lift.efficiency);
        lift.damping_n_s_m=v.value("damping_n_s_m",lift.damping_n_s_m);lift.channels=v.value("channels",lift.channels);
        lift.hold_kp_v_per_m=v.value("hold_kp_v_per_m",lift.hold_kp_v_per_m);
        lift.hold_kd_v_per_m_s=v.value("hold_kd_v_per_m_s",lift.hold_kd_v_per_m_s);
        if(v.contains("position_m"))lift.position_m=v.at("position_m").get<std::array<double,3>>();
        if(v.contains("size_m"))lift.size_m=v.at("size_m").get<std::array<double,3>>();
        for(const char* key:{"collision_boxes","stage_collision_boxes"})if(v.contains(key)){
          const auto& boxes=v.at(key);if(!boxes.is_array()||boxes.size()>8)
            throw std::runtime_error("lift collision boxes must be arrays of at most 8 proxies");
          auto& target=std::string(key)=="collision_boxes"?lift.collision_boxes:lift.stage_collision_boxes;
          for(const auto& box:boxes)target.push_back({box.at("size_m").get<std::array<double,3>>(),box.at("position_m").get<std::array<double,3>>(),box.value("heading_deg",0.)});
        }
      }
      if(m.contains("claw")){
        const auto& v=m.at("claw");auto& claw=c.claw;claw.enabled=v.value("enabled",true);
        claw.reach_extension_m=v.value("reach_extension_m",0.);
        claw.motors=v.value("motors",claw.motors);claw.cartridge_rpm=v.value("cartridge_rpm",claw.cartridge_rpm);
        claw.gear_ratio=v.value("gear_ratio",claw.gear_ratio);claw.mass_kg=v.value("mass_kg",claw.mass_kg);
        claw.efficiency=v.value("efficiency",claw.efficiency);claw.length_m=v.value("length_m",claw.length_m);
        claw.width_m=v.value("width_m",claw.width_m);claw.damping_nm_s=v.value("damping_nm_s",claw.damping_nm_s);
        claw.min_angle_deg=v.value("min_angle_deg",claw.min_angle_deg);claw.max_angle_deg=v.value("max_angle_deg",claw.max_angle_deg);
        claw.start_angle_deg=v.value("start_angle_deg",claw.min_angle_deg);
        claw.intake_reach_m=v.value("intake_reach_m",claw.intake_reach_m);
        claw.feed_reach_m=v.value("feed_reach_m",claw.feed_reach_m);
        claw.feed_speed_m_s=v.value("feed_speed_m_s",claw.feed_speed_m_s);
        claw.feed_force_n=v.value("feed_force_n",claw.feed_force_n);claw.hold_force_n=v.value("hold_force_n",claw.hold_force_n);
        claw.capacity=v.value("capacity",claw.capacity);
        claw.floor_intake_direction=v.value("floor_intake_direction",1);
        if(v.contains("collision_boxes")){
          const auto& boxes=v.at("collision_boxes");
          if(!boxes.is_array()||boxes.size()>16)throw std::runtime_error("claw.collision_boxes must be an array of at most 16 proxies");
          for(const auto& box:boxes)claw.collision_boxes.push_back({box.at("size_m").get<std::array<double,3>>(),box.at("position_m").get<std::array<double,3>>(),box.value("heading_deg",0.)});
        }
        if(v.contains("collision_aperture")){
          const auto& a=v.at("collision_aperture");
          claw.aperture_radius_m=a.at("radius_m").get<double>();
          claw.aperture_frame={a.at("size_m").get<std::array<double,3>>(),a.at("position_m").get<std::array<double,3>>()};
          if(claw.aperture_radius_m<=0)throw std::runtime_error("collision_aperture radius_m must be positive");
        }
        if(v.contains("grip_position_m"))claw.grip_position_m=v.at("grip_position_m").get<std::array<double,3>>();
        if(v.contains("position_m"))claw.position_m=v.at("position_m").get<std::array<double,3>>();
      }
    }
    if(j.contains("rollers"))for(const auto& entry:j.at("rollers")){
      RollerConfig roller;roller.name=entry.at("name").get<std::string>();roller.parent=entry.at("parent").get<std::string>();
      roller.command=entry.at("command").get<std::string>();roller.position_m=entry.at("position_m").get<std::array<double,3>>();
      roller.radius_m=entry.value("radius_m",roller.radius_m);roller.width_m=entry.value("width_m",roller.width_m);
      roller.mass_kg=entry.value("mass_kg",roller.mass_kg);roller.cartridge_rpm=entry.value("cartridge_rpm",roller.cartridge_rpm);
        roller.reversed=entry.value("reversed",false);
        roller.linked_to=entry.value("linked_to",std::string{});roller.chain_ratio=entry.value("chain_ratio",1.);
        c.rollers.push_back(roller);
    }
    if(j.contains("bodies")){
      const auto& entries=j.at("bodies");
      if(!entries.is_array())throw std::runtime_error("bodies must be an array");
      if(entries.size()>24)throw std::runtime_error("bodies supports at most 24 moving parts");
      for(const auto& entry:entries){
        if(!entry.is_object())throw std::runtime_error("each bodies entry must be an object");
        if(standard)for(const char* key:{"efficiency","damping","reflected_inertia"})if(entry.contains(key))
          throw std::runtime_error(std::string("physics \"standard\" fixes body ")+key+"; remove it from the profile");
        static const std::set<std::string> understood_body{"axis","cartridge_rpm","collision_boxes","collision_cylinders",
          "com_offset_m","command","damping","efficiency","hold","hold_kd","hold_kp","inertia_size_m",
          "joint","link_ratio","linked_to","mass_kg","max","min","motors","name","output_per_motor_rev","actuator","pneumatic_force",
          "parent","pivot_m","reflected_inertia","rest_rotation_deg","start","motor_power_w","continuous",
          "ratchet_from","ratchet_direction","ratchet_backdrive","series_stiffness","spool","link_polynomial","adi_port"};
        for(const auto& field:entry.items()){
          if(!field.key().empty()&&field.key().front()=='_')continue;
          if(!understood_body.count(field.key()))
            throw std::runtime_error("unknown key '"+field.key()+"' in a bodies entry; prefix a note with _ or correct the spelling");
        }
        BodySpec body;
        body.name=entry.at("name").get<std::string>();
        body.parent=entry.value("parent",body.parent);
        body.joint=entry.value("joint",body.joint);
        if(entry.contains("axis"))body.axis=entry.at("axis").get<std::array<double,3>>();
        if(entry.contains("pivot_m"))body.pivot_m=entry.at("pivot_m").get<std::array<double,3>>();
        if(entry.contains("rest_rotation_deg"))body.rest_rotation_deg=entry.at("rest_rotation_deg").get<std::array<double,3>>();
        body.min=entry.value("min",0.);body.max=entry.value("max",0.);
        body.start=entry.value("start",body.min);
        body.mass_kg=entry.value("mass_kg",0.);
        if(entry.contains("com_offset_m"))body.com_offset_m=entry.at("com_offset_m").get<std::array<double,3>>();
        if(entry.contains("inertia_size_m"))body.inertia_size_m=entry.at("inertia_size_m").get<std::array<double,3>>();
        if(entry.contains("collision_boxes")){
          const auto& boxes=entry.at("collision_boxes");
          if(!boxes.is_array()||boxes.size()>24)throw std::runtime_error("body collision_boxes must be an array of at most 24 proxies");
          for(const auto& box:boxes){
            body.collision_boxes.push_back({box.at("size_m").get<std::array<double,3>>(),
              box.at("position_m").get<std::array<double,3>>(),box.value("heading_deg",0.)});
            if(box.contains("rotation_deg"))body.collision_boxes.back().rotation_deg=box.at("rotation_deg").get<std::array<double,3>>();
          }
        }
        if(entry.contains("collision_cylinders")){
          const auto& cylinders=entry.at("collision_cylinders");
          if(!cylinders.is_array()||cylinders.size()>8)throw std::runtime_error("body collision_cylinders must be an array of at most 8 proxies");
          for(const auto& cylinder:cylinders){
            for(const auto& key:cylinder.items())if(key.key()!="from_m"&&key.key()!="to_m"&&key.key()!="radius_m"&&key.key().front()!='_')
              throw std::runtime_error("unknown key '"+key.key()+"' in a collision cylinder; expected from_m, to_m and radius_m");
            body.collision_cylinders.push_back({cylinder.at("from_m").get<std::array<double,3>>(),
              cylinder.at("to_m").get<std::array<double,3>>(),cylinder.at("radius_m").get<double>()});
          }
        }
        body.command=entry.value("command",std::string{});
        body.actuator=entry.value("actuator",body.actuator);
        body.pneumatic_force=entry.value("pneumatic_force",body.pneumatic_force);
        body.adi_port=entry.value("adi_port",body.adi_port);
        body.motors=entry.value("motors",body.motors);
        body.cartridge_rpm=entry.value("cartridge_rpm",body.cartridge_rpm);
        body.output_per_motor_rev=entry.value("output_per_motor_rev",body.output_per_motor_rev);
        body.efficiency=entry.value("efficiency",body.efficiency);
        body.damping=entry.value("damping",body.damping);
        body.hold=entry.value("hold",body.hold);
        body.hold_kp=entry.value("hold_kp",body.hold_kp);body.hold_kd=entry.value("hold_kd",body.hold_kd);
        body.reflected_inertia=entry.value("reflected_inertia",0.);
        body.linked_to=entry.value("linked_to",std::string{});
        body.link_ratio=entry.value("link_ratio",body.link_ratio);
        if(entry.contains("link_polynomial")){
          if(entry.contains("link_ratio"))throw std::runtime_error("give link_ratio or link_polynomial, not both: "+body.name);
          body.link_polynomial=entry.at("link_polynomial").get<std::vector<double>>();
        }
        body.motor_power_w=entry.value("motor_power_w",body.motor_power_w);
        body.continuous=entry.value("continuous",false);
        body.ratchet_from=entry.value("ratchet_from",std::string{});
        body.ratchet_direction=entry.value("ratchet_direction",0);
        body.ratchet_backdrive=entry.value("ratchet_backdrive",body.ratchet_backdrive);
        body.series_stiffness=entry.value("series_stiffness",0.);
        if(entry.contains("spool")){
          const auto& spool=entry.at("spool");
          if(!spool.is_object())throw std::runtime_error("body spool must be an object");
          for(const auto& key:spool.items())if(key.key().front()!='_'&&key.key()!="radius_m"&&key.key()!="growth_m_per_turn"&&
              key.key()!="gear_ratio"&&key.key()!="backlash_deg")
            throw std::runtime_error("unknown key '"+key.key()+"' in a body spool; expected radius_m, gear_ratio, growth_m_per_turn, backlash_deg");
          if(entry.contains("output_per_motor_rev"))
            throw std::runtime_error("a spool body takes its travel per motor turn from the spool; remove output_per_motor_rev");
          body.has_spool=true;
          body.spool.radius_m=spool.value("radius_m",0.);
          body.spool.growth_m_per_turn=spool.value("growth_m_per_turn",0.);
          body.spool.gear_ratio=spool.value("gear_ratio",1.);
          body.spool.backlash_deg=spool.value("backlash_deg",0.);
          // Travel per motor turn at the bottom of the winding; armature and limits use it.
          if(body.spool.radius_m>0&&body.spool.gear_ratio>0)body.output_per_motor_rev=2*3.14159265358979323846*body.spool.radius_m/body.spool.gear_ratio;
        }
        // The axis is stored normalised so every downstream consumer -- the MJCF
        // writer, the mapper's rest-pose check and the ratio maths -- reads the same
        // direction regardless of how the CAD stated it.
        const double norm=std::sqrt(body.axis[0]*body.axis[0]+body.axis[1]*body.axis[1]+body.axis[2]*body.axis[2]);
        if(std::isfinite(norm)&&norm>1e-12)for(auto& v:body.axis)v/=norm;
        c.bodies.push_back(std::move(body));
      }
    }
    if(j.contains("motors")){
      const auto& entries=j.at("motors");
      if(!entries.is_array())throw std::runtime_error("motors must be an array");
      for(const auto& entry:entries){
        MotorConfig motor{entry.at("name").get<std::string>(), entry.at("assignment").get<std::string>(),
                          0, entry.value("reversed",false), entry.at("cartridge_rpm").get<double>()};
        // "port": null is a decision not yet made, stated as such; a missing key is still an error.
        const auto& port=entry.at("port");
        if(port.is_null())motor.port_assigned=false;else motor.port=port.get<int>();
        motor.power_w=entry.value("power_w",motor.power_w);
        c.motors.push_back(std::move(motor));
      }
    }
    if(j.contains("controls")){
      const auto& v=j.at("controls");
      if(!v.is_object())throw std::runtime_error("controls must be an object");
      c.controls.device=v.value("device",c.controls.device);
    c.controls.wrist_presets=v.value("wrist_presets",false);
    c.controls.coupled_intakes=v.value("coupled_intakes",false);
      c.controls.field_centric=v.value("field_centric",c.controls.field_centric);
      auto curve=[&](const char* key,DriveCurve& target){
        if(!v.contains(key))return;
        const auto& entry=v.at(key);
        if(!entry.is_object())throw std::runtime_error(std::string("controls.")+key+" must be an object");
        target.deadband=entry.value("deadband",target.deadband);
        target.exponent=entry.value("exponent",target.exponent);
        target.minimum_output=entry.value("minimum_output",target.minimum_output);
      };
      curve("movement_curve",c.controls.movement);curve("rotation_curve",c.controls.rotation);
      if(v.contains("heading_hold")){
        const auto& h=v.at("heading_hold");
        if(!h.is_object())throw std::runtime_error("controls.heading_hold must be an object");
        auto& hold=c.controls.heading_hold;
        hold.enabled=h.value("enabled",hold.enabled);
        hold.kp=h.value("kp",hold.kp);hold.ki=h.value("ki",hold.ki);hold.kd=h.value("kd",hold.kd);
        hold.max_output_counts=h.value("max_output_counts",hold.max_output_counts);
        hold.tolerance_deg=h.value("tolerance_deg",hold.tolerance_deg);
        hold.settle_s=h.value("settle_s",hold.settle_s);
      }
      auto binding=[&](const char* key,AxisBinding& target){
        if(!v.contains(key))return;
        const auto& entry=v.at(key);
        if(!entry.is_object())throw std::runtime_error(std::string("controls.")+key+" must be an object");
        target.axis=entry.value("axis",target.axis);
        target.invert=entry.value("invert",target.invert);
      };
      binding("forward",c.controls.forward);binding("strafe",c.controls.strafe);binding("turn",c.controls.turn);
      if(v.contains("buttons")){
        const auto& b=v.at("buttons");
        if(!b.is_object())throw std::runtime_error("controls.buttons must be an object");
        c.controls.brake=b.value("brake",std::string{});c.controls.reset=b.value("reset",std::string{});
        c.controls.pause=b.value("pause",std::string{});c.controls.recenter=b.value("recenter",std::string{});
        c.controls.lift_up=b.value("lift_up",c.controls.lift_up);c.controls.lift_down=b.value("lift_down",c.controls.lift_down);
        c.controls.claw_up=b.value("claw_up",c.controls.claw_up);c.controls.claw_down=b.value("claw_down",c.controls.claw_down);
        c.controls.intake=b.value("intake",c.controls.intake);c.controls.eject=b.value("eject",c.controls.eject);
        c.controls.grip=b.value("grip",c.controls.grip);c.controls.release=b.value("release",c.controls.release);
      }
      if(v.contains("actions")){
        const auto& entries=v.at("actions");
        if(!entries.is_array())throw std::runtime_error("controls.actions must be an array");
        if(entries.size()>32)throw std::runtime_error("controls.actions supports at most 32 bindings");
        for(const auto& entry:entries){
          ActionBinding binding;
          binding.action=entry.at("action").get<std::string>();
          if(entry.contains("buttons")){
            const auto& buttons=entry.at("buttons");
            if(!buttons.is_array())throw std::runtime_error("controls.actions buttons must be an array; a chord is a list of buttons held together");
            for(const auto& button:buttons)binding.buttons.push_back(button.get<std::string>());
          }
          if(entry.contains("key")){
            const auto key=entry.at("key").get<std::string>();
            if(key.size()!=1)throw std::runtime_error("an action key must be one uppercase character");
            binding.key=key[0];
          }
          binding.axis=entry.value("axis",std::string{});
          binding.deadband=entry.value("deadband",binding.deadband);
          binding.value=entry.value("value",binding.value);
          binding.latch=entry.value("latch",false);
          binding.toggle=entry.value("toggle",false);
          binding.target=entry.value("target",0.);
          c.controls.actions.push_back(std::move(binding));
        }
      }
    }
    if(j.contains("collision_boxes")){
      const auto& boxes=j.at("collision_boxes");
      if(!boxes.is_array()||boxes.size()>64)throw std::runtime_error("collision_boxes must be an array of at most 64 proxies");
      for(const auto& entry:boxes)
        c.collision_boxes.push_back({entry.at("size_m").get<std::array<double,3>>(),
                                     entry.at("position_m").get<std::array<double,3>>(),entry.value("heading_deg",0.)});
    }
    if(j.contains("com_offset_m"))c.com_offset_m=j.at("com_offset_m").get<std::array<double,3>>();
    if(j.contains("chassis_inertia_kg_m2")){
      c.chassis_inertia_kg_m2=j.at("chassis_inertia_kg_m2").get<std::array<double,3>>();
      c.has_chassis_inertia=true;
    }
    if(j.contains("provisional")){
      const auto& entries=j.at("provisional");
      if(!entries.is_array())throw std::runtime_error("provisional must be an array of parameter names");
      for(const auto& entry:entries)c.provisional.push_back(entry.get<std::string>());
    }
    if(!omit_visual_meshes && j.contains("visual_meshes")){
      const auto& meshes=j.at("visual_meshes");
      if(!meshes.is_array() || meshes.size()>96)throw std::runtime_error("visual_meshes must be an array of at most 96 meshes");
      for(const auto& entry:meshes){
        VisualMesh mesh;mesh.body=entry.at("body").get<std::string>();
        const auto text=entry.at("file").get<std::string>();
        const std::filesystem::path relative(text);
        if(text.empty() || text.find('\0')!=std::string::npos || relative.is_absolute())throw std::runtime_error("visual mesh file must be a relative path beneath the profile directory");
        for(const auto& part:relative)if(part=="..")throw std::runtime_error("visual mesh path cannot use '..'");
        mesh.file=c.asset_root/relative;
        if(entry.contains("scale"))mesh.scale=entry.at("scale").get<std::array<double,3>>();
        if(entry.contains("position_m"))mesh.position_m=entry.at("position_m").get<std::array<double,3>>();
        if(entry.contains("rotation_deg"))mesh.rotation_deg=entry.at("rotation_deg").get<std::array<double,3>>();
        if(entry.contains("rgba"))mesh.rgba=entry.at("rgba").get<std::array<double,4>>();
        if(entry.contains("material"))mesh.material=entry.at("material").get<std::string>();
        c.visual_meshes.push_back(std::move(mesh));
      }
    }
    const auto& wheel_entries = j.at("wheels");
    if (!wheel_entries.is_array() || wheel_entries.size() < 2 || wheel_entries.size() > 8)
      throw std::runtime_error("wheels must list two to eight wheels");
    c.wheels.clear();
    for (const auto& w : wheel_entries) {
      for (const auto& entry : w.items())
        if (entry.key() != "x_m" && entry.key() != "y_m" && entry.key() != "drive_angle_deg" && entry.key() != "coupled_to" && entry.key() != "tread" && entry.key().front() != '_')
          throw std::runtime_error("unknown wheel key '" + entry.key() + "'");
      c.wheels.push_back({w.at("x_m").get<double>(), w.at("y_m").get<double>(), w.at("drive_angle_deg").get<double>(),
                          w.value("coupled_to", -1),w.value("tread",std::string("omni"))});
    }
    // Drive motors per wheel and their wiring sign. Without a motors block every
    // wheel has one forward motor, the historical default.
    c.wheel_motors.assign(c.wheels.size(), c.motors.empty() ? 1 : 0);
    c.wheel_sign.assign(c.wheels.size(), 1.0);
    for(const auto& motor:c.motors){
      if(motor.assignment.size()!=6||motor.assignment.rfind("wheel",0)!=0)continue;
      const size_t index=static_cast<size_t>(motor.assignment[5]-'0');
      if(index>=c.wheels.size())continue;
      ++c.wheel_motors[index];
      c.wheel_sign[index]=motor.reversed?-1.0:1.0;
      if(standard&&c.free_speed_rpm==0)c.free_speed_rpm=motor.cartridge_rpm;
    }
    if(standard){
      // Everything below follows from the cartridge, gearing, wheel and motor count.
      if(c.free_speed_rpm!=100&&c.free_speed_rpm!=200&&c.free_speed_rpm!=600)
        throw std::runtime_error("physics \"standard\" needs drive motors in `motors` or free_speed_rpm of 100, 200 or 600");
      c.stall_torque_nm=c.max_torque_nm=standard_stall_torque_nm(c.free_speed_rpm);
      const double r=c.wheel_radius_m,w=c.wheel_width_m,m=c.wheel_mass_kg;
      // An omni wheel carries most of its mass in the rim and rollers; about a
      // diameter a thin rim has half its axial inertia, plus the width term.
      c.wheel_axial_inertia_kg_m2=standard_wheel_axial_inertia_factor*m*r*r;
      c.wheel_radial_inertia_kg_m2=c.wheel_axial_inertia_kg_m2/2+m*w*w/12;
      const int per_wheel=std::max(1,*std::max_element(c.wheel_motors.begin(),c.wheel_motors.end()));
      c.reflected_inertia_kg_m2=standard_reflected_inertia_kg_m2(c.free_speed_rpm,c.external_ratio,per_wheel);
    }
    if (j.contains("mechanism_keys")) {
      if (j.at("mechanism_keys").size() != 8) throw std::runtime_error("mechanism_keys must contain eight entries: lift up/down, claw up/down, intake, eject, grip, release");
      for (size_t i = 0; i < 8; ++i) {
        const auto key = j.at("mechanism_keys").at(i).get<std::string>();
        if (key.size() != 1) throw std::runtime_error("each mechanism_keys entry must be one uppercase character");
        c.mechanism_keys[i] = key[0];
      }
    }
    if (j.at("drive_keys").size() != 6) throw std::runtime_error("drive_keys must contain six entries");
    for (size_t i = 0; i < 6; ++i) {
      const auto key = j.at("drive_keys").at(i).get<std::string>();
      if (key.size() != 1) throw std::runtime_error("each drive_keys entry must be one uppercase character");
      c.drive_keys[i] = key[0];
    }
    c.validate();
    return c;
  } catch (const std::exception& e) {
    throw std::runtime_error("Robot profile '" + path.string() + "': " + e.what());
  }
}
}
