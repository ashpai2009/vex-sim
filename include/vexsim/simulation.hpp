#pragma once
#include "vexsim/config.hpp"
#include <mujoco/mujoco.h>
#include <array>
#include <cstdint>
#include <iosfwd>
#include <memory>
#include <string>
#include <deque>
#include <vector>

namespace vexsim {
constexpr double pi = 3.14159265358979323846;
constexpr double radians(double degrees) { return degrees * pi / 180; }
// Drive axes plus mechanism axes, all normalised to [-1,1] motor command.
enum class WristPose { Keep, Perpendicular, Parallel, MatchLoading };
// One named mechanism request for this control tick, as the bindings resolved
// it. A jog carries a signed value and lasts only while the button is held; a
// latched request names a pose in the joint's own units and persists after the
// button is let go, which is how a preset behaves.
struct ActionCommand {
  std::string name;
  double value{};
  bool latch{};
  double target{};
  bool toggle{};   // A toggle binding is held; the body flips on the press, not while held.
};
struct Command {
  double forward{}, strafe{}, turn{};
  double lift{};    // +1 raises the carriage.
  double claw{};    // +1 rotates the claw away from the floor.
  double intake{};  // Floor intake: +1 pulls Pins toward the claw, -1 ejects.
  double gripper{}; // Claw gripper flexwheels, on their own button like the robot.
  double toggle_roller{};
  WristPose wrist_pose{WristPose::Keep}; // A latched position request, never a jog.
  // Imported mechanisms, one entry per action the driver is asking for. Empty on
  // a robot whose mechanisms are all built-in.
  std::vector<ActionCommand> actions;
  // A desktop autonomous controller can output each configured wheel directly.
  // Empty means mix forward/strafe/turn; otherwise one normalized value per
  // wheel replaces that mixing, and the profile's motor reversal still applies.
  std::vector<double> wheel_effort;
  // With wheel_effort, how each wheel's motor behaves at zero voltage: a V5
  // program sets this per motor. Empty, or Default, keeps the simulator's
  // brake toggle. Brake shorts the windings; Coast leaves them open.
  enum class Stop { Default, Coast, Brake };
  std::vector<Stop> wheel_stop;
};
struct WheelState {
  double voltage_v{}, position_rad{}, speed_rad_s{}, torque_nm{}, load_n{}, force_n{}, slip_m_s{};
  // What a V5 program reads: motor-shaft degrees and RPM, continuous, tareable.
  double encoder_deg{}, encoder_rpm{};
};
struct MechanismState {
  double lift_height_m{}, lift_speed_m_s{}, lift_voltage_v{}, lift_force_n{};
  double claw_angle_deg{}, claw_speed_deg_s{}, claw_voltage_v{};
  double intake_command{};
  int held{};
  bool held_pin{}, held_cup{};
};
// What the robot's own code would read, as opposed to where the robot truly is.
struct ImuState {
  double rotation_deg{};      // Continuous and unwrapped, as PROS get_rotation is.
  double heading_deg{};       // The same value wrapped into [0, 360).
  double yaw_rate_deg_s{};
  bool calibrating{};
};
// The robot's own estimate of where it is, which is not where it is. It drifts
// whenever a wheel slips, which is the point of simulating it separately.
struct OdometryState {
  bool enabled{};
  double x_m{}, y_m{}, heading_deg{}, vx_m_s{}, vy_m_s{};
  double error_m{};            // Distance from ground truth, for practice feedback.
};
// Where one imported joint actually is, in the units its profile states it in:
// degrees for a hinge, metres for a slide. This is ground truth, not a sensor.
struct JointState {
  std::string name;
  double position{}, speed{}, voltage{};
  // Where the joint is being asked to go, and whether a driver input is asking for
  // it right now. A pose that is held and a pose that is being driven look identical
  // in position alone, and telling them apart is most of what a driver needs to see.
  double target{}, min{}, max{};
  bool driven{};
};
struct FieldState {
  double points_red{}, points_blue{}, points_total{};
  double nearest_goal_offset_m{-1}; // Held payload centre to the closest Goal axis.
  double nearest_goal_clearance_m{}; // Lowest payload point above the Goal top.
  // The same offset as a robot-frame vector, so a program can close it: +forward
  // is the way a positive forward command drives, +strafe the way a positive
  // strafe command does. Zero when nothing is held.
  double nearest_goal_forward_m{}, nearest_goal_strafe_m{};
  std::array<double,4> loader_height_m{}, toggle_angle_deg{};
  int scored{}, pieces{};
  // Override scoring per Game Manual v2.1 SC2-SC6 (src/override_scoring.cpp): Placed
  // Pins, visible halves, Toggle-owned yellow halves and Robots in the Midfield. The
  // `points_*` above are the older practice count of pieces in Goal boxes.
  bool official{};
  double official_red{}, official_blue{};
  // SC7.1: the same score without Midfield Robots and Midfield yellow Ownership, which
  // is what the Autonomous Bonus compares (include/vexsim/match_clock.hpp).
  double official_autonomous_red{}, official_autonomous_blue{};
  // Robot Skills field (RSC3): one team's total; official_red/blue stay 0.
  bool official_skills_rules{};
  double official_skills{};
  int placed_pins{}, placed_cups{}, yellow_unowned{}, midfield_robots{};
  std::array<char,4> toggle_set{{'n','n','n','n'}};  // 'r', 'b', 'Y' set; 'n' not set (neutral)
  int loaders{}, toggles{};
  // True when the nearest Goal already holds a piece, so the payload has to
  // balance on that piece rather than drop into an empty socket. Measured with the
  // built-in claw's release, whose bounded guide steers a payload onto the socket:
  // an empty socket then seats from any offset out to 35 mm, an occupied one out to
  // 15 mm. A free upright Pin with no guide (imported claws, piece-trial release)
  // seats only within about 12 mm: its 35.6 mm end must clear the 60.1 mm bore.
  bool nearest_goal_occupied{};
  // The nearest Goal whose socket is empty, in the same terms. This is where a
  // held Pin can actually be dropped, which is not always the closest Goal: in the
  // shipped practice layout every tall Goal starts with a Pin in it.
  bool open_goal{};
  double open_goal_offset_m{-1}, open_goal_forward_m{}, open_goal_strafe_m{}, open_goal_clearance_m{};
  // Measured release window: within 35 mm of the socket axis, or 15 mm when the
  // socket already holds a piece, with the payload clear of the rim and seated on
  // a face of the claw plate it can actually leave from.
  bool goal_aligned{};
  // The payload rests on the upper face of the claw plate, whose 63.5 mm opening
  // is narrower than both a Cup's 80.2 mm rim and a Pin's 80.3 mm mid flange, so
  // letting go leaves it on the plate however well the robot is lined up.
  bool goal_release_blocked{};
};
// Each profile motor's own encoder, in cartridge-output degrees and RPM, signed
// so a positive command reads positive before the profile's reversal. It comes
// from whatever the motor drives through its gearing: a wheel, the lift, the
// claw, a roller or an imported joint. Unmapped means nothing in the model
// tells the simulator how far this motor has turned.
struct MotorEncoderState {
  int port{};
  bool mapped{};
  double encoder_deg{}, encoder_rpm{};
};
struct State {
  double time_s{}, x_m{}, y_m{}, z_m{}, heading_rad{}, vx_m_s{}, vy_m_s{}, yaw_rate_rad_s{};
  // Angle between the chassis' up axis and vertical: 0 upright, 90 on its side.
  double tilt_deg{};
  // Step 4: total normal and tangential contact force between the robot and the
  // perimeter walls this step (N). Zero away from the walls.
  double wall_force_n{}, wall_friction_n{};
  std::vector<WheelState> wheels;
  std::vector<MotorEncoderState> motors; // One per profile motor, in profile order.
  MechanismState mechanisms{};
  std::vector<JointState> joints;
  FieldState field{};
  ImuState imu{};
  OdometryState odometry{};
};
std::vector<double> mix_drive(const Config& config, Command command);
// Linear gearing of a spool lift: motor radians per metre of carriage travel.
double lift_leverage(const LiftConfig& lift);
// `motors` is the number of motors geared to that wheel; their torques add.
// side_gain is the Step 3 side_balance factor for this wheel's side (1 when unset).
double motor_torque(const Config& config, double voltage_v, double wheel_speed_rad_s, bool brake, int motors = 1,
                    double side_gain = 1);
class Simulation {
 public:
  explicit Simulation(Config config);
  void step(Command command);
  void reset();
  void set_brake(bool brake) { brake_ = brake; }
  // Contact test harness (Step 4, tools/contact-eval.py): an external force on the
  // chassis, in world axes (N), applied at a point in chassis axes (m) every step,
  // as a spring scale would pull it; and wheels locked against turning, as a test
  // fixture would hold them. Neither is used in normal driving.
  void set_external_force(const std::array<double,3>& force_world_n, const std::array<double,3>& point_body_m);
  void clear_external_force() { external_active_ = false; }
  void set_wheel_lock(bool locked);
  // Step 5 impact harness: an opt-in energy ledger. While enabled, every step
  // books the work each force source did over that step (force times the
  // step's mean generalised velocity, times dt), and MuJoCo's own kinetic and
  // potential energy of the whole model at the start of the step. Work done by
  // the drive motors, mechanisms and test pull is paid for; the rest (the tile
  // slip law, the Toggle flexwheel law, field assists, passive damping and the
  // solver's constraint forces) should only ever remove energy over a contact.
  // Disabled, nothing is computed and stepping is unchanged.
  struct EnergyLedger {
    // Cumulative work (J) from enabling, aligned with the energies below: both
    // describe the state at the start of the latest step.
    double drive_j{}, mechanism_j{}, tile_friction_j{}, toggle_law_j{}, field_assist_j{},
           external_j{}, passive_j{}, constraint_j{};
    // The same laws' work summed over only the steps where it was positive: a
    // dissipative law keeps these at rounding level even while it averages out.
    double tile_friction_positive_j{}, toggle_law_positive_j{}, field_assist_positive_j{}, constraint_positive_j{};
    double kinetic_j{}, potential_j{};
    // Kinetic energy of the robot's own bodies (chassis, wheels, mechanisms).
    double robot_kinetic_j{};
    // Force the Toggle flexwheel law applied to the robot in the latest step (N),
    // and the elastic energy its pressure spring holds in that state (J). The law
    // may give stored energy back; it must never give back more than it stored.
    double toggle_law_force_n{}, toggle_law_stored_j{};
    std::uint64_t steps{};
  };
  void set_energy_ledger(bool enabled);
  const EnergyLedger& energy_ledger() const { return ledger_; }
  // Lumped payload for impact tests: adds mass (kg) at an existing body's centre
  // of mass, as a carried Pin or Cup would add, and refreshes MuJoCo's derived
  // constants. Throws for an unknown body or a negative mass.
  void add_body_mass(const std::string& body, double kg);
  // Step 8 piece trials (docs/PIECE_TRIALS.md): switch the sleep guard for leaning
  // pieces off, to show what MuJoCo's sleep alone does with the same scene.
  // Diagnostic only; normal play never calls it.
  void set_lean_sleep_guard(bool enabled) { lean_sleep_guard_ = enabled; }
  bool brake() const { return brake_; }
  State state() const;
  const Config& config() const { return config_; }
  const mjModel* model() const { return model_.get(); }
  const mjData* data() const { return data_.get(); }
  // True when no degree of freedom moves faster than `speed` (m/s or rad/s): SC1's
  // "all Scoring Objects, Field Elements, and Robots on the Field come to rest". The
  // manual gives no speed; the caller states the threshold it uses.
  bool at_rest(double speed) const;
  // MuJoCo visualization updates derived data; renderer never changes qpos/qvel.
  mjData* render_data() { return data_.get(); }
  // Per-step cost of the simulator's own physics, separate from MuJoCo's phases,
  // so traction and scoring work can be attributed instead of guessed at.
  struct StepProfile {double traction_s{},grip_s{},score_s{},mechanism_s{},mujoco_s{},collision_s{};std::uint64_t steps{};};
  std::uint64_t ticks() const { return ticks_; }
  const StepProfile& step_profile() const { return profile_; }
  // Zero the encoders where they stand, as a V5 program's tare does.
  void tare_encoders();
  // Pieces currently inside each scoring zone, in field definition order.
  const std::vector<int>& zone_counts() const { return zone_counts_; }
  bool introduce_match_load(int loader, bool cup, bool flipped=false);
  // Dispense a Pin already seated in a Cup as one object, which is the third thing a
  // Loader can drop besides a bare Pin and a bare Cup. Consumes one Cup and one Pin
  // of that alliance's reserve stock and returns false when the chute is occupied or
  // no reserved pair is left.
  bool introduce_match_pair(int loader, bool flipped=false);
  int match_pair_stock(int loader) const;
  void toggle_loader(int loader);
  int match_stock(int loader, bool cup) const;
  int held_piece() const { return held_[0].index>=0?held_[0].index:held_[1].index; }
  int held_pin() const { return held_[0].index; }
  int held_cup() const { return held_[1].index; }
  // Select and seat the alliance-colored Pin with its yellow end upward. Returns
  // false for robots without a built-in claw or a prepared Preload slot.
  bool select_preload(const std::string& alliance);
  // Places the robot on the field, as a driver setting it down before a match
  // does: position in field metres and heading in degrees, counter-clockwise from
  // +X like `start_heading_deg`. Velocities are zeroed and the mechanisms keep
  // their current state, so this is a placement and not a reset. Throws if the
  // pose puts any part of the robot outside the perimeter.
  void place_robot(double x_m, double y_m, double heading_deg);
  // Names the first fixed field structure physically touching the robot at its
  // current pose. Floor/perimeter contact and setup contact with a Pin, Cup or
  // Toggle are allowed; place_robot keeps each such object undisturbed until
  // the robot clears it, then restores its normal contact physics.
  std::string start_contact_violation() const;
  std::size_t start_contact_grace_count() const { return start_grace_body_.size(); }
 private:
  Config config_;
  std::unique_ptr<mjThreadPool, decltype(&mju_threadPoolDestroy)> thread_pool_{nullptr,mju_threadPoolDestroy};
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
  int chassis_{}, floor_{}, chassis_qpos_{}, chassis_dof_{};
  int lift_dof_{-1}, lift_qpos_{-1}, claw_dof_{-1}, claw_qpos_{-1}, claw_body_{-1}, grip_site_{-1};
  MechanismState mechanisms_{};
  double lift_target_m_{}, claw_target_rad_{};
  // Continuous truth, the sensor's own accumulated reading, and its sample clock.
  double true_rotation_deg_{}, previous_heading_rad_{}, imu_reading_deg_{}, imu_sampled_deg_{};
  std::uint64_t imu_ticks_{}, odometry_ticks_{};
  std::vector<double> encoder_previous_rad_, encoder_tare_rad_;
  OdometryState odometry_state_{};
  double odometry_heading_deg_{};
  void update_odometry();
  bool chute_clear(int loader) const;
  std::uint32_t imu_random_{};
  ImuState imu_state_{};
  void update_imu();
  StepProfile profile_{};
  std::vector<int> roller_dof_, roller_geom_;
  std::vector<int> toggle_body_, toggle_dof_, toggle_qpos_;
  std::vector<int> goal_body_;
  std::vector<double> goal_top_m_;
  std::vector<char> goal_colour_;
  std::vector<int> piece_body_, piece_qpos_, piece_dof_;
  std::string preload_alliance_;
  void seat_preload();
  void update_official_score();
  std::vector<int> start_grace_body_;
  bool robot_body(int body) const;
  bool start_grace_candidate(int body) const;
  bool start_contact_graced(int body) const;
  void sync_start_contact_grace();
  void update_start_contact_grace();
  // tension_steps: consecutive steps the weld has pulled the Pin into the Cup
  // (docs/PIECE_TRIALS.md); a sustained pull separates an ungripped pair.
  struct NestedPair { int cup, pin, equality; int tension_steps{}; };
  std::vector<NestedPair> nested_pairs_;
  // Indices into nested_pairs_ that are reserved nested match-load stock rather
  // than pairs standing on the field at the start.
  std::vector<size_t> match_pairs_;
  std::vector<int> zone_counts_;
  struct HeldPiece {
    int index{-1};
    std::array<mjtNum,3> offset{};
    std::array<mjtNum,4> relative_quat{1,0,0,0};
    bool seating{}; // Floor-fed flange must rise clear before entering the rim.
    int follows_slot{-1}; // A nested member shares the first member's seating path.
  };
  std::array<HeldPiece,2> held_{}; // One Pin and one Cup; both remain free bodies.
  bool is_held(int index) const { return held_[0].index==index || held_[1].index==index; }
  void release_piece(bool eject=false);
  std::array<int,2> ejecting_{-1,-1}, eject_direction_{-1,-1};
  double eject_started_s_{};
  // Per piece: until when a payload let go with B is steered onto a Goal socket.
  std::vector<double> guide_until_s_;
  std::vector<bool> piece_active_;
  std::vector<int> loader_body_, loader_dof_, loader_qpos_;
  std::vector<double> loader_target_;
  FieldState field_state_{};
  void apply_grip(const Command& command);
  void keep_leaning_pieces_awake();
  double nested_weld_tension(const NestedPair& pair) const;
  void update_score();
  void apply_mechanisms(const Command& command);
  // Imported bodies, in profile order. A passive or fixed joint still appears in
  // the index with no actuation, so telemetry reports every moving part.
  struct ImportedJoint { int dof{-1}, qpos{-1}; size_t body{}; double leverage{1}, scale{1}; };
  std::vector<ImportedJoint> imported_;
  std::vector<double> imported_target_;   // SI: radians for a hinge, metres for a slide.
  std::vector<double> imported_voltage_;
  std::vector<bool> imported_driven_;
  std::vector<double> ratchet_pawl_;   // Ratchet bodies: furthest engaging-direction slip, motor radians.
  // Series-elastic bodies: the motor rotor's position and speed in joint units, and
  // torque other laws (a ratchet's pawl) put on it during the previous step.
  std::vector<double> rotor_position_, rotor_speed_, rotor_load_;
  std::vector<char> piston_extended_, piston_pressed_;   // Pneumatic bodies: which end, and last tick's toggle.
  void apply_imported(const Command& command);
  std::vector<int> body_, geom_, dof_, qpos_;
  std::vector<WheelState> wheels_;
  std::vector<double> loads_, voltages_;
  std::vector<Command::Stop> wheel_stop_; // Latched with voltages_ each control tick.
  // Step 3 drive response: per-wheel side torque gain, and the command latency queue
  // (one entry per physics step, oldest first; empty when there is no delay).
  std::vector<double> side_gain_;
  int delay_ticks_{};
  std::array<int,4> walls_{-1,-1,-1,-1};
  bool external_active_{};
  std::array<double,3> external_force_{}, external_point_{};
  std::vector<double> wheel_damping_;
  // Energy ledger state: per-phase generalised force booked this step, the last
  // qfrc_applied snapshot, and work that becomes visible at the next step start.
  enum LedgerPhase { ledger_drive, ledger_mechanism, ledger_tile, ledger_toggle, ledger_assist, ledger_external, ledger_phases };
  bool ledger_enabled_{};
  bool lean_sleep_guard_{true};
  EnergyLedger ledger_{}, ledger_pending_{};
  std::vector<mjtNum> ledger_force_, ledger_snapshot_, ledger_velocity_;
  void ledger_mark(LedgerPhase phase);
  std::deque<std::pair<std::vector<double>, std::vector<Command::Stop>>> delayed_;
  // Where each profile motor's encoder comes from: a joint and the motor radians
  // per unit of that joint's travel. qpos < 0 when nothing maps it.
  struct MotorSource { int qpos{-1}, dof{-1}; double motor_per_joint{1}; int body{-1}; };
  std::vector<MotorSource> motor_source_;
  std::vector<double> motor_tare_;
  std::vector<mjtNum> jacobian_;
  std::uint64_t ticks_{};
  bool brake_{};
  void apply_contacts();
  void capture_loads();
};
void csv_header(std::ostream& output, size_t wheels = 4);
void csv_row(std::ostream& output, const State& state);
}
