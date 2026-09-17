#pragma once
#include "vexsim/config.hpp"
#include <mujoco/mujoco.h>
#include <array>
#include <cstdint>
#include <iosfwd>
#include <memory>
#include <vector>

namespace vexsim {
constexpr double pi = 3.14159265358979323846;
constexpr double radians(double degrees) { return degrees * pi / 180; }
// Drive axes plus mechanism axes, all normalised to [-1,1] motor command.
struct Command {
  double forward{}, strafe{}, turn{};
  double lift{};    // +1 raises the carriage.
  double claw{};    // +1 rotates the claw away from the floor.
  double intake{};  // +1 intakes, -1 ejects.
  double toggle_roller{};
};
struct WheelState { double voltage_v{}, position_rad{}, speed_rad_s{}, torque_nm{}, load_n{}, force_n{}, slip_m_s{}; };
struct MechanismState {
  double lift_height_m{}, lift_speed_m_s{}, lift_voltage_v{}, lift_force_n{};
  double claw_angle_deg{}, claw_speed_deg_s{}, claw_voltage_v{};
  double intake_command{};
  int held{};
};
struct FieldState {
  double points_red{}, points_blue{}, points_total{};
  int scored{}, pieces{};
};
struct State {
  double time_s{}, x_m{}, y_m{}, z_m{}, heading_rad{}, vx_m_s{}, vy_m_s{}, yaw_rate_rad_s{};
  std::array<WheelState, 4> wheels{};
  MechanismState mechanisms{};
  FieldState field{};
};
std::array<double, 4> mix_drive(const Config& config, Command command);
// Linear gearing of a spool lift: motor radians per metre of carriage travel.
double lift_leverage(const LiftConfig& lift);
// `motors` is the number of motors geared to that wheel; their torques add.
double motor_torque(const Config& config, double voltage_v, double wheel_speed_rad_s, bool brake, int motors = 1);
class Simulation {
 public:
  explicit Simulation(Config config);
  void step(Command command);
  void reset();
  void set_brake(bool brake) { brake_ = brake; }
  bool brake() const { return brake_; }
  State state() const;
  const Config& config() const { return config_; }
  const mjModel* model() const { return model_.get(); }
  const mjData* data() const { return data_.get(); }
  // MuJoCo visualization updates derived data; renderer never changes qpos/qvel.
  mjData* render_data() { return data_.get(); }
  std::uint64_t ticks() const { return ticks_; }
  // Pieces currently inside each scoring zone, in field definition order.
  const std::vector<int>& zone_counts() const { return zone_counts_; }
  bool introduce_match_load(int loader, bool cup, bool flipped=false);
  void toggle_loader(int loader);
  int match_stock(int loader, bool cup) const;
  int held_piece() const { return held_piece_; }
 private:
  Config config_;
  std::unique_ptr<mjThreadPool, decltype(&mju_threadPoolDestroy)> thread_pool_{nullptr,mju_threadPoolDestroy};
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
  int chassis_{}, floor_{}, chassis_qpos_{}, chassis_dof_{};
  int lift_dof_{-1}, lift_qpos_{-1}, claw_dof_{-1}, claw_qpos_{-1}, claw_body_{-1}, grip_site_{-1};
  MechanismState mechanisms_{};
  double lift_target_m_{}, claw_target_rad_{};
  std::vector<int> roller_dof_;
  std::vector<int> piece_body_, piece_qpos_, piece_dof_;
  std::vector<int> zone_counts_;
  int held_piece_{-1};
  std::vector<bool> piece_active_;
  std::vector<int> loader_body_, loader_dof_, loader_qpos_;
  std::vector<double> loader_target_;
  FieldState field_state_{};
  void apply_grip(const Command& command);
  void update_score();
  void apply_mechanisms(const Command& command);
  std::array<int, 4> body_{}, geom_{}, dof_{}, qpos_{};
  std::array<WheelState, 4> wheels_{};
  std::array<double, 4> loads_{}, voltages_{};
  std::vector<mjtNum> jacobian_;
  std::uint64_t ticks_{};
  bool brake_{};
  void apply_contacts();
  void capture_loads();
};
void csv_header(std::ostream& output);
void csv_row(std::ostream& output, const State& state);
}
