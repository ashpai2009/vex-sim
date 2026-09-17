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
struct Command { double forward{}, strafe{}, turn{}; };
struct WheelState { double voltage_v{}, position_rad{}, speed_rad_s{}, torque_nm{}, load_n{}, force_n{}, slip_m_s{}; };
struct State {
  double time_s{}, x_m{}, y_m{}, z_m{}, heading_rad{}, vx_m_s{}, vy_m_s{}, yaw_rate_rad_s{};
  std::array<WheelState, 4> wheels{};
};
std::array<double, 4> mix_drive(const Config& config, Command command);
double motor_torque(const Config& config, double voltage_v, double wheel_speed_rad_s, bool brake);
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
 private:
  Config config_;
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
  int chassis_{}, floor_{};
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
