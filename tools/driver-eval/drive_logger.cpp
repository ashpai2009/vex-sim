// Drivetrain logger for real-versus-simulated driver evaluation
// (docs/DRIVER_EVALUATION.md). Copy this file and drive_schedule.hpp into a
// PROS 4 project's src/ and include/, check every line of the configuration
// block against the robot, then build and upload it as its own program slot.
//
// On the robot, in driver control: LEFT/RIGHT pick a maneuver, R1/R2 move the
// lift between runs (when LIFT_PORTS is set), A starts the selected run and B
// aborts it. Each run writes /usd/dt_<maneuver>_r<N>.csv when an SD card is in,
// otherwise prints between "#TRACE-BEGIN" and "#TRACE-END" lines on the PROS
// terminal (`pros terminal > log.txt`, then `driver-eval.py extract log.txt DIR`).
// It drives the motors with move_voltage from the same table the simulator uses
// and records what the motors and IMU report. It cannot see the robot's true
// pose: track that separately (docs/DRIVER_EVALUATION.md, "Run sets").
//
// This file has been compiled and run against the simulator's PROS facade
// (VEXSIM_DRIVE_LOGGER_SIM), not yet on a V5 Brain; the first real session
// should check one run's file before recording the full set.
#include "api.h"
#include "drive_schedule.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

// ---- Robot configuration: check every line against the real robot ---------
// Tank drive ports from the team's code (override-1516x, rw_1516X), not yet checked
// on the robot: confirm them with the Brain device list. Negative reverses in
// software so that positive voltage drives each side forward; the logger's sign
// convention needs that. Ports 1 and 10 are the lift in that code: never list them here.
static const std::vector<std::int8_t> LEFT_PORTS{-3, -4, -5};
static const std::vector<std::int8_t> RIGHT_PORTS{6, 7, 8};
static const pros::MotorGears DRIVE_GEARS = pros::MotorGears::blue;
// Ports 5 and 6 are 200 rpm motors in that code (5.5 W or green, unconfirmed) geared up
// 3:1, so their rpm and encoder readings are not on the blue motors' wheel scale. The
// left/right rpm and encoder columns average only the other ports; every port's raw
// readings are still written in its own m<port>_ columns.
static const std::vector<int> SIDE_SPEED_EXCLUDE{5, 6};
static const int IMU_PORT = 0;                  // 0 = none fitted; the tank's IMU port is not yet known
static const std::vector<std::int8_t> LIFT_PORTS{};  // lift motors, for R1/R2 between runs
static const double LIFT_M_PER_DEG = 0;         // lift travel per lift-motor degree; 0 leaves lift_m blank
static const int LIFT_MV = 8000;                // lift voltage while R1/R2 is held
// ---------------------------------------------------------------------------

namespace {
std::vector<pros::Motor> left, right, lift;

void build_motors() {
  for (auto port : LEFT_PORTS) left.emplace_back(port, DRIVE_GEARS, pros::MotorEncoderUnits::degrees);
  for (auto port : RIGHT_PORTS) right.emplace_back(port, DRIVE_GEARS, pros::MotorEncoderUnits::degrees);
  for (auto port : LIFT_PORTS) lift.emplace_back(port, pros::MotorGears::invalid, pros::MotorEncoderUnits::degrees);
  for (auto& m : lift) m.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
}

void drive(const std::vector<pros::Motor>& side, double pct, bool stop_brake) {
  for (const auto& m : side) {
    if (pct == 0) {
      // brake() applies the configured mode; a zero voltage command may not.
      m.set_brake_mode(stop_brake ? pros::E_MOTOR_BRAKE_BRAKE : pros::E_MOTOR_BRAKE_COAST);
      m.brake();
    } else {
      m.move_voltage(static_cast<std::int32_t>(std::lround(pct * 120)));
    }
  }
}

double mean(const std::vector<pros::Motor>& side, double (*read)(const pros::Motor&)) {
  double sum = 0;
  for (const auto& m : side) sum += read(m);
  return sum / side.size();
}
// The mean over a side's motors that share the wheel scale (all of them if none do).
double mean_wheel(const std::vector<pros::Motor>& side, double (*read)(const pros::Motor&)) {
  double sum = 0;
  int count = 0;
  for (const auto& m : side) {
    bool excluded = false;
    for (int port : SIDE_SPEED_EXCLUDE) excluded = excluded || std::abs(m.get_port()) == port;
    if (!excluded) sum += read(m), ++count;
  }
  return count ? sum / count : mean(side, read);
}
double volts(const pros::Motor& m) { return m.get_voltage() / 1000.0; }
double amps(const pros::Motor& m) { return m.get_current_draw() / 1000.0; }
double rpm(const pros::Motor& m) { return m.get_actual_velocity(); }
double degrees(const pros::Motor& m) { return m.get_position(); }

double battery_v() {
#ifdef VEXSIM_DRIVE_LOGGER_SIM
  return NAN;  // the simulator's supply is constant; the facade has no battery
#else
  return pros::battery::get_voltage() / 1000.0;
#endif
}

void imu_read(double& rotation, double& rate) {
  rotation = rate = NAN;
  if (!IMU_PORT) return;
  pros::Imu imu(IMU_PORT);
  rotation = imu.get_rotation();
#ifndef VEXSIM_DRIVE_LOGGER_SIM
  rate = imu.get_gyro_rate().z;
#endif
}

// Blank, not "nan", for values this robot does not provide.
void put(FILE* out, double value) {
  if (std::isfinite(value)) std::fprintf(out, ",%.6g", value);
  else std::fputc(',', out);
}

void header(FILE* out, const DriveManeuver& run, int repetition) {
  std::fprintf(out, "# vexsim-driver-trace/1 source=real maneuver=%s repetition=%d battery_v=%.3f\n", run.key,
               repetition, battery_v());
  std::fprintf(out, "time_s,segment,stick_left_y,stick_right_x,cmd_left,cmd_right,stop,left_voltage_v,right_voltage_v,"
                    "left_current_a,right_current_a,left_rpm,right_rpm,left_encoder_deg,right_encoder_deg,"
                    "imu_rotation_deg,imu_yaw_rate_deg_s,x_m,y_m,heading_deg,lift_m,battery_v");
  for (const auto* side : {&LEFT_PORTS, &RIGHT_PORTS})
    for (auto port : *side)
      std::fprintf(out, ",m%d_voltage_v,m%d_current_a,m%d_rpm,m%d_encoder_deg", std::abs(port), std::abs(port),
                   std::abs(port), std::abs(port));
  std::fputc('\n', out);
}

void sample(FILE* out, double t, const DriveStep& step) {
  double rotation, rate;
  imu_read(rotation, rate);
  std::fprintf(out, "%.4f,%s,0,0,%.4f,%.4f,%s", t, step.label, step.left_pct / 100, step.right_pct / 100,
               step.brake ? "brake" : "coast");
  put(out, mean(left, volts)), put(out, mean(right, volts));
  put(out, mean(left, amps)), put(out, mean(right, amps));
  put(out, mean_wheel(left, rpm)), put(out, mean_wheel(right, rpm));
  put(out, mean_wheel(left, degrees)), put(out, mean_wheel(right, degrees));
  put(out, rotation), put(out, rate);
  put(out, NAN), put(out, NAN), put(out, NAN);  // pose comes from external tracking
  put(out, lift.empty() || !LIFT_M_PER_DEG ? NAN : mean(lift, degrees) * LIFT_M_PER_DEG);
  put(out, battery_v());
  for (const auto* side : {&left, &right})
    for (const auto& m : *side) put(out, volts(m)), put(out, amps(m)), put(out, rpm(m)), put(out, degrees(m));
  std::fputc('\n', out);
}

// Runs one maneuver at 100 Hz. Returns false if B aborted it.
bool run(const DriveManeuver& maneuver, FILE* out, pros::Controller* controller) {
  for (auto* side : {&left, &right})
    for (auto& m : *side) m.tare_position();
  if (IMU_PORT) pros::Imu(IMU_PORT).tare_rotation();
  const std::uint64_t start = pros::micros();
  std::uint32_t wake = pros::millis();
  double step_end = 0;
  for (int i = 0; i < maneuver.steps; ++i) {
    const auto& step = maneuver.step[i];
    step_end += step.seconds;
    drive(left, step.left_pct, step.brake);
    drive(right, step.right_pct, step.brake);
    for (;;) {
      pros::Task::delay_until(&wake, 10);
      const double t = (pros::micros() - start) / 1e6;
      sample(out, t, step);
      if (controller && controller->get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
        drive(left, 0, true), drive(right, 0, true);
        return false;
      }
      if (t + 1e-6 >= step_end) break;
    }
  }
  drive(left, 0, true), drive(right, 0, true);
  return true;
}
}  // namespace

void initialize() {
  build_motors();
  if (IMU_PORT) pros::Imu(IMU_PORT).reset(true);
}

#ifdef VEXSIM_DRIVE_LOGGER_SIM
// In the simulator, autonomous() records one maneuver to stdout, so the logger
// itself is exercised through the same facade a team program uses.
void autonomous() {
  for (int i = 0; i < drive_maneuver_count; ++i) {
    if (std::string(drive_maneuvers[i].key) != VEXSIM_DRIVE_LOGGER_SIM) continue;
    std::printf("#TRACE-BEGIN %s 1\n", drive_maneuvers[i].key);
    header(stdout, drive_maneuvers[i], 1);
    run(drive_maneuvers[i], stdout, nullptr);
    std::printf("#TRACE-END\n");
    std::fflush(stdout);
  }
}
#else
void autonomous() {}

void opcontrol() {
  pros::Controller controller(pros::E_CONTROLLER_MASTER);
  int selected = 0, shown = -1;
  for (;;) {
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) selected = (selected + 1) % drive_maneuver_count;
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT))
      selected = (selected + drive_maneuver_count - 1) % drive_maneuver_count;
    const auto& maneuver = drive_maneuvers[selected];
    if (selected != shown) {
      // The Controller accepts one screen update per 50 ms; faster ones are dropped.
      controller.print(0, 0, "%-16s", maneuver.key);
      pros::delay(60);
      controller.print(1, 0, "%s", maneuver.lift_up ? "RAISE LIFT, A=go " : "A=go  B=abort    ");
      shown = selected;
    }
    const int lift_mv = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1) ? LIFT_MV
                      : controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2) ? -LIFT_MV : 0;
    for (const auto& m : lift) lift_mv ? m.move_voltage(lift_mv) : m.brake();
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
      // The next repetition number is the first file name not already on the card.
      int repetition = 1;
      char name[64];
      FILE* out = nullptr;
      if (pros::usd::is_installed()) {
        for (;; ++repetition) {
          std::snprintf(name, sizeof name, "/usd/dt_%s_r%d.csv", maneuver.key, repetition);
          FILE* existing = std::fopen(name, "r");
          if (!existing) break;
          std::fclose(existing);
        }
        out = std::fopen(name, "w");
      }
      if (!out) std::printf("#TRACE-BEGIN %s %d\n", maneuver.key, repetition);
      header(out ? out : stdout, maneuver, repetition);
      const bool finished = run(maneuver, out ? out : stdout, &controller);
      if (out) std::fclose(out);
      else std::printf("#TRACE-END%s\n", finished ? "" : " aborted");
      controller.print(2, 0, "%s r%d        ", finished ? "saved" : "ABORTED", repetition);
    }
    pros::delay(20);
  }
}
#endif
