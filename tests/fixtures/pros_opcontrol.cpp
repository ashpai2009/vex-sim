// Original-style PROS driver code: arcade drive from the sticks, a button
// counted with get_digital_new_press, and a controller that drops out. Runs
// through the same virtual motors and physics as autonomous().
#define PROS_USE_SIMPLE_NAMES
#include "pros/api.hpp"
#include <cstdio>
pros::Motor left_front(1), right_front(-2), left_back(3), right_back(-4);
pros::Controller master(pros::E_CONTROLLER_MASTER);
pros::Controller partner(pros::E_CONTROLLER_PARTNER);
pros::Imu imu(5);

void initialize() {
  std::fprintf(stderr, "LIFECYCLE initialize autonomous=%d\n", pros::competition::is_autonomous());
}
void autonomous() {
  std::fprintf(stderr, "LIFECYCLE autonomous analog=%d\n", master.get_analog(ANALOG_LEFT_Y));
  left_front.move(60); right_front.move(60); left_back.move(60); right_back.move(60);
  pros::delay(300);
}
void opcontrol() {
  std::fprintf(stderr, "LIFECYCLE opcontrol autonomous=%d partner=%d\n", pros::competition::is_autonomous(),
               partner.is_connected());
  int presses = 0, held_ticks = 0, was_connected = -1;
  while (true) {
    const int forward = master.get_analog(ANALOG_LEFT_Y), turn = master.get_analog(ANALOG_RIGHT_X);
    left_front.move(forward + turn); left_back.move(forward + turn);
    right_front.move(forward - turn); right_back.move(forward - turn);
    if (master.get_digital_new_press(DIGITAL_A)) ++presses;
    if (master.get_digital(DIGITAL_A)) ++held_ticks;
    const int connected = master.is_connected();
    if (connected != was_connected)
      std::fprintf(stderr, "CONTROLLER connected=%d at %u ms\n", connected, pros::millis());
    was_connected = connected;
    if (master.get_digital(DIGITAL_X)) {
      std::fprintf(stderr, "OPCONTROL presses=%d held_ticks=%d heading=%.2f partner_axis=%d\n", presses,
                   held_ticks, imu.get_heading(), partner.get_analog(ANALOG_LEFT_Y));
      return;
    }
    pros::delay(10);
  }
}
