// Synthetic team program for the tests/onshape_fixture.py tank-lift robot: the
// fixture's own opcontrol() with pros::MotorGroup instead of LemLib, plus a
// short autonomous(). Used by tests/acceptance_check_tests.py.
#include "main.h"
pros::Controller master(pros::E_CONTROLLER_MASTER);
pros::MotorGroup left_mg({-1, -2, -3}, pros::MotorGearset::blue);
pros::MotorGroup right_mg({4, 5, 6}, pros::MotorGearset::blue);
pros::Motor lift(7, pros::MotorGearset::green);
pros::Motor claw(8, pros::MotorGearset::red);
pros::Motor intake(9, pros::MotorGearset::blue);

void initialize() { left_mg.tare_position_all(); right_mg.tare_position_all(); }
void autonomous() {
  left_mg.move(80); right_mg.move(80);
  while (left_mg.get_position() < 360) pros::delay(10);
  left_mg.brake(); right_mg.brake();
  lift.move(127); pros::delay(500); lift.move(0);
}
void opcontrol() {
  while (true) {
    int dir = master.get_analog(ANALOG_LEFT_Y);
    int turn = master.get_analog(ANALOG_RIGHT_X);
    left_mg.move(dir + turn);
    right_mg.move(dir - turn);
    if (master.get_digital(DIGITAL_R1)) lift.move(127);
    else if (master.get_digital(DIGITAL_R2)) lift.move(-127);
    else lift.move(0);
    if (master.get_digital(DIGITAL_L1)) claw.move(100);
    else if (master.get_digital(DIGITAL_L2)) claw.move(-100);
    else claw.move(0);
    if (master.get_digital(DIGITAL_Y)) intake.move(127);
    else if (master.get_digital(DIGITAL_B)) intake.move(-127);
    else intake.move(0);
    pros::delay(20);
  }
}
