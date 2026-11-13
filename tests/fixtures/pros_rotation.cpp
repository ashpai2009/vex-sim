// Step 11 facade regression (tests/pros_compat_tests.py): PROS 4 MotorGroup, Rotation
// sensors on the profile's ideal tracking wheels, IMU status and acceleration, a
// static/ asset through the PROS-style ASSET() macro, a quoted header beside its
// library (include/<dir>/ quote path) and GCC's bits/stdc++.h.
#include "main.h"
#include "fixturelib/asset.hpp"
#include "fixturelib/helper.hpp"
#include <bits/stdc++.h>
ASSET(path_txt);
pros::MotorGroup left({-5, 4, -3}, pros::MotorGearset::blue);
pros::MotorGroup right({6, -9, 7}, pros::MotorGearset::blue);
pros::Imu imu(10);
pros::Rotation horizontal(20);
pros::Rotation vertical(-11);
void initialize() { imu.reset(true); vertical.reset_position(); horizontal.reset_position(); }
void autonomous() {
  pros::lcd::print(0, "asset %d %c", int(path_txt.size), char(path_txt.buf[0]));
  pros::lcd::print(1, "helper %d", fixture_helper());
  pros::lcd::print(2, "status %d gears %d", int(imu.get_status()), int(left.get_gearing_all().at(0)));
  left.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE); right.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
  left.move(-60); right.move(60);   // counterclockwise in place, from rest
  pros::delay(800);
  left.move(0); right.move(0); pros::delay(1000);
  pros::lcd::print(4, "turn %d %d imu %.1f", vertical.get_position(), horizontal.get_position(), imu.get_rotation());
  vertical.reset_position(); horizontal.reset_position();
  left.move(80); right.move(80);
  double peak = 0;
  for (int i = 0; i < 100; ++i) { pros::delay(10); peak = std::max(peak, imu.get_accel().y); }
  left.move(0); right.move(0); pros::delay(1000);
  pros::lcd::print(3, "straight %d %d accel %.2f", vertical.get_position(), horizontal.get_position(), peak);
}
