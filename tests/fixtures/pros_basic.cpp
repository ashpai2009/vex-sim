#include "pros/api.hpp"
#include <stdexcept>
pros::Motor left_front(1), right_front(-2), left_back(3), right_back(-4);
pros::Imu imu(5);
void initialize() { left_front.tare_position(); }
void autonomous() {
  const auto start=pros::millis();
  while(pros::millis()-start<500) {
    left_front.move(60);right_front.move(60);left_back.move(60);right_back.move(60);
    pros::delay(10);
  }
  if(left_front.get_position()<1 || imu.get_heading()<0) throw std::runtime_error("virtual sensors failed");
  left_front.move(0);right_front.move(0);left_back.move(0);right_back.move(0);
}
