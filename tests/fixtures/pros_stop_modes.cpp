#include "pros/api.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#ifndef STOP_MODE
#define STOP_MODE pros::E_MOTOR_BRAKE_COAST
#endif
// Drive, stop through the configured brake mode, and report how far each motor
// moved after the stop and how fast it is turning one second later.
pros::Motor motors[]{pros::Motor(1),pros::Motor(-2),pros::Motor(3),pros::Motor(-4)};
void autonomous() {
  for(auto& motor:motors)motor.set_brake_mode(STOP_MODE);
  const auto start=pros::millis();
  while(pros::millis()-start<400){
    for(auto& motor:motors)motor.move(100);
    pros::delay(10);
  }
  double at_stop[4];
  for(int i=0;i<4;++i){at_stop[i]=motors[i].get_position();motors[i].brake();}
  pros::delay(1000);
  double drift=0,speed=0;
  for(int i=0;i<4;++i){
    drift=std::max(drift,std::abs(motors[i].get_position()-at_stop[i]));
    speed=std::max(speed,std::abs(motors[i].get_actual_velocity()));
  }
  std::fprintf(stderr,"STOP mode=%d drift_deg=%.3f speed_rpm=%.3f\n",
               static_cast<int>(motors[0].get_brake_mode()),drift,speed);
}
