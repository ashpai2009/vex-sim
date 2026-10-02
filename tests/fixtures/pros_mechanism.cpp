#include "pros/api.hpp"
#include <cmath>
#include <cstdio>
// A two-motor arm wired like a lift pair: the profile records port 7 as
// reversed, and the code compensates with -7. Both must push the same way and
// read the same encoder, which comes from the arm joint through its gearing.
pros::Motor arm_a(6, pros::MotorGears::red), arm_b(-7, pros::MotorGears::red);
void autonomous() {
  for(int i=0;i<60;++i){arm_a.move_voltage(8000);arm_b.move_voltage(8000);pros::delay(10);}
  const double raised_a=arm_a.get_position(),raised_b=arm_b.get_position();
  const double speed=arm_a.get_actual_velocity();
  arm_a.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);arm_b.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  arm_a.brake();arm_b.brake();
  const double held=arm_a.get_position();
  pros::delay(500);
  std::fprintf(stderr,"ARM a=%.3f b=%.3f speed=%.3f hold_drift=%.3f current=%d\n",raised_a,raised_b,speed,
               std::abs(arm_a.get_position()-held),static_cast<int>(arm_a.get_current_draw()));
}
