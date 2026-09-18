// Copy into src/main.cpp of a SEPARATE empty PROS V5 project.
// This program only reads the controller and prints input. It creates no motors.
#include "main.h"
#include <cstdio>
#include <cstdint>

void initialize() {}
void disabled() {}
void competition_initialize() {}
void autonomous() {}
void opcontrol() {
  pros::Controller master(pros::E_CONTROLLER_MASTER);
  const pros::controller_digital_e_t keys[]{
    pros::E_CONTROLLER_DIGITAL_L1,pros::E_CONTROLLER_DIGITAL_L2,
    pros::E_CONTROLLER_DIGITAL_R1,pros::E_CONTROLLER_DIGITAL_R2,
    pros::E_CONTROLLER_DIGITAL_Y,pros::E_CONTROLLER_DIGITAL_B,
    pros::E_CONTROLLER_DIGITAL_X,pros::E_CONTROLLER_DIGITAL_A,
    pros::E_CONTROLLER_DIGITAL_UP,pros::E_CONTROLLER_DIGITAL_DOWN,
    pros::E_CONTROLLER_DIGITAL_LEFT,pros::E_CONTROLLER_DIGITAL_RIGHT};
  std::uint32_t sequence=0;
  while(true) {
    const bool connected=master.is_connected()==1;
    int axes[4]{};unsigned buttons=0;
    if(connected) {
      axes[0]=master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X);
      axes[1]=master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
      axes[2]=master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
      axes[3]=master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);
      for(unsigned i=0;i<12;++i)if(master.get_digital(keys[i])==1)buttons|=1u<<i;
    }
    std::printf("VEXSIM1 %lu %d %d %d %d %d %u\n",static_cast<unsigned long>(sequence++),
      connected?1:0,axes[0],axes[1],axes[2],axes[3],buttons);
    std::fflush(stdout);
    pros::delay(10);
  }
}
