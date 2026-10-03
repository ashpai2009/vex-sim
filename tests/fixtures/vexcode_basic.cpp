#include "vex.h"
#include <cmath>
using namespace vex;
motor front_left(PORT1,ratio18_1,false), front_right(PORT2,ratio18_1,true);
motor back_left(PORT3,ratio18_1,false), back_right(PORT4,ratio18_1,true);
inertial inertial_sensor(PORT5);
brain Brain;
motor_group left_drive(front_left,back_left), right_drive(front_right,back_right);
competition Competition;
bool pre_auton_ran=false;
void pre_auton(){pre_auton_ran=true;}
void autonomous() {
  if(!pre_auton_ran)throw std::runtime_error("VEXcode pre_auton was skipped");
  const auto start=Brain.timer(msec);
  while(Brain.timer(msec)-start<500){
    left_drive.spin(fwd,6,volt);right_drive.spin(fwd,6,volt);
    wait(10,msec);
  }
  inertial_sensor.setRotation(20,deg);
  if(left_drive.position(deg)<1 || inertial_sensor.heading(deg)<19)
    throw std::runtime_error("VEXcode virtual sensors failed");
  // Hold servoes each motor back to where it stopped.
  const double held=left_drive.position(deg);
  left_drive.stop(hold);right_drive.stop(hold);
  wait(300,msec);
  if(std::abs(left_drive.position(deg)-held)>3)throw std::runtime_error("VEXcode hold did not hold");
  left_drive.stop();right_drive.stop();
}
void usercontrol(){}
int main(){Competition.autonomous(autonomous);Competition.drivercontrol(usercontrol);return 0;}
