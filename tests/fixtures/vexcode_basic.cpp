#include "vex.h"
using namespace vex;
motor front_left(PORT1,ratio18_1,false), front_right(PORT2,ratio18_1,true);
motor back_left(PORT3,ratio18_1,false), back_right(PORT4,ratio18_1,true);
inertial inertial_sensor(PORT5);
brain Brain;
competition Competition;
void autonomous() {
  const auto start=Brain.timer(msec);
  while(Brain.timer(msec)-start<500){
    front_left.spin(fwd,6,volt);front_right.spin(fwd,6,volt);
    back_left.spin(fwd,6,volt);back_right.spin(fwd,6,volt);
    wait(10,msec);
  }
  if(front_left.position(deg)<1 || inertial_sensor.heading(deg)<0)
    throw std::runtime_error("VEXcode virtual sensors failed");
  front_left.stop();front_right.stop();back_left.stop();back_right.stop();
}
void usercontrol(){}
int main(){Competition.autonomous(autonomous);Competition.drivercontrol(usercontrol);return 0;}
