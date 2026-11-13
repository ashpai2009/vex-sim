// Synthetic team 88X driver code: a LABELLED FIXTURE for import testing.
// There is no team 88X and no robot; written 2026-11-11 for the simulator's
// second import rehearsal. VEXcode V5 C++: X-drive, two-motor lift as a
// motor_group, and a pneumatic clamp toggled on A.
#include "vex.h"

using namespace vex;

brain Brain;
controller Controller1 = controller(primary);

motor FrontLeft = motor(PORT11, ratio18_1, false);
motor FrontRight = motor(PORT2, ratio18_1, true);
motor BackLeft = motor(PORT13, ratio18_1, false);
motor BackRight = motor(PORT4, ratio18_1, true);
motor LiftLeft = motor(PORT5, ratio36_1, false);
motor LiftRight = motor(PORT6, ratio36_1, true);
motor_group Lift = motor_group(LiftLeft, LiftRight);
digital_out Clamp = digital_out(Brain.ThreeWirePort.A);

void usercontrol(void) {
  bool clamped = false;
  bool aWasPressed = false;
  while (true) {
    int y = Controller1.Axis3.position();
    int x = Controller1.Axis4.position();
    int r = Controller1.Axis1.position();
    FrontLeft.spin(forward, y + x + r, percent);
    FrontRight.spin(forward, y - x - r, percent);
    BackLeft.spin(forward, y - x + r, percent);
    BackRight.spin(forward, y + x - r, percent);

    if (Controller1.ButtonR1.pressing()) {
      Lift.spin(forward, 100, percent);
    } else if (Controller1.ButtonR2.pressing()) {
      Lift.spin(reverse, 100, percent);
    } else {
      Lift.stop(hold);
    }

    bool aPressed = Controller1.ButtonA.pressing();
    if (aPressed && !aWasPressed) {
      clamped = !clamped;
      Clamp.set(clamped);
    }
    aWasPressed = aPressed;

    wait(10, msec);
  }
}

int main() {
  competition Competition;
  Competition.drivercontrol(usercontrol);
  while (true) {
    wait(100, msec);
  }
}
