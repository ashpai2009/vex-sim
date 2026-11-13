// Synthetic PROS fixture: a solenoid on 3-wire port 'B' toggled with A, as a team's
// pneumatic claw is. With PISTON_UNMAPPED_PORT it writes port 'C' instead, which no
// profile piston claims, and must be refused rather than appear to fire.
#include "main.h"
pros::Controller master(pros::E_CONTROLLER_MASTER);
#ifdef PISTON_UNMAPPED_PORT
pros::adi::DigitalOut claw('C');
#else
pros::adi::DigitalOut claw('B');
#endif
void opcontrol() {
  bool out = false;
  while (true) {
    if (master.get_digital_new_press(DIGITAL_A)) {
      out = !out;
      claw.set_value(out);
    }
    if (master.get_digital(DIGITAL_X)) break;
    pros::delay(10);
  }
}
