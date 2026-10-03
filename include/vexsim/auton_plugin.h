#ifndef VEXSIM_AUTON_PLUGIN_H
#define VEXSIM_AUTON_PLUGIN_H

// Stable C boundary between a desktop autonomous library and the simulator.
// A plug-in is a native macOS dynamic library exporting the three functions
// below. The simulator owns time and physics; plug-ins receive sampled sensors
// and return normalized controls. Nothing in this header requires PROS/VEXcode.
#include <stdint.h>

#define VEXSIM_AUTON_ABI_VERSION 4
#define VEXSIM_AUTON_MAX_WHEELS 8
#define VEXSIM_AUTON_MAX_JOINTS 32
#define VEXSIM_AUTON_MAX_ACTIONS 32
#define VEXSIM_AUTON_NAME_BYTES 48
#define VEXSIM_AUTON_MAX_MOTORS 21

typedef struct vexsim_auton_joint {
  char name[VEXSIM_AUTON_NAME_BYTES];
  double position;       // degrees for hinges, metres for slides
  double speed;          // degrees/s for hinges, m/s for slides
  double voltage;        // applied motor voltage
} vexsim_auton_joint;

typedef struct vexsim_auton_motor {
  int32_t port, mapped;
  double encoder_deg, encoder_rpm;
} vexsim_auton_motor;

typedef struct vexsim_auton_state {
  double time_s;
  double x_m, y_m, heading_deg; // ground truth for a debugging/odometry adapter
  double vx_m_s, vy_m_s, yaw_rate_deg_s;
  double imu_rotation_deg, imu_heading_deg; // simulated device readings
  double odom_x_m, odom_y_m, odom_heading_deg;
  double lift_height_m, claw_angle_deg;
  int32_t held_pin, held_cup;
  uint32_t wheel_count, joint_count;
  double wheel_encoder_deg[VEXSIM_AUTON_MAX_WHEELS];
  double wheel_encoder_rpm[VEXSIM_AUTON_MAX_WHEELS];
  vexsim_auton_joint joints[VEXSIM_AUTON_MAX_JOINTS];
  // ABI 4: every profile motor's own encoder (cartridge-output degrees, RPM),
  // positive for a positive command before the profile's reversal. mapped is 0
  // when the simulator cannot tell how far that motor has turned.
  uint32_t motor_count;
  vexsim_auton_motor motors[VEXSIM_AUTON_MAX_MOTORS];
} vexsim_auton_state;

typedef struct vexsim_auton_action {
  char name[VEXSIM_AUTON_NAME_BYTES]; // profile's controls.actions command
  double value;        // signed motor effort, [-1, 1]
  double target;       // degrees for hinge pose, metres for slide pose
  int32_t latch;       // 1 for target pose, 0 for timed effort
  int32_t toggle;      // 1 for a held pneumatic toggle binding
} vexsim_auton_action;

typedef struct vexsim_auton_command {
  double forward, strafe, turn; // robot-frame effort, [-1, 1]
  double lift, claw, intake, gripper, toggle_roller;
  int32_t wrist_pose;  // 0 keep, 1 perpendicular, 2 parallel, 3 match-load
  uint32_t action_count;
  vexsim_auton_action actions[VEXSIM_AUTON_MAX_ACTIONS];
  // One requested Match Load this update: 0 none, 1 Pin, 2 Cup, 3 nested pair.
  // With a load request, loader is the configured Override Loader index 0..3.
  int32_t load_kind, load_loader;
  // Optional raw wheel outputs in the robot profile's wheel order. Set count to
  // zero for forward/strafe/turn mixing, or to wheel_count for direct control.
  uint32_t wheel_override_count;
  double wheel_effort[VEXSIM_AUTON_MAX_WHEELS];
  // ABI 4: with direct wheel outputs, each wheel motor's zero-voltage mode.
  // 0 keeps the simulator's brake toggle, 1 coasts, 2 shorts the windings
  // (V5 brake). Hold is a position loop the plug-in runs through its effort.
  int32_t wheel_stop[VEXSIM_AUTON_MAX_WHEELS];
} vexsim_auton_command;

// Optional driver-control extension. A library that exports the two functions
// below can also run a team's driver code (PROS opcontrol(), VEXcode
// usercontrol()); one without them is autonomous only. It needs no ABI bump.
#define VEXSIM_RUN_AUTONOMOUS 0
#define VEXSIM_RUN_DRIVER 1
// One V5 Controller sample. analog is left X, left Y, right X, right Y in VEX
// counts -127..127 (up and right positive). Button bits, from bit 0: L1, L2,
// R1, R2, Y, B, X, A, Up, Down, Left, Right. connected 0 means no controller:
// every reading is neutral, as on a V5 Brain whose controller dropped out.
#define VEXSIM_CONTROLLER_BUTTONS 12
typedef struct vexsim_controller_input {
  int32_t connected;
  int32_t analog[4];
  uint32_t buttons;
} vexsim_controller_input;

#ifdef __cplusplus
extern "C" {
#endif
// Optional: called before vexsim_auton_reset with VEXSIM_RUN_AUTONOMOUS or
// VEXSIM_RUN_DRIVER. Return 0 when the library can run that mode.
int vexsim_program_mode(int32_t mode);
// Optional: in driver mode, called before every vexsim_auton_step with the
// controller as it is at that control tick.
void vexsim_controller_update(const vexsim_controller_input* input);
// Return VEXSIM_AUTON_ABI_VERSION. A mismatch is rejected before reset/step.
int vexsim_auton_abi(void);
// Called at the chosen start pose. Return 0 on success; any other value fails.
int vexsim_auton_reset(const vexsim_auton_state* state);
// Called once per simulator control tick. Return 1 with a command, 0 when done,
// or a negative value on error. The command is zero-initialized by the host.
int vexsim_auton_step(const vexsim_auton_state* state, double dt_s,
                     vexsim_auton_command* command);
#ifdef __cplusplus
}
#endif

#endif
