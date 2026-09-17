# Driver setup: ports, controls and practice

One file holds everything about your robot: [`robots/1516X/robot.json`](../robots/1516X/robot.json).
Edit it, save, and relaunch — nothing is compiled into the simulator.

```sh
./build/vex-sim robots/1516X/robot.json           # practice
./build/vex-sim robots/1516X/robot.json --skills  # driver skills against the clock
```

## 1. Motor ports

The `motors` array is the port map. It is pre-filled from `HoloLib` `main.cpp` on
the `main` branch; correct anything that has changed since.

```json
{"name": "drive_fl", "port": 3, "reversed": false, "cartridge_rpm": 600, "assignment": "wheel0"}
```

| Field | Meaning |
| --- | --- |
| `port` | V5 smart port, 1..21, unique across the robot |
| `reversed` | `true` is the same as a negative port in PROS; it drives that corner backwards |
| `cartridge_rpm` | 100 (red), 200 (green) or 600 (blue). Drive motors must match `free_speed_rpm` |
| `assignment` | `wheel0`..`wheel3` for the drivetrain, or a mechanism name such as `lift`, `claw`, `intake` |

Wheel order is `wheel0` front-left, `wheel1` front-right, `wheel2` rear-left,
`wheel3` rear-right. Every wheel needs the same number of drive motors, and
motors on one wheel must agree about `reversed` — two motors on one shaft
fighting each other is rejected rather than simulated.

Currently mapped from your code: drive on ports 3, 2, 4, 1 (blue), lift on 18
and 19 (blue). The claw rotate and intake ports are **placeholders** (20 and 17)
because `main` has no claw code yet. Set them to the real ports.

Sensors are recorded in `_sensors` for completeness: IMU on 10, AI Vision on 8.
Neither is simulated yet, so odometry drift and vision are not reproduced.

## 2. Controllers

**A USB gamepad works now.** Plug in any controller the OS exposes as a gamepad
(Xbox, PlayStation, or anything with an SDL mapping) and it is picked up
automatically. `controls.device` can force `keyboard` or `gamepad`.

**A V5 controller does not, and this is worth knowing before you try.** Plugged
into a computer over USB, the V5 controller enumerates as a serial device for
field control and programming, not as an HID gamepad, so nothing on the computer
sees its sticks. Getting real V5 sticks into the simulator needs a small program
running on the brain that streams the controller state over USB serial, plus a
reader on this side. That bridge is not built yet; it is the first item under
"Controls and autonomous work" in the plan. Until then, practice with a USB
gamepad or the keyboard — the shaping, mixing and field-centric maths are the
same either way.

### Stick mapping

Defaults match your `opcontrol`: left stick Y forward, left stick X strafe,
right stick X turn.

```json
"forward": {"axis": "left_y", "invert": false}
```

Axes are `left_x`, `left_y`, `right_x`, `right_y`, `trigger_l`, `trigger_r` or
`none`. Set `invert` if a stick drives the wrong way.

### Buttons

```json
"buttons": {"brake": "b", "reset": "back", "pause": "start", "recenter": "y",
            "lift_up": "r1", "lift_down": "r2", "claw_up": "up", "claw_down": "down",
            "intake": "a", "eject": "x"}
```

Names: `a`, `b`, `x`, `y`, `l1`, `r1`, `l2`, `r2`, `start`, `back`, `up`, `down`,
`left`, `right`. An empty name leaves that action on the keyboard only.

### Keyboard

| Keys | Action |
| --- | --- |
| W / S, D / A, Q / E | forward, strafe, turn (from `drive_keys`) |
| I / K | lift up / down |
| J / L | claw toward the far side / toward the floor |
| G / H | intake / eject |
| P, N, R, B | pause, single step, reset, brake or coast |
| C, O, F, V | orbit, overhead, third person, show collision proxies |

`mechanism_keys` sets the six mechanism letters. They must be unique, uppercase,
and must not collide with a drive key or with P, N, R, B, C, O, F or V.

## 3. Feel: curves, field-centric and heading hold

These reproduce `Chassis::driveControl`, so the simulator should feel like the
robot rather than like a generic game.

```json
"movement_curve": {"deadband": 0.0394, "exponent": 1.01, "minimum_output": 0.0394},
"rotation_curve": {"deadband": 0.0394, "exponent": 1.028, "minimum_output": 0.0394}
```

Values are fractions of full stick travel, so `0.0394` is your 5 counts out of
127, and the exponents are your `curve_multipler` values. Raising the exponent
softens the centre of the stick; 1.0 is perfectly linear.

`"field_centric": true` matches your `opcontrol`: the stick points where the
driver looks, and the robot works out its own heading. Set it false for
robot-centric driving.

`heading_hold` is your heading-correction PID. It re-arms its target whenever you
stop turning, waits `settle_s`, then holds.

> **A finding from your code, worth checking on the robot.** In
> `driveControl`, `forward` and `sideways` are converted to millivolts by
> `applyCurve` (`JOYSTICK_SCALING_FACTOR = 12000/127`), but the heading
> correction is passed to `drive()` in raw joystick counts and clamped to
> `MAX_CORRECTION = 40`. Since `drive()` treats all three as millivolts, the
> correction can only ever ask for 40 mV of 12000 — about 0.3% authority. The
> simulator keeps your gains as written, so it behaves like the robot does today.
> To feel what the correction was meant to do, raise `kp` toward 2.0 here first
> and see whether you want it on the robot.

## 4. Mechanisms

The `mechanisms` block describes the cascade lift and the claw.

The lift is modelled as one linear gearing from motor to carriage:
motor → `gear_ratio` (12/84) → spool of `spool_radius_m` (1.5 in) → cable →
`stage_multiplier` for the cascade. `stage_multiplier` is 1.0 because your
measured hold voltage (1750 mV for a 2 kg carriage) implies it; if you re-measure
the hold voltage, that number is what to update. Two blue motors through that
chain give roughly 0.34 m/s of carriage speed and about 13 kgf of stall force.

When you let go of the lift, it holds the height it was left at with gravity
feedforward plus `hold_kp_v_per_m` / `hold_kd_v_per_m_s`, which are your LQR `K`
gains converted from motor degrees into metres.

The claw rotates about the robot's left-right axis between `min_angle_deg`
(-90, pointing at the floor) and `max_angle_deg` (0, pointing away from the
robot), starting at `start_angle_deg`. Running the intake picks up the nearest
game piece within `intake_reach_m` of the claw's grip point and holds it with a
capped force, so the piece's weight loads the lift and a hard enough hit strips
it back out. Reversing the intake drops it.

**Measure these before trusting them:** `travel_m`, the claw's length, mass and
gearing, `intake_reach_m` and `hold_force_n` are estimates. The claw pivot must
also sit outside the chassis collision box, or the mechanism jams against its own
frame — the profile's `_position_note` marks where to put the real standoff.

## 5. What is cross-checked, and what is not

Cross-checked against your CAD and your code, and consistent in both:

- X-drive geometry: 229.0 mm track and 256.4 mm wheelbase from CAD, against
  `ChassisConfig` 9.1 in × 10.25 in.
- 2:1 external reduction: a 36T meshing a 72T at every corner in CAD, against
  `gearRatio = 0.5`.
- 3.25 in omni wheels on blue cartridges, four drive motors.
- Free speed: 600 rpm through 2:1 gives 300 rpm wheels and 1.30 m/s of wheel
  surface speed. An X-drive chassis travels √2 times that — about **1.84 m/s,
  4.1 mph** — because each 45° wheel only supplies cos(45°) of the motion. The
  simulator reaches about 1.55 m/s loaded, which is 84% of that limit.

Still assumptions, listed in the profile's `provisional` field and shown in the
on-screen overlay: total mass, centre of mass, inertia, all friction and
efficiency numbers, the lift travel, every claw number, and the whole field
layout. Nothing here has been compared against a measured run of the real robot,
so use it for driver practice and layout work, not for predicting match results.
