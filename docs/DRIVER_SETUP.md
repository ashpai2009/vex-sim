# Driving 1516X on Override

Run `./sim` from the repository, or double-click `run-1516X.command`. This builds and opens `robots/1516X/robot.json` with the articulated-v3 CAD pack. `./sim preview` is a static inspection mode; `./sim example` explicitly selects the example. Close an older simulator window, focus the new window, and press P if paused.

## Controls

| Mechanism | V5 / compatible gamepad | Keyboard |
| --- | --- | --- |
| Drive | Left stick forward/strafe; right X turn | W/S, D/A, Q/E |
| Lift | R1 up, R2 down | I/K |
| Parallel wrist | L1 | J |
| Perpendicular wrist | L2 | L |
| Match-loading wrist | L1+L2 | J+L |
| Both intakes inward | Y | G |
| Both intakes outward | B | H |

Wrist presets latch after release: parallel 0°, perpendicular −90°, match-loading +10°. Combined L1+L2 takes priority. Lift motion stops and holds when released; opposing lift commands cancel. Keyboard B changes brake/coast; it is distinct from the controller's B eject button.

The floor intake always spins when commanded. Floor-to-claw transfer accepts lying, end-first Pins only when the lift is at the bottom and the claw is perpendicular. Cups are not taken through the floor intake. Direct claw capture can retain one Cup and/or one Pin, including a compatible nested pair. B releases both. Capped spring/damper forces approximate the flexwheels; physical contact and robot reaction remain active.

F1 opens controls and Tab switches between robot and field/camera pages. F4 opens telemetry. O repeatedly cycles follow → overhead → orbit → follow. F recenters behind the bot; C selects orbit; drag and scroll adjust the camera. F2 switches keyboard-only/gamepad detection. Held keyboard inputs override the corresponding gamepad input, including mechanism buttons.

P/Space pauses, N steps while paused, R resets and Esc exits. V shows collision proxies. Keys 1–4 introduce a finite load through each Loader, 5–8 raise/lower them, M chooses Pin/Cup, and comma flips the next load. Blocked Loader mouths refuse insertion. Reset restores piece poses, stock, lift, wrist, held state and practice clock.

## Actual V5 controller

A real V5 Controller is not a standard GLFW USB gamepad. The implemented path is paired Controller → V5 Brain radio → Brain USB User port. The [bridge guide](V5_CONTROLLER.md) includes controller-only PROS firmware, build/upload instructions and serial framing. Launch with `./sim --v5-port /dev/cu.usbmodemYOUR_USER_PORT`. Invalid, disconnected or stale frames neutralize commands within 200 ms. No physical controller/Brain has been verified on this host.

For ordinary GLFW gamepads the profile includes X brake, A recenter, Back reset and Start pause. Serial bridge input currently maps drive and mechanism controls; serial edge shortcuts remain future work. Controller USB alone needs a separate documented UserFifo adapter.

## Ports, gearing and CAD

| Mechanism | Smart ports | Cartridge / gearing |
| --- | --- | --- |
| Front-left / front-right drive | 11 /12 | 600 RPM, external 2:1 reduction |
| Back-left / back-right drive | 20 /19 | 600 RPM, external 2:1 reduction |
| Lift | 6 /reversed 7 | 600 RPM, 7.112 mm spool estimate from team code |
| Wrist | reversed 9 | 200 RPM, 12/60 gearing |
| Claw rollers | 10 | 200 RPM; upper/lower shafts counterrotate |
| Floor intake and chained Toggle wheels | 8 | 600 RPM; rear ratio/polarity pending |
| IMU | 18 | 100 Hz modeled update |

The real-robot HoloLib `ashmitBranch` supplied the port map and drive settings; its template `main` branch differs. The owner's later confirmed controls supersede older program button bindings. Drive is robot-centric with heading correction disabled. IMU noise, drift and calibration delay remain zero until measured; encoder odometry is separate from ground truth and is not the team's exact EKF.

All three rail pairs are mapped: fixed 209/306, middle 134/144, final 160/438. The complete claw, four small gray flexwheels, shafts and supports follow the final carriage and wrist. The separate floor module and large rear Toggle wheels remain on the chassis. Final travel 640 mm, middle travel 320 mm and 8 kg total mass are provisional; CAD rail engagement is checked, but real travel and masses still need measurement.

## Graphics and practice scope

Balanced graphics retain the complete CAD geometry while disabling Retina resolution, multisampling and lighting effects. F3 toggles effects; `./sim hq` enables the expensive settings. The compact HUD keeps controls and telemetry off the main view until requested. Physics stays at 500 Hz and control at 100 Hz in either setting. Use `./sim bench --runs 3 --variant= --variant=--serial-physics` for repeated native timings rather than a single FPS sample.

`./sim skills` is a practice timer with placement diagnostics. Official Override scoring and a separate Skills layout are pending. See [field implementation](OVERRIDE_IMPLEMENTATION.md), [physics](PHYSICS.md) and [measurements](MEASUREMENT_PROTOCOL.md) for the limits of the current model.
