# Driving 1516X on Override

Run `./sim` from the repository, or double-click `run-1516X.command`. When the private `robots/local/1516X-tank/robot.json` package exists, this opens the new six-wheel tank bot; otherwise it uses `robots/1516X/robot.json` with the articulated-v4 CAD pack. The controls below describe the older robot. The tank controls and current calibration limits are in `robots/local/1516X-tank/TANK_REVIEW.md`. `./sim preview` is a static inspection mode; `./sim example` explicitly selects the example. Close an older simulator window, focus the new window, and press P if paused.

## Controls

| Mechanism | V5 / compatible gamepad | Keyboard |
| --- | --- | --- |
| Drive | Left stick forward/strafe; right X turn | W/S, D/A, Q/E |
| Toggle drive front | Down: claw-front / intake-front | Down arrow |
| Lift | R1 up, R2 down | I/K |
| Parallel wrist | L1 | J |
| Perpendicular wrist | L2 | L |
| Match-loading wrist | L1+L2 | J+L |
| Both intakes inward | Y | G |
| Both intakes outward | B | H |

Down toggles the driver's robot-relative frame by 180°: forward and strafe reverse together, while turn keeps its normal clockwise/counterclockwise direction. The HUD's **FRONT** row shows **Claw** or **Intake**. Reset restores claw-front driving. Wrist presets latch after release: parallel 0°, perpendicular −90°, match-loading +10°. Combined L1+L2 takes priority. Lift motion stops and holds when released; opposing lift commands cancel. Keyboard B changes brake/coast; it is distinct from the controller's B eject button.

The floor intake always spins when commanded. Floor-to-claw transfer accepts lying, end-first Pins only when the lift is at the bottom and the claw is perpendicular. Cups are not taken through the floor intake. Direct claw capture can retain one Cup and/or one Pin, including a compatible nested pair. B releases both. If an exterior floor Cup rests above the horizontal claw plate, the Goal HUD says `CUP BLOCKED BY CLAW` rather than `READY`; the wide rim cannot drop through the smaller aperture. Capped spring/damper forces approximate the flexwheels; physical contact and robot reaction remain active.

F1 opens controls and Tab switches between robot and field/camera pages. F4 opens telemetry. O repeatedly cycles follow → driver → overhead → orbit → follow. T selects the fixed field-side driver viewpoint, F recenters behind the bot, and C selects orbit; drag and scroll adjust the camera. F2 switches keyboard-only/gamepad detection. Held keyboard inputs override the corresponding gamepad input, including mechanism buttons.

P/Space pauses, N steps while paused, R resets and Esc exits. V shows collision proxies. Keys 1–4 introduce a finite load through each Loader, 5–8 raise/lower them, M chooses Pin/Cup, and comma flips the next load. The HUD reports introduced, blocked and depleted requests. A piece anywhere in the chute or beneath its bottom opening blocks another load. Skills accepts Match Loads through red Loaders 1–2 only. Reset restores piece poses, stock, lift, wrist, held state and practice clock.

## Actual V5 controller

Connect the powered-on V5 Controller directly to the Mac with a micro-USB data cable and run `./sim`. The native HID reader discovers it automatically; the HUD shows **V5 USB connected**. No Brain, firmware upload or serial port is required. Run `./sim controller` for a live input-only check. See the [Controller guide](V5_CONTROLLER.md) for macOS troubleshooting and verification evidence. All twelve physical buttons were verified on the connected Controller.

Direct V5 input uses the same profile bindings and command shaping as keyboard/gamepad driving. X toggles brake/coast and A recenters the camera. F2 selects keyboard-only/automatic input. Disconnect and 200 ms report timeout neutralize Controller requests; the lift/wrist hold their selected positions. Hotplug discovery is implemented; physical reconnect and end-to-end latency remain acceptance checks.

The optional paired Controller → Brain radio → Brain USB User port bridge remains available with `./sim --v5-port /dev/cu.usbmodemYOUR_USER_PORT`. Brain/radio hardware verification remains pending. USB and serial V5 paths now support profile-bound edge shortcuts; ordinary GLFW gamepads also provide Back reset and Start pause.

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

All three rail pairs are mapped: fixed 209/306, middle 134/144, final 160/438. The complete claw, four small gray flexwheels, shafts and supports follow the final carriage and wrist. The current practice profile moves the complete wrist and its fixed motor/pinion/hinge hardware 70 mm forward on visible supports; setting `mechanisms.claw.reach_extension_m` to zero restores the source-CAD mount reach. Real reach and support mass remain unmeasured. The separate floor module and large rear Toggle wheels remain on the chassis. Final travel 640 mm, middle travel 320 mm and 8 kg total mass are provisional; CAD rail engagement is checked, but real travel and masses still need measurement.

## Graphics and practice scope

Balanced graphics retain the complete active CAD pack and contact shadows while disabling Retina resolution and planar reflections. Large windows keep up to 1.5 million scene pixels before scaling, with the HUD drawn at window resolution; this is appreciably sharper than the older 600,000-pixel limit at 1600×1000. F5 restores native scene resolution and `./sim hq` enables multisampling, Retina resolution, and reflections. F3 cycles fast lighting, studio shadows and reflections; studio shadows are the default. F1 opens a full-width controls card at the minimum window size, Tab switches its page, and the compact status cards disappear while a larger panel is open. The neutral studio backdrop and outer flooring are render-only geometry; the competition perimeter remains part of the field. Physics stays at 500 Hz and control at 100 Hz. Latest-state response is the default; F6 selects pre-step render/physics overlap. Use `./sim bench --runs 3 --variant= --variant=--overlap-render` for repeated native timings rather than a single FPS sample.

`./sim skills` uses the Override v2.0 RSC4 starting layout, reduced reserve and red-Loader access with a 60-second timer. Official scoring remains pending, so its placement count is explicitly diagnostic. See [field implementation](OVERRIDE_IMPLEMENTATION.md), [physics](PHYSICS.md) and [measurements](MEASUREMENT_PROTOCOL.md) for the limits of the current model.
