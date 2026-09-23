# Real VEX V5 Controller on macOS

## Direct Controller USB — default

Connect the powered-on V5 Controller directly to the Mac with a micro-USB **data** cable, then run:

```sh
./sim
```

The simulator automatically reads the Controller's USB joystick interface. The HUD shows **V5 USB connected** when fresh input is arriving. No Brain, pairing, PROS project, firmware upload or serial-port argument is needed for this connection. Close an older simulator window before launching the new build. F2 switches between keyboard-only and automatic Controller/gamepad input; held keyboard input takes priority per control group.

| V5 input | Robot action |
|---|---|
| Left stick | Robot-relative translation |
| Right X | Turn; rightward stick turns clockwise in the 1516X profile |
| A | Start or resume from the ready/pause screen; recenter the follow camera while driving |
| Down | Toggle the drive front between the claw and floor-intake sides |
| Up | Introduce the selected Match Load at the nearest eligible Loader |
| Left | Raise/lower the nearest eligible Loader |
| Right | Select Pin/Cup for the next Match Load |
| R1 / R2 | Lift up / down; both stops |
| L1 | Wrist parallel to the ground |
| L2 | Wrist perpendicular to the ground |
| L1 + L2 | Wrist 10 degrees beyond parallel for match-loading |
| Y / B | Intake / eject with floor, claw and chained Toggle wheels |
| X / A | Brake/coast toggle / recenter camera in the 1516X profile |

The drive-front toggle rotates translation controls 180°, reversing forward and strafe while preserving turn direction. The HUD reports the active front, and reset restores claw-front driving. The wrist presets latch after release. Lift motion stops and holds when released. Unplugging the Controller immediately clears its inputs; an interrupted report stream becomes neutral after 200 ms. Reconnecting resumes discovery automatically. The lift and wrist retain their commanded positions when inputs stop. This software only reads HID input; it does not upload firmware or send output reports to the Controller.

### Check the connection

```sh
./sim controller       # live input-only check for 20 seconds
./sim controller 60    # longer check, including unplug/reconnect
```

The check prints device detection, live/stale input, stick values, pressed buttons, raw reports and a final valid-report count. It works without loading private CAD or opening a simulator window. A disconnected Controller may also use its buttons/sticks to navigate its own screen; that does not prevent receiving the USB joystick reports.

If the HUD does not show a live connection:

1. Turn the Controller on, use a data-capable cable, and try unplugging/reconnecting.
2. Press F2 if keyboard-only mode is selected; check that `controls.device` is `auto` or `gamepad` in the robot profile.
3. Run `./sim controller` to distinguish absent hardware from simulator controls. On macOS, an HID access error can result from application sandbox restrictions or privacy permissions. If macOS requests Input Monitoring, allow the application actually launching the simulator (for example Terminal), then relaunch. The simulator does not modify privacy settings.

The Controller may also create `/dev/cu.usbmodem…`. Direct USB joystick input uses HID rather than that serial port; do not pass the Controller's serial port to `--v5-port`.

### Report format and verification

The connected Controller exposes vendor/product `2888:0503`, Generic Desktop/Joystick usage `1:4`, an eight-byte report with ID 1, four axes centered at 127 with range 0..254, sixteen digital bits, and a hat with neutral value 8. The native reader matches only this interface and reads arrival timestamps so queued old reports cannot extend the watchdog.

All twelve physical buttons were verified on the connected Controller in prompted, ordered live checks on September 18, 2026:

| Physical button | USB digital bit |
|---|---|
| B, A, Y, X | 0, 1, 2, 3 |
| L1, R1, L2, R2 | 4, 5, 6, 7 |
| Up, Down, Left, Right | 12, 13, 14, 15 |

The four axis bytes are left X/Y and right X/Y. Left-forward and right-right movements verified their order/polarity. D-pad reports also contained the matching hat positions. A 120-second check received 14,997 valid reports, consistent with approximately 125 Hz. End-to-end input-to-render latency and physical unplug/reconnect recovery were not measured in that check.

The `v5-usb` native suite checks observed button/axis mappings, combined L1/L2, shared Y/B rollers, opposing lift commands, diagonals, report bounds, timestamp ordering, unchanged-report heartbeat, disconnect, watchdog and receiver reconnection. Ordinary mapped GLFW gamepads remain supported when no direct V5 Controller is present.

VEX engineer James Pearman also reports direct USB gamepad operation on Mac in [this firsthand VEX Forum post](https://www.vexforum.com/t/is-it-possible-to-use-the-v5-controller-with-a-pc/81392/7). This project's connected-device descriptor and live input checks establish the mapping used here. Earlier project documentation saying the Controller was not a USB joystick was incorrect.

## Optional Brain USB bridge

The earlier serial bridge remains available if you want a paired Controller/radio path instead of direct Controller USB:

1. Create a **separate** empty PROS V5 project and copy `controller-bridge/pros/src/main.cpp` into its `src/main.cpp`. Its generated `include/main.h` works; a minimal header is also supplied. Build and upload into an identified unused program slot. The bridge creates no motor objects and sends no motor commands.
2. Pair the Controller with the Brain and run the bridge program. It reports input every 10 ms through the PROS controller API and flushes stdout.
3. Connect the Brain to the Mac by USB. Identify its **User/console** serial port in VEXcode or the VEX VS Code extension. Close another terminal consuming that port.
4. Run `./sim --v5-port /dev/cu.usbmodemYOUR_USER_PORT`. This explicit option selects serial input instead of direct HID discovery.

The HUD identifies this path as **V5 Brain bridge**. Hardware verification of the Brain/radio path remains pending; direct USB verification does not validate it. Reading Brain stdout through the Controller's separate communications interface would require VEX User FIFO, but that is unnecessary for the direct joystick path.

Each serial line is `VEXSIM1 sequence connected leftX leftY rightX rightY buttons`. Sticks are -127..127. Sequence is unsigned 32-bit and wraps. Button bits 0..11 are L1, L2, R1, R2, Y, B, X, A, Up, Down, Left, Right. Noise, invalid ranges, repeated/older sequences and oversized lines do not refresh its 200 ms watchdog. The `v5-input` suite exercises the POSIX tty transport with a pseudo-terminal. Firmware syntax was checked against the team's local PROS SDK; no hardware firmware was uploaded during these simulator changes.

Bridge sources: [PROS Controller API](https://pros.cs.purdue.edu/v5/pros-4/controller.html), [VEX Controller API](https://api.vex.com/v5/home/cpp/Controller/index.html), and the serial library author's [V5 serial protocol explanation](https://vexide.dev/blog/posts/serial-deep-dive/).
