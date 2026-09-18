# Real VEX V5 controller

The simulator accepts a real V5 controller through a small PROS program running
on a V5 Brain. Pair the controller with the Brain, connect the Brain to the Mac
by USB, and read the Brain's **user / console** serial port. Ordinary USB gamepads
remain supported separately.

1. Create a separate empty PROS V5 project, and copy
   `controller-bridge/pros/src/main.cpp` into its `src/main.cpp`. Its normal
   generated `include/main.h` works; a minimal header is also supplied here.
   Build that project in PROS and upload it into an unused program slot.
   The supplied bridge creates no motor objects and sends no motor commands.
2. Run the bridge program with the controller paired. It reports input every
   10 ms using the PROS controller API and flushes stdout.
3. Identify the Brain's user port in VEXcode / the VEX VS Code extension's
   device list. On macOS it normally appears as `/dev/cu.usbmodem…`. Use the
   **user** port, rather than choosing between the two Brain ports by guesswork.
   Close any terminal currently consuming that port.
4. From the simulator repository, run:

   ```sh
   ./sim run --v5-port /dev/cu.usbmodemYOUR_USER_PORT
   ```

The HUD shows whether fresh V5 input is arriving. Keyboard keys still take
priority per control group. F2 selects keyboard-only input. Stale input,
controller disconnection, invalid packets and serial errors neutralize the
controller's drive and motor requests; the lift and wrist retain their selected
positions. The watchdog expires after 200 ms without a new valid sequence.

| V5 input | Robot action |
|---|---|
| Left stick | Robot-relative translation |
| Right X | Turn; rightward stick turns clockwise |
| R1 / R2 | Lift up / down; both stops |
| L1 | Wrist parallel to the ground |
| L2 | Wrist perpendicular to the ground |
| L1 + L2 | Wrist 10 degrees beyond parallel for match-loading |
| Y / B | Intake / eject with floor, claw and chained Toggle wheels |

The controller's own USB port exposes VEX communication. Receiving Brain stdout
through that connection requires VEX's User FIFO protocol, so this first native
bridge uses the Brain user port. Plugging an unpaired controller alone into the
Mac does not make it a GLFW gamepad. A controller-USB FIFO transport remains a
separate future adapter; the input and command protocol are already shared.

## Protocol and verification

Each ASCII line is `VEXSIM1 sequence connected leftX leftY rightX rightY buttons`.
Sticks are -127..127. Sequence is unsigned 32-bit and wraps. Button bits 0..11
are L1, L2, R1, R2, Y, B, X, A, Up, Down, Left, Right. Logs and malformed lines
are ignored; oversized lines are bounded. Duplicate and older sequences do not
refresh the watchdog. A restarted bridge reconnects after the watchdog expires.

The native `v5-input` suite exercises the real POSIX tty transport through a
pseudo-terminal, frame fragmentation, noise, button combinations, input ranges,
sequence ordering, disconnect and timeout. Firmware syntax is checked against
the team's installed PROS headers when available. Physical hardware connection
and radio latency require a connected Brain/controller and remain unverified.

Sources: [PROS controller API](https://pros.cs.purdue.edu/v5/pros-4/controller.html),
[VEX controller API](https://api.vex.com/v5/home/cpp/Controller/index.html), and the
serial library author's [V5 serial protocol explanation](https://vexide.dev/blog/posts/serial-deep-dive/)
(Brain user/system ports and controller User FIFO).
