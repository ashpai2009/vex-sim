# Validation ledger — September 19, 2026

These checks establish behavior of the current model, not measured agreement with the real robot. No dynamics have been fitted to a real 1516X dataset. [Measurement protocol](MEASUREMENT_PROTOCOL.md) and [validation workflow](VALIDATION.md) describe the next accuracy gate and exact commands.

## Studio versus fast lighting (September 30)

An A/B/A shadow-map comparison on the same complete 1516X scene measured
38.09–38.17 ms frame medians at 2048 pixels, 35.45–35.59 ms at 1024 pixels,
then 38.26–38.27 ms after restoring 2048. A final 1024 smoke gave 35.59 ms
and reported an allocated 1024-pixel shadow map. Both shadowed field-view
framebuffers were inspected side by side; no obvious loss was visible at that
framing, although close-up shadow sharpness was not resolved by this check.
Normal mode now uses 1024 while `--high-quality` retains 2048; neither changes
contact geometry, mass or physics. The exact saving is host-specific, and the
visible-window measurement remains open.

Two sequential offscreen smoke runs per setting on the current complete 1516X
profile, with 832 submitted geoms, measured median frame times of 38.09–38.17 ms
with studio shadows and 14.10–14.12 ms with shadows disabled. Median graphics
submission plus swap fell from 32.20–32.36 to 11.51–11.57 ms. This is a clear
rendering tradeoff on this host, so `./sim fast` exposes the faster startup mode;
the normal launch keeps shadows. The CAD, collisions, physics timestep and controls
are unchanged. These offscreen samples do not measure visible-window FPS or
Controller-to-photon latency. Per-frame physics time also fell because the faster
renderer produces more frames per simulated second, so that number must not be
mistaken for a physics-engine speedup.

## Lowered 1516X pickup pose (September 22)

The connected moving lift, wrist mount, claw and roller assembly now starts 37 mm lower. The CAD-aligned collision floor for the lowest wrist roller is 11.295 mm above the tiles with lift at zero and wrist at −90°; the prior floor gap was 48.295 mm. The five motor-driven full-CAD pose captures were visually inspected at the lowered and raised states; moving hardware remains attached. The nine staged Goal approaches now raise the carriage by an additional 37 mm to preserve the earlier lip clearance, without bypassing solid contacts. Field pickup, nine Goal placements, untouched Skills Pin scoring route and the dedicated floor-clearance gate pass. This extra retraction is a practice geometry adjustment requested by the owner, not a measured lift endpoint on the real robot.

## Untouched Skills field Pin scoring route

`score-route` is an independent headless acceptance route; it applies the same RSC4 Skills preset as `./sim skills` without staging or teleporting a piece. It selects a loose Pin, drives to the end-first pickup, raises and rotates the claw, steers the held piece to empty goal_6, presses B and waits for contact settling. The current trace captures at 6.578 s, releases at 27.778 s and finishes at 36 s with the Pin upright at (0.597351, −1.19587, 0.156711) m, 0.784 mm from the Goal axis. Peak measured Pin/Goal contact force is 20.495 N during landing; the body then sleeps, so its final frame has no active contact pair. The Goal supports it at the modeled seat height. This is a scripted route on the real Skills layout, not a driver assist or official scoring validation. The headless test now omits ignored render-only CAD meshes during profile load; its tracked collision proxies, masses, motors and field pieces remain identical. Config regression proves normal loading still rejects missing visual assets and headless omission preserves physical configuration. The full native suite passes 13/13 in 51.92 s after that change.

`./sim test` now passes **13/13 native suites** in 77.08 s during the same heavy backup load. The existing head-to-head Toggle/Loader benchmark route remains unchanged. Cup outer-face scoring is still unresolved.

## September 22 performance measurement under backup load

Two sequential three-run comparisons on the complete 845-geom CAD scene gave default warm-frame medians of 12.96 and 13.02 ms (roughly 77 FPS before the normal 60 Hz interactive pacing). Graphics submission/swap used 9.90/9.85 ms, physics 2.68/2.75 ms and input-read-to-first-step about 0.01 ms. `--overlap-render` was 12.95 ms total with 0.36 ms input age; `--uncapped` was 13.12 ms versus its 13.02 ms baseline, within run spread. This is slower than an earlier ~5.8 ms sample. A concurrent macOS backup process was using ~147% CPU and no thermal/performance warning was recorded, so these results cannot isolate a code regression or justify changing visual quality. Repeat when the host is idle; input-read timing is not USB-to-display latency.

After backupd dropped from ~147% to ~5% CPU, a new sequential three-run sample recovered to **6.27 ms** default frame median (6.16–6.35), graphics 3.89 ms and physics 1.82 ms. Optional overlap measured 5.96 ms (5.92–6.02) but presented older state and increased input-read-to-first-step age from ~0.01 to ~0.35 ms. The 0.31 ms total difference is specific to this host sample; latest-state remains the interactive default. This repeat supports host contention as the cause of the apparent 13 ms slowdown, without proving a general FPS guarantee.

## Floor-to-Goal scoring integration (September 22)

The actual 1516X profile now has a regression that starts with a horizontal loose Pin on the floor, intakes it through the rear feed, raises the lift, rotates the wrist, aligns over a low Goal, outtakes, and waits for physical settling. The Pin ends upright on the Goal at z≈0.0902 m, within 0.4 mm of its axis, with negligible vertical speed. `./sim test -R ^scoring$` passes all nine staged payload/Goal cases plus this end-to-end Pin route.

A floor Cup captured on the outer claw face is **not yet scoreable by stationary B release**. Its 80.2 mm rim cannot pass through the 63.5 mm rigid claw plate. The Cup exits the rollers but settles back onto the plate at z≈0.455 m. Extending ejection lifts it as high as 0.74 m and causes a miss; simple forward/sideways withdrawal also misses or catches on chassis. The production ejection behavior was left unchanged. A validated release path or revised hardware contact geometry is needed before claiming this Cup route works.
The HUD now reports `CUP BLOCKED BY CLAW` for that specific outer-face, horizontal-plate pose and does not show `READY`. A new actual-profile negative regression reaches the same centered and raised Goal pose with a floor Cup, while the nine staged rear-face payload cases still pass. Full native suite: 12/12 in 43.82 s; full-CAD 760×560 menu smoke passes. This warning does not move or score the Cup.

## Current scoring, compound-piece and response checkpoint

Tested branch: `codex/scoring-and-lag` through `fcf2a52`. The complete native suite passes **12/12 in 52.73 s** under the validation host's current load. The active ignored `articulated-v4` pack has 75 render batches, 776 components, 23 colors and 1,847,127 triangles. Source STEP geometry remains preserved.

- Every field Pin and Cup remains an independent free body with no field equality welds. Contact alone controls loose pairs; the claw can retain one Pin and one Cup in separate bounded slots and releases both physically.
- The field-side Driver camera is centered outside the near perimeter at a 1.35 m eye height. T selects it directly; O cycles Follow → Driver → Overhead → Orbit. Dragging the fixed view enters orbit.
- Default latest-state response joins physics before scene construction; one native smoke measured 0 ms median/p95 displayed state age. Optional `--overlap-render` measured 6 ms median and 10 ms p95 in one comparison run. Those are simulation-state presentation measurements, not Controller-to-display latency. The same samples measured frame medians 5.58 ms and 6.03 ms respectively; host load and GPU scheduling make one run insufficient for an FPS claim.
- CAD member contacts, the supported 70 mm practice wrist extension, bounded flexwheel exit traction and the partial-lift brace-clearance sequence allow all nine staged Pin/Cup/pair × Goal-height placements to pass. The source STEP mount reach is unchanged; real reach, added support mass, grip behavior and eject speed remain unmeasured. The HUD reports `CENTER`, `RAISE` or `READY`; ready requires a held payload inside 25 mm horizontally and at least 3 mm above the Goal lip.
- Override v2.0 RSC4 Skills setup removes five pre-placed Goal Pins and keeps 3 red/yellow Pins, 4 blue/yellow Pins and 7 Cups through red Loaders, reducing the Skills model to 82 piece bodies. Loader requests report success, obstruction or depletion; a piece in the chute or bottom opening prevents another insertion. Loader heights and Toggle angles are copied into the driver UI state.
- The untouched-field pickup route previously reached the rear intake but never captured because retention waited for the wrist's 100 mm direct-capture radius. It now engages across the bounded floor-feed corridor and captures at 6.692 s in that route. A perimeter Toggle regression holds the drivetrain against the wall while outtaking, requires meaningful bar rotation and bounds chassis rise to 40 mm and planar speed to 1.5 m/s.
- **Front intake flexwheels (owner request, not in the source CAD).** `entry_left`/`entry_right`, a 70 mm pair on the throat centreline at the intake entry, chained 1:1 to the floor intake so they turn on the same port 8 motor. Placement changes nothing else: the rear surface at y -0.2410 m stays inside the existing -0.2413 m envelope edge, so the robot's measured 0.4514 m length is unchanged, and their 50 g comes out of the chassis so the declared 8.0 kg total holds. MEASURED with the chassis pinned so the intake is the only force available: a side-lying Cup is drawn 0.1265 m toward the intake, an off-axis one 0.1261 m while being centred 36 mm, an upright Cup 0.0265 m; with the intake off nothing moves at all, 0.000 m. The assist acts on **Cups only**. Sweeping Pins as well broke two validated behaviours, because the Pin path already has an owner in the Pin feed and the claw approach window, and a Cup has no owner at all, which is the gap the wheels were asked to close. Three things were found and fixed while building it: applying the force through the piece's centre of mass merely slid a tall upright Cup (36 mm, still upright) instead of tipping and sweeping it; clamping the application point to the piece's half height gave a 61 mm lever arm, and 3 N at 61 mm on a body with about 1e-4 kg m^2 of inertia diverged the solver, so the arm is capped at 25 mm; and applying the assist to everything in the corridor at once put several force budgets and their chassis reactions into one jam, which also diverged, so it acts on the nearest eligible piece only. Wheel size, position, chain ratio and the sweep force are estimates, not measurements of a built mechanism.
- **The driver's point of view now tracks the robot.** It was a fixed view of the field centre, so the robot left the frame as soon as it drove away. The eye stays exactly where the driver stands, centred outside the near perimeter at 1.35 m, and only the aim moves, which is what a driver does: stand still and turn their head. The aim eases with time-based smoothing, so it is frame-rate independent to 1e-10 between 60 and 144 Hz, and the camera suite asserts the eye does not move when the aim swings to a robot 1.5 m away.
- **Autonomous routines.** A routine is a JSON file of steps a driver could have written down, run through the same Command path a human drives through. Deterministic to 1e-12 across repeated runs. Every step reports its time, its final error and whether it finished or timed out, and the routine exits non-zero if anything timed out. Suite coverage: `autonomous` (parsing, validation, execution, reporting, determinism) and `auton-example` (the shipped 12-step routine, which completes all 12 steps in 13.1 s).
- **Claw reach, measured rather than adjusted.** Asked whether the claw is too long, so a head-on approach to the mid-height Goal was measured: with the shipped 70 mm reach extension the grip point ends 2.1 mm from the Goal axis, essentially on it. Removing the extension leaves it 65.4 mm short, and the robot then cannot reach over the Goal at all. `claw.length_m` does not affect reach: 0.129, 0.100 and 0.090 m all give the identical 65.4 mm shortfall, because length sets the plate, not the mount standoff. So shortening the claw would not move the drop point and removing the extension would lose the Goal. A Pin held parallel overhangs the grip by its own half length, 82.5 mm, which is the geometry that would drop it past the Goal; that is a release-pose question, not a claw-length one, and it needs the owner's decision before anything changes.
- **Mechanism end stops were soft enough to be pushed through.** Held against its limit under full motor torque, the claw reached 11.55 deg against a configured 10 deg maximum and -91.43 deg against a -90 deg minimum, and the lift reached 642.7 mm against 640 mm of travel plus 2.0 mm below zero. Downstream logic reads `claw_angle_deg` and `lift_height_m` against exactly those configured limits. Both joints now carry `solreflimit='.002 1'` instead of MuJoCo's default 20 ms limit constraint, an order of magnitude stiffer while still compliant, because a real stop does deflect. Measured after: claw +0.237 / -0.177 deg, lift +0.531 / -0.226 mm. A regression in the physics suite bounds the deflection at 0.5 deg and 2 mm and also checks the mechanisms still reach their limits rather than stopping short. SIDE EFFECT WORTH RECORDING: this also fixed the concurrently added `score-route` regression, which had been failing; the claw overshoot past 10 deg was breaking the Goal release check.
- **One smart port, one device.** The motor list rejected two motors sharing a port, but the IMU port was only range-checked, so a profile could put it on a port a motor already owned. Now refused, with a config regression.
- **Unknown profile keys were silently ignored.** A misspelled parameter, or a block for a feature that does not exist such as `vision`, was accepted and quietly did nothing, so an author could set a value, watch it have no effect, and have no way to tell that nothing read it. `load_config` now rejects any top-level key the parser does not read; keys beginning with an underscore remain the documented exception for human notes. Both shipped profiles still load.
- **Field layout audit, now a suite gate.** `vex-sim-headless PROFILE field-audit [skills]` inspects the compiled model rather than the JSON: surface span and wall face, tile grid and corners, tape extent, every structure's authored against compiled position with geom counts, every Toggle's blade sweep against its wall standoff, every Loader's clearance, travel and stock, piece inventory by type and Pin colour pair, free joints against piece count, 180-degree symmetry, deepest overlap at load, and settling drift and residual speed over 3 s. It exits non-zero on any of those failing and runs as the `field-audit` and `field-audit-skills` tests. Practice preset: 115 pieces, 115 free joints, 0 unmatched by symmetry, deepest load overlap 1.97 mm on the rim-to-rim Cup rows, 1.45 mm settling drift, 0 residual. Skills preset: 82 pieces, 82 free joints, same symmetry and settling result. FOUND by it: the Loaders compile 6.0 mm outward of their authored x, from the concurrent loader-slide change rather than from the profile.
- **Toggle contact was never being measured.** All four rotary axes sat at +/-1.7832 m, exactly the perimeter collision face, so half of each 60.4 mm bar was inside the wall and the solver spun every Toggle to exactly 30.000 degrees within 0.5 s of load, untouched. The bar's blades also collided with its own bearing blocks. Both are fixed: the axes stand 45 mm in past the 42.7 mm blade sweep, the blocks carry a collision bit the blades do not answer, and `Config::validate` now refuses a rotary Toggle whose sweep reaches the wall. Hinge damping went back to 0.004 N m s/rad from the 0.04 that had been masking the symptom and left the bar over-damped against the 0.12 N m the rollers deliver. Measured after: untouched drift 0.000 deg over 3 s; intake -0.926 rad and outtake +0.926 rad, exactly mirrored; 1887.7 deg on the route's Toggle leg, other three at 0. The route's Toggle leg now steers at a named Toggle instead of a fixed heading.
- **Starting-layout interpenetration scan.** Five Pins were pre-seated 5.4 mm inside their Goal sockets; the seat is 6.4 mm above the pedestal top and the layout used 1.0 mm. Corrected. Deepest overlap anywhere at load is now 1.97 mm, which is the Cup rows laid out rim to rim exactly one 80.2 mm rim diameter apart. Over 3 s the largest height change across all 73 on-field pieces is 1.45 mm and the fastest residual speed is 0.000 m/s.
- **Structural audit of the robot, unchanged as a result.** 17 bodies summing to exactly 8.0000 kg against a declared 8.0; every geom is a CAD mesh; the claw carries 31 of them (15 visual, 16 collision); with the lift fully raised and the claw swung to +11 deg, 0 geoms within 90 mm of the claw origin belong to another body. 115 pieces, 115 free joints. Field inventory: 59 Pins, 56 Cups, 42 match-load reserves, 9 Goals, 4 Loaders, 4 Toggles, no duplicate placements, and a 180-degree rotational partner for every piece and structure.
- The current full-field Pin fixture captures at about 1.068 s and carries the center to about 0.8646 m. Earlier 2/1/0.5 ms convergence differs by 0.173 mm then 0.011 mm in carried height. This validates numerical consistency of that fixture, not real-world accuracy.

Direct pushes to `master` were rejected by automatic approval review, so these completed subtasks were pushed to the feature branch. No merge was performed.

### UI, arena and scheduler follow-up

Commits `1032914`, `d7f86a8` and `ce70b3a` remove the unnecessary worker/future handoff in latest-state mode, restyle the HUD/help as responsive accented cards, and add a non-colliding arena sky/floor/wall treatment. The arena increases the submitted scene from 826 to 845 geoms and adds no contacts. The minimum 760×560 controls framebuffer and 1200×800 Driver framebuffer were inspected without panel overlap; latest-state age remained 0 ms.

A three-run comparison after the scheduler change measured latest-state frame median 5.41 ms (run-median range 5.12–5.44) and physics median 2.13 ms. Optional overlap measured 5.07 ms and physics 2.11 ms. Latest-state p95 was noisy at 20.06 ms in that sample, so the small median difference is not evidence of a general FPS improvement. After adding the arena, one 1200×800 smoke submitted 845 geoms with graphics median 3.17 ms. The complete native regression passes 12/12 in 44.82 s.

## Earlier revision and host

Tested physical code/profile revision: `f133304` (paired CAD rail contacts and populated timestep acceptance). Driver/physics/measurement documentation checkpoints: `ceabcc9`, `0d7073c`, `a3b2de4`. Branch is `master`; each completed subtask was committed and pushed separately. Later ledger/documentation commits do not change the tested model.

| Item | Local validation host |
| --- | --- |
| CPU /memory | Intel i7-7820HQ, 2.90 GHz /16 GiB |
| Graphics | Radeon Pro 560 /Intel HD Graphics 630; active GPU timing not measured |
| OS | macOS 13.7.8, build 22H730 |
| Build | Release, Apple Clang 15, CMake 3.15.5, MuJoCo 3.4.0 /GLFW 3.4 |
| Profile | `robots/1516X/robot.json`, full Override field, 2 physics workers |
| CAD pack | ignored `local-assets/articulated-v3`, 70 batches, 776 components, 23 colors, 1,847,127 triangles |

The source STEP and generated meshes remain local/ignored. Direct V5 Controller USB inputs have since been verified as recorded below. The optional Brain/radio input path remains unverified. V5 bridge parser/PTY checks and the earlier local team-SDK firmware syntax check passed; no hardware firmware was uploaded.

## Final automated evidence

| Check | Result |
| --- | --- |
| Nine native CTest suites | 9/9 pass, 23.44 s on final physical code; includes V5 serial and actual-profile payload/rail fixtures |
| Six offline CAD suites | Conversion, optimization, packing, assembly mapping, profile generation and articulation all pass |
| Component/rail audit | 776 unique component frames; common source rest pose; 101 engaged lift positions |
| Actual full-field Pin cycle, 8 s | Capture 1.112 s, carried center 0.854016 m, upright presentation, physical release 0.870959 m from claw |
| Actual-profile direct Cup fixture | Full lift travel and match-load pose, released Cup separation 0.879928 m |
| Actual-profile nested pair fixture | Both members stay carried and physically release; Cup separation 0.855563 m; Pin also >0.2 m |
| Independent four-Pin/four-Cup stack | Separate free bodies, contact-only centered middle-Goal stack; modeled top 0.89445 m (35.21 in) |
| Piece balance/settling | 10° Pin stable, 16° falls; full-field pieces sleep naturally and wake/reset tests pass |

The Pin cycle stages one existing loose Pin before simulation construction; all 115 pieces, structures and reserves remain. Cup/pair fixtures stage direct loading on the accessible roller face and omit render-only meshes. These checks do not demonstrate a complete untouched-field drive-to-Goal scoring route. The heuristic `pickup` planner can be blocked by a starting Cup/Goal cluster.

## Populated-robot timestep check

The same full-field force-driven cycle was run with private visual meshes omitted, maintaining physical proxies/mass/motors and 100 Hz controller cadence. All traces finite, upright presentation and physical release pass:

| Physics timestep | Capture time | Maximum carried center |
| --- | --- | --- |
| 2 ms | 1.112 s | 0.854016 m |
| 1 ms | 1.113 s | 0.854015 m |
| 0.5 ms | 1.1125 s | 0.854015 m |

Final chassis differences: 2→1 ms, 1.826 mm /0.267°; 1→0.5 ms, 0.169 mm /0.014°. Carry-height difference is ≤0.001 mm at the printed precision. This convergence applies to this staged cycle, not every impact/stack condition. The check exposed and fixed residual contact on a fallback carriage visual; omission of CAD now preserves full payload travel.

## Native rendering and UI

Five motor-driven audit poses passed and wrote actual application framebuffers:

| Pose | Final lift /wrist |
| --- | --- |
| Lowered | ~0 m /−90.009° |
| Mid lift | 0.317012 m /−90.009° |
| Raised parallel | 0.637000 m /−0.345027° |
| Raised match-load | 0.637347 m /9.690950° |
| Lowered again | 0.002904 m /−90.009° |

Intermediate deployment was checked within 2 mm of half final travel. Raised-parallel and match-load frames were inspected; all four small flexwheels and shaft/support hardware follow the wrist, while rear floor/Toggle components stay on the chassis. The declared hierarchy and source transforms are connected; flexible chain/cable paths and every collision surface still need refinement.

Final visible balanced smoke with controls at 760×560 passed force-driven motion (1.05466 m), pause, step and reset. Controls/HUD fit without clipping. The final app framebuffer and pose captures are local under `/private/tmp/vex-go-final-*`; CTest details are in ignored `build/Testing/Temporary/LastTest.log`. Earlier minimum-window help and Retina telemetry layout checks also passed. HQ was not benchmarked at this final revision.

## Repeated performance

Three sequential hidden balanced smoke runs per variant, complete CAD/full field, 815 submitted geoms. Values below are median of run medians, the range of those medians and median of run p95s, in milliseconds. The benchmark refuses failed routes or fewer than 30 warm frames.

| Metric | Overlapped median (range) /p95 | Serial median (range) /p95 |
| --- | --- | --- |
| Frame | 5.21 (5.11–5.23) /9.46 | 6.35 (5.80–6.70) /21.39 |
| Graphics +swap | 4.25 (4.03–4.30) /7.51 | 2.82 (2.77–3.38) /6.78 |
| Physics | 2.21 (2.12–2.25) /8.26 | 1.91 (1.72–2.09) /16.70 |
| Snapshot copy | 0.53 (0.50–0.54) /0.78 | 0.52 (0.51–0.53) /0.75 |

Default overlap improves end-to-end median frame time by 1.14 ms in this sample. Per-phase CPU contention makes serial graphics submission faster; phase times should not be added for the overlapped path. These ranges are descriptive measurements, not statistical confidence intervals.

One separate visible 760×560 balanced smoke measured 588 warm frames: frame median 8.764 ms, p95 12.935 ms, p99 13.224 ms, max 38.233 ms. Physics median 3.653 ms; graphics+swap 4.841 ms; copy 0.504 ms; final backlog 1.94 ms. This is one visible-window sample at a smaller resolution, not a sustained FPS guarantee. Hidden and visible runs, window size, display synchronization and host load differ. GPU execution time and human input latency are unmeasured. Preserve 500 Hz physics/100 Hz control when optimizing further.

Reproduce with `./sim bench --runs 3 --variant= --variant=--serial-physics`. Historical startup and FPS figures from earlier mesh packs/physics settings are superseded; no current cold/warm startup benchmark is recorded here.

## Remaining limits

Real mass/COM/inertia, material/impact behavior, plastic/rubber flexibility, motor firmware response, loaded guiding/seating and ejection, cascade ratio/travel and rear chain ratio need measured calibration. The lower chassis proxies remain broad and complete Goal approach/four-pair placement is unverified. Official scoring/match phases, Toggle seating physics, Brain/radio verification, direct USB reconnect acceptance/input latency, exact EKF/sensor delay, bot configuration UI and team-code editor remain future work. The v2.0 RSC4 Skills inventory and red-Loader access are implemented; scoring remains diagnostic.

## Independent starting-cluster impact — September 19

The four field clusters each contain one Cup and four independent horizontal Pins. Their previous 80.4 mm center spacing drove each 165 mm Pin through the Cup collision shell, creating a jammed five-body contact island that translated like one attachment even though no weld existed. Radial Pin centers now sit 122.8 mm from the Cup center, leaving the Pin tips at the Cup wall without initial overlap.

The native regression settles the full field, gives only one cluster Pin a 2 m/s inward velocity, and checks all five world positions. The contacted Cup and two collinear Pins move 40–60 mm while the perpendicular Pins remain stationary. A separate horizontal-piece fixture gives a Pin and Cup the same 2 m/s transverse hit; they roll 0.358 m and 0.343 m, then the full 115-piece field still reaches sleep. These are simulator response checks, not measured real-object calibration.

## Direct V5 USB follow-up — September 18

- `177ad25`: input-only macOS HID reader, timestamp watchdog and decoder tests. `e0a8266`: all twelve button mappings verified using ordered physical presses; no Brain was connected or firmware uploaded.
- Connected hardware descriptor: VEX Robotics V5 Controller, VID/PID 2888:0503, joystick usage 1:4, eight-byte report ID 1. Centered axes read 127; left-forward decreases the left Y byte, and right-right increases right X.
- Native HID checker: 14,997 accepted reports over 120 seconds, approximately 125 Hz. Live X/A and Up/Down/Left/Right reports matched physical presses; first probe confirmed L1/L2/R1/R2/Y/B. Physical unplug/reconnect transitions were not observed in the recorded run.
- Ten native suites pass (33.52 s); the expanded final USB mapping suite separately passes after adding the last six mappings. Physics/profile geometry is unchanged.
- Full-CAD minimum-window smoke passes with direct USB active: 1.05668 m force-driven motion, pause/step/reset and rendered **V5 USB connected**. The added help row initially exceeded MuJoCo's 500-character overlay limit; help was compacted and visually rechecked before integration was committed.
- Receiver reconnection/watchdog are automated checks. Physical reconnect recovery, sustained interactive Controller driving and input-to-render latency remain acceptance work. Hidden smoke timing during this input/debugging pass is not a new performance benchmark.

## Nested payload and Goal reach correction

Nested capture now shares the leading member's retention frame and seating path, with Cup-first engagement to keep its oversized rim on the accessible roller face. Actual-profile tests check coaxial spacing and orientation through full lift travel and match-load wrist rotation. B releases both; force overload releases the pair together.

A force-driven diagnostic reproduced the original middle-Goal failure: filled chassis slabs stopped the release center 87 mm short. Forty CAD member envelopes improve that to 36 mm short. A configurable 70 mm forward wrist mount extension, with visible connected supports, gives manual driving additional placement margin. This is a requested practice geometry adjustment; the supplied STEP is unchanged and real reach is still unmeasured. `scoring-tests` covers low/intermediate/middle Goals with Pin, Cup and nested pair payloads. It stages loading before construction and uses only motor commands thereafter, checking centered upright settling, Goal support contact during landing, release and reset. This does not yet establish an untouched-field pickup/planning route.

All nine Goal placement cases pass after the bounded compliant exit correction. Pure Pins settle within 1 mm of center; Cup/pair members within 6 mm in this staged fixture. The full-field Cup fixture reaches 641 mm carriage travel and releases >0.83 m from the grip; the nested case releases >0.87 m. It uses partial lift and parallel wrist presentation to clear the newly modeled fixed brace. Retention now releases a payload displaced beyond the physical capture reach.

## Ground pickup window — September 22

Actual-profile fixtures now start pieces on the floor, settle for 250 ms, then use intake and lift commands. Nine rear Pin approaches and nine exterior claw-side Cup approaches span lateral offsets of -35/0/+35 mm and headings of -25/0/+25 degrees. All 18 acquire and retain the piece above 140 mm. Pin capture occurs at 0.384–0.652 s; Cup capture at 0.252 s in this stationary fixture. Floor transfer remains Pin-only, end-first, with lift down and perpendicular wrist.

The guide accepts a 45 mm lateral / 30 degree approach window. Direct capture reach is provisionally 125 mm; Cup reach uses its axial extent and retention keeps it on its approach face while centering clear of the plate. The measured 63.5 mm aperture stays unchanged. Cups trapped under chassis rails can still jam; the test approaches the accessible outer claw face. These are simulated acceptance checks, not measured rubber compliance. The field suite and all nine staged Goal-placement cases pass.

## Controller Match Loading — September 22

D-pad/keyboard Up introduces the selected finite-stock piece at the nearest eligible Loader, Left changes its height, and Right selects Pin/Cup. Down continues to switch the drive front. Skills nearest-selection excludes blue Loaders. The HUD identifies the chute, stock, type and height.

The full-CAD smoke verifies nearest selection, type switching, one stock decrement and immediate duplicate rejection. The new check exposed an insertion gap: a just-spawned piece sat 10 mm above the old occupancy bound and accepted a second overlapping piece before the next physics tick. The occupancy check now includes that spawn region; the native Pin regression and full-CAD Cup smoke pass. Physical chute falling, bottom-opening obstruction and reset remain covered by the field suite.

## Driver response — September 22

The 1516X practice profile now uses movement and turn curve exponents 1.5 and 1.7 for finer low-stick positioning. Gearing and the 0.9 full-stick command remain unchanged. In a roomy actual-profile fixture with full mass and no field obstructions, steady 2-second speeds are 0.076, 0.403 and 1.437 m/s at quarter, half and full stick when driving straight; strafe differs by less than 0.002 m/s. After release from full stick, the robot travels 0.557 m and falls below 0.001 m/s by 2 s. This is a simulator measurement, not a real drivetrain calibration.

## Loose-piece contact checks — September 22

New field regressions bracket the modelled Pin toppling threshold between 12° and 13°, matching its tip-support geometry. A fallen Pin rests on its middle flange at 38.70 mm centre height with both narrow ends clear. Axial rays confirm a Cup remains hollow upright, inverted and on its side. After a 3.5 m/s strike at the perimeter, a Pin and Cup remain inside the wall and settle; peak Cup/Pin height was 85 mm. Contact alone seats a Pin 83.15 mm above a Cup centre, adds a second Pin/Cup at about 165 mm spacing, and lets a lifted Pin separate while the Cup moves about 1.4 mm. These are simulator consistency checks; physical materials still need calibration.

## Driver interface and camera — September 22

The full-CAD minimum-window smoke renders a ready screen with a clear Start action, mode and input status. It asserts that the physics clock stays at zero until Enter starts the session, then drives, pauses, steps and resets. Controller A follows the same start/resume path and retains its follow-camera recenter action during driving; clickable controls and Driver POV actions use the same callbacks. Help is split into drive, pickup/loading and view/session pages. All three 760×560 framebuffer captures fit within the renderer's 500-character text limit.

The follow camera now brings its eye inside obstructing walls/mechanisms and eases back out; native camera tests cover a field corner, an unobstructed view and return smoothing. Field orbit remembers user framing across POV cycles. Focus loss or gamepad disconnect clears held inputs and button-edge state. The smoke reports command-read-to-first-physics-step age as a software timing measure, not physical Controller-to-display latency.

## Goal reach, release face and socket window — September 23

Why a carried Pin could not be put in a Goal, measured rather than guessed.

- **Approach angle decides everything, and it was the hidden variable.** The Goal
  casing is 142.5 mm square and axis-aligned, so a bumper that meets a *face* stops
  71.25 mm from the socket axis while one that meets a *corner* stops 100.8 mm away.
  Measured corner-on, a carried Pin stalled **54 mm short** of the axis with the
  chassis pressed on the base at **7.9 N**. Both the scoring route and the autonomous
  score step now square up to the nearest field axis before closing in, which is what
  a driver does and what the claw's overhang is sized for.
- **Claw reach, measured face-on.** Driving square into a tall Goal until the bumper
  rests on the casing, the grip sits **32.9 mm past** the socket axis with a 70 mm
  extension, and every extra 10 mm of extension pushes it 10 mm further past. The
  relationship is exactly linear over 25–140 mm. `reach_extension_m` is therefore
  **0.037**, which puts the grip **0.1 mm** from the axis on goal_6 and on the centre
  goal_8 — so a Pin carried at the grip drops straight down onto the socket rather
  than beyond it. The value is read off that sweep, not chosen.
- **Short Goals differ by 44 mm.** They have no raised base, so the bumper reaches
  44 mm closer before touching the tapered shell and the grip passes the axis about
  43 mm before the casing is met. The driver stops short of the casing on those. No
  single extension centres both Goal types; the tall ones set the value because their
  base is the hard stop that cannot be driven through.
- **The value is no longer sharp.** With squaring and lowering in place, `score-route`
  passes at 0.030, 0.037 and 0.045 and fails at 0.055. Before those two changes it
  passed at exactly one value. Treat 0.037 as the middle of a real band.
- **A payload on the upper face of the claw plate cannot be dropped.** Six contacts
  totalling 49 N hold a released Pin on the plate over an empty socket; the 80.3 mm
  flange does not fit the 63.5 mm opening and reversing the rollers pushes it further
  on. Reported as `goal_release_blocked` for Pins as well as Cups.
- **Socket capture window**, Pin released from rest over goal_6/goal_1/goal_7: empty
  socket seats from any offset to 35–40 mm when released within 40 mm of the rim,
  25 mm at 70 mm up, 10 mm at 100 mm up; an occupied socket seats only within 15 mm
  and only from within 30 mm of the rim, and **0 of 11** offsets seated from 60–80 mm.
- **Lowering the carriage swings the payload forward 47 mm** over the last 58 mm of
  travel, so an autonomous score has to lower before aligning, not after.
- **The carriage stops coming down around 100 mm of lift** while carrying with the
  claw parallel, against its own hardware rather than at zero, which leaves the
  payload about **46 mm** over a tall Goal's rim. That is inside the measured release
  band, but code that waited for the lift to reach zero deadlocked with the Pin held
  half a metre out; "low enough" has to mean the carriage stopped descending.
- **Releasing near the rim is what makes it seat.** The scoring route used to eject
  from the top of the lift, dropping the Pin 240 mm onto the socket. Lowering first
  moved the settled Pin from 105–174 mm off the axis to **0.4 mm** off it, and pulled
  the release from 18.3 s to 11.4 s into the route.

Not measured on hardware: whether the real claw plate opening is a closed hole or a
slot open at one side. Every conclusion above assumes the closed 63.5 mm hole the
source OBJ boundary gives. If it is a slot, the real release is "back away and the Pin
slides out", which the model does not represent.


## Floor Pin transfer follow-up — September 26

The original `field` regression failed exactly two of 18 practical approaches:
Floor Pin at -35 mm/+25° and +35 mm/-25°. The owner reports that the real robot
usually collects this approach. In the simulated trace, each Pin became held near
0.308 s but jammed around 48 mm height against diagonal chassis members while
the lift reached 130 mm. Bounded floor-intake centring, yaw guidance and continued
transfer during the claw handoff clear the physical passage. The same 18 starts
now pass, as do both mirrored approaches after rotating the setup 90°. No solver
warnings occurred in the rotated checks. This is a behavioural regression, not a
measured rubber model.

Full `./sim test` after the initial correction: 26/26 CTest targets passed
(215.31 s). After the final body-frame, outtake and shaft-load refinements, the
focused `field`, `scoring`, `score-route`, `claw-clearance`, `loader-controls`
and `nested-pair` targets passed (6/6); after adding the rotated regression,
`field` passed again. The full suite has not been repeated after those final
small changes.


## Reference-video visual pass — September 26

The supplied `IMG_6179.mov` is a phone recording of a monitor, so color and
contrast are approximate references. The compared scene has an open neutral gray
studio, a full Override field from a raised spectator angle, muted gray tiles,
bright red/blue/yellow game pieces, and translucent gray status cards. The prior
simulator frame had a dark blue room, overhead workbench and almost-black HUD
cards. The render-only room was replaced by an open gray stage and neutral gradient;
contact shadows and two-sample edge smoothing now run in balanced graphics. The C
spectator preset is closer and lower; the default robot-follow view is unchanged.
No collision, mass, physics timestep, or game-piece placement changed.

Captured normal 1200×800 driver and spectator framebuffers and a 760×560
three-page help smoke. All visual smokes passed. Two quiet-host shadowed runs
reported frame medians 16.50 and 16.62 ms, p95 18.90 and 19.12 ms; graphics
submission/swap and physics both varied sharply during other runs on this host.
These hidden-window samples are not a visible-play guarantee. F3 now cycles
fast (no shadow/reflection), studio (shadows), and reflections; the studio tier
is the default. Exact material texture, official CAD-based field surface detail,
and visible-window latency are still open visual/performance work.


## CAD surface response — September 26

All imported 1516X meshes formerly used the aluminum material, regardless of
source color. The visual mesh schema now accepts an explicit render-only
`material` (aluminum, rubber, polymer, acrylic). The reviewed 1516X pack tags
32 saturated/dark plastic groups and 10 evident wheel or mechanism roller rubber
groups; unclassified groups retain aluminum. Source CAD color, geometry, body
attachment and collision masks are unchanged. These assignments are visual
judgments from the CAD palette/body group, not verified manufacturer material
records. The visual-asset regression checks that a declared rubber mesh gets its
material, remains non-colliding, and leaves the simulated drive trajectory
identical to the no-CAD fixture. `visual-assets` and `config` passed (2/2).
The five motor-driven 1516X pose audits passed from lowered through full lift and
match-load wrist; lowered and raised-parallel framebuffers were inspected.
