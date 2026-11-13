# 1516X six-wheel tank: hardware audit

Step 2 of the [quality plan](QUALITY_13_STEPS.md). This records what each file
can and cannot prove about the as-built tank, then lists the questions only the
team can answer, with the photo or measurement that settles each one. Audited
2026-11-06 against the local tank package (`robots/local/1516X-tank/`, private);
updated 2026-11-07 with the team's own code, found on this machine after the
first pass. No Onshape call was made; the cached snapshot (2026-10-03) was enough.
**No photo, Brain screenshot or wheels-off check of the built robot exists yet.**

## Evidence levels

| Level | Meaning | Sources used |
| --- | --- | --- |
| **CAD** | How the robot was designed in Onshape | `1516X_Tank.step`, `cad/converted/assembly.json` and `mates.json` (workspace microversion `fb072fb50f78c4c70ea0a13e`, mate snapshot 2026-10-03), `bodies.json`, `build_tank.py` |
| **Team** | Something the owner said, with no file to support it | Recorded in the profile's `_drive`, `_controls`, `_lift_motion` notes and `TANK_REVIEW.md` |
| **Code** | The team's robot program: what they configured, written independently of the CAD. Stronger than a verbal statement, but a port, cartridge or comment in code is not a photo of what is installed | See "Team code" below |
| **Profile** | A value the simulator uses because something had to be chosen | `robot.json` |
| **Built** | A measurement or photo of the real robot | **None yet** |

### Team code

The first pass (2026-11-06) wrongly said no program for this tank was on this
machine. Two are, both six-drive-motor tanks for Override:

| Program | Commit | Author, date | What it configures |
| --- | --- | --- | --- |
| `~/Documents/code/Projects/override-1516x` (github.com/Omk-Anand/override-1516x, LemLib) | `db47981` drive lines; `b13ce17` head | Omk-Anand 2026-10-18 (drive, lift, Toggle); owner's account 2026-10-30 (claw) | Motors `-3` blue, `-4` blue, `-5` **green**, `6` **green**, `7` blue, `8` blue; `leftMotors {-3,-4,-5}`, `rightMotors {6,7,8}`; `Drivetrain(…, 10.8 in track, 2.78 in wheel, 450 rpm, …)`; IMU 2; horizontal tracking Rotation 9 (2 in wheel); lift `{1,-10}` blue; Toggle 20 green; pneumatic `'H'` |
| `~/Documents/code/Projects/RW-Template` (github.com/ashpai2009/rw_1516X, RW-Template 4.1.0), `pros/src/rw-config.cpp` | `0fed3f4` drive lines; `668774c` head | owner's account 2026-10-28 (drive, "port 5 is a 5.5W motor", "port 6 is a 5.5W motor"); Omk-Anand 2026-11-07 (lift, claw) | Same drive ports, all declared blue with the 5.5 W comments; `wheel_distance_in = 0.75 × 2.8 × π` ("push test read 47.1 for 48 at 2.75"); `imu_scale = 1800/1784` (turned five times by hand); lift `{1,-10,13}` with 13 a "5.5W motor, fixed 200 RPM"; Toggle 20 green; `'H'` "single-acting claw" |

Not this robot: `~/1516X_Personal_Lemlib` (two motors per side, 3.25 in
wheels, 10.2 in track), HoloLib (the old holonomic robot) and
`tests/fixtures/acceptance_tank` (synthetic). The verbal drive ports
`{1,-2,-3}` / `{8,9,-10}` appear in neither program, and both programs use
ports 1 and 10 for the lift, so that statement is superseded.

Whether these programs have run on the built robot is not on file. Today's
`3 pin auto made` / `40 point auto` commits suggest the RW one is being driven,
which would make a wrong sign within a side noticeable (that motor would fight
the others), but nobody has said so.

`python3 tools/audit-drive-train.py robots/local/1516X-tank/cad/converted/assembly.json --profile robots/local/1516X-tank/robot.json --code-ports LEFT=-3:600,-4:600,-5:200 --code-ports RIGHT=6:200,7:600,8:600 --code-wheel-rpm 450`
reproduces the drive findings below from the CAD and the LemLib program's
declarations (tested on a synthetic fixture in `tests/drive_train_audit_tests.py`).

Positions are CAD millimetres (Z up; claw end toward −Y). Robot left/right and
front/rear assume the claw end is the front, which is itself unconfirmed.

## Drive: CAD and team code agree; the built robot is unchecked

**What the files prove (about the CAD only):**

1. Each side has three motors: two `V5 Smart Motor (6:1)` (11 W, blue 600 rpm
   cartridge) sitting directly on 36T idlers, and one `V5 Smart Motor (5.5W)`
   (fixed 200 rpm) whose 36T drives a 12T on a third idler. CAD part counts:
   7 × 11 W (four drive, two lift, one Toggle) and 3 × 5.5 W (two drive, one claw).
2. The gearing is deliberate and self-consistent: 11 W 600 rpm × 36/48 =
   450 wheel rpm, and 5.5 W 200 rpm × 36/12 × 36/48 = 450 wheel rpm. All 14
   drive meshes match VEX pitch within 0.45 mm. This is not a placeholder part.
3. Within a side all three motors face the same way (shaft axis inboard) and
   each turns opposite to the wheels, so **all three need the same software
   sign**. The stated signs `{1,-2,-3}` and `{8,9,-10}` mix signs, and **no
   port order can make them fit this CAD**.

**What the team code says (2026-11-07):** the LemLib program, written by the
builder independently of the CAD, matches the CAD on every point it states:

4. Two blue (600 rpm) and one 200 rpm motor per side: `-3, -4` blue and `-5`
   green on the left, `7, 8` blue and `6` green on the right. The RW program
   calls ports 5 and 6 5.5 W.
5. One sign per side (left all negative, right all positive), which the CAD
   requires and the verbal `{1,-2,-3}` / `{8,9,-10}` could not satisfy.
6. A 450 rpm drivetrain: 600 × 36/48 = 450 for the blue motors, and
   200 × 36/12 × 36/48 = 450 for the 200 rpm motors only through the CAD's
   36T→12T step-up (directly on an idler a 200 rpm motor would give 150 rpm and
   drag). `tools/audit-drive-train.py` checks these declarations.

**What neither the CAD nor the code can prove:** what is installed. A declared
200 rpm fits a 5.5 W motor and an 11 W motor with a green cartridge equally:
both give 450 wheel rpm through the step-up. Free speed is the same either way;
a 5.5 W pair would make the drive about 17% weaker than six 11 W motors
((4 × 11 + 2 × 5.5) / 66 = 0.83). Which of ports 3/4 (and 7/8) sits fore or aft
is not stated; within one train it does not change the motion, only which motor
a program reads first. Code signs cannot reveal which end is the front: swapping
front and back leaves the pattern "left negative, right positive" unchanged.

**Profile choice (2026-11-07):** ports now follow the code: left 3, 4, 5 and
right 7, 8, 6, with 5 and 6 named `*_stepup`. As before, PROS negative ports
count as mounting compensation, so no profile motor is reversed. All six stay
11 W blue at 1.333 (same free speed as the code), because the drive law has one
11 W torque curve and one cartridge and the 5.5 W question is open. A program
that declares port 5 or 6 green, such as the LemLib one, is refused by the PROS
runtime (`tools/pros-runtime.cpp`, cartridge check) rather than run with wrong
encoder scaling. The simulated motion is unchanged: the tank controller check
gives an identical pose trace before and after the port change.

| Position (if claw end is front) | CAD part | Type / cartridge | Gear path → wheel, signed wheel turns per motor turn | Sign needed (relative) | Port (code) | Status |
| --- | --- | --- | --- | --- | --- | --- |
| Left, idler between middle and rear wheel (y 0) | 241 | 11 W, blue (CAD) | 36T→48T, −0.75 | + | 3 or 4, reversed; blue | CAD and code agree; built unchecked |
| Left, idler between middle and front wheel (y −88.9) | 254 | 11 W, blue (CAD) | 36T→36T→36T→48T, −0.75 | + | 4 or 3, reversed; blue | CAD and code agree; built unchecked |
| Left, step-up into idler y −127 | 211 | **5.5 W**, 200 rpm (CAD) | 36T→12T, 36T→36T→48T, −2.25 | + | 5, reversed; green (LemLib), "5.5W" (RW) | 200 rpm agreed; **5.5 W vs 11 W green open** |
| Right, y 0 | 280 | 11 W, blue (CAD) | mirror, −0.75 | + | 7 or 8; blue | CAD and code agree; built unchecked |
| Right, y −88.9 | 18 | 11 W, blue (CAD) | mirror, −0.75 | + | 8 or 7; blue | CAD and code agree; built unchecked |
| Right, step-up into idler y −127 | 440 | **5.5 W**, 200 rpm (CAD) | mirror, −2.25 | + | 6; green (LemLib), "5.5W" (RW) | 200 rpm agreed; **5.5 W vs 11 W green open** |

"Left" here is robot left with the claw end as front (CAD +X). The code's
`leftMotors` is the team's left; if the front is the other end, the two sides
swap names and the table's ports move with them.

The relative sign assumes both V5 motor models share one shaft-axis convention
in the CAD; check it on the robot (Q3).

## Moving mechanisms

| Mechanism | CAD location and parts | Actuator, port | Gear / chain path, signed ratio | Joint limits | Source and status |
| --- | --- | --- | --- | --- | --- |
| Lift stage 1 (middle 14 in C-channel pair, 28-hole) | Rides the fixed 14.5 in pair on the chassis | Two 11 W blue (CAD 182, 296), coaxial on a 6.2 in HS shaft; ports unknown | Direct to the spool shaft. The motors face opposite ways on one shaft, so their software signs must be opposite. **No spool, pulley or string in CAD.** Profile 0.0638 m/motor turn from the team's 0.4 in winding radius | CAD mate 0–317.5 mm; the export is unsolved by 19.3 mm at both lift sliders, so the CAD pose is 19.3 mm above the mate's bottom. Profile 0–0.298 m from the CAD pose | Motors/coaxiality: CAD. Radius: team. Route: unknown |
| Lift stage 2 (outer 14 in pair) | On stage 1 | Follows stage 1 | CAD relation `Linear 1`, 1:1 | CAD 15.2–350.5 mm (wider than stage 1; the 1:1 relation limits it). Profile 0–0.298 m | 1:1: CAD. Real string ratio: unknown |
| Claw carriage (4 in pair, 8-hole) | On the outer stage; carries pivot and cylinder | Not driven in CAD (no relation) | Team: rises with the lift. Profile links it at 0.079/0.298 of stage 1 | CAD mate 0–254 mm. Mesh sweep: first obstruction is shaft collars at **79.4 / 81.3 mm** (left/right); the next is spacers at 245 mm. Profile 0–0.079 m | **Contradicted:** team says bottom to top; CAD collars stop it at 79 mm |
| Claw pivot | Revolute on the carriage | 25 mm stroke cylinder plus a reservoir (CAD); solenoid ADI port unknown | Rod end unmated in CAD; profile rod motion is visual only | CAD mate 270–360°, CAD pose 341.5°. Profile −18.5°→+26.5° (team ~45°) = mate 341.5°→296.5°, **inside** the CAD limits; +45° lowers the claw by 3.3 in | Swing: team. Direction and polarity: unknown |
| Jaws | Two arms on the claw frame | 5.5 W motor (CAD 601) on the right jaw shaft; port unknown | Right jaw fastened through a square-bore adapter to the motor shaft (1:1). Left jaw counter-rotates 36T:36T (−1). Profile 1:1, −1 | Profile 0–35° (estimate). CAD jaw mate locked at −30° | Gearing: CAD. Travel: unknown |
| Flex wheels (1.625 in 30A) | One shaft on each jaw | Same claw motor, through a one-way drive (team) | 36T on the right jaw axis → 36T idler → 36T flex: 1:1 each side. A 12T fixed to the motor shaft meshes with nothing in CAD (possibly a ratchet wheel). **No ratchet in CAD.** | Continuous | **Unexplained by CAD:** the team says the flex wheels keep spinning after the jaws stop, but CAD locks the right jaw to the motor shaft |
| Toggle | 10 in shaft at the rear top (y 127, z 242.6) | 11 W blue (CAD 217); port unknown | 8T sprocket on the motor, 101.6 mm from the Toggle shaft; **the driven sprocket and chain are absent**. Profile 1:1 placeholder | Continuous | Ratio: unknown. "Up" direction: unknown |

**Team code on the mechanisms (code level, profile unchanged):** both programs
put the lift on `1` and `-10` (blue), opposite signs as the coaxial,
opposite-facing CAD motors require. The Toggle is port 20 with a **green**
cartridge in both (the profile's 600 rpm 1:1 is a placeholder; the chain ratio
is still unknown). IMU port 2. The claw has changed over time: until 2026-10-30
the LemLib program had a claw motor on port 18 (green, 5.5 W in CAD) closing
with a torque limit plus pivot piston `'H'`, which is the CAD's layout; commit
`b13ce17` (owner's account, "Pneumatics claw control") removed the motor and
made `'H'` open and close the claw; the RW program (2026-11-07) calls `'H'` a
"single-acting claw: low output closes, high opens" and adds a 5.5 W motor on
port 13 to the lift group. Its driver code uses R1/R2 lift, L1 toggles the
piston, Down runs the Toggle until a colour, Right stops it, and tank or
arcade sticks, which differs from the profile's L1/L2 jaws, B pivot and Y
Toggle (Q15–Q17). If the robot was rebuilt this way, the CAD's claw motor and
jaws no longer describe it. The profile keeps the CAD claw and null mechanism
ports until the team confirms; a program addressing ports 1, 10, 13 or 20 is
refused by the runtime until they are assigned.

Documentation errors this audit found: `TANK_REVIEW.md` calls the lift channels
"28 in" and the carriage "8 in"; those are hole counts (14 in and 4 in long). The
builder's `_drive` note put the step-up idler at the "rear"; at y −127 it is in
the claw half. The builder's note that the claw starts "−18.5° relative to
360°" has the sign the wrong way: profile 0° is mate 323°. The private notes are
corrected locally.

## Robot-level values

| Value | CAD says | Profile uses | Status |
| --- | --- | --- | --- |
| Total mass | Nothing: the export has no mass properties, battery or radio | 5.5 kg placeholder | **Unknown** |
| Mass allocation | — | Bodies 1.30 kg (lift 0.40, carriage 0.12, claw parts 0.66, Toggle 0.12), estimated from parts; chassis = remainder | **Unknown** |
| Wheel | 2.75 in Anti-Static omni (276-8106, catalogue "220 mm travel" = 35.0 mm radius); CAD envelope 69.9 mm | 34.925 mm (2.75 in nominal) | Loaded rolling radius **unknown** |
| Track width | 276.6 mm between wheel centres | 276.6 mm | Matches CAD; effective turning track **unknown** |
| Wheel spacing | Front–middle 165.1 mm, middle–rear 88.9 mm (wheelbase 254.0 mm) | Same | CAD only |
| Centre of mass | Not available without masses | Chassis COM at the mean wheel centre on the axle plane (no `com_offset_m`) | **Unknown**; certainly higher than the axle |
| Physical front | Claw at −Y; Brain centred at y +19, Toggle at the +Y end | Claw end (`_frame`) | **Unknown** |
| IMU | **No IMU in the CAD** | None configured | Port and orientation **unknown** |
| Lift string route | Absent: no spool, pulley or string parts | 0.4 in radius (team), 1:1 cascade | **Unknown**. Wound on the bare 1/4 in shaft, the radius would be about 0.13–0.18 in, not 0.4 in |

### The 42-inch point

Heights above the floor (2.75 in wheels at catalogue size), at the CAD claw pose:

| Claw point | Lift down | Profile full (0.596 m + carriage 0.079 m) | CAD mate limits (0.596 m + carriage 0.254 m) | Carriage travel needed for 42 in |
| --- | --- | --- | --- | --- |
| Top of claw assembly | 11.1 in | 37.6 in | 44.5 in | 190 mm |
| Flex wheel centres | 6.1 in | 32.7 in | 39.6 in | 315 mm (beyond the 254 mm mate) |
| Pivot axis | 5.0 in | 31.6 in | 38.5 in | 343 mm (beyond the mate) |

Step 7 (2026-11-08, [Lift and pivot trials](LIFT_TRIALS.md)) re-measured these in
the running profile, pivot at its start end: claw top 37.8 in, flex centres 33.5 in,
pivot axis 31.3 in at full travel. `tools/cad-sweep.py` confirms the collars (79.2 /
81.1 mm) as the first hard hit and finds the next one, with the collars removed, at a
screw at 221 mm. A carriage reaching about 186 mm would put the claw top at 41.9 in;
the flex centres and pivot cannot reach 42 in even at the 254 mm mate limit (40.2 and
38.1 in). The rod end is 66 mm from any claw part, so the piston linkage is undefined.

So 42 in is out of reach of the current profile at every claw point. Within the
CAD it is possible only near the top of the claw, and only if the carriage rises
at least 190 mm, which the collars at 79 mm forbid. If the team measured the
flex wheels or the pivot, the real lift is longer than the CAD.

## Questions for the team (fillable)

Record each answer with the date, who checked, and a photo or data file. One
**Brain device-list screenshot** (Devices screen showing every port and device
type) answers parts of Q1, Q3, Q11, Q12, Q15 and Q16 at once.

| # | Question | What answers it | Answer | Evidence file |
| --- | --- | --- | --- | --- |
| Q1 | Which motor type is at each of the six drive positions: 11 W or 5.5 W, and which cartridge? | Photo of each drive motor's label and size from outside (5.5 W is visibly smaller), with its position marked | **Partial (code, not built):** 3, 4, 7, 8 blue; 5, 6 at 200 rpm (LemLib: green; RW comment: 5.5 W). 5.5 W vs 11 W green unconfirmed. "Six blue" superseded | override-1516x `db47981`; rw_1516X `0fed3f4` |
| Q2 | How is the third motor on each side geared: 36T→12T step-up as in CAD, or directly on an idler? | Close photo of the gear train at the front idler, both sides | **Inferred (CAD + code), not built:** the step-up, because the code's 450 rpm drivetrain with 200 rpm motors needs ×3 | as Q1 |
| Q3 | Which port is at which position, and which way does a positive command turn its wheels? | Wheels off the floor; run one port at a time at low voltage (or `drive_logger.cpp`); note position and wheel direction | **Partial (code, not built):** left `-3,-4,-5`, right `6,7,8`, one sign per side (matches CAD). Fore/aft of 3/4 and 7/8, the absolute wheel direction and the front unknown | as Q1 |
| Q4 | What tooth counts are on the wheels, idlers and motor gears? | Photo or count of each gear in both trains | **CAD only:** 48T wheels, 36T idlers and motor gears, 36T→12T step-up; the code's 450 rpm is consistent | `tools/audit-drive-train.py` |
| Q5 | What is the total mass with battery? | Weigh three times; note battery and attachments | | |
| Q6 | Where is the centre of mass, lift down and fully raised? | Two scales under front and rear wheels (and left/right), lift down and full; record support positions | | |
| Q7 | What is the loaded rolling radius? | Roll 10 motor-output turns on tiles, each side, three times; measure distance | | |
| Q8 | What is the track width between wheel contact lines? | Tape measure between left and right wheel centres, front and rear | | |
| Q9 | Which end is the front? | Team statement plus a photo with the front marked | | |
| Q10 | Where are the battery and radio mounted? | Photo from above and side | | |
| Q11 | IMU: port, location, and is it face up or face down? | Photo of the IMU in place; Brain device list | Code: port 2; location and orientation unknown | override-1516x, rw_1516X |
| Q12 | Lift: motor ports and reversal, spool diameter, string route and anchor points | Photo of the spool with a caliper; photos of the route along each stage; ports from the device list | Code: `1`, `-10` blue (opposite signs, as CAD); RW adds `13` (5.5 W) on 2026-11-07, not in CAD. Spool and route unknown | as Q11 |
| Q13 | Which point on the claw is 42 in above the floor at full lift? | Photo at full lift with a tape measure from the floor to the named point | Open. CAD at full: top 37.8, flex centres 33.5, pivot 31.3 in (Step 7) | |
| Q14 | Does the carriage reach the top of the outer stage? Are there collars about 9 in above the outer stage bottom (CAD z ≈ 230 mm)? | Measure carriage travel relative to the outer stage at full lift; photo of the outer stage's upper section | Open. CAD sweep: collars 236/11 at 79 mm, then a screw at 221 mm, spacers 244 mm, mate 254 mm (Step 7) | |
| Q15 | Pivot: solenoid port, does extend raise or lower the claw, and what are the angles at both stops? | Phone inclinometer on the claw frame at each stop; device list for the port | Code: `'H'` was the pivot until 2026-10-30, now opens/closes the claw. Is there still a pivot? | as Q11 |
| Q16 | Jaws: motor port, open and closed angles, and what lets the flex wheels keep spinning after the jaws stop? | Photo of the jaw shaft and any ratchet/pawl; angle at open and closed | Code: claw motor on 18 removed 2026-10-30; claw now pneumatic. Is the CAD jaw motor still on the robot? | as Q11 |
| Q17 | Toggle: motor port, driven sprocket teeth, chain, and which way is "up"? | Photo of the Toggle drive; tooth count | Code: port 20, green cartridge; ratio unknown | as Q11 |
| Q18 | Where is the tank's team code (repository and commit)? | Repository URL or a local path | **Answered:** override-1516x `b13ce17`, rw_1516X `668774c` (which one runs on the robot?) | local clones |

After the answers come in, update the profile through `build_tank.py` (the
profile is generated), rerun `tools/audit-drive-train.py`, and remove a
`provisional` entry only when its answer is a built-robot measurement.

## Evidence still needed for Q1–Q4 (exact checklist)

Record the date, who checked, and the robot revision. Put files in
`measurements/<date>-tank/` (see [Physical measurements](TEAM_PHYSICAL_MEASUREMENTS.md#e-data-handoff-and-validation-rules))
and keep them out of Git if they show people.

1. **Front.** Put tape marked FRONT on the front of the robot and keep it in
   every photo.
2. **Brain device list.** One screenshot (or two if it scrolls) of
   Devices showing every port with its device type. A 5.5 W motor and an 11 W
   motor are listed differently, so this alone may settle Q1 for ports 5 and 6.
3. **Each drive motor, six photos.** From outside, each motor with its port
   cable followed back to the Brain or labelled with tape (`L-front`,
   `L-middle`, `L-stepup`, …). Show the case size (5.5 W is visibly smaller) and,
   for 11 W motors, the cartridge colour or the label.
4. **Both drive gear trains.** One side-on photo per side covering all three
   wheels and every gear, plus a close-up of the third motor's gears on each
   side showing whether its 36T drives a 12T (step-up) or sits on an idler. If a
   count is not readable, write the teeth on tape beside the gear.
5. **Wheels-off-floor sign check.** Robot on a stand, wheels clear. Spin each
   drive port alone, **unreversed**, at a low positive command (about +3 V or
   20%) for one second, ports 3, 4, 5, 6, 7, 8 in turn: either from the Brain's
   Devices screen or with a short test program that uses positive port numbers.
   For each, write down which way the top of the wheels on that side moves:
   toward the FRONT tape or away. Then run the team program's left group and
   right group at a low positive command and record the same. A phone video
   with the port number spoken aloud is enough. Stop at once if a motor fights
   its side (buzzing, one wheel stalling).
6. **Which program runs.** Say whether override-1516x or rw_1516X (and which
   commit) is on the Brain, and whether the robot drives straight with it.
