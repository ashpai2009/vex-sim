# 1516X six-wheel tank: hardware audit

Step 2 of the [quality plan](QUALITY_13_STEPS.md). This records what each file
can and cannot prove about the as-built tank, then lists the questions only the
team can answer, with the photo or measurement that settles each one. Audited
2026-11-06 against the local tank package (`robots/local/1516X-tank/`, private).
No Onshape call was made; the cached snapshot (2026-10-03) was enough.

## Evidence levels

| Level | Meaning | Sources used |
| --- | --- | --- |
| **CAD** | How the robot was designed in Onshape | `1516X_Tank.step`, `cad/converted/assembly.json` and `mates.json` (workspace microversion `fb072fb50f78c4c70ea0a13e`, mate snapshot 2026-10-03), `bodies.json`, `build_tank.py` |
| **Team** | Something the owner said, with no file to support it | Recorded in the profile's `_drive`, `_controls`, `_lift_motion` notes and `TANK_REVIEW.md` |
| **Profile** | A value the simulator uses because something had to be chosen | `robot.json` |
| **Built** | A measurement or photo of the real robot | **None yet** |

Team code checked: no program for this tank exists on this machine.
`~/1516X_Personal_Lemlib` drives two motors per side on 3.25 in wheels with a
10.2 in track, so it is a different robot; HoloLib is the old holonomic robot;
`tests/fixtures/acceptance_tank` is a synthetic test program. The drive ports
`{1,-2,-3}` / `{8,9,-10}` are therefore a team statement, not code.

`python3 tools/audit-drive-train.py robots/local/1516X-tank/cad/converted/assembly.json --profile robots/local/1516X-tank/robot.json --code-ports LEFT=1,-2,-3 --code-ports RIGHT=8,9,-10`
reproduces the drive findings below from the CAD (tested on a synthetic fixture
in `tests/drive_train_audit_tests.py`).

Positions are CAD millimetres (Z up; claw end toward −Y). Robot left/right and
front/rear assume the claw end is the front, which is itself unconfirmed.

## Drive: CAD four 11 W + two 5.5 W versus the team's six blue 11 W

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

**What the files cannot prove:** what is built. Nothing on disk supports
"six blue 11 W" except the statement itself.

**What follows logically:** an 11 W blue motor in the CAD's 5.5 W position,
through the same 36T→12T step-up, would turn its wheels at 1350 rpm against the
others' 450 and fight them. So "six blue 11 W" requires the third motor on each
side to be geared differently from the CAD. Either the build differs from the
CAD (motor type, gearing or mounting), or the stated port signs belong to a
different configuration. The profile keeps six 11 W at 1.333 (the team
statement) and stays `provisional`. The simulator cannot model the CAD option
yet: the validator refuses a 5.5 W drive motor (one torque curve per drive).

| Position (if claw end is front) | CAD part | Type / cartridge | Gear path → wheel, signed wheel turns per motor turn | Sign needed (relative) | Port | Status |
| --- | --- | --- | --- | --- | --- | --- |
| Left, idler between middle and rear wheel (y 0) | 241 | 11 W, blue (CAD) | 36T→48T, −0.75 | + | unknown (team: one of 1, −2, −3) | CAD only; contradicts stated signs |
| Left, idler between middle and front wheel (y −88.9) | 254 | 11 W, blue (CAD) | 36T→36T→36T→48T, −0.75 | + | unknown | CAD only |
| Left, step-up into idler y −127 | 211 | **5.5 W**, 200 rpm (CAD) | 36T→12T, 36T→36T→48T, −2.25 | + | unknown | **contradicted** by team (all 11 W) |
| Right, y 0 | 280 | 11 W, blue (CAD) | mirror, −0.75 | + | unknown (team: one of 8, 9, −10) | CAD only; contradicts stated signs |
| Right, y −88.9 | 18 | 11 W, blue (CAD) | mirror, −0.75 | + | unknown | CAD only |
| Right, step-up into idler y −127 | 440 | **5.5 W**, 200 rpm (CAD) | mirror, −2.25 | + | unknown | **contradicted** by team |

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
| Q1 | Which motor type is at each of the six drive positions: 11 W or 5.5 W, and which cartridge? | Photo of each drive motor's label and size from outside (5.5 W is visibly smaller), with its position marked | | |
| Q2 | How is the third motor on each side geared: 36T→12T step-up as in CAD, or directly on an idler? | Close photo of the gear train at the front idler, both sides | | |
| Q3 | Which port is at which position, and which way does a positive command turn its wheels? | Wheels off the floor; run one port at a time at low voltage (or `drive_logger.cpp`); note position and wheel direction | | |
| Q4 | What tooth counts are on the wheels, idlers and motor gears? | Photo or count of each gear in both trains | | |
| Q5 | What is the total mass with battery? | Weigh three times; note battery and attachments | | |
| Q6 | Where is the centre of mass, lift down and fully raised? | Two scales under front and rear wheels (and left/right), lift down and full; record support positions | | |
| Q7 | What is the loaded rolling radius? | Roll 10 motor-output turns on tiles, each side, three times; measure distance | | |
| Q8 | What is the track width between wheel contact lines? | Tape measure between left and right wheel centres, front and rear | | |
| Q9 | Which end is the front? | Team statement plus a photo with the front marked | | |
| Q10 | Where are the battery and radio mounted? | Photo from above and side | | |
| Q11 | IMU: port, location, and is it face up or face down? | Photo of the IMU in place; Brain device list | | |
| Q12 | Lift: motor ports and reversal, spool diameter, string route and anchor points | Photo of the spool with a caliper; photos of the route along each stage; ports from the device list | | |
| Q13 | Which point on the claw is 42 in above the floor at full lift? | Photo at full lift with a tape measure from the floor to the named point | | |
| Q14 | Does the carriage reach the top of the outer stage? Are there collars about 9 in above the outer stage bottom (CAD z ≈ 230 mm)? | Measure carriage travel relative to the outer stage at full lift; photo of the outer stage's upper section | | |
| Q15 | Pivot: solenoid port, does extend raise or lower the claw, and what are the angles at both stops? | Phone inclinometer on the claw frame at each stop; device list for the port | | |
| Q16 | Jaws: motor port, open and closed angles, and what lets the flex wheels keep spinning after the jaws stop? | Photo of the jaw shaft and any ratchet/pawl; angle at open and closed | | |
| Q17 | Toggle: motor port, driven sprocket teeth, chain, and which way is "up"? | Photo of the Toggle drive; tooth count | | |
| Q18 | Where is the tank's team code (repository and commit)? | Repository URL or a local path | | |

After the answers come in, update the profile through `build_tank.py` (the
profile is generated), rerun `tools/audit-drive-train.py`, and remove a
`provisional` entry only when its answer is a built-robot measurement.
