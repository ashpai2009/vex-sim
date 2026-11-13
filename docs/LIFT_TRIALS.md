# Lift and pivot trials (Step 7)

Step 7 of the [quality plan](QUALITY_13_STEPS.md): trace the lift from motor to
claw, measure heights, clearance, timing and hold, check the pneumatic pivot, and
quantify the reported 42-inch claw height against the CAD. **Every figure here is a
simulator or CAD output, not a measurement of the built robot.** The measurements
that would validate it are in [Physical measurements](TEAM_PHYSICAL_MEASUREMENTS.md)
("Added by Step 7").

## Tools

```sh
# One trial: poses, timing, hold, piston, as JSON.
./build/vex-sim-headless PROFILE lift-trial [fractions=0:0.5:1,turns=1:2,piece=pin|cup|pair,
    payload_kg=,point=NAME=BODY@x:y:z,rod_tip=x:y:z,extend=BODY:MAX,visual=1,timing=0,piston=0]
# A report: empty and with each payload, optional what-ifs and a reported height.
python3 tools/lift-trials.py PROFILE --out DIR [--visual] [--turns 1:2:3] [--rod-tip x:y:z]
    [--extend BODY:MAX ...] [--target-in 42]
# How far CAD bodies can slide before parts collide (CAD Python environment).
.deps/cad-venv/bin/python tools/cad-sweep.py PACKAGE --move BODY --with-children --against BODY
    [--ignore PART_ID ...] [--axis 0,0,1] [--max 0.4]
```

`lift-trial` drives the slide bound to `lift` (or `lift_cmd=`) and the pneumatic pivot
through their own commands. For each pose (fractions of travel, or motor turns
inverted through the spool) it reports:

- every linked stage's displacement and retained overlap with the part it rides on;
- motor turns;
- the height above the tile of each named point: the **claw pivot axis**, each
  **flex-wheel centre**, the **top** and **bottom** of the claw's collision proxies,
  plus any `point=`;
- clearance from the claw subtree to the chassis, wheels and Toggle, and from the lift
  to the floor. The robot's own parts never collide in the engine, so this is the only
  place an overlap would show;
- with `visual=1`, the gap between each moving body's CAD and its parent's, measured on
  convex hulls: a positive gap is a detached, floating part.

Timing covers the full-power rise to 50 and 95 %, the lower time, the overrun after
the button is released at the top, a 0.25 s tap's overrun and settling, and hold
error and two-second drift at bottom, halfway and full.

The piston section covers which end extend selects, both stop angles, the time to
90 % of the swing each way, claw heights at both ends, clearance, and how far the rod
tip strays from the point on the claw it should be pinned to (at rest at each end,
and the worst during the swing).

Payloads (`piece=`) are point masses on the claw body: Pin 60 g, Cup 45 g, pair 105 g.
`claw-trial … raise=` lifts real gripped pieces. `extend=` is a what-if that lengthens
a linked stage's travel and scales its link to match. It is never hardware.

## Profile features added

- **`spool`** on a motor-driven slide: `{"radius_m", "gear_ratio", "growth_m_per_turn",
  "backlash_deg"}` (docs/ROBOT_CONFIG.md). Each motor turn winds 2πr of string, and r
  grows as the string layers. The motor law, the hold and the motor encoders use the
  position-dependent leverage, so a PROS program reads the right encoder counts.
  Backlash is a dead band in a `series_stiffness` spring. With growth and backlash at 0
  it reproduces `output_per_motor_rev` to rounding (the tank matches to about 1e-6).
- **`link_polynomial`** (replaces `link_ratio`): a follower joint as a polynomial of its
  leader, for linkages such as a cylinder pinned between a carriage and a swinging
  claw. The validator refuses a start that disagrees with the polynomial.

## The 1516X tank CAD profile (private), traced

Profile `robots/local/1516X-tank/robot.json` as rebuilt by `build_tank.py`:

- **Drive:** two 11 W blue motors on the spool shaft (CAD: coaxial, gear 1), with the
  owner's 0.4 in winding radius (`spool`, growth and backlash 0 and provisional).
- **Stages:** the fixed 14.5 in pair stays on the chassis; `lift_stage1` (middle 14 in
  pair) slides 0–0.298 m; `lift_stage2` (outer pair) follows 1:1 (CAD relation
  `Linear 1`); `claw_carriage` (4 in) follows at 0.265, through its 79 mm CAD clearance.
- **Claw and attached parts:** the claw pivot, jaws, flex wheels, cylinder and rod all
  ride the carriage.

`python3 tools/lift-trials.py … --visual --target-in 42` (2026-11-08):

| Pose | Motor turns | Stage 1 / 2 / carriage, m | Stage 1 / 2 overlap retained, m | Pivot axis / flex centres / claw top, in |
| --- | --- | --- | --- | --- |
| bottom | 0 | 0 / 0 / 0 | 0.338 / 0.360 | 5.0 / 7.2 / 11.5 |
| halfway | 2.30 | 0.147 / 0.146 / 0.038 | 0.191 / 0.214 | 18.1 / 20.2 / 24.5 |
| full | 4.64 | 0.296 / 0.295 / 0.077 | **0.042** / 0.065 | 31.3 / 33.5 / **37.8** |

- **Following:** the claw and every attached part follow their stage at every pose.
  Each body's CAD overlaps its parent's (no floating part). Linked stages lag their
  leader by 1–4 mm under load (constraint compliance).
- **Clearance:** the claw stays at least 48 mm from the chassis and the Toggle. The
  lift clears the floor by at least 0.10 m with the pivot retracted and 0.25 m extended
  at mid-lift.
- **Retained overlap:** stage 1 keeps only 42 mm (1.6 in) on the fixed rail at full
  travel. Whether the built rails have stops that keep more is a team question.
- **Timing, empty:** 95 % of travel in 0.93 s; down in 0.45 s.
- **Stop on release:** a full-speed 0.25 s tap overruns 7 mm after release, then the
  HOLD returns and settles 2.6 mm below the release point.
- **Hold:** about 1.9 mm of sag at mid and full travel, no creep (4 µm in 2 s). The
  hold gains are simulator-tuned.
- **Payloads:** a nested pair adds 0.07 s to the rise and 0.3 mm to the sag. Gripped
  pieces raised through 0.62 m of claw travel stayed held: Cup 3/3, Pin 2/3, pair 2/3.
  On the fixture, all three stayed held.

### The 42-inch claw height

The owner reports a claw point 42 in above the floor at full extension; which point
is pending (audit Q13).

**The current CAD profile cannot reach it at any claw point.** At full travel, with
the pivot at its start (CAD) end:

| Point | Height | Short by |
| --- | --- | --- |
| top of the claw's collision proxies | 37.8 in | 4.2 in |
| flex-wheel centres | 33.5 in | 8.5 in |
| claw pivot axis | 31.3 in | 10.7 in |

Extending the pivot lowers the flex wheels about 2.7 in.

**What limits it:** the claw carriage. Its travel is linked at 79 mm because the CAD
blocks it there. `tools/cad-sweep.py` (2026-11-08) finds that, sliding the carriage
and everything on it up the outer stage:

- At **79.2 / 81.1 mm** shaft collars 236 and 11 (fastened to the outer stage at CAD
  z ≈ 230 mm) hit the carriage channels, 11 mm deep.
- The 5.9 in standoffs at 29 mm and 220 mm only graze: tangent, 0.1 mm, no overlap.
- With the collars removed (`--ignore 236 --ignore 11`), the next hit is a screw at
  **221 mm** (1.1 mm overlap), then nylon spacers at 244 mm.
- The mate limit is 254 mm.
- Nothing on the chassis or stage 1 obstructs it.

What a longer carriage coupling would reach (`extend=claw_carriage:MAX`, a what-if,
not hardware):

| Carriage travel | Claw top | Flex centres | Pivot axis | Conflict |
| --- | --- | --- | --- | --- |
| 79 mm (profile) | 37.8 in | 33.5 in | 31.3 in | stops at the collars |
| 186 mm | **41.9 in** | 37.6 in | 35.5 in | collars 236/11 must move |
| 221 mm | 43.3 in | 39.0 in | 36.8 in | collars, then a screw |
| 254 mm (mate limit) | 44.5 in | 40.2 in | 38.1 in | collars, screw, spacers |

So within this CAD only the **top of the claw** can reach 42 in. It needs about
190 mm of carriage travel and the collars moved. The flex-wheel centres and the pivot
axis cannot reach 42 in even at the mate limit. If the team measured those points,
the real lift is longer than the CAD. The profile keeps 79 mm. Nothing was stretched.

### The pneumatic pivot

- **Polarity and stops:** extend selects the `max` end (+26.5°), retract the start end
  (−18.5°), a 45° swing. At −18.5° the flex axles are vertical; at +26.5° they lean
  45° and the flex wheels drop about 2.7 in.
- **Switching time:** 90 % of the swing in 0.07 s extending and 0.09 s retracting, from
  a provisional 3 N·m and a 15 rad/s exhaust limit.
- **Real direction, stops and pressure:** unknown (audit Q15).
- **The rod is attached to nothing in CAD.** Its free end is 66 mm from the nearest
  claw part, so the linkage is undefined.

Before Step 7 the cylinder turned 1:1 with the claw and the rod slid a fixed 16 mm per
radian. The rod tip then strayed **17.9 mm** from where it sat on the claw.
`build_tank.py` now assumes a pin on the claw where the rod tip is drawn, solves the
cylinder angle and rod extension that keep the tip there, and fits them as
`link_polynomial`. The tip now stays within 0.8 mm of that pin at rest and 1.7 mm
during the swing.

The assumption exposes a real problem. That pin needs only **3.7 mm** of the 25 mm
stroke for the whole 45°, and the cylinder line passes about 6 mm from the claw's
pivot. A cylinder mounted like that could hardly drive the claw, so the CAD does not
show how the real piston actuates it. The cylinder and rod carry no collision proxies
and only 60 g between them; they are visual. Their mass rides the equality links.

The newer team code (rw_1516X, 2026-11-07) drives a single-acting pneumatic claw on
`'H'` and adds a 5.5 W motor on port 13 to the lift group. That claw and that motor
are not in the CAD. The profile keeps the CAD claw, two lift motors and null ports
until the team confirms (audit Q12, Q15, Q16).

### Step 6 tank trials after the Step 7 changes

`tools/claw-trials.py` rerun (2026-11-08, same grid, 569 trials, simulator only):

| Task (10 trials) | Pin | Cup | Pair |
| --- | --- | --- | --- |
| Carry | 4/10 | 4/10 | 7/10 |
| Score, low / high / centre Goal | **0/10 / 0/10 / 0/10** | 0/10 / 5/10 / 5/10 | 5/10 / 3/10 / 3/10 |
| Retrieve from a low Goal | 3/10 | 7/10 | 8/10 |

**Pin scoring is still 0/10 on every Goal.** The Pin is gripped with the pivot down on
its narrow upper shaft and sits 20–28° off the claw axis. It hits a raised Goal's side
(`did_not_reach_goal (piece hit the Goal)`) or tips on the Goal.

Trying the pivot back to upright after lifting (`score_pivot=min`, a driver using the
robot's own piston) still leaves it 21–28° off vertical. It tipped, dragged or missed
on all three Goals in single trials.

The Pin's carry result is chaotic at this operating point. Perturbations of about 1e-6
(the spool's rounding, the cylinder link) move it between 4/10 and 7/10. Treat ±2/10
there as noise. No scoring was forced; no snap or contact bypass was added.

There were no phantom contacts and no capacity breaches. One capacity trial tripped
the launch check: two Pins wedged together squirted one out at 1.5 m/s past the
spinning flex gear. It is reported, not filtered (Step 5/Step 9).

## Public fixture

`tests/profiles/lift_cascade.json` is an invented six-wheel tank:

- a spool-driven stage 1 (10 mm radius, 0.5 mm growth per turn);
- stage 2 at 1:1 and a carriage at 0.4;
- a 20° pneumatic pivot;
- a cylinder and rod solved for a defined pin, needing 17 mm of stroke.

CTest `lift-trials` (`tests/lift_trial_tests.py`) checks, on the fixture:

- spool turns against the analytic winding;
- the cascade ratios at every pose;
- the claw rising exactly with its stages;
- shrinking overlap;
- stop on release, hold, payload effect;
- piston polarity, stops and switching;
- rod on its pin (1.2 mm), against 33 mm for the fixed-ratio links it replaced;
- the what-if travel;
- six validator refusals.

With the private package installed it also checks the tank's heights, carriage stop,
piston pin, the 254 mm what-if and the CAD sweep's 79.2 mm and 221 mm obstructions.

## Limits

- Provisional and unmeasured: spool radius (owner), growth, backlash, the 1:1 cascade,
  the carriage's 0.265 link, hold gains, the 3 N·m piston, stop angles and the piston
  pin.
- Payloads in `lift-trial` are point masses on the claw.
- CAD attachment is checked on convex hulls, so only gross detachment shows.
- The carriage obstruction is a CAD sweep at 1.5 mm tolerance on 2 mm surface samples.
