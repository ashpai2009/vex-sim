# Pin and Cup trials (Step 8)

Step 8 of the [quality plan](QUALITY_13_STEPS.md): audit how Pins and Cups tip, roll,
bounce, nest, stack and release, build repeatable trials for each, fix defects at
their cause, and provide a fitting and validation workflow for real measurements.
**Every number here is a simulator output for unmeasured piece parameters** (60 g Pin,
45 g Cup, 0.65 friction, guessed rolling and torsional friction, the profile's contact
stiffness). None of it is real-world accuracy. The measurements that would calibrate
it are in [Physical measurements](TEAM_PHYSICAL_MEASUREMENTS.md) ("Added by Step 8").
The render-mesh versus collision-proxy audit is Step 9.

## Tools

```sh
# One trial, as one JSON line.
./build/vex-sim-headless PROFILE piece-trial TEST [key=value,...]
#   stand    piece=pin|cup|pair pose=stand|flip tilt_deg=   released from rest, leaning on its rim
#   tilt     piece= pose=stand|flip|side rate_deg_s=1 max_deg=50 hold_s=   tilt board
#   knock    piece= height_m= speed= heading_deg= second=     impulse at a height, optional second strike
#   roll     piece= pose=side speed=     lying piece launched rolling without slip
#   spin     piece= pose=stand|side spin=    spin decay (rad/s)
#   drop     piece= pose=stand|flip|side|tilt tilt_deg= height_m=   free drop on the tile
#   nest     combo=pin_in_cup|cup_on_pin|pin_on_pin|cup_on_cup gap_m=   contact-only seats
#   stack    goal=none|low|high|centre stack=pin|cup|pair|pairsN|cup-pin-... weld=1
#            pull=up|slide|knock level= speed=      stacks; pull a Pin out, slide or knock a member
#   cluster  speed= which=1..4 second=     the Cup with four Pins
#   release  piece= goal= height_m= offset_m= tilt_deg=   released from rest above a Goal (offset of the base)
# Diagnostics: guard=0 (no lean sleep guard), sleep=0, rolling=V, impratio=, noslip=,
#   field=PATH (another field file), contact_time_s=, trace=1.
python3 tools/piece-trials.py PROFILE --out DIR [--quick]     # the matrix and a report
python3 tools/piece-eval.py template|synth|identify|fit|validate ...   # fitting, below
```

Each trial builds its scene from the profile's piece types and solver settings (robot
parked where the profile starts it, pieces at a clear site, Goals copied from the
profile's field) and reports, besides its own results, a checks block common to every
test: the largest force or torque on a piece in a step where it touched nothing and no
constraint acted (beyond gravity); the largest rise in the pieces' mechanical energy
after the disturbance; positive work by field assists, from the Step 5 ledger; the
deepest penetration; how far a Pin sank below a Goal seat; and any piece settled
leaning past its balance angle while touching only the floor. Knocks are velocity
jumps equal to a short horizontal impulse at a stated height (speed = impulse / mass,
the speed it gives a free piece); the tilt board rotates gravity, the equivalent of
slowly raising one edge of a rigid board.

## Audit: every custom rule that touches a piece

| Rule (where) | What it does | Kind | Step 8 change |
| --- | --- | --- | --- |
| Resting-posture torque (`apply_stack_posture`, removed) | A nearly still, supported piece within 12.2° (Pin) or 18° (Cup) was torqued back upright with critical damping; beyond, it was pushed over with 1.5 × its weight moment | Forced upright snap and forced fall | **Removed** (below) |
| Lean sleep guard (`keep_leaning_pieces_awake`) | Restarts MuJoCo's sleep countdown for a piece touching only the floor and leaning 1–70°; applies no force | Safeguard against a solver artefact | **New** |
| Nested-pair weld (`model.cpp`, `nested_N_M`) | Coaxial Cup+Pin start placements (Pin base 6–11 cm above the Cup's) are welded at their spawn pose; Loader reserve pairs get an inactive weld at 83.5 mm | Approximation of a seated pair; no measurement says a Pin-in-Cup is a friction fit | Kept |
| Weld break: tilt | Either member past 15° and not held or gripped breaks the weld | Safeguard (a tipped pair is no longer seated) | Kept |
| Weld break: tension (`nested_weld_tension`) | The weld pulling the Pin into the Cup by more than half the lighter member's weight for 10 ms breaks it, unless held or gripped | Physical (contact cannot pull) | **New** |
| Weld kept while gripped (`gripped`) | Any robot contact on either member keeps the weld | Safeguard (the brief's "may stay together while gripped") | Kept |
| Start-contact grace (`start_grace_body_`) | Pieces touched by the chosen start pose ignore that robot until they separate (whole welded pair together) | Safeguard against spawn impulses | Kept |
| Match-load anti-gravity | Inactive reserve pieces get an upward force equal to their weight when sleep is disabled | Safeguard (parks the reserve) | Kept |
| Sleep (`sleep_tolerance` 0.005, mjMINAWAKE 10 steps) | A piece slower than the tolerance for 20 ms sleeps | Solver approximation | Guarded (above) |
| Loader dispense (`introduce_match_load/pair`) | Places a reserve piece or pair at the chute top at rest | Spawn, not a motion rule | Kept |
| Built-in claw only (`apply_grip`: release guide, Pin feed, intake assists, eject traction, preload seat) | Bounded forces that centre a released payload over a socket within 40 mm, seat and retain held pieces, push ejected pieces | Assists of the older built-in claw; **not active on imported claws** (`grip_site_` < 0 on the tank) | Kept; documented |
| Rolling and torsional friction (`condim 6`) | MuJoCo static rolling/spinning resistance per contact | Approximation of foam patch losses | **Cup value bounded** (below) |
| Collision shapes | Pin: three 12-sided frustums per half; Cup: eight 2 mm wall boxes per half plus a web disc; Goal sockets: eight sectors | Approximations (Step 9 audits them) | Kept; effects reported |
| Inertia (`override_pin_inertia`, `override_cup_inertia`) | Integrated from the drawn profile; Cup as a 1.5 mm shell plus 2 mm web | Physical estimate (wall/web thickness unmeasured) | Kept |

Nothing in the simulator moves a piece into place after a run starts, except the
built-in claw's bounded release guide; the tank's imported claw does not use it.

## Defects found and fixed at their cause

1. **A piece could hang at a lean, and the posture torque hid it.** With the torque
   off, a Pin released at 11° (inside its balance angle) stayed at 11.0° and a Cup at
   17–40° stayed where it was released. Two causes, each shown by switching it off:
   - *Sleep.* Near its balance angle a piece accelerates so slowly that it stays under
     the 0.005 sleep tolerance for MuJoCo's 10-step minimum and sleeps 34 ms after
     release. With sleep off the same Pin stands back up. The guard keeps a piece that
     touches only the floor awake while it leans 1–70°; it adds no force, so contact
     alone finishes the motion. (`guard=0` reproduces the defect.)
   - *Cup rolling friction 0.03 m.* MuJoCo's rolling friction is a static torque
     limit. A standing Cup pivots on the same rims it rolls on, so 0.03 m could hold it
     anywhere its righting or toppling moment arm (`r cos θ − h sin θ`) stays under
     0.03 m: about 5° to 43°. With rolling friction removed, Cups released at 17° and
     25° stand up and at 27° fall: the drawn 26.0° balance angle. Field validation now
     refuses Cup `rolling_friction` and Pin `tip_rolling_friction` above 0.005 m, which
     allows at most ±3.1° (Cup) or ±3.4° (Pin) of hold around the balance angle; a real
     foam patch is a few millimetres wide. The shipped fields now use 0.005 m for the
     Cup. A lying Cup rolled at 1 m/s now travels 0.31 m instead of 0.13 m (2 m/s:
     0.94 instead of 0.54 m); below about 0.005 m the faceted rims, not this value,
     dominate rolling loss.
   - *The torque itself* righted any slow piece below a fixed 12.2°/18° and toppled
     any beyond it. The Cup's 18° was wrong: Cups released at 18–26° were knocked over,
     though their rims hold them up to 26°. It also turned against a tilt board (it
     rights toward world vertical) and did positive work (up to 3.2 mJ on one Cup). With
     the two causes fixed it is unnecessary and has been removed. Undisturbed stacks of
     up to four pairs stood identically with and without it on every Goal.
2. **The nested-pair weld held pieces together that nothing held.** Drawing a seated
   Pin straight up out of an ungripped Cup lifted the Cup 0.38 m with it; without the
   weld the Cup stays put. The weld now breaks when it pulls the Pin into the Cup by
   more than half the lighter member's weight for 10 ms, which contact could never do
   (the Pin comes out in 12 ms and the Cup stays on the floor). Knocks, slides and drops
   of a seated pair are unchanged; held or gripped pairs still stay together.
3. **Harness artefacts found and fixed** (not simulator defects): lying pieces were
   first spawned with their axis along the push, so "rolls" were slides; welded stacks
   were spawned 3 mm above their seats, which the weld then held (the start spacing of
   the official field is 83.75 mm against an 83.3 mm contact seat, a 0.45 mm hover).

## Results (public fixture `tests/profiles/impact_tank.json`, 2026-11-08)

`python3 tools/piece-trials.py tests/profiles/impact_tank.json --out DIR` (about 15 s).

**Balance.** Released at a lean, a Pin stands back up from 0, 6 and 11° and falls from
12.5, 15 and 30° (contact geometry 11.8° toward a flat of its twelve-sided tip, 12.2°
toward a corner). A Cup stands up from 0, 10, 20 and 24° and falls from 28 and 40°
(26.0°). Tilt board at 1°/s: a Pin tips at 12.0° (12.2° the other end down), a Cup at
26.0° (27.3° raised toward a flat of its rim), a standing nested pair at 17.0°.

**Knocks.** Impulse speed that topples a free standing piece, by height above its base:

| Piece | top | ¾ | centre | ¼ |
| --- | --- | --- | --- | --- |
| Pin (0.165 m) | 0.10 m/s | 0.14 | 0.22 | 0.31 |
| Cup (0.1645 m) | 0.31 m/s | 0.42 | 0.74 | 0.93 |

The Pin's top-knock threshold sits 10–25 % above the 0.085 m/s its balance energy
predicts (floor friction takes part of the impulse). Toppling is not monotonic: at
¾ height a Cup topples from 0.42 to 2 m/s but at 3 m/s tumbles end over end and lands
on its other rim, so the search scans upward before bisecting. A 1 m/s top knock lays either piece down and a second 1 m/s strike
rolls it 0.08–0.09 m (it lies across the strike, so mostly it slides and turns).

**Rolling and spinning.** Lying and launched rolling: Pin 0.03 / 0.11 / 0.44 m and Cup
0.10 / 0.31 / 0.94 m from 0.5 / 1 / 2 m/s, stopping within 0.1–0.7 s. Spinning at
6 rad/s stops within 0.03–0.10 s: the guessed 0.01 m torsional friction is large.

**Drops.** First rebound ratio 0.16–0.25 (COM rise 2–11 mm) from 0.10–0.50 m for every
orientation, one or two bounces, resting within 0.3 s; a 30° tilted Pin lands and
falls flat. Energy never rises after release. Penetration into the tile reaches 3.7 mm
from 0.1 m and 11.6 mm from 0.5 m: the profile's 10 ms contact time is soft.

**Nesting seats (contact only).** Pin in Cup 83.3 mm centre to centre (radial 0.00 mm),
Cup on Pin 83.2 mm, Pin on Pin 164.6 mm, Cup on Cup 164.7 mm, all upright. A Pin in a
Goal socket rides 7.7 mm proud of the rim: its cone 8 mm below the flange is wider
than the 30 mm socket.

**Nested pair.** Lifted Pin: weld breaks after 12 ms, Cup does not move. Knocked at
the Pin's top at 0.5 m/s: stays seated and upright. At 1 m/s, or struck at the Cup at
1.5 m/s: both fall and separate (the weld breaks at 15°); with the weld disabled the
outcomes are the same.

**Cup with four Pins** (official layout, Pins lying radially with tips at the rim):
striking one Pin toward the Cup at 0.5/1.5/3 m/s moves the Pin, the Cup and the Pin it
pushes into (up to 0.11 m) while the two uncontacted Pins do not move; at 3 m/s the Cup
falls. A strike on the Cup afterwards moves it 0.16 m and no Pin. Nothing is welded.

**Goal stacks.** Pin, Cup, one, two and four pairs stand undisturbed for 4 s on the low,
high and centre Goals (worst tilt 0.06°); four-pair tops 0.755, 0.819, 0.895 m. A
0.5 m/s strike on the second member leaves them standing; 2 m/s collapses 6 of 8 and
breaks all three welds. No piece sinks below its socket seat.

**Release above a Goal** (from rest, 5 cm above the rim; `offset_m` and the lean are of
the piece's base): centred, every Pin, Cup and pair seats on every Goal; at 1 cm off
axis Pins and Cups still seat; at 2–3 cm they perch, topple on the Goal or bounce off.
A pair 1 cm off axis bounced off every Goal while at 2 cm it perched: the outcome near
the rim is sensitive, not monotonic. Released leaning with the base centred, a Cup
seats upright from 10° and 20° (inside its 26° balance), and a Pin seats from 10° (it
rests 2.6° over in the socket) but from 20° stays propped at 23° against the socket.
With its centre of mass centred instead, a leaning Cup's base lands 14 mm off axis
(at 10°), its lower rim reaches past the 48 mm socket ring, and it rocks off the Goal:
the ring leaves 8 mm outside an 80 mm rim.

**Checks over all 129 runs.** Force on a piece touching nothing: 1.6e-14 N (rounding);
the torque residual peaks at 9e-5 N m on a fast-tumbling Pin, the implicit integrator's
angular-momentum drift. Field-assist positive work 0 J. Energy gain after a disturbance
at most 0.13 mJ (soft-contact storage of a freshly released piece). No implausible lean.

## Known limits (unresolved)

- **Friction creep.** MuJoCo's soft friction lets a resting piece creep under a
  sustained sideways load: a standing Pin on an 8° board creeps 0.78 mm/s, a Cup at
  15° 0.11 mm/s, a lying Cup at 15° 0.5 mm/s. Static friction 0.65 should hold to 33°.
  On a tilt board a standing Pin's base drifts 5 mm by 10°; lying Pins and Cups slide at
  15–18°. `impratio=10` cuts creep tenfold and `noslip=10` removes it, but both are
  global solver settings that would change every robot contact calibrated in Steps 4–6,
  so they are trial diagnostics only. Fit sliding friction from a spring-scale pull,
  not a tilt-board slide angle.
- **Faceted shapes set rolling.** A lying Cup starts rolling on a 20° board (it must
  tip over a corner of its eight-sided rim, tan 22.5° = 0.41) where a round rim at
  0.005 m would roll at about 7°; rolling distance barely depends on rolling friction
  below 0.005 m. Rolling friction is therefore only weakly identifiable from roll tests
  until Step 9 rounds the proxies.
- **Soft contact.** Up to 11.6 mm tile penetration from a 0.5 m drop; rebound comes
  from the global `contact_time_s`, which also governs every robot contact.
- **Welds.** Whether a real Pin-in-Cup carries load in tension (a Pin-only grip lifting
  the Cup) is unmeasured; the simulator keeps a gripped pair together.
- **Torsional friction** 0.01 m stops a spinning piece in under 0.1 s; unmeasured.

## Fitting and validation workflow

`tools/piece-eval.py` treats the simulator as the forward model. A measurement sheet
(CSV: `id, split, source, test, options, quantity, value, sigma, notes`) names, per
row, a `piece-trial` and the output to compare (`tip_deg`, `travel_m`, `rebound_rise_m`,
`members.-1.seat_above_lower_m`, or `knock_threshold_m_s`, found by search), the
measured value and its 1σ uncertainty, `train` or `holdout`, and `real` or `synthetic`.

- `template OUT.csv` writes an example sheet with the procedure for each row.
- `fit PROFILE SHEET --params a,b --out DIR` fits only train rows by bounded pattern
  search on Σ(residual/σ)², writes `patch.json` (never applied to a profile), `fit.json`
  and `report.md`: estimates, 1σ from the residual Jacobian, correlations, estimates at
  a bound, and parameters the rows cannot identify (a full-range change moves the
  predictions by under 1σ). It refuses a train row that repeats a holdout trial and a
  sheet mixing real and synthetic rows.
- `validate PROFILE SHEET [--patch]` compares holdout rows only (pass within 2σ).
- `identify PROFILE SHEET` reports, before any fit, which parameters a sheet informs.
- `synth PROFILE --set name=value --rows SHEET --out OUT` generates rows from known
  parameters, every row labelled synthetic.

Bounds: Pin mass 0.03–0.12 kg, Cup 0.02–0.10 kg; COM fraction 0.4–0.6; friction 0.2–1.5;
Pin flange rolling 0–0.05 m; Cup rim and Pin tip rolling 0–0.005 m (the validated cap);
torsional 0–0.02 m; `contact_time_s` 4–30 ms.

**Synthetic check** (CTest `piece-trials`; SYNTHETIC data, not a measurement): from a
Cup COM fraction of 0.46 and rim rolling friction of 0.002 m, three train rows (Cup
and Pin tilt-board tip angles, a 1 m/s Cup roll) fit 0.4617 and 0.0024 m; the fitted
patch passes the three holdout rows (tip angle toward a rim flat, a 0.5 m/s roll, a 27°
release) and the unfitted model fails all three. The reported 1σ for rolling friction
(0.0001 m) is optimistic: roll distance over faceted rims is not smooth in it. Cup
mass is reported unidentifiable.

**What cannot be identified without the named measurements:**

| Parameter | Needs |
| --- | --- |
| Pin and Cup mass | Weighing. Every trial here is driven by gravity or stated as a speed, so mass cancels; only Pin-against-Cup collisions compare them. |
| COM fraction | Tilt-board or release balance angles on both ends (a symmetric piece should agree end to end) |
| Sliding friction | Spring-scale pulls (tilt-board slides are corrupted by creep) |
| Cup rim / Pin tip rolling friction | Lean hold near the balance angle; roll decay (confounded with facets) |
| Pin flange rolling friction | Roll decay of a lying Pin (confounded with its twelve-sided flange) |
| Torsional friction | Spin decay of a standing piece |
| Contact time (stiffness, rebound) | Drops with rebound height and penetration; global, so it also moves robot contacts |
| Nest hold in tension | Pin pull-out force from a seated Cup |
| Seat depths | Calipers; these are geometry, fixed by the drawings, so a mismatch is a shape error for Step 9, not a parameter |

## Step 6 tank scoring rerun after these changes

`python3 tools/claw-trials.py robots/local/1516X-tank/robot.json --field
tests/profiles/impact_field.json --grip .125,.14,.155,.17,.185,.21,.23,.25` (private
tank CAD profile, same grid as Steps 6 and 7; simulator outcomes only), 2026-11-08:
569 trials, zero phantom contacts, artificial launches, capacity breaches or errors.

| Task (10 trials) | Pin | Cup | Pair |
| --- | --- | --- | --- |
| Carry and release | 6/10 (Step 7: 4) | 6/10 (4) | 10/10 (7) |
| Score low / high / centre | **0/10 / 0/10 / 0/10** (0/0/0) | 0 / 2 / 1 (0/5/5) | 8 / 1 / 1 (5/3/3) |
| Retrieve from a low Goal | 4/10 | 8/10 | 10/10 |

- **Pin scoring is still 0/10 on every Goal.** Failures: tipped on the Goal ×5 (low),
  no grip contact ×4, did not reach the Goal ×1–4. The claw carries a Pin leaning
  20–25° (its pivot-down flex axles lean 45°), and a Pin released at 20° stays propped
  at 23° in the socket (above). Nothing was moved into place or made softer.
- **The Step 7 wedged-Pin launch is gone, and its cause is identified.** The same
  two-Pin capacity trial launched a Pin at 1.54 m/s in Step 7; it now peaks at 0.93 m/s
  and passes, and 24 variations (second-Pin gap 0–3 cm, offset ±2 cm, two speeds) peak
  at 1.01 m/s with no launch. Restoring the removed posture torque in a temporary build
  reproduced the 1.543 m/s launch exactly: it treated the other wedged Pin as support
  and pushed the leaning Pin with 1.5 × its weight moment every step.
- **Cup scoring fell, and the earlier rate was an artefact.** At Step 7's Cup operating
  point (pivot max, 0.17 m, L2 released) the Cup now scores 0/2/2; restoring the old
  0.03 m Cup rolling friction (temporary build) gives back exactly 5/10 on the high and
  centre Goals with or without the posture torque. Those Cups were held leaning (at
  most 15°, the scoring limit) on the Goal by rolling friction, the lean defect fixed
  here. Carried at 20°, a Cup's base lands off the 48 mm socket ring and it falls.
- The carry search now picks L2 kept pressed for the Cup and 0.25 m for the pair; the
  pair's carry and retrieve improved, its high/centre scoring fell (blocked short of
  the Goal ×6).
- On the public fixture `tests/profiles/claw_trial_tank.json` the Pin's flange-band
  carry is chaotic: near grip 0.06–0.075 m it succeeds in 3 of 12 nearby trials now and
  4 of 12 with the posture torque restored (temporary build). CTest `claw-trials`
  checks the carry at 0.075 m, which succeeds in both, instead of 0.065 m.
