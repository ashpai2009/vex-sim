# Contact calibration (Step 4)

Step 4 of the [quality plan](QUALITY_13_STEPS.md): wheel–tile grip, omni slip,
turning scrub and wall pressure. This page traces the contact model, lists the
shared guesses and the duplicated or conflicting effects found, and gives the
bench tests and commands a team runs. **No real measurement has been fitted.**
Every friction value in every shipped profile is the same shared guess; the
checks below were run on synthetic data with known coefficients and test the
software only. Impacts and launching beyond ordinary wall pressure are Step 5;
Pin and Cup contact is Step 8; collision-shape fidelity is Step 9.

## 1. The contact model, wheel by wheel and at the wall

| Effect | How it is modelled (`src/simulation.cpp` `apply_contacts`, `src/model.cpp`) | Parameters |
| --- | --- | --- |
| Wheel on tile, normal | Each wheel has an invisible **support sphere** of the wheel radius. Its floor contact is an explicit MuJoCo pair with `condim=1`: MuJoCo supplies only the normal force, no friction | `contact_time_s` (10 ms) |
| Wheel load | The normal force of the previous step (`capture_loads`), so every friction force lags its load by one 2 ms step | — |
| Load transfer | Emergent: chassis mass, COM and the four or six normal forces in MuJoCo; acceleration, braking and a raised lift move load between wheels | Step 2 mass and COM; nothing in Step 4 |
| Forward grip | Custom force along the wheel's rolling direction: `drive_friction × load × tanh(slip / slip_speed_m_s)`, slip = wheel surface speed − ground speed. No separate static friction: grip builds smoothly with slip | `drive_friction` (0.9), `slip_speed_m_s` (0.12 m/s) |
| Sideways (omni rollers) | Custom force across the wheel: `roller_friction × load × tanh(v_across / roller_slip_speed_m_s)`; traction treads use `drive_friction` instead | `roller_friction` (0.035), `roller_slip_speed_m_s` (0.06 m/s) |
| Combined | Both scaled down together when they exceed a friction ellipse | — |
| Numerical limiter | Each force is clamped to what would reverse the slip in one step (0.5 × effective mass × slip / dt), so a wall jam cannot pump energy through the explicit friction | Fixed; acts like a hidden stiffness near zero slip |
| Rolling resistance | `rolling_resistance × load × tanh(v_hub / 0.05 m/s)`, opposing the **hub** velocity, applied **at the hub** | `rolling_resistance` (0.012), `resistance_speed_m_s` (0.05, fixed) |
| Turning scrub | No separate term: in a point turn, wheels ahead of and behind the turning centre slide sideways, and the roller friction above resists it | Emerges from `roller_friction` and wheel positions |
| Bearing drag, drivetrain losses | Wheel joint drag 0.001 N m s/rad; Step 3 `friction_torque_nm` / `viscous_drag_nm_per_rad_s` at the motors | Step 3 |
| Robot on wall | Ordinary MuJoCo contacts between the perimeter boxes and any robot collision geom (chassis boxes, mechanisms, and since Step 5 each wheel's **tread** cylinder at the wheel's own radius and width; the support spheres touch only the tile), `condim=3`, soft (10 ms) | `collision_friction` (0.4, shared), or `contact_response.wall_friction` |

Default values are identical in every shipped profile (`robots/example`,
`robots/1516X`, the 1516X tank under standard physics, and the test fixtures):
0.9 / 0.12 m/s / 0.035 / 0.06 m/s / 0.012 / 0.05 m/s / 0.4. They are shared
guesses, not measurements.

### Duplicated, conflicting or hidden effects found

1. **Rolling resistance mostly did nothing (fixed).** It was applied at the
   contact patch, which also torques the wheel forward; the slip friction then
   handed the force back. A free wheel kept about a fifth of it (free forward pull
   on the tank fixture 0.12 N against an intended 0.54 N), and a driven wheel at
   steady speed none. It now acts at the hub, as its comment always said. This is
   the one deliberate change to existing behaviour; see section 5.
2. **Sideways sliding pays twice.** An omni wheel sliding sideways feels both
   roller friction and rolling resistance (hub speed includes the sideways part).
   Only their sum is visible in a sideways test; a forward free test isolates
   rolling resistance, so the two are separable with both. Turning scrub alone
   cannot separate them (the fitter reports a −1.00 correlation and leaves both
   provisional).
3. **Coast deceleration has four sources:** rolling resistance (Step 4), wheel
   bearing drag (fixed), and Step 3 drivetrain friction and viscous drag. Floor
   coast-downs cannot separate drivetrain from tile; Step 3's stand free-spin runs
   do. Fit Step 3 first and hold it fixed here (the fitter warns otherwise).
4. **`drive_friction` is two things** for traction treads: forward grip and
   sideways grip.
5. **`collision_friction` is shared** by the perimeter, field structures, game
   pieces and chassis-on-floor scraping. `wall_friction` overrides the perimeter
   only, at runtime (MuJoCo geom priority), without touching the others.
6. **No static friction.** Grip rises with slip speed (`tanh`), so a slow pull
   reads low: a locked-wheel pull at 5 cm/s gives 0.36 W, at 20 cm/s 0.85 W, on the
   same coefficient. Pulling at two speeds separates `drive_friction` from
   `slip_speed_m_s`; a real breakaway peak above the sliding force is not modelled.
7. **Wheel spheres were wider than wheels (fixed in Step 5).** A support sphere is a
   full wheel diameter across (70 mm for a 2.75 in wheel whose tread is 25 mm), and
   until Step 5 it also met walls, Goals and game pieces. On the example X-drive the
   spheres reached the wall first and made a full-power wall push **judder** at about
   20 Hz. In Step 5 the impact harness showed every front-wall impulse of that robot
   going through sphere surface outside the real tread, so the sphere now touches only
   the tile and each wheel meets everything else with a tread cylinder of its own
   radius and width ([Impact validation](IMPACT_VALIDATION.md), section 2). The
   example X-drive's wheels still reach the wall first, now with their real treads,
   and its full-power push still judders (0.12 m/s peaks, unchanged); with
   `wall_friction` 0 it stays still. A real tread on a wall also rubs upward, so this
   is not called an artefact without video. Exact proxy shape remains a Step 9 item.
8. **One-step load lag and soft contacts.** Loads are one step old; wall contacts
   are soft (millimetres of penetration under full push). Both are numerical.

## 2. Parameters: the `contact_response` block

Optional under either physics mode; each value present replaces the profile (or
standard) value; absent values are untouched; `source` is required. All act at
runtime, so the compiled model and its cache never change, and the 500 Hz step is
fixed. Motor response (Step 3), mass, COM and yaw inertia are never adjusted here.

| Parameter | Unit | Shared guess | Bounds | Identified by |
| --- | --- | --- | --- | --- |
| `drive_friction` | — | 0.9 | 0.2–1.6 | Locked-wheel forward pulls at two speeds; wall push (when the wheels slip) |
| `slip_speed_m_s` | m/s | 0.12 | 0.01–0.5 | Locked-wheel forward pulls at two or more speeds |
| `roller_friction` | — | 0.035 | 0.002–0.3 | Free sideways pulls minus the free forward pull; sideways glide; point-turn scrub once rolling resistance is known |
| `roller_slip_speed_m_s` | m/s | 0.06 | 0.005–0.5 | Free sideways pulls at two or more speeds |
| `rolling_resistance` | — | 0.012 | 0–0.08 | Free forward glide distance; free forward pulls (after Step 3 losses) |
| `wall_friction` | — | 0.4 (`collision_friction`) | 0–1.2 | Wall slide: robot driven into the wall and pulled along it |

`resistance_speed_m_s` (0.05 m/s) is a smoothing constant and stays fixed.

## 3. Bench tests

Each is reproduced in the simulator by
`vex-sim-headless PROFILE contact-test TEST [speed=,height=,v0=,effort=]`,
which prints one JSON line (force or distance, wall force, wheel slip, peak rise
and tilt, kinetic energy, and which robot geoms touched the wall). Pulls are
velocity-controlled, as a steady hand pull is. Procedures are in
[Physical measurements](TEAM_PHYSICAL_MEASUREMENTS.md).

| Test | Manifest value | Robot state |
| --- | --- | --- |
| `pull_locked_forward` | `force_n` at `speed_m_s` | wheels locked; pulled forward |
| `pull_free_forward` | `force_n` at `speed_m_s` | motors unplugged (coast); pulled forward |
| `pull_locked_lateral`, `pull_free_lateral` | `force_n` at `speed_m_s` | pulled sideways |
| `forward_glide`, `lateral_glide` | `distance_m` from release speed `v0_m_s` | pushed to speed, released, coasts |
| `wall_push` | `force_n` (wall force) at `effort` | full-power drive into the wall |
| `wall_slide` | `force_n` at `speed_m_s` | driven into the wall and pulled along it |
| `wall_bump` | (regression only) | coasting into the wall at 0.4 m/s |

Optional `height_m` is the pull height above the floor (default: chassis origin);
`uncertainty_n` / `uncertainty_m` weight each test (defaults 0.5 N or 3 %, 2 cm or 5 %).
A `vexsim-contact-tests/1` manifest:

```json
{"format": "vexsim-contact-tests/1", "source": "real", "robot": "1516X six-wheel tank",
 "mass_kg": 6.12,
 "conditions": {"date": "...", "tiles": "...", "scale": "digital luggage scale, 0.05 N"},
 "tests": [
  {"id": "locked_fwd_slow_r1", "test": "pull_locked_forward", "repetition": 1, "speed_m_s": 0.05,
   "height_m": 0.06, "force_n": 31.2, "uncertainty_n": 0.4},
  {"id": "fwd_glide_r1", "test": "forward_glide", "repetition": 1, "v0_m_s": 0.52, "distance_m": 0.84}
 ]}
```

`mass_kg` is the measured mass, and must match the profile within 2 %.

## 4. The workflow

```sh
python3 tools/contact-eval.py split measurements/contact/tests.json        # repetition 3 of each held out
python3 tools/contact-eval.py fit measurements/contact/tests.json PROFILE build/step4-fit \
    --runs measurements/real/runs.json                                       # optional tracked Step 1 runs
python3 tools/contact-eval.py validate measurements/contact/tests.json PROFILE \
    build/step4-fit/contact-response-patch.json build/step4-validate --runs measurements/real/runs.json
python3 tools/contact-eval.py measure PROFILE                                # what the model predicts now
```

**What `fit` uses.** Fit tests (by the fixed rule) and, with `--runs`, fit runs
with **tracked pose** (straight drift, point turns, coast, brake; arcs are always
held out). Runs are replayed at their measured motor voltage with the profile's
Step 3 `drive_response` held fixed, and compared on along-track, cross-track and
heading error. Residuals are errors over their stated uncertainty.

**Refusals.** An unassigned test, a repetition-3 test marked fit, a fit test that
repeats a held-out test exactly, no fit data, a profile mass more than 2 % from the
measured mass (friction must not absorb a mass error), an output path that is the
profile, and for runs every Step 3 leakage rule. `validate` refuses a patch whose
fit tests or runs include a held-out one or its content, or whose profile changed.

**Identifiability.** A parameter no fit test moves is reported not identifiable.
If two parameters correlate above 0.95, **both** stay provisional at their current
value (fitting one would make it absorb the other's error), and the rest are
refitted. A parameter whose 1σ exceeds 15 % of its range stays provisional; the
worst one is dropped first. A wall push the simulator says is motor-limited (wheels
not slipping) measures Step 3 torque, so it is reported and not used for grip.
Without a Step 3 `drive_response` the report warns that wall tests and driven runs
may absorb a motor error.

**Outputs.** `contact-response-patch.json` (`vexsim-contact-response-patch/1`,
with the profile hash, fit test hashes, fit trace hashes and the excluded held-out
ids), `contact-fit-report.md` and `.json`. The profile is never written.

**Validation.** Held-out bench tests pass within proposed tolerances (force 1 N or
10 %, distance 3 cm or 15 %; override with `--tolerances`). Held-out runs are judged
with the Step 1 metrics, and only tracked ones can pass. Without held-out runs, the
report says drift, turning scrub and arcs are not validated.

## 5. Change to existing behaviour (rolling resistance at the hub)

Simulator reports before and after, all from the 15 standard maneuvers
(`driver-eval.py sim` + `report`):

| Profile | Metric | Before | After |
| --- | --- | --- | --- |
| 1516X tank | top speed, 100 % | 1.418 m/s | 1.405 m/s (−0.9 %) |
| 1516X tank | steady speed, 25 % | 0.353 m/s | 0.340 m/s (−3.8 %) |
| 1516X tank | brake stop from 100 % / 25 % | 0.590 / 0.146 m | 0.570 / 0.129 m (−3.4 / −11.6 %) |
| 1516X tank | coast stop from 100 % | 1.666 m | 1.617 m (−2.9 %) |
| 1516X tank | point-turn rate, 100 % | 581 °/s | 576 °/s (−0.8 %) |
| Synthetic ratchet tank | top speed / 25 % speed | 2.000 / 0.499 m/s | 1.970 / 0.469 m/s |
| Synthetic ratchet tank | brake stop from 100 % | 0.620 m | 0.656 m (+5.9 %: the old placement also changed wheel spin while braking) |
| Free forward pull, tank / example | force | 0.25 / 1.43 N | 0.74 / 1.78 N |

All 52 tests pass with it. The Step 3 driver-evaluation baseline in
[DRIVER_EVALUATION.md](DRIVER_EVALUATION.md) predates the change.

## 6. Software checks (CTest `contact`, `contact-fit`)

- Locked forward pull follows `drive_friction × W × tanh(v / slip_speed)` within
  5 %; a sideways pull is roller friction plus hub rolling resistance within 12 %;
  forward grip exceeds omni sideways grip more than tenfold; traction treads grip
  sideways; a slow pull reads lower than a fast one.
- Doubling rolling resistance adds its full force to a free pull; more of it
  shortens the free glide and the driven coast-down; brake stops before coast.
- Doubling roller friction shortens the sideways glide; point turns slow as roller
  scrub rises and never exceed the free-speed kinematic rate.
- Full-power wall push on the bumper fixtures (contact tank, 1516X X-drive): no lift
  or tip, no kinetic energy gained while pressed, wall force at least 0.3 W but no
  more than the wheels can grip; less grip pushes less hard; wall friction acts on
  the wall normal force.
- A coasting robot meeting the wall at about 0.4 m/s rebounds at under 0.3 of its
  impact speed and never leaves with more kinetic energy (four profiles).
- The example X-drive's wheel-on-wall judder (its treads meet the wall first) stays
  bounded and vanishes with `wall_friction` 0.
- A `contact_response` equal to the profile values changes nothing; bounds match
  `src/config.cpp`; the simulator refuses unknown keys, text values, a missing
  source and out-of-range or wrong-unit values.
- From defaults, the fit recovers six deliberately changed coefficients (0.7, 0.08,
  0.06, 0.04, 0.02, 0.25) on noisy synthetic bench tests to within 0.04, 0.015,
  0.008, 0.015, 0.003 and 0.05; the patch passes at least 8 of 10 held-out tests
  where the uncalibrated profile passes 3. With two fit repetitions the reported
  1σ is optimistic (some misses are 2–2.5σ).
- Turns alone report roller friction and rolling resistance as inseparable and fit
  neither; with rolling resistance known, turning scrub recovers roller friction.
- A motor-limited wall push is excluded; every leakage and mass refusal fires.

## 7. What stays uncertain

- Every coefficient, until the bench tests and tracked runs exist.
- Static (breakaway) friction, which the model lacks.
- Whether the real robot's wheels or bumper meet the wall, and whether a tread on the
  wall judders (video needed; the Step 5 impact trials record it).
- Load transfer under hard braking and with the lift raised: it depends on the
  measured COM (Step 2) and is only indirectly checked by the wall push.
- Turning scrub on the tank is weak in the model (824 to 805 °/s for roller
  friction 0.005 to 0.035 on the fixture), so point turns are a poor roller-friction
  probe unless the real scrub is much larger; sideways pulls and glides are better.
- Tile condition and wheel wear change every value; record them.
