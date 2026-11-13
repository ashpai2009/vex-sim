# Override rules check against the official manual

Step 13 of the [quality plan](QUALITY_13_STEPS.md). First pass 2026-11-09 (field, SC2–SC6);
completed 2026-11-10 (SC1, SC7, SC8, SG1–SG13, the definitions used by scoring, Robot
Skills RSC1–RSC5). Sources:

- **V5RC Override Game Manual, version 2.1, current, published October 8, 2026**:
  Section 2 <https://manuals.vex.com/v5/override/v2.1/game/?view=core>, Section 3 Robot
  Skills <https://manuals.vex.com/v5/override/v2.1/skills/>, definitions
  <https://manuals.vex.com/v5/override/v2.1/definitions/>. Version list:
  <https://manuals.vex.com/v5/override/v2.1/versions/> (2.1 current; 2.0 Sep 3, 1.1 Aug 6,
  1.0 Jul 2, 0.2 Jun 4, 0.1 Apr 27, 2026). Changelog:
  <https://manuals.vex.com/v5/override/v2.1/prefix/#changelog>. **Recheck at 2.2,
  scheduled December 3, 2026.**
- **Appendix A drawings, release 2026-04-27**: Toggle specifications
  <https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/ToggleSpecs.png>,
  scoring-object locations
  <https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/ScoringObjectLocations.png>,
  field view <https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/SideView.png>,
  field element locations (…/FieldElementLocations.png), Figure SC4-1 (…/SC4-1.png) and
  the Toggle render (…/Toggle.png). Pin, Cup and Goal drawings are listed in
  [Override implementation](OVERRIDE_IMPLEMENTATION.md).

**Rechecked 2026-11-11** for the match clock: the version page still lists 2.1 (October 8,
2026) as current with no newer version; its changelog has no entry for match timing, the
Endgame, SC1 or SC7. Section 2 was read again for those rules (excerpts below). The
official Q&A was searched for them: **Q&A 3188** (answered August 6, 2026) says a Robot's
Midfield position at the end of Autonomous earns nothing until the end of the Match,
consistent with SC7.1; no Endgame or SC1 ruling was found. The rest of the Q&A is still
unreviewed.

**How it was read.** The manual pages block scripted downloads, so the text was read
through a fetch tool that returns excerpts and paraphrase in 100 000-character parts
(the Section 3 page would not return verbatim text at all). Rule numbers and values
below come from those excerpts; wording in quotes is as the tool returned it. Before
relying on a rule for a dispute, read it in the manual. **The official Q&A
(events.vex.com) is part of the rules and was not reviewed.**

Three kinds of entry below: **implemented** (the simulator does what the rule says),
**interpretation** (the rule gives no number or geometry and the simulator chose one;
stated so it can be corrected), and **open** (not modelled or not enforced).

## Implemented

| Rule | Manual 2.1 | Simulator | Evidence |
| --- | --- | --- | --- |
| Field: Goals | 9: 2 red, 2 blue, 4 neutral, 1 tall Midfield Goal; rims 82.5 / 146.5 / 222.7 mm | same | `field-audit` |
| Field: Toggles | 4, one at the centre of each perimeter wall, each set to yellow at the start (setup drawings) | same; the seated start and the mirrored colour order were fixed 2026-11-09 | `field`, `override-scoring` |
| Field: Loaders | 4, two beside each Alliance Station | same | `field-audit` |
| Field: Pins | 63: 4 red/blue start; red/yellow 2 Preload + 10 Match Load + 8 start; blue/yellow the same; yellow/yellow 2 Match Load + 17 start | same | `field-audit` |
| Field: Cups | 56: 20 Match Loads (10 per Alliance), 24 start gray side up, 12 clear side up | same | `field-audit` |
| Quadrant colour (definition) | each Quadrant "is described as red or blue based on the Alliance-colored Goal it includes"; each holds two Goals | each diagonal Quadrant holds one Alliance Goal and one neutral Goal; colour read from the Alliance Goal (red: −x and −y walls, blue: +x and +y) | `override-scoring` |
| SC2 Placed | a Pin is Placed when a half is nested in a Goal, or in a Cup nested with another Placed Pin; such a Cup is Placed | `src/override_scoring.cpp`, every physics step; held pieces are never Placed | `override-scoring` |
| SC3 Scored | each visible half of a Placed Pin; a half in a Goal or in the opaque (gray) half of a Cup is hidden; yellow halves must be Owned | same | `override-scoring` |
| SC4 Toggle set | fully seated, a face parallel to its mounts, at rest, not touched by a Robot; otherwise neutral | seated + untouched → colour of the face up and toward the field (Figure SC4-1) | `override-scoring` |
| SC5 Ownership | yellow halves in a Quadrant Goal: that Quadrant's Toggle colour; Midfield Goal: the Alliance with more Robots in the Midfield | same; a tie owns nothing | `override-scoring` |
| SC6 Midfield | each Robot ending partly in the Midfield scores 8 | same (footprint–square overlap) | `override-scoring` |
| Points | Alliance half 5, Owned yellow half 10, Robot in Midfield 8 | same | `override-scoring` |
| SG5 / RSC2.3 Preload | one Pin per Robot (Skills: a red/yellow Pin) | one Preload for the selected Alliance | `preload` |
| RSC2.1 start | Skills starts in the Quadrant beside the red Alliance Station | Skills mode allows only R1 (B1 when `skills.alliance` is blue: a simulator option, not in the manual) | `start-placement` |
| RSC2.4–2.5 Loaders | Skills Match Loads only through red Loaders | the window refuses blue Loaders in Skills | code: `apps/simulator/main.cpp` `load()` |
| RSC4 setup | Goals start empty; Match Loads 3 red/yellow + 4 blue/yellow Pins + 7 Cups | `override_skills_field` (unchanged since v2.0; matches 2.1) | `field-audit-skills` |
| **RSC3 Skills scoring** (new 2026-11-10) | red/blue halves Scored only in a Goal of their own colour's Quadrant or the Midfield Goal; yellow halves only when Owned: the Quadrant's Toggle matches the Quadrant's colour (manual's example: a yellow Pin in a red Quadrant with a blue Toggle earns nothing), Midfield Goal: a Robot ends in the Midfield; 5 / 10 / 8 to one team | `score_override(..., skills_rules=true)`, switched on by the Skills field; HUD shows "Skills N (manual 2.1 RSC3)", headless prints `official skills`. Before this, Skills was scored with head-to-head SC3/SC5 | `override-scoring` (5 synthetic cases + the real Skills field), `score-route` |
| Skills duration | 1:00 for Driving and Autonomous Coding Skills | `skills.duration_s` 60 | — |
| **Match periods** (new 2026-11-11) | "a fifteen (0:15) second Autonomous Period followed by a one minute and forty-five second (1:45) Driver Controlled Period" | `MatchClock` (`include/vexsim/match_clock.hpp`): Autonomous until 0:15 of Match time, Driver Control until 2:00 | `override-scoring` boundaries (14.998 / 15.0 s, 120 s); `match-clock` |
| **Endgame period** (new) | "the last 10 seconds of a Head-to-Head Match" | flagged from 1:50 to 2:00 (SG12's rule in it is still open) | `override-scoring` (109.998 / 110.0 s) |
| **SC1 final scoring** (new) | evaluated after the Match ends: "five seconds after the Match ends" or once everything on the Field comes to rest, whichever first | the score is taken at end + 5 s, or earlier once at rest, then frozen | `override-scoring` (124.998 / 125 s, at rest at 121 s, frozen afterwards), `match-clock` |
| **SC7 Autonomous Bonus arithmetic** (new) | 12 to the Alliance with the most points at the end of Autonomous; tie including 0–0, 6 each (SC7.2); Midfield Robots and Midfield yellow Ownership not counted (SC7.1) | evaluated at 0:15 from `autonomous_red/blue` (the SC2–SC6 score less SC7.1's two items), frozen, added to the final score. **SC7.3/SC7.4 (violations) are not evaluated**: every result says `violations_checked = false` and is labelled not official | `override-scoring` (SC7.1 23 → 5, 12 to the leader, 6–6 on 0–0, frozen), `match-clock` |

## Interpretations (no number in the manual; confirm or correct)

| Item | Manual wording | Simulator choice |
| --- | --- | --- |
| Nested | "one half of a Pin is partially or completely contained within the inner volume of a Cup or Goal" ("Nested" itself is not a defined term) | Goal: a Pin tip within the socket radius + 6 mm of the axis and between 120 mm below and 12 mm above the rim. Cup: inside the rim radius, 5 mm to a half-length + 4 mm from the Cup's centre along its axis |
| Toggle "fully seated" | a face "in contact and parallel with its mounts" | a face normal within 5° of horizontal, pointing away from the field; geometric, with no detents (a real Toggle seats on its mounts under gravity) |
| Midfield boundary | "bounded by the inner edges of the white tape line square" | a square of half-side field/12 (0.297 m, one tile across); tape width and exact size not measured |
| Quadrant boundary | "defined by the outer edges of the white tape lines, the Field Perimeter, and the colored tape that defines the Load Zones" | the field diagonals (`override_quadrant`); tape width ignored. Only used to find a Goal's Quadrant, where the difference cannot matter |
| SC1 "at rest" | "once all Scoring Objects, Field Elements, and Robots on the Field come to rest" (no speed given) | in `match` mode: every degree of freedom under 5 mm/s (or 5 mrad/s). Outside a Match (Free Practice, Skills) scores stay live every step |
| Pause between periods | not part of Match time | not modelled: Match time runs straight from Autonomous into Driver Control |
| Autonomous in `match` mode | the team's autonomous runs | the headless `match` mode runs no autonomous program (controller disabled, robot idle); team code runs through `pros-run`/`vex-run` separately |
| Alliance Goal colour | — | read from the Goal's drawn colour in the field file (saturated red/blue; gray is neutral) |

## Open (not modelled or not enforced)

| Rule | Manual 2.1 | Status |
| --- | --- | --- |
| Match clock in the window | — | the clock exists headless (`vex-sim-headless PROFILE match [SCRIPT]`); the window's Free Practice and Skills modes do not use it, and no window mode shows a Head-to-Head Match yet |
| SC7.3 / SC7.4 | a violating Alliance's bonus goes to the opponent (GG13); both violate: none | not evaluated: no violation is detected |
| SC8 Autonomous Win Point | ≥ 6 Pin Halves Scored for the Alliance, ≥ 2 Goals each with ≥ 2 of them, neither Robot touching the Field Perimeter, no violations; halves/Goals across the Autonomous Line do not count (events that qualify directly for Worlds: 7 halves, 3 Goals) | not evaluated, deliberately: the conditions are verified (2026-11-11), but "no violations" cannot be judged, the Autonomous Line's geometry is not in the field file, and perimeter contact is not tracked per Robot. A partial check would look official and be wrong |
| SG1 start | ≤ 18 × 18 × 18 in, stationary, touching tiles and perimeter on its side of the Autonomous Line, not touching Goals, Loaders, Load Zones, Toggles or other Robots, one Robot per Quadrant | start poses are placed by the simulator; size and contact are not checked (the 640 mm 99R fixture imported without a warning: [rehearsal](BLIND_IMPORT_REHEARSAL.md)) |
| SG2 / SG3 expansion | never wider or longer than 24 in; never taller than 50 in | not checked |
| SG4 | keep Scoring Objects in the Field | not enforced |
| SG6 Possession | at most one Pin and one Cup; no interacting with Toggles, Goals or Scoring Objects while over the limit | not enforced (claw capacity is physical only) |
| SG7 / SG8 Autonomous Line | do not cross it or touch the opponent's tiles, objects or elements in Autonomous; Midfield engagement at own risk | not enforced |
| SG9 Alliance Goals | no interaction with opposing Alliance-coloured Goals | not enforced |
| SG10 neutral Goals | Placed objects may not be removed from neutral Goals (removing 4+ Pins is a major violation) | not enforced |
| SG11 Match Loads | introduced only through Loaders; removed from the bottom opening, only by Robots | Loaders dispense; the rest is not enforced |
| SG12 Endgame | no Placing on the Midfield Goal in the Endgame | the Endgame period is flagged (match clock); the rule is not enforced |
| SG13 Load Zones / Loaders | protected in Driver Control; no adding to or removing from opposing Loaders | not enforced |
| RSC1 | removing objects from the Field is not a violation in Skills, but they cannot return | not modelled |
| RSC4.1 | GPS code strip installed for Autonomous Coding Skills | not modelled (no GPS sensor) |
| RSC5 Skills Stop Time | optional early stop for tie-breaks; no 5 s grace when used | not modelled |
| GG rules | holding (3-count), Disqualification and so on | not modelled |
| Q&A | part of the rules | not reviewed |

## Focused tests

- `override-scoring` (2026-11-11 additions): SC7.1 autonomous score, and the match clock
  at its boundaries: 14.998 s Autonomous / 15.0 s Driver Control with the bonus taken and
  frozen; 109.998 s not Endgame / 110.0 s Endgame; 120 s ended with no score; 124.998 s
  still waiting; 125 s scored (field + bonus); at rest 1 s after the end scores then; a 0–0
  tie gives 6 each; time cannot run back; every result says violations were not checked.
- CTest `match-clock`: one simulated Match on the shipped field; the robot drives into the
  Midfield in Driver Control and the result is 0–0 after Autonomous (6–6 bonus), Endgame
  at 1:50, final score at 2:00 because everything rests, red 18 + 6, blue 0 + 6, labelled
  not official.

- CTest `override-scoring` (`tests/override_scoring_tests.cpp`), 21 checks: quadrants; a
  red half up in a Goal scores 5; yellow halves need a set Toggle; Pins beside or above a
  Goal are not Placed; Pin–Cup–Pin stacks with the gray and the clear side up; Midfield
  Robots and Midfield Goal Ownership (a tie owns nothing); **RSC3**: red half in a red
  Quadrant 5, blue half there nothing, blue Toggle in a red Quadrant owns nothing, red
  Toggle owns (10), Midfield Goal any colour and yellow only with a Robot in the Midfield
  (8 + 10). On the shipped field: Toggles start set to yellow, five Pins Placed, nothing
  scores; a Robot across the Midfield edge scores 8 + 10. On the Skills field: RSC3 on,
  empty Goals, 0 at the start, 8 for the Robot in the Midfield.
- CTest `score-route`: on the Skills field, the scripted route Places one Pin and the
  headless report reads `official skills (manual 2.1 RSC3) score=5`.
- CTest `field` (2026-11-09): with the mounts now all facing the field, the same drive
  direction turns every wall's Toggle the same way (the test had encoded the old
  mirrored signs).
- CTest `impact` (2026-11-09): two measuring-tool corrections exposed by the seated
  Toggle (its front edge now reaches a tall chassis at 335 mm, as on the real field): the
  clearance is recomputed on any step with contact force, and the Toggle-law energy check
  allows one 2 ms step of its explicit 450 N/m spring, ½·k·(v·dt)².

None of this is checked against a real field or a referee. The physical field checks are
in [Physical measurements](TEAM_PHYSICAL_MEASUREMENTS.md).
