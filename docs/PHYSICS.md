# Physics and realism

The simulator uses measured CAD/drawing geometry with provisional dynamics. Native checks establish stability and modeled behavior; they do not establish agreement with the real 1516X robot. [Measurement protocol](MEASUREMENT_PROTOCOL.md) lists the data needed for calibration.

## Integration and coordinates

Units are meters, kilograms, seconds, radians, newtons and N·m. At zero heading, +X is right, +Y forward and +Z up; positive yaw is counterclockwise. External drivetrain ratio is motor-output revolutions per wheel revolution. Reduction divides wheel speed and multiplies torque.

MuJoCo 3.4.0 integrates the chassis, four wheels, moving lift stages, wrist, eight rollers, Pins/Cups and articulated field elements. The profile runs 2 ms physics and 10 ms control with implicit-fast integration. Override contacts use an elliptic solver with 40 iterations and 1e−6 tolerance; generic profiles retain their stricter defaults. Rendering quality changes no timestep, geometry or controller cadence. Default latest-state mode advances physics on the calling thread before preparing the displayed scene, so input from that frame is visible immediately without a worker wake/join. F6/`--overlap-render` uses a persistent worker and prepares a pre-step scene while physics advances, which can reduce scheduling overlap cost at the price of an older displayed state. Rendering reads the owning scene, and live simulation access waits for the worker when overlap is enabled.

Settled Override pieces may sleep at the unchanged 0.005 m/s tolerance. Reserves initialize asleep; insertion and impacts wake them. The robot remains awake. Contact settling, wake and reset are tested. Simulation does not skip time to conceal a backlog.

The 1516X profile enables owner-requested `keep_upright` practice mode: solver-native X/Y/Z slides plus a yaw hinge preserve translation, wheel slip, turning and a small vertical contact allowance while excluding roll/pitch. This explicitly prevents flips; it is not a measured stability claim. Set the option false to restore a free chassis for balance experiments. Piece bodies remain fully free.

## Motors and omniwheel traction

The shaft law is `tau = stall_torque * (voltage/nominal_voltage − motor_speed/free_speed)`, capped by configured torque. Gearing and efficiency convert shaft torque to wheel or mechanism load. Coast disconnects electrical damping; brake retains back-EMF damping. Fixed supply, provisional torque/efficiency and omitted current regulation, heating, backlash and exact V5 firmware limit transfer accuracy.

Wheel support uses a spherical contact envelope; omni roller details are visual. Native normal forces determine available directional traction. Smooth driven/passive slip forces are limited to a friction ellipse and applied at the real contact point, with wheel reaction torque. Rolling resistance acts at the wheel hub (since Step 4; at the contact point it spun the wheel and the slip friction cancelled most of it). The contact model, its shared guesses and the bench tests that calibrate it are in [contact calibration](CONTACT_CALIBRATION.md). Airborne wheels do not propel the chassis. Normal load comes from the preceding completed tick, gated by current floor contact, giving a known one-timestep lag. Explicit tire slip correction is limited by the effective wheel/chassis mass and timestep to prevent a large wall-jam impulse from reversing slip and adding energy. Reflected drivetrain inertia remains configurable.

## Connected lift and wrist

1516X has fixed, intermediate and final rail pairs. The final carriage rises 640 mm and the intermediate rises half that distance provisionally; equality constraints transfer intermediate mass and load. CAD engagement remains at least 27 mm /37 mm. Thin paired rail proxies replace the filled central carriage and overly deep fixed tower slabs. Forty CAD-derived member envelopes replace the two solid side slabs. Horizontal axes follow source transforms, preserving the open chassis throat. Channel cross-sections and holes remain simplified.

The lowered practice rest pose places the moving lift and its attached wrist 37 mm below the imported CAD rest, leaving the lowest claw roller collision surface about 11 mm above the tiles. This remains unmeasured against the real bot. Goal approaches must raise the carriage 37 mm more than before to preserve the same lip clearance.

The 8 kg total robot mass includes wheels, rollers and the 2 kg moving assembly; the 0.25 kg intermediate pair and 0.8 kg claw are not counted twice. Moving-stage COM and inertia use CAD group bounds as estimates, not actual component mass properties. Lift holding includes gravity feedforward, intermediate deployment and station keeping. The wrist uses capped motor response and gravity holding with latched −90°, 0° and +10° presets. Payload contact/reaction contributes load; no mechanism pose is teleported by driver input.

The four small wrist wheels belong to two shafts: wheels on one shaft rotate together, upper/lower shafts oppose. Floor and large rear Toggle wheels share a motor through joint coupling, transmitting load. Rear chain ratio/polarity remain provisional +1:1.

## Intake, claw and release

Floor intake can spin in any pose. Transfer assistance applies to lying, end-first Pins only with lift ≤8 mm and wrist within 6° of perpendicular. Its narrow corridor excludes broad-side and upright Pins and Cups. Once the rear rollers engage an eligible Pin, bounded claw retention may act across the configured feed corridor instead of waiting until the Pin is already inside the wrist's short direct-capture radius. Loaded transport approaches a bounded surface speed with capped force, equal chassis reaction and source shaft load. This approximates belt/flexwheel contact. Incoming pressure supports a floor-fed Pin at an estimated guide height derived from the floor shaft plane minus half the Pin flange radius. Total feed force remains capped, with equal chassis reaction and rigid chassis contacts active. This prevents normal pickups from stalling inside the chassis passage; the guide path is not measured real contact geometry.

Claw capture has one Pin slot and one Cup slot. A second object must satisfy radial, axial and orientation checks for nesting. Each remains a free body; contact between the pair and with the field stays active. A mass-scaled spring/damper supplies retention, capped by a shared 60 N estimated pressure budget. Angular resistance uses the actual roller span and a capped torque budget. Equal and opposite reaction loads the robot. Strong external displacement can strip a piece free.

The blue plate has a CAD-measured 63.5 mm round opening and 1.6002 mm thickness, represented by sixteen convex sectors. Its rigid contacts remain active while carrying. Scoped per-data filtering substitutes compliance only for the flexwheels; it never changes shared collision masks. Floor-fed Pin guiding first clears the flange on the intake face, then seats its narrow end. A Cup is held by its flared end on the roller side so its 80.2 mm rim is not pulled through the smaller opening. Nested members share one seating frame; their coaxial spacing and orientation are checked through lift and wrist motion. Excess separation from the physical retention target releases the pair rather than holding a blocked object remotely. These guiding/seating paths, grip force and rubber deformation still need bench validation.

B clears both held slots together. For at most 450 ms, departing flexwheel contacts remain compliant while actual shaft speed drives capped exit traction, with shaft load and equal wrist reaction. Rigid rim and field contacts remain active throughout; complete flexwheel contact returns once the payload clears or the exit times out. Acceptance checks require spatial separation as well as an empty held flag. The native full-field Pin cycle and staged actual-profile Cup/pair checks exercise carrying, wrist presentation and physical release. The staged scoring suite now uses only motor commands after construction to approach and place Pins, Cups and nested pairs on all three Goal heights; it verifies centered upright settling and supporting Goal contact forces. Real loaded eject direction/speed remains unmeasured.

### Which side of the plate the payload sits on decides whether it can be dropped

**Confirmed against the robot by the owner:** the plate opening is a closed hole, not
a slot. A Pin loaded from underneath has to come back out underneath, and one placed
on top has to come back off the top, because the whole Pin does not fit through the
hole. Everything below follows from that rather than assuming it.

The plate's 63.5 mm opening is narrower than both an Override Pin's 80.3 mm mid
flange and a Cup's 80.2 mm rim, so neither can be drawn through it. A payload
resting on the upper face of the plate is therefore supported by the plate once the
grip lets go, and reversing the rollers pushes it further onto the plate rather than
through it. Measured: a Pin released from that seat directly over an empty socket
stays on the claw at six contacts totalling 49 N and never descends. `FieldState`
reports this as `goal_release_blocked`, now for Pins as well as Cups, and it clears
`goal_aligned`, so lining up over a socket cannot read as ready to score when the
release cannot happen. Which face a floor-collected Pin ends up on follows from which
end of the robot collected it; that is why the same scoring approach used to drop a
Pin sometimes and leave it balanced on the claw other times.

The consequence for scoring is a rule, not a tuning parameter: a Pin can only be
dropped downward into a Goal if it entered the plate from underneath, so that the
flange is below the plate and the narrow upper end passes up through the hole. The
floor intake feeds a Pin up into the claw from below while the wrist is perpendicular,
which is the seat that can be dropped; the scoring regression exercises exactly that
path. A Pin that ends up resting on top of the plate can only leave upward, and
`goal_release_blocked` now says so instead of letting a release fail silently.

A related defect is fixed with it: the seating target for a Pin was unconditionally
set on the far face of the plate, a face the flange cannot reach, so `seating` never
cleared and a carried Pin spent its whole carry in an approach state. The target now
follows the face the piece is actually on, as it already did for Cups.

### Measured socket capture window

Spawning an upright Pin above a Goal socket and letting it fall from rest:

| release height above the rim | empty socket | socket already holding a Pin |
|---|---|---|
| 10–40 mm | seats out to 35–40 mm offset | seats out to 15 mm offset |
| 60–80 mm | seats out to 25–35 mm | none of 11 offsets seated |
| 100 mm+ | seats out to 10–20 mm | not measured |

`goal_aligned` uses the lateral half of this: 35 mm for an empty socket, 15 mm for an
occupied one, which `FieldState` now reports as `nearest_goal_occupied`. Release
height is deliberately **not** bounded. Those numbers are for a Pin dropped from
rest; an actual release off the claw is driven down by the gripper rollers and guided
by the plate opening, and the scoring regression places payloads from well over
100 mm up and still seats them, including onto an occupied socket. Bounding the height
on the free-fall numbers made that regression fail, which is the evidence that the two
cases are not the same.

`FieldState` also reports the nearest **empty** socket separately (`open_goal*`),
because in the shipped practice layout every tall Goal starts with a Pin in it, and
the carriage bottoms out about 70 mm above a tall Goal's rim — too high for the 30 mm
release an occupied socket needs from a standing drop.

### Loaders dispense a nested Cup+Pin as one object

**Confirmed by the owner:** a Loader can drop a bare Pin, a bare Cup, or a Pin already
seated in a Cup as one object. The third is `Simulation::introduce_match_pair`, with
its own reserve stock: `match_load_cup_pin_pairs` reserves one match-load Cup and one
match-load Pin of the same alliance per pair, and the weld holding them together is
authored in the MJCF at the field's own 83.5 mm nesting spacing with `active='false'`,
so nothing is written to the model at runtime.

The relative pose has to be stated in the MJCF rather than inferred. Reserve bodies
park several metres off the field, so a weld whose pose was baked from those positions
asks the solver to close a several-metre violation in the step it is activated, and
both bodies are thrown off the field — measured, before the pose was authored.

Measured: dispensed from a raised red Loader, the pair falls the 594 mm of the chute
and lands on the tiles with the Pin still 0.0008 mm off the Cup's axis at an 83.45 mm
seat, both upright, with no solver divergence. One nested load consumes one Pin and
one Cup of stock, and the chute refuses a second load while the first is still in it,
the same rule a single piece obeys.

## Pins, Cups and field contact

Pins use the official symmetric tapered profile, 165 mm long with an 80.3 mm flange and 35.6 mm tips. At the provisional 60 g mass, uniform-density integration gives transverse inertia 0.00010068 and axial 0.00002169 kg·m². Hollow-wall mass distribution and elasticity are unmeasured. Faceted tip colliders settle more reliably than the trial analytic cylinders.

Cups use tapered hollow wall boxes and an estimated central web. Inertia integrates a provisional 1.5 mm shell and 2 mm web at 45 g; actual thickness, material and mass need measurement. Ends remain open and nesting depth comes from contact. Goal sockets also remain open. An independent four-Pin/four-Cup middle-Goal stack settles through contact only; its seating depths are modeled.

Piece contacts use `condim=6`. Rolling/torsional friction parameters have units of length in MuJoCo and act as static torque limits. The practice field uses Pin flange rolling resistance 0.03 m, Pin tip 0.001 m and Cup 0.005 m; validation refuses more than 0.005 m where a standing piece pivots (Cup rims, Pin tips), because a larger value lets it rest leaning (0.03 m held Cups anywhere from 5° to 43°; docs/PIECE_TRIALS.md). Contact alone gives the drawn balance angles: Pin 11.8° toward a flat of its twelve-sided tip (12.2° toward a corner), Cup 26.0°. A lying Cup rolled at 1 m/s travels about 0.31 m. These thresholds and drag coefficients are not measured real-material values.

No torque stands a piece up or pushes it over. Until Step 8 a resting-posture correction did both (12.2° Pin, 18° Cup thresholds); it hid a sleep artefact and an over-large Cup rolling friction and was removed. A piece touching only the floor and leaning 1–70° has its sleep countdown restarted instead, so MuJoCo cannot freeze it at a lean near its balance angle; this applies no force (docs/PIECE_TRIALS.md).

Every field Pin and Cup has its own free body. Coaxial Cup+Pin start placements (and dispensed Loader pairs) are joined by a weld at their spawn pose that breaks when either member tips past 15° or when, ungripped, the weld would have to pull the Pin into the Cup (docs/PIECE_TRIALS.md). Nothing on the starting field overlaps at load by more than the 1.97 mm that the Cup rows read, and those are laid out rim to rim exactly one 80.2 mm rim diameter apart, so they are born touching by design; five Pins that used to start 5.4 mm inside their Goal sockets now sit on the seat, 6.4 mm above the pedestal top. Over 3 s the largest height change across all 73 on-field pieces is 1.45 mm and the fastest residual speed is 0.000 m/s. The four Cup-plus-four-Pin starting clusters also begin without collision-shape interpenetration: radial Pins start with their tips at the Cup wall instead of extending through its center. In a cluster-impact regression, only the struck Pin, contacted Cup and opposite Pin move; the two uncontacted Pins stay stationary. Rigid contact transfers impacts; contact alone settles pieces, and the nested-pair break rules govern when a welded pair separates. One Pin and one Cup captured in the claw use bounded two-slot retention through deliberate wrist rotation, then return to independent contact dynamics on release. Goals are anchored independently. Loaders slide with finite-stock gravity insertion and reject another load while the chute or bottom opening is occupied. Toggles rotate in both directions from actual chained-wheel contact, and symmetrically: the same 400-step contact gives -0.926 rad at intake and +0.926 rad at outtake. Each rotary axis stands 45 mm in from the perimeter collision face, clear of the 42.7 mm blade sweep, and the bar's bearing blocks carry a collision bit the blades do not answer, so the bar turns through its own mounts. Both were defects: an axis on the wall face buried half the bar and spun every Toggle to 30 degrees at load, and blade-on-bracket contact hammered the mounts once per revolution. Config validation now rejects a rotary Toggle whose sweep reaches the wall. Only the Toggle-wheel pair uses compliant radial pressure (capped at 12 N per wheel) and a slipping shaft transmission with a 4 rad/s target limit and motor reaction. Rigid triangle/cylinder contact previously pumped energy into wall jams. The four externally driven bars stay awake, with provisional 0.004 N·m·s/rad hinge damping. It had been raised tenfold to mask wall-launch symptoms, which left the bar over-damped: 0.16 N·m of drag at the 4 rad/s target against the 0.12 N·m the two rollers deliver. Chassis stability comes from keep_upright instead. These flexwheel parameters are practice approximations. Rotary detents/seated states remain uncalibrated. Placement counts are practice diagnostics; official scoring and match phases are future work.

## Accuracy gates

Measure mass/COM, shaft ratios, lift deployment, wrist alignment, slip, piece inertia, nesting depths, impact bounce, rubber pressure and loaded feed/ejection first. Fit against one set of measured runs and validate on independent drive/mechanism/stack runs. Check smaller timesteps for the actual populated robot and payload, not just the example drivetrain. Tire compliance, plastic flexibility, chain/cable slack, detailed V5 firmware, real sensor delay/noise and GPU-side/input latency remain limitations.

Sources: [MuJoCo computation](https://mujoco.readthedocs.io/en/stable/computation/), [MuJoCo simulation API](https://mujoco.readthedocs.io/en/stable/programming/simulation.html), [VEX Override drawings](OVERRIDE_IMPLEMENTATION.md), [V5 motor performance](https://kb.vex.com/hc/en-us/articles/360044325872-Understanding-V5-Smart-Motor-11W-Performance).

The 1516X practice profile adds a provisional 70 mm forward wrist mount extension on visible supports. The source CAD is unchanged. CAD member contacts alone improve the blocked release center from 87 mm short to 36 mm short; the extension supplies additional approach margin for manual placement. Set `mechanisms.claw.reach_extension_m` to zero to retain source-CAD mount reach. Loaded scoring reach and added support mass must be measured before predicting the real robot.

A horizontal Pin, Cup or pair can hit the fixed upper tower brace if lifted horizontally through it. The staged full-travel fixtures raise roughly 100 mm, presents the wrist parallel, then extends the lift. It verifies the full travel instead of ignoring the brace contacts.

## Deformation that is deliberately not modelled

Every body in this simulation is rigid. Where real hardware deforms, the effect is
either approximated by a contact model or left out, and this is the complete list
so that no reader mistakes a simplification for a measurement.

- **Front intake flexwheels (`entry_left`/`entry_right`).** Rigid cylinders plus a
  bounded sweep force that draws Cups toward the intake, capped at half the feed
  force budget with its application point held within 25 mm of the piece's centre
  of mass. The force exists because a rigid cylinder either misses a piece or
  interferes with it: with contact alone, driving the intake into a centred piece
  moved it exactly as far as with the intake switched off. These wheels are not in
  the source CAD.
- **Toggle flexwheels.** The only rigid-body compliance in the model. The rigid
  cylinder-on-triangle contact is replaced by a radial pressure of 450 N/m capped
  at 12 N per wheel, plus a slipping shaft transmission with a 4 rad/s target and
  motor reaction. It exists because the rigid contact pumped energy into wall
  jams. The stiffness, the cap and the slip target are all practice estimates.
- **Gripper flexwheels.** Modelled as rigid cylinders plus a bounded grip spring
  capped at 60 N. The rubber does not deform, so retention comes from the spring
  rather than from a contact patch. A carried piece also drops one collision bit so
  it stops fighting the jaws that hold it, which is a modelling device, not physics.
- **Foam tiles.** Not compliant. A real tile deforms under a piece and produces a
  contact patch; here that is represented as rolling friction on the pieces
  (0.03 m broad side, 0.001 m on a Pin tip). This is why a fallen Pin rests flat on
  its mid flange instead of tipping onto one end, which matches what a real Pin
  does on foam, but by a different mechanism.
- **Pin and Cup shells.** Rigid, and faceted. A Pin is three stacked 12-gon
  frustums per half, so every radius is cos(pi/12) = 96.6 percent of nominal at the
  facet centres; a Cup is eight thin tapered boxes per half plus a central web
  disc, not a smooth shell. Neither flexes or dents on impact.
- **Restitution.** Not fitted. Contact bounce comes from MuJoCo's default solver
  parameters, softened only for the Toggle wheel pair.
- **Chain and cable.** Rigid. Chain runs are modelled as joint coupling with a
  ratio, so a chain cannot stretch, skip or go slack.
- **Structure flex.** The chassis, lift and tower are rigid bodies with CAD-derived
  collision proxies. Real aluminium C-channel bends under load; nothing here does.

All seven are listed against `provisional` parameters in the robot profile and
printed at the start of every headless run, so a run never presents them silently.


## Off-centre floor Pin guidance — September 26

A real-robot check from the owner confirms that an end-first Pin about 35 mm off centre
and angled 25° toward the opposite side usually enters the 1516X floor intake. The
previous simulation captured both mirrored approaches, then wedged the Pin against
the diagonal chassis members during lift. The existing virtual flexwheel feed now
shares its capped force among forward transport, lateral centring and vertical guide
pressure. An opposed-roller yaw couple straightens a glancing Pin; equal and
opposite force and torque act on the chassis. A Pin already marked held can keep
receiving floor-roller guidance while it crosses the intake corridor. Outtake does
not apply the inward centring or yaw couple. The model still uses rigid collision
for the Pin and chassis, and the total feed force remains capped.

The 35 mm/25° owner observation constrains behaviour, not the centring stiffness,
damping or roller contact shape. Those remain provisional approximations of rubber
compliance. The 18-case actual-profile floor sweep now passes all nine Pin and
nine Cup starts. Two previously failing mirrored Pin starts also pass after the
entire approach is rotated 90°, checking that guidance follows the chassis frame.
These tests verify capture and lift retention without solver warnings; they do not
measure pickup probability, real transfer time or exact contact forces.
