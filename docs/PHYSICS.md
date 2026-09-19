# Physics and realism

The simulator uses measured CAD/drawing geometry with provisional dynamics. Native checks establish stability and modeled behavior; they do not establish agreement with the real 1516X robot. [Measurement protocol](MEASUREMENT_PROTOCOL.md) lists the data needed for calibration.

## Integration and coordinates

Units are meters, kilograms, seconds, radians, newtons and N·m. At zero heading, +X is right, +Y forward and +Z up; positive yaw is counterclockwise. External drivetrain ratio is motor-output revolutions per wheel revolution. Reduction divides wheel speed and multiplies torque.

MuJoCo 3.4.0 integrates the free chassis, four wheels, moving lift stages, wrist, eight rollers, Pins/Cups and articulated field elements. The profile runs 2 ms physics and 10 ms control with implicit-fast integration. Override contacts use an elliptic solver with 40 iterations and 1e−6 tolerance; generic profiles retain their stricter defaults. Rendering quality changes no timestep, geometry or controller cadence. A persistent worker advances physics without creating a thread or copying the solver workspace each frame. In the default latest-state response mode, the main thread joins the worker before preparing the displayed scene, so input from that frame is visible immediately. F6/`--overlap-render` prepares a pre-step scene while physics advances, which can reduce scheduling overlap cost at the price of an older displayed state. Rendering reads the owning scene, and live simulation access waits for the worker.

Settled Override pieces may sleep at the unchanged 0.005 m/s tolerance. Reserves initialize asleep; insertion and impacts wake them. The robot remains awake. Contact settling, wake and reset are tested. Simulation does not skip time to conceal a backlog.

## Motors and omniwheel traction

The shaft law is `tau = stall_torque * (voltage/nominal_voltage − motor_speed/free_speed)`, capped by configured torque. Gearing and efficiency convert shaft torque to wheel or mechanism load. Coast disconnects electrical damping; brake retains back-EMF damping. Fixed supply, provisional torque/efficiency and omitted current regulation, heating, backlash and exact V5 firmware limit transfer accuracy.

Wheel support uses a spherical contact envelope; omni roller details are visual. Native normal forces determine available directional traction. Smooth driven/passive slip forces are limited to a friction ellipse and applied at the real contact point, with wheel reaction torque. Airborne wheels do not propel the chassis. Normal load comes from the preceding completed tick, gated by current floor contact, giving a known one-timestep lag. Reflected drivetrain inertia remains configurable.

## Connected lift and wrist

1516X has fixed, intermediate and final rail pairs. The final carriage rises 640 mm and the intermediate rises half that distance provisionally; equality constraints transfer intermediate mass and load. CAD engagement remains at least 27 mm /37 mm. Thin paired rail proxies replace the filled central carriage and overly deep fixed tower slabs. Forty CAD-derived member envelopes replace the two solid side slabs. Horizontal axes follow source transforms, preserving the open chassis throat. Channel cross-sections and holes remain simplified.

The 8 kg total robot mass includes wheels, rollers and the 2 kg moving assembly; the 0.25 kg intermediate pair and 0.8 kg claw are not counted twice. Moving-stage COM and inertia use CAD group bounds as estimates, not actual component mass properties. Lift holding includes gravity feedforward, intermediate deployment and station keeping. The wrist uses capped motor response and gravity holding with latched −90°, 0° and +10° presets. Payload contact/reaction contributes load; no mechanism pose is teleported by driver input.

The four small wrist wheels belong to two shafts: wheels on one shaft rotate together, upper/lower shafts oppose. Floor and large rear Toggle wheels share a motor through joint coupling, transmitting load. Rear chain ratio/polarity remain provisional +1:1.

## Intake, claw and release

Floor intake can spin in any pose. Transfer assistance applies to lying, end-first Pins only with lift ≤8 mm and wrist within 6° of perpendicular. Its narrow corridor excludes broad-side and upright Pins and Cups. Once the rear rollers engage an eligible Pin, bounded claw retention may act across the configured feed corridor instead of waiting until the Pin is already inside the wrist's short direct-capture radius. Loaded transport approaches a bounded surface speed with capped force, equal chassis reaction and source shaft load. This approximates belt/flexwheel contact. Incoming pressure supports a floor-fed Pin at an estimated guide height derived from the floor shaft plane minus half the Pin flange radius. Total feed force remains capped, with equal chassis reaction and rigid chassis contacts active. This prevents normal pickups from stalling inside the chassis passage; the guide path is not measured real contact geometry.

Claw capture has one Pin slot and one Cup slot. A second object must satisfy radial, axial and orientation checks for nesting. Each remains a free body; contact between the pair and with the field stays active. A mass-scaled spring/damper supplies retention, capped by a shared 60 N estimated pressure budget. Angular resistance uses the actual roller span and a capped torque budget. Equal and opposite reaction loads the robot. Strong external displacement can strip a piece free.

The blue plate has a CAD-measured 63.5 mm round opening and 1.6002 mm thickness, represented by sixteen convex sectors. Its rigid contacts remain active while carrying. Scoped per-data filtering substitutes compliance only for the flexwheels; it never changes shared collision masks. Floor-fed Pin guiding first clears the flange on the intake face, then seats its narrow end. A Cup is held by its flared end on the roller side so its 80.2 mm rim is not pulled through the smaller opening. Nested members share one seating frame; their coaxial spacing and orientation are checked through lift and wrist motion. Excess separation from the physical retention target releases the pair rather than holding a blocked object remotely. These guiding/seating paths, grip force and rubber deformation still need bench validation.

B clears both held slots together. For at most 450 ms, departing flexwheel contacts remain compliant while actual shaft speed drives capped exit traction, with shaft load and equal wrist reaction. Rigid rim and field contacts remain active throughout; complete flexwheel contact returns once the payload clears or the exit times out. Acceptance checks require spatial separation as well as an empty held flag. The native full-field Pin cycle and staged actual-profile Cup/pair checks exercise carrying, wrist presentation and physical release. The staged scoring suite now uses only motor commands after construction to approach and place Pins, Cups and nested pairs on all three Goal heights; it verifies centered upright settling and supporting Goal contact forces. Real loaded eject direction/speed remains unmeasured.

## Pins, Cups and field contact

Pins use the official symmetric tapered profile, 165 mm long with an 80.3 mm flange and 35.6 mm tips. At the provisional 60 g mass, uniform-density integration gives transverse inertia 0.00010068 and axial 0.00002169 kg·m². Hollow-wall mass distribution and elasticity are unmeasured. Faceted tip colliders settle more reliably than the trial analytic cylinders.

Cups use tapered hollow wall boxes and an estimated central web. Inertia integrates a provisional 1.5 mm shell and 2 mm web at 45 g; actual thickness, material and mass need measurement. Ends remain open and nesting comes from contact, not welds. Goal sockets also remain open. An independent four-Pin/four-Cup middle-Goal stack settles through contact only; its seating depths are modeled.

Piece contacts use `condim=6`. Rolling/torsional friction parameters have units of length in MuJoCo. The practice field uses broad-side rolling resistance 0.03 m and narrow Pin tip resistance 0.001 m, allowing settling without resisting tip-over excessively. Native checks keep a 10° Pin stable and allow a 16° Pin to fall; geometry alone estimates a 12.2° balance limit. These thresholds and drag coefficients are not measured real-material values.

Every field Pin and Cup has its own free body and no hidden equality weld. Contact alone determines whether standing or nested field objects remain together or separate after impact. One Pin and one Cup captured in the claw use bounded two-slot retention through deliberate wrist rotation, then return to independent contact dynamics on release. Goals are anchored independently. Loaders slide with finite-stock gravity insertion and reject another load while the chute or bottom opening is occupied. Toggles rotate in both directions from actual chained-wheel contact. Their dedicated flexwheel contacts use a softer normal response than rigid chassis contacts so spinning against a perimeter-mounted bar does not launch the robot; provisional hinge damping is 0.004 N·m·s/rad. Rotary detents/seated states remain uncalibrated. Placement counts are practice diagnostics; official scoring and match phases are future work.

## Accuracy gates

Measure mass/COM, shaft ratios, lift deployment, wrist alignment, slip, piece inertia, nesting depths, impact bounce, rubber pressure and loaded feed/ejection first. Fit against one set of measured runs and validate on independent drive/mechanism/stack runs. Check smaller timesteps for the actual populated robot and payload, not just the example drivetrain. Tire compliance, plastic flexibility, chain/cable slack, detailed V5 firmware, real sensor delay/noise and GPU-side/input latency remain limitations.

Sources: [MuJoCo computation](https://mujoco.readthedocs.io/en/stable/computation/), [MuJoCo simulation API](https://mujoco.readthedocs.io/en/stable/programming/simulation.html), [VEX Override drawings](OVERRIDE_IMPLEMENTATION.md), [V5 motor performance](https://kb.vex.com/hc/en-us/articles/360044325872-Understanding-V5-Smart-Motor-11W-Performance).

The 1516X practice profile adds a provisional 70 mm forward wrist mount extension on visible supports. The source CAD is unchanged. CAD member contacts alone improve the blocked release center from 87 mm short to 36 mm short; the extension supplies additional approach margin for manual placement. Set `mechanisms.claw.reach_extension_m` to zero to retain source-CAD mount reach. Loaded scoring reach and added support mass must be measured before predicting the real robot.

A horizontal Pin, Cup or pair can hit the fixed upper tower brace if lifted horizontally through it. The staged full-travel fixtures raise roughly 100 mm, presents the wrist parallel, then extends the lift. It verifies the full travel instead of ignoring the brace contacts.
