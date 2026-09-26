# Realism blueprint for the VEX Override simulator

## What we are building

A driver should be able to put on a V5 Controller, recognize the field and their own robot, and practise decisions that transfer to a real Override match. A builder should be able to import a different robot without turning it into a static prop. A team should be able to compare simulated motion with measured robot and game-piece motion and know where the prediction is trustworthy.

The reference recording `IMG_6179.mov` shows a complete Override practice scene, a moving robot, clear field objects, a readable score/timer strip, and a camera that keeps the entire interaction understandable. It is a useful presentation target. The recording does **not** reveal its collision model, motor model, input delay, piece masses, or prediction accuracy. Matching its appearance alone would not establish physics realism.

“20× more realistic” is a direction, not a measurable unit. We will track separate improvements in **visual fidelity**, **mechanical fidelity**, **physical prediction**, **rules fidelity**, and **responsiveness**. Each should have a reproducible comparison. We should not trade one away silently for another.

## The experience we want

- The default view follows the bot from a useful third-person driving angle. A centered field-side driver view and a stable spectator view are available. Cameras move smoothly, maintain useful scale, and do not lunge inward when an object crosses the sight line. The robot, target, and next obstacle remain legible while driving.
- The field looks like a recognisable Override field: correct dimensions and starting positions, recognizable Goals, Toggles, Loaders, Pins, Cups, tiles, perimeter, markings, and alliance colors. Objects cast plausible shadows and respond to lighting without obscuring their state.
- The 1516X visual is the actual articulated CAD, including connected fixed/middle/final lift stages, wrist, shafts and rollers. Wheels, intake, lift, wrist, and Toggle wheels visibly move in the direction their physical joints move. Another team's imported robot gets the same coherent treatment through a reviewed body map.
- Controller commands produce the right motion at a useful speed and with predictable latency. Status panels communicate pose, held payload, Loader state, match state, and uncertainty without hiding the field. A user can learn controls without reading source code.
- Pins and Cups can be approached, collected, carried, nested, released, toppled, rolled, stacked, and scored. A collision or failed attempt has a physically understandable cause. There are no pickups through solid walls, silent teleports, or scoring claims based solely on a HUD flag.

## What the current implementation already gives us

The native app uses MuJoCo with a fixed 2 ms physics step and 10 ms control period. It has 1516X CAD visuals split among moving bodies, a mapped drivetrain/lift/wrist/roller hierarchy, an Override field, separate physical pieces, direct V5 Controller input, a generic imported-mechanism path, a CAD-to-profile pipeline, several camera modes, and native tests. The 1516X practice profile can complete a scripted floor-Pin-to-Goal route. These are foundations to validate and refine, not evidence that the complete robot matches hardware.

The earlier flat-render September 2026 offscreen smoke on this Mac moved the actual-CAD profile and rendered at about 160 FPS, with a 5.84 ms median frame and 8.83 ms p95. The newer shadowed studio mode has a higher graphics cost, so those older figures must not be used to describe it. That is one hidden, balanced-quality run; visible fullscreen performance and Controller-to-photon delay require separate measurement. The reference clip is a phone recording of a screen, so it cannot provide an apples-to-apples frame-time or image-quality measurement.

The 8 kg robot mass, piece masses, rubber pressure, friction, lift deployment ratio, wrist rest offset, sensor noise/delay, and several field contact values are still estimates. The two angled floor-Pin approach failures were corrected on September 26 with bounded floor-roller guidance and a rotated regression; the rubber interaction is still unmeasured. An exterior-face Cup can be held above the claw plate but not physically dropped into a Goal from that pose. This remains a visible gap until a measured or geometric correction passes the relevant tests.

## Visual fidelity

### Geometry and structure

1. Preserve the full source CAD and a per-component inventory. Record source hashes, units, colors, parent body, rest transform, and whether each component is visual, collidable, or excluded. No part may float, duplicate, disappear, or remain fixed when its parent joint moves.
2. Use source-backed field dimensions and placements, with a recorded official drawing/CAD revision. Compare top/side views against the source. Small brackets, acrylic thickness, Goal lips, Toggle shape, Loader rails, fasteners, and labels matter where drivers use them for alignment.
3. Keep render meshes distinct from collision proxies and mass. The real wrist hole, intake passage, Goal socket and Loader throat must also be open in collision geometry. Fine cosmetic screws need not each create solver contacts.
4. Use level of detail and batching per moving body without merging moving parts into a rigid render batch. Preserve colors, silhouette, openings, source component count, and pose bounds at every quality level.

### Materials, lighting, and camera

1. Give metal, rubber, foam, plastic, and acrylic visibly different roughness, reflectance, and transparency. Improve contact shadows, exposure, and color balance so object shape reads at both field and close-up scales. Avoid dramatic lighting that hides game-piece orientation.
2. The current MuJoCo OpenGL renderer has conventional lighting; a photoreal material system would require a separately benchmarked render path. Do not replace the physics backend merely to improve appearance.
3. Provide driver, chase, overhead, and inspection cameras with documented behavior. Check every view at the minimum window size and during lift extension, wall approach, scoring, and rapid turns. Keep HUD cards out of the robot's working area.
4. Capture matched screenshots from the app and the reference recording at comparable framing, then review field readability, silhouette, color, shadows, object scale, camera height, and UI density. The recording is a visual reference only.

**Visual acceptance:** Pose audits at rest, intermediate lift, full lift, perpendicular/parallel/match-load wrist, and spinning wheels/rollers show one connected robot. A field overview and a close-up make every object type identifiable. The visual optimization does not alter collision, mass, or joint state.

## Physical and mechanical fidelity

### Robot dynamics

1. Measure the complete competition robot mass and center of mass at several lift/payload poses; derive body inertias from those measurements and CAD. Account for chassis, wheels, lift stages, wrist and rollers exactly once.
2. Confirm drivetrain geometry, wheel diameter under load, cartridge, external gearing, motor reversal, available torque, and brake/coast behavior. Compare straight, strafe, turn, and combined-stick runs at several commands and battery voltages. Report trajectory, acceleration, terminal speed, slip, and stopping errors.
3. Wheel contact should transmit load and slip plausibly, including wall pressure and partial unloading. Omniwheel lateral rolling remains an approximation until its roller geometry/contact is measured. Keep the robot from launching during Toggle contact without injecting energy or deleting the contact that should stop it.
4. Lift stages must follow their actual cascade relationship and retain mechanical overlap throughout travel. Confirm endpoints, speed, sag, holding voltage, backlash, friction and payload effects. The claw and all its visible hardware move with the final stage. Confirm wrist hinge, zero, three requested poses and hard stops under load.
5. Model motor sharing and gear/chain polarity explicitly. Imported robot joints need valid limits, damping, motor assignment and reflected inertia; values inferred from a generic motor are labelled provisional. Commands and sensors follow the same paths whether input comes from keyboard, V5 Controller, a routine, or supported team code.

### Grip, intake, and game pieces

1. Use a measured Pin and Cup model: mass variation, center of mass, wall/flange/tip dimensions, inertia, sliding friction, rolling friction, restitution and contact compliance. Measure on the actual foam tiles, not a desk. Check falling time, tipping threshold, bounce, side-roll distance, and settling.
2. The floor intake accepts only correctly oriented Pins on its physically reachable path when the lift is down and the claw is perpendicular. It may spin in any pose. The claw has one Pin slot and one Cup slot and may retain one of each when nested. The pair's relationship must be visible and physically testable, and it must separate when knocked or released as specified.
3. Use real plate and roller geometry for pickup and scoring. Measure flexwheel compression, grip/pull-out force, loaded feed/eject speed, and which face of the claw plate a payload occupies. Do not pull an 80 mm flange through the measured 63.5 mm hole. Show why a blocked release is blocked.
4. A successful scoring route starts with an ordinary field object, uses motor/controller commands, reaches a Goal, releases, and settles in a supported pose. Test Pin, Cup and nested pair at each Goal height and on occupied Goals. A staged object spawned in the claw proves less than a floor-to-Goal route.
5. Cup+four-radial-Pin clusters contain five independent objects. Upright nested Cup+Pin stacks may behave as one while standing/carrying, but their Cup and Pin remain identifiable and become independent when knocked. Reserve match loads support Pin, Cup and nested pair, obey stock and chute occupancy, and physically descend from a raised or lowered Loader.
6. Avoid magic capture radii, pose snaps, post-step corrections and arbitrary fall impulses. If a bounded assistance model is needed for rubber or conveyors, apply forces at a reachable contact region with equal reaction, motor load and a measured calibration target. Label it as an approximation.

**Physics acceptance:** Repeated real runs and simulated runs are compared on withheld trials. Required metrics include speed/position/heading traces, lift and wrist trajectories, pickup and release success, piece final pose, penetration, solver warnings, and sensitivity to halved timestep. Define tolerances from practice needs and measurement uncertainty before fitting. Tests that only compare a model to itself do not establish real-world accuracy.

## Field, rules, and practice fidelity

- Version the official Override manual, Q&A, field drawing/CAD, and the preset built from each revision. Keep practice shortcuts visibly separate from official match and Skills configurations.
- Give every Pin, Cup, Goal, Loader and Toggle a stable identity and inspectable state. Match starting inventory, colors, orientations, Preloads, Loader stock and legal introduction conditions to the current rules. Do not silently replace a missing field element with a generic cylinder.
- Implement scoring from physical, rule-defined relationships: support/seating, visible colors, Cup interactions, Goal ownership, Toggles, match phases and Skills differences. Explain each score with object IDs and rule clauses. Keep proximity/zone counts labelled as diagnostics until official rules are implemented.
- Check crowded field behavior: wall strikes, robot interference, stacks, tipped pieces, Loader jams, partially turned Toggles and reset. Objects should sleep when genuinely settled and wake from relevant contacts.

## Input, code, UI, and performance

- Direct V5 Controller input must preserve verified button/stick mapping, simultaneous presses, disconnect watchdog and keyboard priority. Measure report arrival → command → physics → displayed frame, including reconnect and long sessions. Keep 500 Hz physics/100 Hz control independent of rendering.
- The generic importer must produce a portable robot package with a reviewed body/joint map, working `motors` assignments, action bindings, collision proxies and provenance. Parsing team code proposes ports and controls; it is not equivalent to executing arbitrary HoloLib/PROS code. Unsupported code paths must report errors.
- Main UI should show the selected robot/preset, Controller connection, live command, payload, lift/wrist, Loader, Toggle, score and provisional status without covering the next driving target. Help, calibration and debugging belong in separate readable pages.
- Profile startup, physics step, collision phase, render submission, GPU/swap, frame percentiles, physics backlog and input age separately. Compare visible, same-resolution runs on the target Mac. LOD and graphics settings may improve speed but may not delete physical contacts, skip simulation time or alter the robot's joint graph.

## Evidence and workflow

Use [the measurement protocol](MEASUREMENT_PROTOCOL.md) to gather real robot and object data. Preserve raw video/logs, instrument details, battery/load state, repeats and uncertainty. Split data into fitting and validation sets. For every realism change, record the old symptom, the physical or source evidence, changed parameter/geometry, focused test, broader regression, performance impact and remaining uncertainty in [the validation ledger](VALIDATION_LEDGER.md).

Work in small, reviewable subtasks, with a commit and push after each completed subtask. Never stage private CAD, generated meshes, dependencies, build output, local raw measurements or ignored `plan.md`. Preserve unrelated user changes. A new parameter should either have a measurement/source or be marked provisional. A visual-only improvement should be described as visual-only.

## Order of work

1. **Establish a comparable baseline.** Save app screenshots and frame/physics timings; use the reference video for visual framing only. Inventory every known estimated parameter and failing acceptance test.
2. **Fix broken interactions first.** Keep the now-passing angled floor-Pin regression, then complete physically valid Cup/pair pickup, Loader delivery and scoring routes without bypassing geometry.
3. **Measure and fit robot motion.** Mass/COM, drivetrain acceleration/braking/slip, lift/wrist loaded response, shaft ratios and Controller latency. Validate on different runs.
4. **Measure and fit game-piece contact.** Piece mass/inertia, friction, bounce, tipping, nesting, roller pressure and Goal placement. Validate crowded as well as isolated cases.
5. **Refine field CAD, materials and lighting.** Add detail only with source-backed geometry and a measured frame-time budget; audit all animated poses.
6. **Complete official rules and portable import.** Make score/presets source-backed, and make another team's robot pass the same visual, motion and validation gates.

“Done” means drivers can repeatedly perform representative real match actions, the simulated outcomes fall within declared errors on independent real-world trials, the view remains clear and responsive, and the remaining approximations are visible. More polygons, a passing self-test suite, or a high FPS number alone do not satisfy that definition.
