# Override field and 1516X implementation

Updated September 18, 2026. The active profile uses the owner's STEP robot and geometry reconstructed from VEX Override drawings. The field is procedural, not imported official field CAD; drawing agreement does not establish calibrated materials or complete rules.

## Primary references

- [Override manual](https://www.vexrobotics.com/override-manual) and [competition page / official PDF](https://www.vexrobotics.com/v5/competition). The online companion currently displays version 2.0, September 3, 2026; use the current official PDF/Q&A for rules implementation.
- [Pin](https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/PinSpecs.png), [Cup](https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/CupSpecs.png), [Goal](https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/GoalSpecs.png) drawings.
- [Toggle](https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/ToggleSpecs.png), [Loader](https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/LoaderSpecs.png), [field locations](https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/FieldElementLocations.png), [starting objects](https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/ScoringObjectLocations.png), [side view](https://content.vexrobotics.com/docs/2026-2027/override/online-manual/assets/image/SideView.png).
- [Team repository](https://github.com/Omk-Anand/hololib-omkar), with real ports/drive setup from `ashmitBranch`; the owner's later confirmed controls supersede older jog/button bindings.

## Field geometry

| Element | Representation |
| --- | --- |
| Pin | 165 mm double-ended taper, 80.3 mm flange, 35.6 mm tips, colored halves and ribs |
| Cup | 164.5 mm hourglass, 80.2 mm rims /59 mm waist, clear/opaque halves, hollow ends and central web |
| Goal | Nine octagonal sockets, 60.1 mm opening, 82.5 /146.5 /222.7 mm heights; full black pedestal casing on raised Goals |
| Toggle | Four 660.2 mm triangular bars with longitudinal rotation, mounts and axle |
| Loader | Four acrylic chutes, 86 mm throat, 365 mm lower height and 218.5 mm sliding travel |

Inside-wall span is 3566.4 mm. Field locations, tape and object headings are drawing based. The head-to-head setup contains 37 starting Pins and 36 Cups; off-field finite stock adds 22 Pins and 20 Cups. All 115 pieces are independent free bodies. Goals are separate anchored bodies, with independent Loaders and Toggles. Four robot Preload Pins are not automatically attached. `./sim skills` applies version 2.0 RSC4: five pre-placed Goal Pins are removed and the reserve becomes three red/yellow Pins, four blue/yellow Pins and seven Cups routed through the red Loaders, for 82 bodies total.

Sparse compound contacts preserve hollow Cup ends, Goal sockets and Pin nesting. Render meshes batch taper/ribs and shell halves separately from collisions. Raised Goal pedestals have full casing rather than open corner posts. Molded surface patterns and marker plates are decorative approximations, not exact official graphics or valid AprilTags. Acrylic brackets, bolt details and Toggle detents need further refinement.

## Actual CAD bot and mechanisms

The original 97.2 MB STEP is preserved locally. Active `robots/1516X/local-assets/articulated-v4` retains 776 robot components, 23 colors and 1,847,127 triangles in 75 body/material batches, including the separate fixed wrist-mount group. Seven reference/nonrobot components are excluded explicitly; the source Pin halves 231/232 remain reference data. The earlier render-v2 source was optimized from 7,688,283 to 1,933,102 triangles; seven explicit reference/nonrobot exclusions leave 1,847,127 active triangles. The v4 articulation pass preserves those active triangle records and adds no further LOD.

Tracked `robots/1516X/articulation.json` records source hash, component membership, rest transforms and engagement. Fixed rails 209/306 remain on the chassis; middle 134/144 and final 160/438 telescope with the complete wrist/claw on the final pair. Final 640 mm travel and half-speed middle deployment preserve at least 27 mm /37 mm engagement but remain provisional until measured. Small gray upper/lower flexwheel shafts counterrotate; shaft hardware and supports move with the wrist. The separate rear floor intake and large rear Toggle wheels stay on the chassis.

CAD-derived paired rail colliders leave the transfer corridor open. The blue plate opening is measured at 63.5 mm, thickness 1.6002 mm, with rigid contact retained during carrying. Forty oriented CAD member envelopes replace the former filled chassis slabs, preserving the intake throat and Goal approach. Hollow channel sections and small hardware still use simplified contact envelopes.

R1/R2 raise/lower, L1 selects parallel, L2 perpendicular, both select +10°; presets latch. Y drives floor and claw inward, B reverses both. Floor Pin transfer requires lift down, perpendicular wrist and end-first orientation. Claw has one Pin and one Cup slot, with compatible nested capture. Capped compliance and a contact-safe seating approximation supply flexwheel retention, with equal robot reaction and physical release. Floor→Toggle drive is physically coupled at provisional +1:1; team ratio/polarity are pending.

Direct [V5 Controller→Mac USB](V5_CONTROLLER.md) input is automatically discovered and physically verified for every button and required stick direction. No Brain or firmware upload is required. The optional Brain serial bridge retains its watchdog and parser/PTY checks; Brain/radio hardware remains unverified.

## Reach and validation

The official middle Goal is 222.7 mm (8.77 in). The independent native four-Pin/four-Cup contact stack reaches about 894.45 mm (35.21 in) with the modeled seating depths. A conditional height formula is `222.7 + 4×165 + 4×164.5 − sum(interface overlaps)` in millimeters. Eight assumed 74.5 mm overlaps would give 944.7 mm (37.19 in); this is arithmetic, not a measured seating depth or robot reach. Do not set lift travel to 38 inches from this estimate.

Thirteen native suites cover drive physics, camera, visual import, controls, sensors, field contacts, V5 USB/serial safety, persistent frame work and staged scoring. Six offline CAD suites cover conversion, optimization, packing, mapping, profile generation and articulation. A staged full-field Pin mechanism cycle requires actual upright presentation and physical separation after B. Actual-profile Cup/pair fixtures likewise require both payload members to separate. Nine staged motor-driven cases place a Pin, Cup or nested pair on each Goal height and verify supporting Goal contact, upright settling, release and reset. An additional actual-profile fixture now intakes a loose floor Pin, carries it and physically settles it on a low Goal. An exterior floor Cup reaches the same alignment but is blocked from falling by the smaller claw aperture; the HUD warns instead of reporting READY. A separate scripted route drives from the untouched RSC4 Skills field, captures a loose Pin, aligns over goal_6 and physically settles it there with measured Goal contact. It does not establish reliable human-guided scoring, floor-Cup scoring or four-pair robot placement. See [validation ledger](VALIDATION_LEDGER.md) for final revision and measured host timings.

Native pose audit drives all five lift/wrist states with motor commands and captures the application framebuffer. Balanced/HQ retain the same active CAD and physics. The compact HUD has paged F1 controls and F4 telemetry; O cycles Follow/Driver/Overhead/Orbit and T selects Driver directly. Latest-state response is the default and F6 selects pre-step overlap. `./sim` defaults to this actual CAD profile. `./sim bench` measures repeated frame/physics/graphics/copy percentiles; a single FPS sample is not a performance guarantee.

## Remaining game and calibration work

Practice placement counts are not official Placed/visible-half evaluation. Yellow ownership/chaining, Cup neutralization, seated Toggle states, Midfield and end-match bonuses, autonomous periods and full legal loading phases remain future work. The RSC4 Skills inventory and red-Loader access are implemented; official Skills scoring is not. The current manual SC4 describes discrete seated states despite infinitely many possible orientations; physics detent behavior still needs measurement.

Calibrate masses/COM/inertia, actual stage deployment/travel, motor behavior, Pin/Cup materials and nesting, loaded intake/ejection, chain ratio and wrist zero. Implement full motor-driven Goal placement checks, tighter structural contacts, sensor delay/noise, a bot configuration area and team-code workspace. The ignored local `plan.md` holds the larger Claude handoff; [measurement protocol](MEASUREMENT_PROTOCOL.md) explains the missing measurements.
