# 1516X bot mechanics — implementation checklist

Recorded 2026-09-17 from the robot owner's explanation and two CAD screenshots; updated with subsequent owner clarifications. This is a specification for future simulator work, not a claim that these behaviors are implemented. The owner requested documentation only at this stage: **do not implement changes yet**.

These confirmed mechanics supersede earlier simulator assumptions where they conflict, particularly independent rear Toggle control and continuous manual wrist jogging as a substitute for the actual three-state control.

## Visual references

- Screenshot 2026-09-17 at 11.33.53 PM: wrist/claw assembly, shown in its perpendicular-to-ground state.
- Screenshot 2026-09-17 at 11.36.29 PM: floor intake assembly.

Use these supplied screenshots together with the original robot STEP to identify the moving components. The screenshots establish the owner's mechanism references; do not infer unspecified motor ports, gearing or limits from appearance alone.

## Claw / wrist rotation

The claw rotates angularly around its wrist pivot. There are three intended positions:

| State | Physical orientation | Relative rotation from the pictured state | Controller input |
| --- | --- | --- | --- |
| Pickup / vertical | Perpendicular to the ground, as pictured | 0° reference | L2 |
| Carry / score | Parallel to the ground | 90° away from the bot | L1 |
| Match loading | 10° beyond parallel | 100° away from the bot | L1 + L2 |

These angles describe physical orientation relative to the supplied perpendicular pose. They are not yet verified absolute encoder values or the boot-relative angles used in earlier code.

The owner reports that the claw currently does not visibly rotate in the simulator. Future work must animate the actual claw CAD assembly, including its frame, guides, flexwheels, shafts and attached moving components—not only a hidden proxy or internal joint reading.

L1 always selects parallel; L2 selects perpendicular. They are explicit position commands, not a toggle between positions. When both are pressed, the combined L1 + L2 command takes priority and selects the match-loading pose. Behavior after releasing the buttons still needs confirmation; do not infer it from the preset mapping.

## Lift attachment

The claw is attached to the lift's moving C-channel assembly. Raising or lowering the lift translates the whole claw assembly linearly with the carriage. Wrist rotation remains relative to that moving carriage.

Required hierarchy:

```text
Robot chassis
└── Lift / moving carriage and appropriate C-channel stages
    └── Wrist pivot
        └── Claw frame and guides
            └── Opposing driven flexwheels
```

A retained Pin follows the claw's combined lift translation and wrist rotation through physical retention. The owner reports this visible lift-to-claw motion is missing in the simulator. Confirm the actual cascade-stage travel ratios before mapping individual C-channels.

## Claw flexwheels: intake and outtake

The two claw flexwheels counter-rotate: their rotational directions oppose one another so their facing surfaces draw a Pin into the claw. Reversing the drive pushes the Pin out for scoring.

- Show the correct opposing visible spin directions.
- Keep Pin capture/retention consistent with the claw's guides and roller contacts.
- A retained Pin must remain inside the claw during lift and wrist motion, subject to physical grip limits.
- Outtake must release and propel the Pin through the real exit direction; it must not simply disappear or teleport into a scoring zone.

The claw can hold at most **one Pin and one Cup**. Confirmed occupied configurations are:

- One Pin by itself.
- One Cup by itself.
- One Pin nested inside one Cup.

Do not enforce a Pin-only restriction on the claw: that restriction belongs to the floor intake. Do not treat the nested Pin/Cup as a single merged rigid object; their retention and contact need to represent the actual physical configuration. How the claw acquires a Cup and handles the nested pair still needs clarification.

Exact roller commands, rotation polarity in CAD coordinates, gear ratios and roller speeds still need confirmation.

## Floor intake: end-first Pin pickup

The second screenshot is the floor intake. It accepts **Pins only** and feeds them directly into the claw.

A Pin must approach end-first: its long axis points toward the bot/intake mouth. A sideways Pin is not a valid direct pickup orientation. The acceptable alignment tolerance and whether the intake can straighten a partly misaligned Pin remain to be measured or confirmed.

Successful floor-to-claw transfer requires both:

1. The lift is all the way down.
2. The claw is perpendicular to the ground in its pickup state.

The floor intake can always spin, regardless of lift height or claw orientation. These conditions gate successful physical transfer into the claw, not motor operation. If the lift is raised and/or the claw is not perpendicular, Pins do not enter the claw. The simulator must not acquire a Pin through a distant gap, an obstructing surface or a misaligned raised claw.

Cups can collide with the bot, but they must not be fed through this Pin-only floor-intake path. The claw itself can hold a Cup or a Pin inside a Cup, as specified above; its Cup acquisition path remains to be confirmed.

## Intake and rear Toggle wheels share a drivetrain

The rear flexwheels used to turn field Toggles are **chained to the floor intake**. Spinning the floor intake also spins these rear Toggle wheels. They are not an independent actuator.

This resolves the earlier uncertainty about whether the rear Toggle wheels are mechanically coupled to the intake. Future implementation must:

- Represent the shared mechanical drive/command and chain ratio.
- Animate intake and rear Toggle wheels together with their correct relative direction.
- Reverse both coupled mechanisms when their shared drive reverses, according to the actual transmission.
- Account for motor load/torque sharing when a rear wheel engages a Toggle while the intake is running.
- Turn the field Toggle through actual wheel contact, rather than directly commanding the field object's angle.

The shared motor port, gear/chain ratio and relative spin polarity still require confirmation. Mechanical coupling is confirmed; those numerical details are not. The owner does not yet know the intake-to-Toggle chain ratio and plans to provide it tomorrow. Leave it pending; do not invent a value.

## Intended pickup-to-score sequence

1. Lower the lift fully and put the claw perpendicular to the ground.
2. Approach a Pin with its long axis pointing toward the bot.
3. Run the floor intake and appropriate claw rollers to feed the Pin directly into the claw. Rear Toggle wheels also spin because they are chained to the intake.
4. Retain the Pin in the claw and raise the lift; the entire claw and Pin rise with it.
5. Press L1 to rotate the claw 90° away from the bot into its parallel scoring pose, Use L1 + L2 for the separate match-loading pose, 10° beyond parallel.
6. Position at the scoring target and reverse the claw rollers to outtake the Pin.

Confirm whether floor intake and claw rollers share a user command or are independently commanded before implementing step 3 controls.

## Future implementation / acceptance checklist

Implementation awaits the owner's next instruction. Each completed subtask should be verified and committed/pushed separately; preserve other contributors' working changes.

- [ ] Identify the wrist pivot and all claw CAD parts explicitly.
- [ ] Attach claw visuals and collision bodies to the moving lift carriage.
- [ ] Map moving C-channel stages with the actual travel ratios.
- [ ] Verify lift motion visibly carries the whole claw assembly.
- [ ] Implement L2 → perpendicular, L1 → parallel, and L1 + L2 → match-loading angle, with the combined command taking priority.
- [ ] Implement the actual controller preset behavior and matching keyboard equivalents.
- [ ] Verify the three poses visually at the bottom, middle and top of lift travel.
- [ ] Counter-rotate the claw flexwheels with correct intake/outtake directions.
- [ ] Require end-first Pin alignment and a physically clear pickup path.
- [ ] Require bottomed-out lift and perpendicular claw for floor-to-claw transfer while allowing floor intake rotation in every pose.
- [ ] Reject invalid sideways, obstructed and raised-claw pickups without teleporting Pins.
- [ ] Reject Cup feeding through the floor intake while supporting the confirmed claw occupancy states: one Pin, one Cup, or one Pin inside one Cup.
- [ ] Enforce a maximum of one Pin and one Cup; confirm Cup acquisition and nested-pair release behavior.
- [ ] Model shared intake/rear Toggle wheel drive, ratio, direction and loading.
- [ ] Remove independent rear Toggle actuation from the actual-bot model; decide whether old debug controls remain explicitly marked.
- [ ] Validate Pin retention through lift travel, wrist rotation, driving and braking.
- [ ] Validate physical Pin outtake into targets and release back onto the field.
- [ ] Validate intake and rear Toggle wheels spin together in both directions.
- [ ] Validate a full end-first pickup → lift → rotate → score cycle with the actual CAD bot.
- [ ] Update controls/configuration/physics docs after implementation; keep this specification distinct from implementation status.

## Remaining questions before implementation

1. What controls raise/lower the lift, run/reverse the floor intake and run/reverse the claw flexwheels? Are floor and claw rollers independently commanded?
2. When a wrist preset button is released, does the claw hold the selected pose? What happens when releasing one button from L1 + L2?
3. How does the claw acquire a Cup or a Pin inside a Cup? Can outtake release the nested pair together, or separate the Pin from the Cup?
4. What are the shared intake/Toggle motor port and relative wheel directions? The chain ratio is pending the owner's follow-up tomorrow.
5. What are the measured lift travel and cascade-stage ratios?

L1/L2 mappings, unrestricted floor-intake rotation and maximum claw capacity are now confirmed; do not ask the owner to reconfirm them. Do not replace remaining unanswered details with defaults presented as the real robot's behavior.
