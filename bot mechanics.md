# 1516X bot mechanics — implementation checklist

Recorded 2026-09-17 from the robot owner's explanation and two CAD screenshots. This is a specification for future simulator work, not a claim that these behaviors are implemented. The owner requested documentation only at this stage: **do not implement changes yet**.

These confirmed mechanics supersede earlier simulator assumptions where they conflict, particularly independent rear Toggle control and continuous manual wrist jogging as a substitute for the actual three-state control.

## Visual references

- Screenshot 2026-09-17 at 11.33.53 PM: wrist/claw assembly, shown in its perpendicular-to-ground state.
- Screenshot 2026-09-17 at 11.36.29 PM: floor intake assembly.

Use these supplied screenshots together with the original robot STEP to identify the moving components. The screenshots establish the owner's mechanism references; do not infer unspecified motor ports, gearing or limits from appearance alone.

## Claw / wrist rotation

The claw rotates angularly around its wrist pivot. There are three intended positions:

| State | Physical orientation | Relative rotation from the pictured state | Controller input |
| --- | --- | --- | --- |
| Pickup / vertical | Perpendicular to the ground, as pictured | 0° reference | Return input still to be confirmed |
| Carry / score | Parallel to the ground | 90° away from the bot | L1 |
| Extended score | 10° beyond parallel | 100° away from the bot | L1 + L2 |

These angles describe physical orientation relative to the supplied perpendicular pose. They are not yet verified absolute encoder values or the boot-relative angles used in earlier code.

The owner reports that the claw currently does not visibly rotate in the simulator. Future work must animate the actual claw CAD assembly, including its frame, guides, flexwheels, shafts and attached moving components—not only a hidden proxy or internal joint reading.

The command for returning to perpendicular, whether commands are toggles or held presets, and what L2 alone does remain open. Do not invent these behaviors.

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

Exact commands, rotation polarity in CAD coordinates, gear ratios, roller speeds and Pin capacity still need confirmation.

## Floor intake: end-first Pin pickup

The second screenshot is the floor intake. It accepts **Pins only** and feeds them directly into the claw.

A Pin must approach end-first: its long axis points toward the bot/intake mouth. A sideways Pin is not a valid direct pickup orientation. The acceptable alignment tolerance and whether the intake can straighten a partly misaligned Pin remain to be measured or confirmed.

Successful floor-to-claw transfer requires both:

1. The lift is all the way down.
2. The claw is perpendicular to the ground in its pickup state.

These are the aligned physical feeding conditions. Do not assume this means the motor is electronically disabled in other poses; whether there is a software interlock is still an open question. The simulator must not acquire a Pin through a distant gap, an obstructing surface or a misaligned raised claw.

Cups can collide with the bot, but they must not be accepted or retained by this Pin-only pickup path.

## Intake and rear Toggle wheels share a drivetrain

The rear flexwheels used to turn field Toggles are **chained to the floor intake**. Spinning the floor intake also spins these rear Toggle wheels. They are not an independent actuator.

This resolves the earlier uncertainty about whether the rear Toggle wheels are mechanically coupled to the intake. Future implementation must:

- Represent the shared mechanical drive/command and chain ratio.
- Animate intake and rear Toggle wheels together with their correct relative direction.
- Reverse both coupled mechanisms when their shared drive reverses, according to the actual transmission.
- Account for motor load/torque sharing when a rear wheel engages a Toggle while the intake is running.
- Turn the field Toggle through actual wheel contact, rather than directly commanding the field object's angle.

The shared motor port, gear/chain ratio and relative spin polarity still require confirmation. Mechanical coupling is confirmed; those numerical details are not.

## Intended pickup-to-score sequence

1. Lower the lift fully and put the claw perpendicular to the ground.
2. Approach a Pin with its long axis pointing toward the bot.
3. Run the floor intake and appropriate claw rollers to feed the Pin directly into the claw. Rear Toggle wheels also spin because they are chained to the intake.
4. Retain the Pin in the claw and raise the lift; the entire claw and Pin rise with it.
5. Press L1 to rotate the claw 90° away from the bot into its parallel scoring pose, or L1 + L2 for the additional 10°.
6. Position at the scoring target and reverse the claw rollers to outtake the Pin.

Confirm whether floor intake and claw rollers share a user command or are independently commanded before implementing step 3 controls.

## Future implementation / acceptance checklist

Implementation awaits the owner's next instruction. Each completed subtask should be verified and committed/pushed separately; preserve other contributors' working changes.

- [ ] Identify the wrist pivot and all claw CAD parts explicitly.
- [ ] Attach claw visuals and collision bodies to the moving lift carriage.
- [ ] Map moving C-channel stages with the actual travel ratios.
- [ ] Verify lift motion visibly carries the whole claw assembly.
- [ ] Define verified perpendicular / parallel / extra-10° presets and return controls.
- [ ] Implement the actual controller preset behavior and matching keyboard equivalents.
- [ ] Verify the three poses visually at the bottom, middle and top of lift travel.
- [ ] Counter-rotate the claw flexwheels with correct intake/outtake directions.
- [ ] Require end-first Pin alignment and a physically clear pickup path.
- [ ] Require bottomed-out lift and perpendicular claw for floor-to-claw transfer.
- [ ] Reject invalid sideways, obstructed and raised-claw pickups without teleporting Pins.
- [ ] Reject Cup capture while preserving Cup collisions.
- [ ] Model shared intake/rear Toggle wheel drive, ratio, direction and loading.
- [ ] Remove independent rear Toggle actuation from the actual-bot model; decide whether old debug controls remain explicitly marked.
- [ ] Validate Pin retention through lift travel, wrist rotation, driving and braking.
- [ ] Validate physical Pin outtake into targets and release back onto the field.
- [ ] Validate intake and rear Toggle wheels spin together in both directions.
- [ ] Validate a full end-first pickup → lift → rotate → score cycle with the actual CAD bot.
- [ ] Update controls/configuration/physics docs after implementation; keep this specification distinct from implementation status.

## Questions to resolve before control implementation

1. What input returns the claw to perpendicular? Does L1 toggle between perpendicular and parallel, or select parallel while held? What should L2 alone do?
2. What controls raise/lower the lift, run/reverse the floor intake and run/reverse the claw flexwheels? Are floor and claw rollers independently commanded?
3. Can intake motors still spin with the lift raised or claw rotated, with pickup failing because the path is misaligned, or does robot code actively block them?
4. What are the shared intake/Toggle motor port, chain ratio and relative wheel directions? What lift travel/cascade ratio and Pin capacity should the model use?

Do not replace these unanswered details with defaults presented as the real robot's behavior.
