# Field definitions and game objects

A profile can name a field with `"field_file": "field.json"`. The file must sit
beneath the profile's own directory, like visual meshes. It describes the game
objects and structures around the robot; it never changes the robot itself.

Every element carries a `confirmed` flag. `false` means its dimensions have not
been checked against official drawings, and the simulator prints every
unconfirmed element at startup and refuses to present its scoring as official.
Set `confirmed: true` only once you have checked that element against the
official field documentation.

## Game pieces

```json
"piece_types": {
  "pin": {"shape": "cylinder", "radius_m": 0.0401, "height_m": 0.0875,
          "mass_kg": 0.06, "com_fraction": 0.35, "friction": 0.8,
          "rgba": [0.11, 0.35, 0.78, 1], "confirmed": false}
}
```

`com_fraction` is the centre of mass above the base as a fraction of height: 0.5
is uniform, lower is bottom-heavy and harder to tip. It is what decides whether a
piece topples or slides when a robot clips it, so it is worth measuring rather
than guessing.

Pieces are placed as free rigid bodies:

```json
"pieces": [{"type": "pin", "alliance": "blue", "position_m": [-0.9, 0.9, 0.0]}]
```

`position_m` is the base of the piece on the floor; the simulator lifts it by
half its height so it starts standing. Tipping, rolling, sliding and
piece-on-piece contact all come from the rigid-body solver — there is no
scripted knock-over behaviour.

The 1516X field file's pin and cup dimensions are measured from the 276-9250
components in the team's own STEP export: the pin is an 80.2 mm base tapering to
a 35 mm neck over 87.5 mm, the cup is a hollow 80.2 mm by 86 mm vessel. Both are
modelled as straight cylinders at the base diameter for collision; the taper is
not represented yet. Masses are estimates.

## Structures and toggles

`structures` are static boxes or cylinders: match loaders, platforms, barriers.
`collides: false` makes one a visual marker only.

`toggles` are hinged elements a robot can push over:

```json
{"name": "toggle_red", "position_m": [1.0, 1.0, 0.0], "size_m": [0.22, 0.03, 0.26],
 "axis": [1, 0, 0], "min_angle_deg": -55, "max_angle_deg": 55, "mass_kg": 0.6}
```

They are real hinged bodies with mass and damping, so pushing one takes force and
it stays where physics leaves it.

## Scoring zones

```json
{"name": "red_goal", "alliance": "red", "position_m": [1.35, -1.35, 0.15],
 "size_m": [0.7, 0.7, 0.3], "points": {"pin": 3, "cup": 2}}
```

A zone is a box volume. A piece whose centre is inside it scores, in the first
zone that contains it, and a piece held by the claw never scores. Zones are drawn
as translucent volumes and never collide. `alliance` selects which running total
a zone feeds; a zone with no alliance contributes to the overall total only.

## Skills

```json
"skills": {"duration_s": 60, "alliance": "red"}
```

`./build/vex-sim PROFILE --skills` runs driver skills: the clock starts on your
first input, the score updates live, and at zero the robot stops and the run is
reported. R resets for another attempt, and the session's best is kept.

## Limits and validation

At most 12 piece types, 120 pieces, 64 structures, 16 toggles and 24 zones. The
loader rejects undefined piece types, non-positive dimensions, implausible piece
mass or size, zero-length toggle axes, duplicate names, a field side that does not
match the profile, and any zone scoring a piece type that does not exist. Errors
name the field file and the reason.

Field definitions are data, not code. A field cannot change the robot's mass,
gearing, mechanisms or collision proxies.
