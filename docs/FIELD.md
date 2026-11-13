# Field definitions and game objects

The 1516X field now uses drawing-based Override shapes and layout. See [current implementation and sources](OVERRIDE_IMPLEMENTATION.md). Generic examples below illustrate the schema, not official Override geometry or scoring.

A profile can name a field with `"field_file": "field.json"`. The file must sit
beneath the profile's own directory, like visual meshes. It describes the game
objects and structures around the robot; it never changes the robot itself.

Every element carries a `confirmed` flag. `false` means geometry, physical parameters or rules remain provisional. The simulator lists these at startup; zone scoring remains a practice diagnostic even when geometry is confirmed. The 1516X piece shapes are drawing-based, but their masses/friction and full game scoring are uncalibrated.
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

Override types use `shape: override_pin` and `shape: override_cup`, with fixed official dimensions of 165 mm / 164.5 mm total height. `top_color`, `bottom_color`, `roll_deg` and `heading_deg` set half colors and orientation. Goal and Loader structures use `override_goal` / `override_loader`; `rotary: true` Toggles create triangular bars rotating longitudinally. `match_load: true` pieces are finite practice reserve, introduced with the app's Loader controls. Mass and friction remain provisional. Optional `rolling_friction`, `tip_rolling_friction` (Pin ends) and `torsional_friction` are MuJoCo lengths (m) and act as static torque limits; Override Cup `rolling_friction` and Pin `tip_rolling_friction` above 0.005 m are refused, because a standing piece pivots on those surfaces and a larger value lets it rest leaning (see [Pin and Cup trials](PIECE_TRIALS.md)). A coaxial Cup+Pin placement (Pin base 6–11 cm above the Cup's) starts welded as a nested pair; the weld breaks when either member tips past 15°, or, when nothing holds or grips the pair, when it would have to pull the Pin into the Cup.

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
