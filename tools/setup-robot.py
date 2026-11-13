#!/usr/bin/env python3
"""Turn a filled-in setup form into a loadable robot profile.

Three inputs, each carrying only what it actually knows:

  --proposal   tools/propose-mechanisms.py output: wheel size and placement, drive
               layout, pivot axes, motor inventory. Geometry only.
  --controls   tools/parse-opcontrol.py output: ports, cartridges, button bindings.
               Facts from the program, with no opinion on which motor is what.
  --answers    the setup form: the numbers only a person can supply, and the one
               judgement neither tool can make -- which motor drives which mechanism.

Write a blank form with --template, fill it in, then run again to produce the profile.
Every value the form leaves at its default is recorded in the profile's `provisional`
list, so the simulator prints it at every run and nobody mistakes a default for a
measurement.
"""
import argparse
import json
import math
from pathlib import Path

VERSION = 'vexsim setup-robot.py v1'
CARTRIDGE_RPM = {'red': 100, 'green': 200, 'blue': 600}
# Stall torque at the output shaft for each cartridge, from the V5 motor curve.
CARTRIDGE_STALL = {100: 2.10, 200: 1.05, 600: 0.35}

TEMPLATE = {
    '_README': [
        'Fill in what you know and leave the rest. Anything left as null is either',
        'derived from the CAD proposal or recorded as provisional and printed at',
        'every run. Nothing here is guessed silently.',
        'Run: python3 tools/setup-robot.py --answers setup.json --proposal proposal.json',
        '     --controls controls.json --out robots/myteam/robot.json',
    ],
    'name': 'My team robot (not calibrated)',
    '_vital': 'Measured on the real robot. These are the numbers CAD cannot give you.',
    'mass_kg': None,
    '_mass_note': 'Whole robot on a scale, battery installed.',
    'width_m': None,
    'length_m': None,
    'height_m': None,
    '_dimensions_note': 'Leave null to take the envelope from the CAD proposal.',
    'drivetrain': {
        'type': None,
        '_type_note': 'x_drive or tank. Leave null to take it from the CAD proposal.',
        'cartridge': None,
        '_cartridge_note': 'red, green or blue. Leave null to take it from your program.',
        'external_ratio': 1.0,
        '_ratio_note': 'Motor revolutions per wheel revolution. A 36T motor gear '
                       'driving a 72T wheel gear is 2.0.',
        'motors': None,
        '_motors_note': 'Leave null to count the drivetrain motors in your program.',
        'wheels': None,
        '_wheels_note': 'X-drive only: which motor variable drives each corner, '
                        '{"front_left": .., "front_right": .., "rear_left": .., "rear_right": ..}. '
                        'Left null, ports are given to wheels in numeric order and marked provisional.',
    },
    '_frame': 'Which way the robot faces in its own CAD. Nobody can derive this; look '
              'at the assembly and say. Only used with --bodies.',
    'frame': {'forward_axis_in_cad': '+Y', 'up_axis_in_cad': '+Z'},
    '_bodies_form': [
        'With --bodies the mechanisms below are keyed by the body names in your',
        'map-bodies.py manifest, and each one takes:',
        '  motor     the variable name from your program that drives it, or a list',
        '            of names when several motors drive it: ["arm_left", "arm_right"].',
        '            Every motor no mechanism lists is taken as a drive motor.',
        '  mass_kg   weighed; null splits the robot total by bounding-box volume',
        '  buttons   {"up": "r1", "down": "r2"}; null takes the program\'s bindings',
        '  keys      {"up": "I", "down": "K"} for keyboard practice, optional',
        '  presets   [{"buttons": ["r1","r2"], "target": 90}] -- a chord that asks for a',
        '            pose and keeps it, rather than a jog that stops when you let go',
        'Without --bodies the lift/claw/intake entries below are used instead. A robot',
        'is described one way or the other, never both.',
    ],
    '_mechanisms': 'One entry per moving mechanism. Delete any you do not have.',
    'mechanisms': {
        'lift': {
            'motor': None,
            '_motor_note': 'The variable name from your program, e.g. "lift".',
            'cartridge': None,
            'gear_ratio': 1.0,
            '_gear_ratio_note': 'Motor revolutions per spool revolution.',
            'travel_m': None,
            '_travel_note': 'Floor to full height, measured.',
            'spool_radius_m': 0.007112,
            'carriage_mass_kg': None,
            'channels': 1,
            '_channels_note': 'Number of cascade stages, 1 for a single-stage lift.',
        },
        'intake': {
            'motor': None,
            '_motor_note': 'The intake/roller motor from your program. Only its button '
                           'bindings are used: roller positions and sizes are not derived, '
                           'so add a `rollers` block by hand if you want them simulated.',
        },
        'claw': {
            'motor': None,
            'cartridge': None,
            'gear_ratio': 1.0,
            'pivot_from_proposal': None,
            '_pivot_note': 'The component ids of the pivot you picked from the '
                           'proposal, e.g. [267, 295]. Leave null to place it by hand.',
            'min_angle_deg': None,
            'max_angle_deg': None,
            'start_angle_deg': None,
            '_angle_note': 'Measured travel. The pivot axis does not state how far it turns.',
            'length_m': None,
            'hold_force_n': 60.0,
        },
    },
    '_roles': 'Which button does what, using the motor names from your program.',
    'roles': {
        'lift_up': None, 'lift_down': None,
        'claw_up': None, 'claw_down': None,
        'intake': None, 'eject': None,
        '_note': 'Leave null to take these from the button bindings in your program.',
    },
    'controls': {
        'forward_axis': 'left_y', 'forward_invert': True,
        'strafe_axis': 'left_x', 'strafe_invert': False,
        'turn_axis': 'right_x', 'turn_invert': True,
        '_note': 'Simulator positive yaw is counter-clockwise, so a right-stick-right '
                 'turn needs turn_invert true on a standard mapping.',
    },
}


def unnamed_motor_problem(name):
    return (f'{name} is driven but the form does not say which motor drives it; a variable name '
            f'in your program is a hint, not a mechanism. Set mechanisms.{name}.motor to its name, '
            'or a list of names when several motors drive it (setup-robot.py --template --bodies '
            'lists the motors your program declares)')


def bodies_template(manifest, controls=None):
    """The setup form for a robot described by a map-bodies.py manifest.

    One mechanism entry per body that moves, keyed by the body's own name and saying
    what the manifest already states about it (joint, command, travel, motor count),
    so nobody has to translate the generic lift/intake/claw form into body names.
    Fields only the team can answer stay null: which motor drives a body is a
    judgement (a variable name is a hint, not a mechanism), and a weight is a
    measurement. Bodies that need no motor (passive or linked joints) ask only for a
    weight; a piston asks for its solenoid. Nothing here is filled in from a guess."""
    form = {k: v for k, v in TEMPLATE.items()
            if k not in ('_bodies_form', '_mechanisms', 'mechanisms', '_roles', 'roles')}
    form['_bodies_form'] = [
        'Mechanisms are keyed by the body names in your map-bodies.py manifest. Each driven',
        'body takes:',
        '  motor     the variable name from your program that drives it, or a list of',
        '            names when several motors drive it: ["arm_left", "arm_right"].',
        '            Every motor no mechanism lists is taken as a drive motor.',
        '  mass_kg   weighed; null splits the robot total by bounding-box volume',
        '  buttons   {"up": "r1", "down": "r2"}; null takes the program\'s bindings',
        '  keys      {"up": "I", "down": "K"} for keyboard practice, optional',
        '  presets   [{"buttons": ["r1","r2"], "target": 90}] -- a chord that asks for a',
        '            pose and keeps it, rather than a jog that stops when you let go',
        'A piston body takes `piston` (the solenoid\'s name in your program) instead of',
        'a motor. Entries starting with "_" are notes and are ignored.',
    ]
    mechanisms = {}
    for body in manifest.get('bodies', []):
        if body.get('name') == 'chassis' or body.get('joint') in ('fixed', 'builtin'):
            continue
        units = 'm' if body.get('joint') == 'slide' else 'deg'
        travel = (f'{body["min"]:g} .. {body["max"]:g} {units}'
                  if body.get('min') is not None and body.get('max') is not None else 'not measured yet')
        about = f'{body["joint"]}, travel {travel}'
        if body.get('actuator') == 'pneumatic':
            mechanisms[body['name']] = {'_body': f'piston: {about}, command "{body.get("command")}"',
                                        'piston': None, 'mass_kg': None, 'buttons': None}
        elif body.get('command'):
            count = body.get('motors')
            entry = {'_body': f'{about}, driven as "{body["command"]}"'
                              + (f', {count} motor(s) in assignments.json' if count else ''),
                     'motor': None, 'mass_kg': None, 'buttons': None}
            if isinstance(count, int) and count > 1:
                entry['_motor_note'] = f'{count} motors drive it: list every one, e.g. ["a", "b"]'
            mechanisms[body['name']] = entry
        else:
            linked = f', follows {body["linked_to"]}' if body.get('linked_to') else ', passive'
            mechanisms[body['name']] = {'_body': f'{about}{linked}: no motor to name', 'mass_kg': None}
    form['_mechanisms'] = ('One entry per moving body in the manifest. motor null is refused for a '
                           'driven body: only you know which motor drives it.')
    form['mechanisms'] = mechanisms
    if controls:
        # What the program declares, so the names can be copied exactly. A listing,
        # not an assignment: the form still has every motor field null.
        listing = []
        for motor in controls.get('motors', []):
            ports = ','.join(str(port) for port in motor.get('ports', []))
            buttons = sorted({b['button'].upper() for b in controls.get('bindings', [])
                              if b.get('motor') == motor['name']})
            listing.append(f'{motor["name"]}: port {ports}, {motor.get("cartridge") or "cartridge not stated"}'
                           + (f', moved by {"/".join(buttons)}' if buttons else '')
                           + (f', {motor["drive_side"]} drive side' if motor.get('drive_side') in ('left', 'right') else ''))
        form['_program_motors'] = listing
        pistons = [f'{piston["name"]}: port {piston.get("port")}, '
                   + ('/'.join(f'{b["button"].upper()} {b["action"]}' for b in controls.get('piston_bindings', [])
                               if b.get('piston') == piston['name']) or 'no button found')
                   for piston in controls.get('pistons', [])]
        if pistons:
            form['_program_pistons'] = pistons
    return form


class Build:
    def __init__(self):
        self.provisional = []
        self.problems = []
        self.notes = []
        # Checked and look wrong, but do not stop a profile being built.
        self.warnings = []
        # Questions neither the CAD nor the program can answer; a person must.
        self.unknown = []

    def need(self, value, default, name):
        """Use the measured value, or fall back and record that it is not measured."""
        if value is None:
            self.provisional.append(name)
            return default
        return value


PROVISIONAL_LIMIT = 32   # src/config.cpp refuses a longer list


def compact_provisional(names, b):
    """The provisional list, folded per field when it is longer than the simulator takes.

    `bodies.lift.travel` and `bodies.claw.travel` become `bodies.*.travel`; the
    report and setup.json still name each body. Nothing is dropped.
    """
    names = sorted(set(names))
    if len(names) <= PROVISIONAL_LIMIT:
        return names
    folded = sorted({f'bodies.*.{n.split(".", 2)[2]}' if n.startswith('bodies.') and n.count('.') >= 2 else n
                     for n in names})
    if len(folded) > PROVISIONAL_LIMIT:
        folded = sorted({n.split('.', 1)[0] + '.*' if '.' in n else n for n in folded})
    b.notes.append(f'{len(names)} provisional values folded into {len(folded)} entries to fit the '
                   f'simulator\'s limit of {PROVISIONAL_LIMIT}; setup.json lists each one')
    if len(folded) > PROVISIONAL_LIMIT:
        b.problems.append(f'{len(folded)} provisional groups still exceed {PROVISIONAL_LIMIT}; '
                          'measure some values and remove them from setup.json')
    return folded


def load(path):
    return json.loads(Path(path).read_text()) if path else None


def visual_meshes_from(directory, profile_path, known_bodies, b):
    """Per-body render meshes from a tools/pack-cad-meshes.py output directory.

    The packer has already split the assembly's triangles by body, so this only has
    to state where each file is and which body it rides on. Paths are written
    relative to the profile, and a directory outside the profile's own is refused:
    a profile that points at meshes somewhere else on your disk renders on your
    computer and nowhere else, which is the whole reason a robot is a package.
    """
    directory = Path(directory).resolve()
    root = Path(profile_path).resolve().parent
    try:
        directory.relative_to(root)
    except ValueError:
        b.problems.append(f'mesh directory {directory} is outside the profile directory {root}; '
                          'move the packed meshes into the package so it stays portable')
        return None
    packed = directory / 'assembly.json'
    if not packed.exists():
        b.problems.append(f'{packed} is missing; point --meshes at a pack-cad-meshes.py output '
                          'directory, not at the raw conversion')
        return None
    meshes = []
    for asset in json.loads(packed.read_text()).get('visual_meshes', []):
        if asset['body'] not in known_bodies:
            b.problems.append(f'the packed meshes carry a body "{asset["body"]}" that this profile '
                              'does not have; pack against the same body manifest the profile was built from')
            continue
        if not (directory / asset['file']).exists():
            b.problems.append(f'packed mesh {asset["file"]} is listed but not present')
            continue
        meshes.append({'body': asset['body'],
                       'file': str((directory / asset['file']).relative_to(root)),
                       'rgba': asset.get('rgba', [.65, .67, .70, 1])})
    if len(meshes) > 96:
        b.problems.append(f'{len(meshes)} mesh files; a profile takes at most 96. Re-pack with a '
                          'larger --max-faces or a smaller source palette')
    if not meshes:
        b.problems.append('the packed mesh directory lists no meshes')
    return meshes


def drive_motors_from(controls, mechanism_motors):
    """Motors in the program that no mechanism claims are the drivetrain."""
    if not controls:
        return []
    return [m for m in controls['motors'] if m['name'] not in mechanism_motors]


def bindings_to_roles(controls, mechanism_motors):
    """Turn "R1 moves lift positive" into the simulator's role names."""
    roles = {}
    if not controls:
        return roles
    for binding in controls['bindings']:
        motor = binding['motor']
        role = None
        for mechanism, name in mechanism_motors.items():
            if motor not in ([name] if isinstance(name, str) else name):
                continue
            if mechanism == 'lift':
                role = 'lift_up' if binding['direction'] > 0 else 'lift_down'
            elif mechanism == 'claw':
                role = 'claw_up' if binding['direction'] > 0 else 'claw_down'
            elif mechanism == 'intake':
                role = 'intake' if binding['direction'] > 0 else 'eject'
        if role and role not in roles:
            roles[role] = binding['button']
    return roles


def build(answers, proposal, controls, build_state, manifest=None, meshes_dir=None,
          out_path=None, assembly=None):
    b = build_state
    # Values an earlier step took from CAD or code without a measurement (mates-to-bodies
    # lists them in the form). Removing a name from the form's list is how a person
    # records that they checked it.
    for name in answers.get('provisional') or []:
        if isinstance(name, str) and 0 < len(name) <= 64:
            b.provisional.append(name)
        else:
            b.problems.append(f'provisional entry {name!r} must be a parameter name of 1-64 characters')
    # Ports and cartridges are copied from the program, which states what the code
    # expects and not how the robot is wired, until someone marks controls.json reviewed.
    if controls is not None and not controls.get('reviewed'):
        b.provisional += ['motors.port', 'motors.cartridge_rpm']
    drivetrain = answers.get('drivetrain') or {}
    mechanisms_in = answers.get('mechanisms') or {}
    # A mechanism may name one motor or several. Each entry is checked and normalised
    # to a list once, here, so the drivetrain pool is "whatever no mechanism claimed"
    # either way and a malformed entry is refused by name rather than half-used.
    for name, spec in mechanisms_in.items():
        if isinstance(spec, dict) and spec.get('motor') is not None:
            names = motor_list(spec['motor'], name, b)
            spec['motor'] = names[0] if len(names) == 1 else names
    mechanism_motors = {name: (spec or {}).get('motor')
                        for name, spec in mechanisms_in.items() if (spec or {}).get('motor')}
    mechanism_motor_names = set()
    for named in mechanism_motors.values():
        mechanism_motor_names.update([named] if isinstance(named, str) else named)

    # --- geometry, from the CAD proposal where the form is silent ----------------
    envelope = (proposal or {}).get('envelope_m')
    width = answers.get('width_m') or (envelope[0] if envelope else None)
    length = answers.get('length_m') or (envelope[1] if envelope else None)
    if width is None or length is None:
        b.problems.append('robot footprint is unknown: give width_m and length_m, or supply a '
                          'CAD proposal to take the envelope from')
        return None
    if not answers.get('width_m'):
        b.notes.append('width and length taken from the CAD envelope, not a sizing box')
    import_checks(proposal, controls, b)
    # Height is the drive base, not the whole robot. The CAD envelope's height includes
    # the lift tower and the claw at whatever pose they were exported in, and using it
    # as the chassis collision box makes the robot drag its belly on the tiles: a
    # 0.47 m box around a chassis sitting on 41 mm wheels reaches the floor, and the
    # robot then moves 0.5 mm in two seconds under full power.
    height = answers.get('height_m')
    if height is None:
        height = b.need(None, 0.10, 'height_m')
        if envelope:
            b.notes.append(f'height_m defaulted to {height:g} m for the drive base; the CAD '
                           f'envelope is {envelope[2]:.3f} m tall including the tower and claw, '
                           f'which is not the collision box')

    dt_proposal = (proposal or {}).get('drivetrain') or {}
    layout = drivetrain.get('type') or dt_proposal.get('layout')
    if layout not in ('x_drive', 'tank', 'parallel'):
        b.problems.append('drivetrain type unknown: set drivetrain.type to x_drive or tank')
        return None
    layout = 'x_drive' if layout == 'x_drive' else 'tank'

    wheel_radius = dt_proposal.get('wheel_radius_m')
    if wheel_radius is None:
        b.problems.append('wheel radius unknown: supply a CAD proposal, or add '
                          'wheel_radius_m to the form')
        return None

    centres = dt_proposal.get('centres_m') or []
    axles = dt_proposal.get('axles') or []
    if not dt_proposal.get('wheels_robot') and any(axle is None for axle in axles):
        b.problems.append(f'the CAD proposal could not establish the axle of wheel(s) '
                          f'{dt_proposal.get("axles_unresolved") or "?"}. Established: where each wheel is '
                          'and its size. Not established: which way it rolls. Next: re-export so each '
                          'wheel is one part with its own geometry and run propose-mechanisms.py again, '
                          'or check the wheels in the CAD and state drivetrain.axles in proposal.json '
                          '(one unit vector per wheel, CAD axes); propose-mechanisms.py says why each failed')
        return None
    if dt_proposal.get('wheels_robot'):
        # An importer that already knows the robot's frame (mates-to-bodies.py) states
        # each wheel in it, in the engine's order, with any chain between wheels.
        wheels = [dict(w) for w in dt_proposal['wheels_robot']]
    elif len(centres) != 4 or len(axles) != 4:
        b.problems.append(f'{len(centres)} wheel placements in the proposal, expected 4')
        return None
    else:
        wheels = None
    placed = []
    for centre, axle in (zip(centres, axles) if wheels is None else ()):
        # drive_angle_deg is the direction the wheel rolls, which is perpendicular to
        # its axle: an omni on a 135 degree axle drives along 45. Using the axle angle
        # directly puts two wheels on the wrong diagonal and the drive cancels itself
        # out, which reads as a robot that will not move.
        axle_angle = math.degrees(math.atan2(axle[1], axle[0])) % 180
        placed.append({'x_m': round(centre[0], 6), 'y_m': round(centre[1], 6),
                       'drive_angle_deg': round((axle_angle + 90) % 180, 3)})
    # The model indexes wheels front-left, front-right, rear-left, rear-right, with +Y
    # forward and +X right. CAD component order is arbitrary, so sort into that order
    # rather than trusting it.
    def corner(wheel):
        return (0 if wheel['y_m'] > 0 else 1, 0 if wheel['x_m'] < 0 else 1)
    if wheels is None:
        wheels = sorted(placed, key=corner)
    if layout == 'x_drive' and len({corner(w) for w in wheels}) != 4:
        b.problems.append('the four wheel centres do not fall in four different quadrants; '
                          'check the assembly is centred on its own origin')
        return None

    # A driven body with no motor named is the root cause of the drivetrain refusals
    # that follow (its motors land in the drive pool), so it is said first, by name.
    for body in (manifest or {}).get('bodies', []):
        if (body.get('command') and body.get('actuator') != 'pneumatic'
                and body.get('joint') not in ('fixed', 'builtin')
                and not (mechanisms_in.get(body['name']) or {}).get('motor')):
            b.problems.append(unnamed_motor_problem(body['name']))

    # --- drivetrain motor and cartridge, from the program where possible --------
    drive_pool = drive_motors_from(controls, mechanism_motor_names)
    cartridge = drivetrain.get('cartridge')
    if cartridge is None and drive_pool:
        stated = {m['cartridge'] for m in drive_pool if m['cartridge']}
        if len(stated) == 1:
            cartridge = stated.pop()
            b.notes.append(f'drivetrain cartridge {cartridge} read from your program')
        elif len(stated) > 1:
            listed = ', '.join(f'{m["name"]} ({m["cartridge"]})' for m in drive_pool)
            b.problems.append(f'drivetrain motors state different cartridges {sorted(stated)}: {listed}. '
                              'Every motor no mechanism lists is taken as a drive motor')
            for problem in stray_mechanism_motors(drive_pool, controls, mechanism_motors):
                b.problems.append(problem)
    if cartridge not in CARTRIDGE_RPM:
        b.problems.append('drivetrain cartridge unknown: set drivetrain.cartridge to red, '
                          'green or blue')
        return None
    free_rpm = CARTRIDGE_RPM[cartridge]
    drive_ports = sorted(p for m in drive_pool for p in m['ports'])
    motor_count = drivetrain.get('motors') or (len(drive_ports) if drive_ports else 4)
    if layout == 'x_drive' and motor_count != 4:
        b.problems.append(f'{motor_count} drivetrain motors found; the x_drive model uses one '
                          'per wheel, so say which four drive the wheels')

    stated = (controls or {}).get('drivetrain') or {}
    if drivetrain.get('external_ratio') is None and stated.get('wheel_rpm'):
        drivetrain = dict(drivetrain, external_ratio=round(free_rpm / stated['wheel_rpm'], 4))
        b.notes.append(f'external ratio {drivetrain["external_ratio"]:g} from your program: {stated.get("source")} '
                       f'says the wheels turn at {stated["wheel_rpm"]:g} rpm on {free_rpm} rpm motors')
    elif drivetrain.get('external_ratio') is None and dt_proposal.get('external_ratio'):
        drivetrain = dict(drivetrain, external_ratio=dt_proposal['external_ratio'])
        b.notes.append(f'external ratio {drivetrain["external_ratio"]:g} traced through the CAD gear train')
    profile = {
        'schema_version': 1,
        'name': answers.get('name') or 'Imported robot (not calibrated)',
        'drivetrain_type': layout,
        'mass_kg': b.need(answers.get('mass_kg'), 8.0, 'mass_kg'),
        'width_m': round(width, 6), 'length_m': round(length, 6), 'height_m': round(height, 6),
        'wheel_radius_m': round(wheel_radius, 6),
        'wheel_width_m': b.need(None, 0.0254, 'wheel_width_m'),
        'wheel_mass_kg': b.need(None, 0.12, 'wheel_mass_kg'),
        'wheel_axial_inertia_kg_m2': b.need(None, 0.00016, 'wheel_axial_inertia_kg_m2'),
        'wheel_radial_inertia_kg_m2': b.need(None, 8.5e-05, 'wheel_radial_inertia_kg_m2'),
        'reflected_inertia_kg_m2': b.need(None, 0.002, 'reflected_inertia_kg_m2'),
        # Half a wheel radius of belly clearance, with the wheels reaching the floor.
        'wheel_offset_z_m': round(wheel_radius - (wheel_radius/2 + height/2), 6),
        'free_speed_rpm': float(free_rpm),
        'stall_torque_nm': CARTRIDGE_STALL[free_rpm],
        'max_torque_nm': CARTRIDGE_STALL[free_rpm],
        'external_ratio': float(drivetrain.get('external_ratio') or 1.0),
        'efficiency': b.need(None, 0.85, 'efficiency'),
        'drive_friction': b.need(None, 0.9, 'drive_friction'),
        'roller_friction': b.need(None, 0.035, 'roller_friction'),
        'rolling_resistance': b.need(None, 0.012, 'rolling_resistance'),
        'bearing_drag_nm_per_rad_s': 0.001,
        'slip_speed_m_s': 0.12, 'roller_slip_speed_m_s': 0.06, 'resistance_speed_m_s': 0.05,
        'nominal_voltage_v': 12.0, 'supply_voltage_v': 12.0,
        'timestep_s': 0.002, 'control_period_s': 0.01, 'contact_time_s': 0.01,
        'gravity_m_s2': 9.81,
        'field_side_m': 3.6576, 'wall_height_m': 0.2, 'wall_thickness_m': 0.04,
        'collision_friction': 0.4,
        'input_scale': 0.65,
        # Keyboard fallback: forward, back, strafe right, strafe left, turn left, right.
        'drive_keys': ['W', 'S', 'D', 'A', 'Q', 'E'],
        'brake': True,
        'start_x_m': 0.0, 'start_y_m': 0.0,
        'start_z_m': round(wheel_radius/2 + height/2, 6), 'start_heading_deg': 0.0,
        'wheels': wheels,
        'camera': {'distance_m': 1.15, 'elevation_deg': -20, 'target_height_m': 0.07,
                   'lookahead_m': 0.12, 'smoothing_s': 0.08},
    }
    if drivetrain.get('external_ratio') is None:
        b.provisional.append('external_ratio')

    # --- mechanisms -------------------------------------------------------------
    # With a body manifest the mechanisms come from the reviewed CAD assignment, and
    # `mechanisms` in the form is keyed by body name instead of by the built-in
    # lift/claw slots. The two are not mixed: a robot is described one way or the other.
    if manifest is not None:
        bodies, motors, actions, placement = build_imported(answers, manifest, controls, proposal,
                                                            b, wheels, free_rpm, profile['wheel_offset_z_m'],
                                                            layout, assembly)
        if b.problems:
            return None
        profile['bodies'] = bodies
        profile['motors'] = motors
        if placement and placement[2]:
            profile['collision_boxes'] = placement[2]
        control_form = answers.get('controls') or {}
        profile['controls'] = {
            'device': 'auto',
            'field_centric': False,
            'forward': {'axis': control_form.get('forward_axis', 'left_y'),
                        'invert': bool(control_form.get('forward_invert', True))},
            'strafe': {'axis': control_form.get('strafe_axis', 'left_x'),
                       'invert': bool(control_form.get('strafe_invert', False))},
            'turn': {'axis': control_form.get('turn_axis', 'right_x'),
                     'invert': bool(control_form.get('turn_invert', True))},
            'movement_curve': {'deadband': 0.04, 'exponent': 1.5, 'minimum_output': 0.04},
            'rotation_curve': {'deadband': 0.04, 'exponent': 1.7, 'minimum_output': 0.04},
            'actions': actions,
        }
        if meshes_dir:
            known = {'chassis', 'field'} | {f'wheel{i}' for i in range(len(wheels))}
            known.update(body['name'] for body in bodies)
            found = visual_meshes_from(meshes_dir, out_path, known, b)
            if b.problems:
                return None
            # The packed triangles are still in assembly coordinates. Each file is
            # placed so it lands where its body's parts were in the CAD: turned into the
            # robot frame, and offset by where that body's own frame sits.
            rotation, offsets = placement[0], placement[1]
            for mesh in found:
                where = offsets.get(mesh['body'])
                if where is None:
                    continue
                mesh['position_m'] = round3(where)
                mesh['rotation_deg'] = [round(v, 6) for v in rotation]
            profile['visual_meshes'] = found
            b.notes.append(f'{len(found)} packed mesh file(s) attached to '
                           f'{len({m["body"] for m in found})} bodies')
        profile['provisional'] = compact_provisional(b.provisional, b)
        profile['_setup'] = {'tool': VERSION,
                             'from_cad': (proposal or {}).get('source_file'),
                             'from_bodies': manifest.get('mapper'),
                             'from_program': bool(controls),
                             'notes': b.notes}
        return profile
    mechanisms = {}
    lift = mechanisms_in.get('lift')
    if lift:
        travel = lift.get('travel_m')
        if travel is None:
            b.problems.append('lift travel_m is required: measure floor to full height')
        rpm = CARTRIDGE_RPM.get(lift.get('cartridge')) or free_rpm
        mechanisms['lift'] = {
            'enabled': True,
            'motors': lift.get('motors') or 1,
            'cartridge_rpm': rpm,
            'gear_ratio': float(lift.get('gear_ratio') or 1.0),
            'spool_radius_m': float(lift.get('spool_radius_m') or 0.007112),
            'channels': int(lift.get('channels') or 1),
            'stage_multiplier': 1.0,
            'travel_m': travel or 0.3,
            'carriage_mass_kg': b.need(lift.get('carriage_mass_kg'), 1.0,
                                       'lift.carriage_mass_kg'),
            'efficiency': 0.8, 'damping_n_s_m': 6.0,
            'hold_kp_v_per_m': 31.0, 'hold_kd_v_per_m_s': 15.0,
            'position_m': [0.0, -0.06, round(height/2, 6)],
            'size_m': [0.12, 0.1, 0.14],
        }
        if lift.get('travel_m') is None:
            b.provisional.append('lift.travel_m')
    if (mechanisms_in.get('intake') or {}).get('motor'):
        b.notes.append('the intake motor supplies its button bindings only; roller geometry '
                       'is not derived from CAD, so no rollers block is written')
    claw = mechanisms_in.get('claw')
    if claw:
        rpm = CARTRIDGE_RPM.get(claw.get('cartridge')) or free_rpm
        pivot = None
        wanted = claw.get('pivot_from_proposal')
        if wanted:
            for candidate in (proposal or {}).get('pivot_candidates') or []:
                if sorted(candidate['component_ids']) == sorted(wanted):
                    pivot = candidate
                    break
            if pivot is None:
                b.problems.append(f'claw.pivot_from_proposal {wanted} is not one of the '
                                  'proposal\'s pivot candidates')
        low = claw.get('min_angle_deg')
        high = claw.get('max_angle_deg')
        if low is None or high is None:
            b.problems.append('claw min_angle_deg and max_angle_deg are required: a pivot '
                              'axis does not state how far it turns')
        mechanisms['claw'] = {
            'enabled': True,
            'motors': claw.get('motors') or 1,
            'cartridge_rpm': rpm,
            'gear_ratio': float(claw.get('gear_ratio') or 1.0),
            'mass_kg': b.need(claw.get('mass_kg'), 0.6, 'claw.mass_kg'),
            'efficiency': 0.8,
            'length_m': b.need(claw.get('length_m'), 0.12, 'claw.length_m'),
            'width_m': 0.15,
            'min_angle_deg': low if low is not None else -90.0,
            'max_angle_deg': high if high is not None else 10.0,
            'start_angle_deg': claw.get('start_angle_deg', low if low is not None else -90.0),
            'position_m': ([round(v, 6) for v in pivot['origin_m']] if pivot
                           else [0.0, round(length/2 - 0.05, 6), round(height/2, 6)]),
            'hold_force_n': float(claw.get('hold_force_n') or 60.0),
            'damping_nm_s': 0.35,
            'intake_reach_m': 0.125,
            'capacity': 1,
        }
        if pivot:
            b.notes.append(f'claw pivot placed on the {pivot["teeth"]}T coaxial gear pair '
                           f'{pivot["component_ids"]} from the CAD, axis '
                           f'({pivot["axis"][0]:+.3f} {pivot["axis"][1]:+.3f} '
                           f'{pivot["axis"][2]:+.3f})')
        else:
            b.provisional.append('claw.position_m')
    if mechanisms:
        profile['mechanisms'] = mechanisms

    # --- controls ---------------------------------------------------------------
    control_form = answers.get('controls') or {}
    roles = dict(bindings_to_roles(controls, mechanism_motors))
    for role, button in (answers.get('roles') or {}).items():
        if role.startswith('_') or not button:
            continue
        roles[role] = button
    missing = [r for r in ('lift_up', 'lift_down') if r not in roles] if lift else []
    missing += [r for r in ('claw_up', 'claw_down') if r not in roles] if claw else []
    if missing:
        b.problems.append('no button found for ' + ', '.join(missing) +
                          '; set them in the form\'s roles block')
    profile['controls'] = {
        'device': 'auto',
        'field_centric': False,
        'forward': {'axis': control_form.get('forward_axis', 'left_y'),
                    'invert': bool(control_form.get('forward_invert', True))},
        'strafe': {'axis': control_form.get('strafe_axis', 'left_x'),
                   'invert': bool(control_form.get('strafe_invert', False))},
        'turn': {'axis': control_form.get('turn_axis', 'right_x'),
                 'invert': bool(control_form.get('turn_invert', True))},
        'buttons': {role: button for role, button in sorted(roles.items())},
        'movement_curve': {'deadband': 0.04, 'exponent': 1.5, 'minimum_output': 0.04},
        'rotation_curve': {'deadband': 0.04, 'exponent': 1.7, 'minimum_output': 0.04},
    }
    if drive_ports:
        profile['_ports'] = {'drivetrain': drive_ports,
                             **{name: [p for m in (controls or {}).get('motors', [])
                                       if m['name'] in ([motor] if isinstance(motor, str) else motor)
                                       for p in m['ports']] or None
                                for name, motor in mechanism_motors.items()}}
    profile['provisional'] = compact_provisional(b.provisional, b)
    profile['_setup'] = {'tool': VERSION,
                         'from_cad': (proposal or {}).get('source_file'),
                         'from_program': bool(controls),
                         'notes': b.notes}
    return profile



# --------------------------------------------------------------------------- #
# Imported mechanisms: bodies, wiring and bindings
#
# Everything below turns a reviewed body manifest (tools/map-bodies.py) plus the
# program's own declarations (tools/parse-opcontrol.py) into the three parts of a
# profile that make a mechanism actually work: the body tree, the motors wired to
# it, and the buttons that reach it. Each of the three refuses rather than guesses,
# because a mechanism that loads and cannot move is the failure mode this whole
# pipeline exists to prevent.
# --------------------------------------------------------------------------- #
AXIS_VECTORS = {'+X': (1, 0, 0), '-X': (-1, 0, 0), '+Y': (0, 1, 0),
                '-Y': (0, -1, 0), '+Z': (0, 0, 1), '-Z': (0, 0, -1)}


def cross(a, b):
    return (a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0])


def frame_matrix(forward, up, b):
    """CAD axes to robot axes: +X right, +Y forward, +Z up.

    Which way the robot faces is a choice a person makes by looking at the CAD, not
    something geometry states, so it is asked for rather than inferred. The matrix
    is a signed permutation, which is why extents can be permuted rather than
    re-measured further down.
    """
    if forward not in AXIS_VECTORS or up not in AXIS_VECTORS:
        b.problems.append(f'frame axes must be one of {sorted(AXIS_VECTORS)}; got {forward!r} and {up!r}')
        return None
    f, u = AXIS_VECTORS[forward], AXIS_VECTORS[up]
    if sum(f[i]*u[i] for i in range(3)):
        b.problems.append(f'frame forward {forward} and up {up} are not perpendicular')
        return None
    right = cross(f, u)
    return [list(right), list(f), list(u)]


def to_robot(matrix, vector):
    return [sum(matrix[r][c] * vector[c] for c in range(3)) for r in range(3)]


def round3(vector, places=6):
    return [round(v, places) for v in vector]


def port_reversed(motor, port):
    """Is this port wired backwards?

    Teams state reversal three ways and a profile has to honour all of them: a
    negative port number in PROS, a trailing boolean in a VEXcode declaration, and
    a MotorGroup that reverses only some of its ports. Reading only the sign of the
    port loses the second and third, and a drivetrain with one wheel silently the
    right way round pulls to one side in a way nobody can find in the JSON.
    """
    return port < 0 or port in (motor.get('reversed_ports') or []) or bool(motor.get('reversed'))


SG1_LIMIT_M = 18 * .0254   # V5RC SG1: a Robot starts within 18 x 18 x 18 in


def import_checks(proposal, controls, b):
    """Warnings about the robot as imported, kept apart from what cannot be known."""
    envelope = (proposal or {}).get('envelope_m')
    if envelope:
        over = [f'{label} {size * 1000:.0f} mm' for label, size in zip(('x', 'y', 'z'), envelope)
                if size > SG1_LIMIT_M + .0005]
        if over:
            b.warnings.append('the CAD envelope ' + ' x '.join(f'{v * 1000:.0f}' for v in envelope)
                              + f' mm (CAD x, y, z) exceeds the 18 in (457 mm) starting size of SG1 in '
                              + ', '.join(over) + '. Established: the parts as exported span that much. '
                              'Not established: whether that is the starting pose (an arm exported raised '
                              'or a mechanism folded out adds to it). Next: measure the robot in its '
                              'starting configuration; over 18 in it cannot start a match. The simulator '
                              'does not enforce SG1, and a long robot may start against a wall')
        b.unknown.append('whether the CAD is in the starting configuration: the envelope covers every '
                         'part as exported, and a folded or expanded mechanism changes it')
    else:
        b.unknown.append('the robot\'s size: no CAD envelope, so SG1 (18 in start) was not checked')
    cad = (proposal or {}).get('motors')
    if cad is None or controls is None:
        b.unknown.append('whether every motor in the program is drawn in the CAD (needs both the '
                         'CAD proposal and the program)')
        return
    cad_by = {}
    unstated = 0
    for motor in cad:
        rpm = motor.get('free_rpm')
        if rpm is None:
            unstated += 1
        else:
            cad_by[rpm] = cad_by.get(rpm, 0) + 1
    code_by, code_names = {}, {}
    for motor in controls.get('motors', []):
        rpm = CARTRIDGE_RPM.get(motor.get('cartridge'))
        code_by[rpm] = code_by.get(rpm, 0) + len(motor.get('ports') or [])
        code_names.setdefault(rpm, []).append(motor['name'])
    declared = sum(code_by.values())
    if declared > len(cad):
        b.warnings.append(f'your program declares {declared} motor port(s) but the CAD draws '
                          f'{len(cad)} V5 motor(s); a declared motor is missing from the CAD. '
                          'Not established: which one (see "cannot establish" below). Next: add the '
                          'missing motor to the CAD, or confirm the extra declaration is not on the '
                          'robot; its mass and position are not in the model until it is drawn')
    for rpm, count in sorted(code_by.items(), key=lambda kv: kv[0] or 0):
        if rpm is None:
            continue
        drawn = cad_by.get(rpm, 0)
        if count > drawn + unstated:
            names = ', '.join(code_names[rpm])
            b.warnings.append(f'{count - drawn} {rpm} rpm motor(s) in your program have no {rpm} rpm '
                              f'motor in the CAD (program: {names}; CAD: {drawn}). Next: check those '
                              'motors are drawn, and that the CAD part names state their cartridges')
            b.unknown.append(f'which of {names} is the one not drawn: the CAD names a motor\'s '
                             'cartridge, not which variable drives it')
    if unstated:
        b.unknown.append(f'the cartridge of {unstated} CAD motor(s) whose part name does not state it')
    if declared < len(cad):
        b.warnings.append(f'the CAD draws {len(cad)} V5 motor(s) but your program declares {declared} '
                          'port(s); a drawn motor is driven by nothing in the program. Next: find the '
                          'file that declares it, or confirm the motor is unused; an undeclared motor '
                          'is mass in the model and moves nothing')


def stray_mechanism_motors(drive_pool, controls, claimed=None):
    """Motors left for the drivetrain that look like mechanism motors nobody listed:
    the program moves them with buttons and puts them on no drive side. `claimed`
    maps each mechanism to its listed motor(s), to name the likely owner."""
    problems = []
    for motor in drive_pool:
        bound = bindings_for(controls, motor['name']) if controls else []
        if motor.get('drive_side') or not bound:
            continue
        buttons = {binding['button'] for binding in bound}
        shown = '/'.join(sorted(b.upper() for b in buttons))
        owners = []
        for mechanism, named in (claimed or {}).items():
            names = [named] if isinstance(named, str) else list(named or [])
            if any(buttons & {binding['button'] for binding in bindings_for(controls, n)} for n in names):
                owners.append((mechanism, names))
        if len(owners) == 1:
            mechanism, names = owners[0]
            listed = ', '.join(f'"{n}"' for n in names + [motor['name']])
            problems.append(f'motor "{motor["name"]}" is left over for the drivetrain, but your program '
                            f'moves it with {shown}, like {mechanism}\'s motor. If both drive {mechanism}, '
                            f'list them together: mechanisms.{mechanism}.motor = [{listed}]')
        else:
            problems.append(f'motor "{motor["name"]}" is left over for the drivetrain, but your program '
                            f'moves it with {shown} and puts it on no drive side. If it drives a '
                            'mechanism, list it with that mechanism\'s other motors, e.g. '
                            f'"motor": ["<its other motor>", "{motor["name"]}"]')
    return problems


def motor_list(named, mechanism, b):
    """A mechanism's motor: one variable name, or a list of them for a mechanism several
    motors drive together (two arm motors, a MotorGroup written as separate motors)."""
    if named is None:
        return []
    if isinstance(named, str):
        return [named] if named.strip() else []
    if not isinstance(named, list) or not all(isinstance(n, str) and n.strip() for n in named):
        b.problems.append(f'mechanisms.{mechanism}.motor must be a variable name or a list of names, '
                          f'not {named!r}')
        return []
    if len(set(named)) != len(named):
        b.problems.append(f'mechanisms.{mechanism}.motor lists a motor twice: {named}')
    return list(dict.fromkeys(named))


def motor_named(controls, name):
    for motor in (controls or {}).get('motors', []):
        if motor['name'] == name:
            return motor
    return None


def bindings_for(controls, motor_name):
    return [binding for binding in (controls or {}).get('bindings', [])
            if binding['motor'] == motor_name]


def fitted_boxes(boxes, limit, grid_m=.06):
    """At most `limit` axis-aligned boxes covering the given ones, merging whichever
    pair adds the least empty volume. Parts are first pooled on `grid_m` cells,
    so a frame of hundreds of screws and channels is tractable in plain Python.
    Use smaller cells for contact-critical moving parts to avoid colliders that
    bridge empty space between nearby CAD components."""
    if grid_m <= 0:
        raise ValueError('collision fitting grid_m must be positive')
    pooled = {}
    for low, high in boxes:
        key = tuple(int(((low[a] + high[a]) / 2) // grid_m) for a in range(3))
        if key in pooled:
            a, b = pooled[key]
            pooled[key] = ([min(a[i], low[i]) for i in range(3)], [max(b[i], high[i]) for i in range(3)])
        else:
            pooled[key] = (list(low), list(high))
    boxes = list(pooled.values())

    def volume(box):
        return max((box[1][0] - box[0][0]) * (box[1][1] - box[0][1]) * (box[1][2] - box[0][2]), 0.)

    def union(a, b):
        return ([min(a[0][i], b[0][i]) for i in range(3)], [max(a[1][i], b[1][i]) for i in range(3)])
    while len(boxes) > limit:
        best = None
        for i in range(len(boxes)):
            for k in range(i + 1, len(boxes)):
                merged = union(boxes[i], boxes[k])
                cost = volume(merged) - volume(boxes[i]) - volume(boxes[k])
                if best is None or cost < best[0]:
                    best = (cost, i, k, merged)
        _, i, k, merged = best
        boxes = [b for n, b in enumerate(boxes) if n not in (i, k)] + [merged]
    return boxes


def triangle_samples(triangles, spacing_m):
    """Points covering every triangle (n x 3 x 3, metres) no farther apart than spacing_m."""
    import numpy as np
    triangles = np.asarray(triangles, dtype=float).reshape(-1, 3, 3)
    longest = np.max(np.linalg.norm(triangles - np.roll(triangles, 1, axis=1), axis=2), axis=1)
    steps = np.maximum(1, np.ceil(longest / spacing_m)).astype(int)
    points = []
    for n in np.unique(steps):
        group = triangles[steps == n]
        i, j = np.meshgrid(np.arange(n + 1), np.arange(n + 1), indexing='ij')
        keep = i + j <= n
        a, b = i[keep] / n, j[keep] / n
        weights = np.stack([1 - a - b, a, b], axis=1)           # k x 3
        points.append(np.einsum('kv,tvc->tkc', weights, group).reshape(-1, 3))
    return np.concatenate(points) if points else np.zeros((0, 3))


def surface_fitted_boxes(points_m, limit, cell_m=.005):
    """At most `limit` axis-aligned boxes covering a sampled CAD surface.

    `fitted_boxes` works from part bounding boxes, which for an angled plate or a
    V-shaped claw arm fill the open space between the arms. Here the surface itself
    is voxelised (cell_m), runs of cells are joined along x, and the pair whose
    union adds the least empty volume is merged until `limit` boxes remain, so an
    opening the CAD leaves free stays free unless the budget forces it shut."""
    import numpy as np
    points = np.asarray(points_m, dtype=float).reshape(-1, 3)
    if not len(points):
        return []
    cells = np.unique(np.floor(points / cell_m).astype(int), axis=0)
    lows, highs = [], []
    order = np.lexsort((cells[:, 0], cells[:, 1], cells[:, 2]))
    run = None
    for c in cells[order]:
        if run is not None and c[1] == run[1][1] and c[2] == run[1][2] and c[0] == run[1][0] + 1:
            run = (run[0], c)
            continue
        if run is not None:
            lows.append(run[0]); highs.append(run[1] + 1)
        run = (c, c)
    lows.append(run[0]); highs.append(run[1] + 1)
    low = np.array(lows, dtype=float) * cell_m
    high = np.array(highs, dtype=float) * cell_m
    filled = np.prod(high - low, axis=1)        # occupied volume each box stands for
    while len(low) > limit:
        ul = np.minimum(low[:, None, :], low[None, :, :])
        uh = np.maximum(high[:, None, :], high[None, :, :])
        cost = np.prod(uh - ul, axis=2) - filled[:, None] - filled[None, :]
        np.fill_diagonal(cost, np.inf)
        i, k = np.unravel_index(np.argmin(cost), cost.shape)
        keep = np.ones(len(low), dtype=bool); keep[[i, k]] = False
        merged_low, merged_high = np.minimum(low[i], low[k]), np.maximum(high[i], high[k])
        merged_fill = filled[i] + filled[k]
        low = np.vstack([low[keep], merged_low]); high = np.vstack([high[keep], merged_high])
        filled = np.append(filled[keep], merged_fill)
    return [(list(map(float, a)), list(map(float, b))) for a, b in zip(low, high)]


def surface_fitted_proxies(points_m, limit, cell_m=.005, frame=None):
    """Profile `collision_boxes` entries for a sampled surface, fitted in `frame`.

    `frame` is a 3x3 rotation whose rows are the fitting axes in body coordinates
    (for example a tilted claw's own plate directions). The boxes are axis-aligned
    in that frame and carry `rotation_deg` back to the body frame, so an angled arm
    is covered by boxes along its edges instead of a staircase across it."""
    import numpy as np
    R = np.eye(3) if frame is None else np.asarray(frame, dtype=float)
    local = np.asarray(points_m, dtype=float).reshape(-1, 3) @ R.T
    proxies = []
    rotation = None if frame is None else [round(v, 6) for v in euler_xyz(R.T.tolist())]
    for lo, hi in surface_fitted_boxes(local, limit, cell_m=cell_m):
        centre = R.T @ ((np.array(lo) + np.array(hi)) / 2)
        entry = {'size_m': round3([max(hi[a] - lo[a], .004) for a in range(3)]), 'position_m': round3(list(centre))}
        if rotation is not None and any(abs(v) > 1e-9 for v in rotation):
            entry['rotation_deg'] = rotation
        proxies.append(entry)
    return proxies


def euler_xyz(matrix):
    """MuJoCo's default intrinsic x-y-z Euler angles, in degrees, of a rotation matrix."""
    sy = max(-1., min(1., matrix[0][2]))
    b_angle = math.asin(sy)
    if abs(sy) < .999999:
        a = math.atan2(-matrix[1][2], matrix[2][2])
        c = math.atan2(-matrix[0][1], matrix[0][0])
    else:
        a, c = math.atan2(matrix[2][1], matrix[1][1]), 0.
    return [math.degrees(a), math.degrees(b_angle), math.degrees(c)]



X_DRIVE_WHEELS = ('front_left', 'front_right', 'rear_left', 'rear_right')


def wheel_form(drive_pool, wheels, b):
    """The setup form's `drivetrain.wheels` -- which program motor drives which
    corner of an X-drive -- applied to the drive motors, so the wiring can be stated
    in the form a team edits instead of in controls.json. A variable name such as
    FrontLeft is a hint and is never read as a position."""
    if not wheels:
        return drive_pool
    if not isinstance(wheels, dict) or set(wheels) != set(X_DRIVE_WHEELS):
        b.problems.append('drivetrain.wheels must name the motor at each of '
                          + ', '.join(X_DRIVE_WHEELS))
        return drive_pool
    names = {motor['name']: motor for motor in drive_pool}
    position_of = {}
    for position, name in wheels.items():
        if name not in names:
            b.problems.append(f'drivetrain.wheels.{position}: "{name}" is not one of the drive motors '
                              f'({", ".join(names) or "none"})')
        elif name in position_of:
            b.problems.append(f'drivetrain.wheels: "{name}" is named at both {position_of[name]} and {position}')
        else:
            position_of[name] = position
    return [dict(motor, wheel=position_of.get(motor['name'], motor.get('wheel'))) for motor in drive_pool]


def x_drive_port_order(drive_pool, report):
    """Keep explicit wheel-to-port wiring instead of silently sorting port numbers."""
    roles = {'front_left': 0, 'front_right': 1, 'rear_left': 2,
             'rear_right': 3, 'back_left': 2, 'back_right': 3}
    explicit = [motor for motor in drive_pool if motor.get('wheel') is not None]
    ports = [port for motor in drive_pool for port in motor['ports']]
    if not explicit:
        report.provisional.append('drivetrain.port_to_wheel')
        report.notes.append('X-drive ports were assigned to wheels in numeric order, which is a '
                            'guess: a program whose front-left motor is not its lowest port drives '
                            'the wrong corners. Name each corner\'s motor in setup.json '
                            'drivetrain.wheels (front_left, front_right, rear_left, rear_right)')
        return list(enumerate(sorted(ports)[:4]))
    if len(explicit) != len(drive_pool):
        report.problems.append('some X-drive motors name a wheel and others do not; '
                               'label all four front_left/front_right/rear_left/rear_right')
    ordered = {}
    for motor in explicit:
        role = motor.get('wheel')
        index = roles.get(role)
        if index is None or len(motor['ports']) != 1:
            report.problems.append(f'X-drive motor {motor["name"]} needs one port and a '
                                   'front_left/front_right/rear_left/rear_right wheel')
            continue
        if index in ordered:
            report.problems.append(f'two X-drive motors claim {role}')
        ordered[index] = motor['ports'][0]
    if len(ordered) != 4:
        report.problems.append('X-drive wiring must name all four wheel positions')
        return list(enumerate(sorted(ports)[:4]))
    report.notes.append('X-drive ports assigned to wheel positions explicitly by the team')
    return sorted(ordered.items())

def build_imported(answers, manifest, controls, proposal, b, wheels, free_rpm, wheel_offset_z=0.,
                   layout='x_drive', assembly=None):
    """The body tree, the motors wired to it, the bindings that reach it, and where
    each body's meshes go."""
    frame = answers.get('frame') or {}
    matrix = frame_matrix(frame.get('forward_axis_in_cad', '+Y'),
                          frame.get('up_axis_in_cad', '+Z'), b)
    if matrix is None:
        return None, None, None, None
    origin = (manifest.get('frame') or {}).get('origin_m') or [0, 0, 0]
    if (manifest.get('frame') or {}).get('origin_source', '').startswith('the assembly origin'):
        b.notes.append('the robot origin was taken from the assembly origin, not from the '
                       'drive-wheel centres; check the robot is not offset from its own zero')

    forms = answers.get('mechanisms') or {}
    manifest_bodies = {body['name']: body for body in manifest['bodies']}
    children = {}
    for body in manifest['bodies']:
        children.setdefault(body.get('parent', 'chassis'), []).append(body['name'])

    total_mass = answers.get('mass_kg')
    shares = manifest.get('mass_share') or {}
    absolute = {}   # body name -> its joint origin in robot metres

    bodies, motors, actions = [], [], []
    used_names = set()
    motor_owner = {}
    for body in manifest['bodies']:
        name = body['name']
        pivot_robot = to_robot(matrix, [body.get('pivot_m', [0, 0, 0])[a] - origin[a] for a in range(3)])
        # The manifest's origin is at wheel-axle height; the engine's chassis frame sits
        # wheel_offset_z above that plane's floor contact, i.e. the axles are at
        # wheel_offset_z in the chassis frame.
        pivot_robot[2] += wheel_offset_z
        if name == 'chassis':
            pivot_robot = [0., 0., 0.]
        absolute[name] = pivot_robot
        # chassis, the four drive wheels and anything else the engine already owns are
        # mesh and assignment targets, not entries in `bodies`.
        if name == 'chassis' or body['joint'] in ('fixed', 'builtin'):
            continue
        form = forms.get(name) or {}
        parent = body.get('parent', 'chassis')
        if parent != 'chassis' and parent not in absolute:
            b.problems.append(f'{name} is parented to {parent}, which the manifest lists after it; '
                              'order the manifest parents first')
            continue
        base = absolute.get(parent, [0, 0, 0]) if parent != 'chassis' else [0, 0, 0]

        rest = body.get('rest_rotation_deg') or [0, 0, 0]
        if any(rest) and children.get(name):
            # A rotated body turns the frame its own children hang in, and this
            # builder composes pivots as plain offsets in one frame. Rather than
            # emit a tree that is subtly wrong for every child, say so.
            b.problems.append(f'{name} has a rest rotation and also has children; that needs the '
                              'child pivots stated in the rotated frame, which this builder does '
                              'not do. Give the children their own rest rotations instead.')

        share = shares.get(name)
        measured_mass = form.get('mass_kg')
        if measured_mass is None:
            if total_mass is None or not share:
                b.problems.append(f'{name}: no mass. Weigh it, or weigh the whole robot so its '
                                  'share of the assembly volume can stand in')
                mass = .5
            else:
                mass = round(total_mass * share, 4)
                b.provisional.append(f'bodies.{name}.mass_kg')
                b.notes.append(f'{name} mass {mass:.3f} kg is {share:.1%} of the weighed total by '
                               'bounding-box volume, which is a share and not a weighing')
        else:
            mass = measured_mass

        extents = [abs(v) for v in to_robot(matrix, body.get('extents_m') or [.05, .05, .05])]
        extents = [max(v, .01) for v in extents]
        centroid = to_robot(matrix, [body.get('centroid_m', [0, 0, 0])[a] - body.get('pivot_m', [0, 0, 0])[a]
                                     for a in range(3)])
        bounds = body.get('bounds_m') or [[0, 0, 0], [0, 0, 0]]
        box_centre = to_robot(matrix, [(bounds[0][a] + bounds[1][a]) / 2 - body.get('pivot_m', [0, 0, 0])[a]
                                       for a in range(3)])

        entry = {
            'name': name, 'parent': parent, 'joint': body['joint'],
            'axis': round3(to_robot(matrix, body['axis'])),
            'pivot_m': round3([pivot_robot[a] - base[a] for a in range(3)]),
            'rest_rotation_deg': rest,
            'min': body['min'], 'max': body['max'],
            'start': body.get('start', body['min']),
            'mass_kg': mass,
            'com_offset_m': round3(centroid),
            'inertia_size_m': round3(extents),
            # One box around the whole body. It is a proxy and it is stated as one:
            # press V in the simulator to see it against the rendered parts before
            # trusting anything a mechanism collision decides.
            'collision_boxes': [{'size_m': round3(extents), 'position_m': round3(box_centre)}],
        }
        b.provisional.append(f'bodies.{name}.collision_boxes')
        # The reflected rotor inertia the simulator derives for this joint comes from
        # one figure for a V5 motor, implied by the drivetrain's own measured value.
        # It is the right order of magnitude and it is not this robot's measurement,
        # so every joint that leans on it says so at every run rather than letting one
        # guessed constant stand for all hardware.
        if body.get('command') and not body.get('reflected_inertia') and body.get('actuator') != 'pneumatic':
            b.provisional.append(f'bodies.{name}.reflected_inertia')
        for key in ('command', 'cartridge_rpm', 'efficiency', 'damping', 'hold',
                    'output_per_motor_rev', 'linked_to', 'link_ratio', 'actuator', 'pneumatic_force',
                    'continuous'):
            if body.get(key) is not None:
                entry[key] = body[key]
        if entry.get('actuator') == 'pneumatic':
            # A piston: no motor to wire, and buttons from the program's solenoid.
            for key in ('cartridge_rpm', 'output_per_motor_rev', 'efficiency'):
                entry.pop(key, None)
            if entry.get('pneumatic_force') is None:
                b.provisional.append(f'bodies.{name}.pneumatic_force')
            piston = form.get('piston')
            fired = [p for p in (controls or {}).get('piston_bindings', []) if p['piston'] == piston]
            declared = next((p for p in (controls or {}).get('pistons', []) if p['name'] == piston), None)
            if piston and declared is None:
                b.problems.append(f'{name}: your program declares no piston called "{piston}"')
            elif declared and str(declared.get('port', '')).upper() in tuple('ABCDEFGH'):
                # Team code's digital_out on this port then fires this body. Which way
                # the valve is plumbed is not in the CAD or the code: set(true) is taken
                # to extend the cylinder towards the joint's maximum, and said to be a guess.
                entry['adi_port'] = str(declared['port']).upper()
                b.provisional.append(f'bodies.{name}.adi_polarity')
                b.notes.append(f'{name}: team code fires it through 3-wire port {entry["adi_port"]} '
                               f'("{piston}"); set(true) is taken to extend it towards {body["max"]:g}, which '
                               'depends on how the valve is plumbed: check it on the robot')
            buttons = form.get('buttons') or {}
            if buttons.get('toggle'):
                actions.append({'action': entry['command'], 'buttons': [buttons['toggle']], 'toggle': True})
            for binding in ([] if buttons else fired):
                if binding['action'] == 'toggle':
                    actions.append({'action': entry['command'], 'buttons': [binding['button']], 'toggle': True})
                else:
                    actions.append({'action': entry['command'], 'buttons': [binding['button']],
                                    'value': 1 if binding['action'] == 'extend' else -1})
                b.notes.append(f'{name}: {binding["button"].upper()} {binding["action"]}s it, from your '
                               f'program\'s piston "{piston}"')
            if not any(a['action'] == entry['command'] for a in actions):
                b.problems.append(f'{name} is a piston but no button fires it; set mechanisms.{name}.piston '
                                  'to the solenoid\'s name in your program, or mechanisms.'
                                  f'{name}.buttons.toggle to a button')
            bodies.append(entry)
            continue

        # --- wiring ----------------------------------------------------------
        if entry.get('command'):
            # One mechanism, one or several motors. Teams write both shapes: a
            # MotorGroup of two, or two separately named motors that happen to move
            # together, so the form takes a name or a list of names.
            named = form.get('motor')
            motor_names = motor_list(named, name, b)
            if not motor_names:
                b.problems.append(unnamed_motor_problem(name))
            for motor_name in motor_names:
                other = motor_owner.get(motor_name)
                if other and other != name:
                    b.problems.append(f'motor "{motor_name}" is listed under both {other} and {name}; '
                                      'one motor drives one mechanism')
                motor_owner[motor_name] = name
            wired = []
            cartridges = set()
            for motor_name in motor_names:
                declared = motor_named(controls, motor_name)
                if declared is None:
                    b.problems.append(f'{name}: your program declares no motor called '
                                      f'"{motor_name}". Check the name, or paste the file that '
                                      'declares it')
                    continue
                if declared.get('cartridge'):
                    cartridges.add(declared['cartridge'])
                else:
                    b.problems.append(f'{name}: motor "{motor_name}" does not state a cartridge in '
                                      'your program; add the gearset or set it in the form')
                for index, port in enumerate(declared['ports']):
                    wire = motor_name if len(declared['ports']) == 1 else f'{motor_name}{index + 1}'
                    if wire in used_names:
                        b.problems.append(f'two motors would be called "{wire}"')
                    used_names.add(wire)
                    wired.append((wire, port, port_reversed(declared, port)))
            if len(cartridges) > 1:
                b.problems.append(f'{name} is driven by motors with different cartridges '
                                  f'{sorted(cartridges)}; geared together they would fight')
            elif cartridges:
                entry['cartridge_rpm'] = CARTRIDGE_RPM[next(iter(cartridges))]
            stated = body.get('motors')
            if wired and isinstance(stated, int) and stated != len(wired):
                listed = ', '.join(f'"{m}"' for m in motor_names)
                b.problems.append(f'{name}: the assignment file says {stated} motor(s) drive it, but '
                                  f'the form names {listed}, which is {len(wired)} port(s). For a '
                                  'mechanism with several motors list every one, e.g. '
                                  f'"motor": ["{name}_left", "{name}_right"]; any motor left out '
                                  'would otherwise be counted as a drive motor')
            if wired:
                entry['motors'] = len(wired)
                for wire, port, reverse in wired:
                    motors.append({'name': wire, 'assignment': name, 'port': abs(port),
                                   'reversed': reverse,
                                   'cartridge_rpm': entry.get('cartridge_rpm', free_rpm)})

            # --- bindings ------------------------------------------------------
            command = entry['command']
            buttons = form.get('buttons') or {}
            keys = form.get('keys') or {}
            if buttons.get('up') or buttons.get('down'):
                for direction, value in (('up', 1), ('down', -1)):
                    if buttons.get(direction):
                        binding = {'action': command, 'buttons': [buttons[direction]], 'value': value}
                        if keys.get(direction):
                            binding['key'] = keys[direction]
                        actions.append(binding)
            elif motor_names:
                # Nothing stated, so take what the program does. This is a proposal
                # being adopted, and it is said out loud, because a program that
                # moves a motor on R1 has not told anyone that R1 means "up".
                for motor_name in motor_names:
                    for binding in bindings_for(controls, motor_name):
                        if binding.get('combination'):
                            continue   # Chords are poses; they are set in the form.
                        if any(a['action'] == command and a['buttons'] == [binding['button']]
                               for a in actions):
                            continue
                        actions.append({'action': command, 'buttons': [binding['button']],
                                        'value': 1 if binding['direction'] > 0 else -1})
                        b.notes.append(f'{name}: {binding["button"].upper()} taken from your '
                                       f'program, which moves "{motor_name}" '
                                       f'{"forward" if binding["direction"] > 0 else "backward"} on it')
            if not any(action['action'] == command for action in actions):
                b.problems.append(f'{name}: no button reaches it. Set mechanisms.{name}.buttons, '
                                  'or bind the motor to a button in your program')
            for preset in form.get('presets') or []:
                chord = preset.get('buttons') or []
                if len(chord) < 1:
                    b.problems.append(f'{name}: a preset needs the buttons that call it')
                    continue
                if preset.get('target') is None:
                    b.problems.append(f'{name}: preset on {"+".join(chord)} has no target pose')
                    continue
                actions.append({'action': command, 'buttons': chord, 'latch': True,
                                'target': preset['target']})
        bodies.append(entry)

    # --- the drivetrain gets whatever the mechanisms did not claim -------------
    claimed = set()
    for body in manifest['bodies']:
        named = (forms.get(body['name']) or {}).get('motor')
        claimed.update([named] if isinstance(named, str) else (named or []))
    drive_pool = [motor for motor in (controls or {}).get('motors', [])
                  if motor['name'] not in claimed]
    drive_ports = [port for motor in drive_pool for port in motor['ports']]
    if controls and layout == 'x_drive' and len(drive_ports) != 4:
        b.problems.append(f'{len(drive_ports)} motor(s) are left over for the drivetrain after the '
                          'mechanisms have taken theirs, and an X-drive needs exactly four; say '
                          'which motors drive which mechanism')
    # Whatever is left over is the drivetrain, and it has to look like one. Four
    # motors that disagree about their cartridge are not a drivetrain, and neither
    # are four whose cartridge is not the one the rest of the profile was built
    # around: the free speed, the stall torque and the motor law all follow from it.
    drive_cartridges = {motor.get('cartridge') for motor in drive_pool}
    # A motor the program moves with buttons and that has no drive side is almost
    # always a mechanism motor nobody listed: name it, rather than leave a team to
    # work out why the drivetrain suddenly has the wrong cartridge.
    claimed_by = {body['name']: (forms.get(body['name']) or {}).get('motor') for body in manifest['bodies']
                  if (forms.get(body['name']) or {}).get('motor')}
    for problem in stray_mechanism_motors(drive_pool, controls, claimed_by):
        if problem not in b.problems:
            b.problems.append(problem)
    if len(drive_cartridges) > 1:
        listed = ', '.join(f'{motor["name"]} ({motor.get("cartridge")})' for motor in drive_pool)
        b.problems.append(f'the motors left for the drivetrain state different cartridges '
                          f'{sorted(c for c in drive_cartridges if c)}: {listed}; four wheels geared '
                          'together cannot run at two speeds')
    stated = next(iter(drive_cartridges), None) if len(drive_cartridges) == 1 else None
    if stated and CARTRIDGE_RPM[stated] != free_rpm:
        b.problems.append(f'the drivetrain motors left over are {stated} '
                          f'({CARTRIDGE_RPM[stated]} rpm), but this profile is built around '
                          f'{free_rpm:g} rpm. Either the wrong motors are left over, or '
                          'drivetrain.cartridge in the form is wrong')
    port_motor = {port: motor for motor in drive_pool for port in motor['ports']}
    # Reversal is copied for a mechanism motor and deliberately NOT for a drive one.
    # A program reverses the right-hand wheels because they are bolted on mirrored,
    # and the simulator already knows that: each wheel's rolling direction comes from
    # the axle direction measured in the CAD. Copying the program's flag on top of
    # the geometry would reverse those wheels twice and the robot would drive into
    # itself. Which wheels really are wired backwards is not in the CAD and not in
    # the program either -- it shows up as a robot that pulls to one side when you
    # drive it -- so it is left alone and named as provisional.
    reversed_in_program = [port for port in sorted(drive_ports)
                           if port_reversed(port_motor.get(port, {}), port)]
    if reversed_in_program:
        b.provisional.append('drivetrain.reversed')
        b.notes.append(f'your program reverses drive ports {reversed_in_program}, which is how a '
                       'mirrored motor is made to run forward. The simulator takes wheel direction '
                       'from the CAD axle placements instead, so that flag is not copied; if the '
                       'robot pulls to one side when you drive it, set reversed on that wheel by hand')
    if layout == 'tank':
        # Each side's motors go on that side's wheels. Where wheels share a chain the
        # motors all sit on the chain's first wheel, which is where the torque enters.
        form = answers.get('drivetrain') or {}
        side_of = {}
        for motor in drive_pool:
            side = motor.get('drive_side')
            if motor['name'] in (form.get('left_motors') or []):
                side = 'left'
            elif motor['name'] in (form.get('right_motors') or []):
                side = 'right'
            side_of[motor['name']] = side
        for side, test in (('left', lambda w: w['x_m'] < 0), ('right', lambda w: w['x_m'] >= 0)):
            members = [i for i, w in enumerate(wheels) if test(w)]
            roots = [i for i in members if wheels[i].get('coupled_to', -1) < 0]
            ports = [p for m in drive_pool if side_of.get(m['name']) == side for p in m['ports']]
            if not members:
                b.problems.append(f'no {side} wheels; a tank needs wheels on both sides')
                continue
            if not ports:
                b.problems.append(f'no {side} drive motors in your program; name them in '
                                  f'drivetrain.{side}_motors in the setup form')
                continue
            if len(roots) > 1 and len(ports) % len(roots):
                b.problems.append(f'{len(ports)} {side} motor(s) cannot be shared evenly over {len(roots)} '
                                  'independent wheels; chain the wheels or say which motor drives which')
                continue
            for index, port in enumerate(sorted(ports)):
                source = port_motor.get(port, {})
                wheel = roots[index % len(roots)]
                motors.append({'name': f'{side}{index + 1}', 'assignment': f'wheel{wheel}', 'port': abs(port),
                               'reversed': False,
                               'cartridge_rpm': CARTRIDGE_RPM.get(source.get('cartridge'), free_rpm)})
        unsided = [m['name'] for m in drive_pool if side_of.get(m['name']) not in ('left', 'right')]
        if unsided:
            b.problems.append(f'drive motor(s) {unsided} are on neither side; set drivetrain.left_motors '
                              'and right_motors in the setup form')
    else:
        drive_pool = wheel_form(drive_pool, (answers.get('drivetrain') or {}).get('wheels'), b)
        for index, port in x_drive_port_order(drive_pool, b):
            source = port_motor.get(port, {})
            motors.append({'name': f'drive{index}', 'assignment': f'wheel{index}', 'port': abs(port),
                           'reversed': False,
                           'cartridge_rpm': CARTRIDGE_RPM.get(source.get('cartridge'), free_rpm)})

    ports_seen = {}
    for motor in motors:
        if motor['port'] in ports_seen:
            b.problems.append(f'port {motor["port"]} is wired to both "{ports_seen[motor["port"]]}" '
                              f'and "{motor["name"]}"; one smart port carries one device')
        ports_seen[motor['port']] = motor['name']
    # Where each body's packed meshes go: assembly point P lands at
    # R (P - origin) + (0, 0, wheel_offset_z) in the chassis frame, less the body's own
    # frame position there.
    anchor = to_robot(matrix, [-v for v in origin])
    anchor[2] += wheel_offset_z
    where = {name: absolute.get(name, [0., 0., 0.]) for name in absolute}
    for index, wheel in enumerate(wheels):
        where[f'wheel{index}'] = [wheel['x_m'], wheel['y_m'], wheel_offset_z]
    offsets = {name: [anchor[a] - position[a] for a in range(3)] for name, position in where.items()}
    offsets['chassis'] = anchor
    # With the assembly to hand, each body collides as a few boxes fitted to its own
    # parts rather than one box around all of them, which is the difference between
    # an intake roller that reaches a piece and a slab that shoves it.
    if assembly is not None:
        parts = {c['id']: c['bounds_m'] for c in assembly['components']}
        by_name = {entry['name']: entry for entry in bodies}

        def local(box, body):
            corners = [to_robot(matrix, [box[k >> a & 1][a] for a in range(3)]) for k in range(8)]
            low = [min(c[a] for c in corners) + offsets[body][a] for a in range(3)]
            high = [max(c[a] for c in corners) + offsets[body][a] for a in range(3)]
            return low, high
        chassis_boxes = []
        floor = wheel_offset_z - (proposal or {}).get('drivetrain', {}).get('wheel_radius_m', .04) + .008
        for body in manifest['bodies']:
            name = body['name']
            members = [parts[c] for c in body.get('components', []) if c in parts]
            if not members or name.startswith('wheel') and body['joint'] == 'builtin':
                continue
            fitted = [local(box, name) for box in fitted_boxes(members, 16 if name == 'chassis' else 8)]
            proxies = []
            for low, high in fitted:
                if name == 'chassis':
                    low[2] = max(low[2], floor)    # never below the tiles: the wheels carry it
                size = [max(high[a] - low[a], .004) for a in range(3)]
                if high[2] - low[2] < .004:
                    continue
                proxies.append({'size_m': round3(size), 'position_m': round3([(low[a] + high[a]) / 2 for a in range(3)])})
            if name == 'chassis':
                chassis_boxes = proxies
            elif name in by_name and proxies:
                by_name[name]['collision_boxes'] = proxies
        if chassis_boxes:
            b.notes.append(f'the frame collides as {len(chassis_boxes)} boxes fitted to its parts, all clear of the tiles')
        return bodies, motors, actions, (euler_xyz(matrix), offsets, chassis_boxes)
    return bodies, motors, actions, (euler_xyz(matrix), offsets, [])

def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--template', type=Path, help='write a blank setup form and exit')
    parser.add_argument('--answers', type=Path, help='the filled-in setup form')
    parser.add_argument('--proposal', type=Path, help='propose-mechanisms.py output')
    parser.add_argument('--controls', type=Path, help='parse-opcontrol.py output')
    parser.add_argument('--bodies', type=Path, help='map-bodies.py manifest: the reviewed '
                        'component-to-body assignment and its joints')
    parser.add_argument('--meshes', type=Path, help='pack-cad-meshes.py output directory, inside '
                        'the profile directory; attaches per-body render meshes')
    parser.add_argument('--assembly', type=Path, help='the converted assembly.json; with --bodies, fits '
                        'collision boxes to each body\'s own parts')
    parser.add_argument('--out', type=Path, help='profile to write')
    args = parser.parse_args()

    if args.template:
        if args.template.exists():
            raise SystemExit(f'{args.template} exists; choose a new filename')
        manifest = load(args.bodies) if args.bodies else None
        form = bodies_template(manifest, load(args.controls)) if manifest else TEMPLATE
        args.template.write_text(json.dumps(form, indent=2) + '\n')
        print(f'blank setup form written to {args.template}'
              + (f', with {len(form["mechanisms"])} mechanism(s) keyed by the body names in {args.bodies}'
                 if manifest else ''))
        print('Fill in mass_kg, the drivetrain ratio, and each mechanism\'s travel and angles.')
        return 0
    if not args.answers:
        raise SystemExit('give --answers a filled-in form, or --template to write one')

    state = Build()
    if args.meshes and not args.out:
        raise SystemExit('--meshes needs --out, because mesh paths are written relative to the profile')
    profile = build(load(args.answers), load(args.proposal), load(args.controls), state,
                    load(args.bodies), args.meshes, args.out, load(args.assembly))
    print(VERSION)
    for note in state.notes:
        print(f'  note: {note}')
    if profile is not None and profile['provisional']:
        print('  provisional (printed by the simulator at every run): '
              + ' '.join(profile['provisional']))
        print(f'    {len(profile["provisional"])} value(s) above are guesses, shares or readings from CAD or '
              'code, not measurements. Next: give each measured value in setup.json or assignments.json '
              '(docs/IMPORT_YOUR_ROBOT.md "The measurements"; docs/TEAM_PHYSICAL_MEASUREMENTS.md for '
              'how) and rebuild; or record that a person accepted them with robot-package.py seal '
              '--accept-review. Until then the simulator is not evidence about the real robot')
    for warning in state.warnings:
        print(f'  warning: {warning}')
    for unknown in state.unknown:
        print(f'  cannot establish: {unknown}')
    if state.problems:
        print('\nthis form is not complete enough to build a profile:')
        for problem in dict.fromkeys(state.problems):
            print(f'  - {problem}')
        return 1
    if args.out:
        if args.out.exists():
            raise SystemExit(f'{args.out} exists; choose a new filename')
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(profile, indent=2) + '\n')
        print(f'\nprofile written to {args.out}')
        print(f'check it loads:  ./build/vex-sim-headless {args.out} idle 1')
    else:
        print(json.dumps(profile, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
