"""Import-pipeline regression: program parsing, the setup form, and refusals.

Covers tools/parse-opcontrol.py and tools/setup-robot.py end to end on synthetic
inputs; no private CAD and no network are required. When the native binary has been
built, the generated profile is additionally loaded and driven, because a profile
that validates but cannot move is not a working import.
"""
import importlib.util
import json
import math
import subprocess
from pathlib import Path
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def load_tool(filename, name):
    spec = importlib.util.spec_from_file_location(name, ROOT/'tools'/filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


OP = load_tool('parse-opcontrol.py', 'opcontrol')
SETUP = load_tool('setup-robot.py', 'setup')

failures = []


def check(condition, why):
    if not condition:
        failures.append(why)
        print(f'FAIL {why}')
    return condition


# Contact-critical CAD parts need a fine fitting grid. The default coarse grid
# pools these neighboring rails into one box across the empty claw gap.
separate_parts = [([0, 0, 0], [.005, .005, .005]),
                  ([.035, 0, 0], [.04, .005, .005])]
coarse = SETUP.fitted_boxes(separate_parts, 2)
fine = SETUP.fitted_boxes(separate_parts, 2, grid_m=.02)
check(len(coarse) == 1 and len(fine) == 2,
      'fine collision fitting keeps nearby CAD parts separate')
check(all(not (low[0] < .02 < high[0]) for low, high in fine),
      'fine collision fitting leaves the physical gap free')


PROGRAM = '''
pros::MotorGroup leftDrive({-1, 2}, pros::MotorGears::blue);
pros::MotorGroup rightDrive({3, -4}, pros::MotorGears::blue);
pros::Motor lift(11, pros::E_MOTOR_GEARSET_18, false);
pros::Motor claw(-8, pros::MotorGears::green);
pros::Motor intake(9, pros::MotorGears::blue);
void opcontrol() {
  while (true) {
    leftDrive.move(master.get_analog(ANALOG_LEFT_Y));
    if (master.get_digital(DIGITAL_R1)) { lift.move(127); }
    else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) { lift.move(-127); }
    if (master.get_digital(DIGITAL_L1)) claw.move(90);
    else if (master.get_digital(DIGITAL_L2)) claw.move(-90);
    if (master.get_digital(DIGITAL_Y)) intake.move(127);
    if (master.get_digital(DIGITAL_B)) intake.move(-127);
  }
}
'''

# --- the program parser -------------------------------------------------------
parsed = OP.parse(PROGRAM)
motors = {m['name']: m for m in parsed['motors']}
check(motors['lift']['ports'] == [11], 'a motor port is read from the declaration')
check(motors['lift']['free_rpm'] == 200, 'GEARSET_18 is a green 200 rpm cartridge')
check(motors['intake']['free_rpm'] == 600, 'MotorGears::blue is 600 rpm')
check(motors['claw']['ports'] == [8] and motors['claw']['reversed'],
      'a negative port is read as reversed, on the absolute port number')
check(motors['leftDrive']['ports'] == [1, 2], 'a motor group lists all its ports')
check(motors['leftDrive']['free_rpm'] == 600, 'a group cartridge is read from its tail')
bindings = {(b['button'], b['direction']): b['motor'] for b in parsed['bindings']}
check(bindings.get(('r1', 1)) == 'lift' and bindings.get(('r2', -1)) == 'lift',
      'R1/R2 are read as lift up and down')
check(bindings.get(('l1', 1)) == 'claw' and bindings.get(('l2', -1)) == 'claw',
      'L1/L2 are read as claw either way')
check(bindings.get(('y', 1)) == 'intake' and bindings.get(('b', -1)) == 'intake',
      'single-clause buttons bind too, not only if/else chains')
check('left_y' in parsed['axes'], 'a stick axis is recognised')

# --- the parser reports what it cannot read ----------------------------------
vague = OP.parse('pros::Motor lift(11);\nif (master.get_digital(DIGITAL_R1)) mystery.move(127);')
check(any('does not state a cartridge' in p for p in vague['problems']),
      'a motor with no cartridge is reported')
check(any('not a declared motor' in p for p in vague['problems']),
      'a button driving an unknown name is reported, not silently dropped')
check(not OP.parse('int main(){}')['motors'], 'a file with no motors yields no motors')
check(any('no motor declarations' in p for p in OP.parse('int main(){}')['problems']),
      'a file with no motors says so')

# --- comments must not contribute bindings -----------------------------------
commented = OP.parse('pros::Motor lift(11, pros::MotorGears::green);\n'
                     '// if (master.get_digital(DIGITAL_X)) lift.move(127);\n'
                     '/* if (master.get_digital(DIGITAL_A)) lift.move(-127); */\n')
check(not commented['bindings'], 'commented-out code does not become a binding')

# --- the setup form -----------------------------------------------------------
d = 1/math.sqrt(2)
PROPOSAL = {
    'source_file': 'synthetic.step',
    'envelope_m': [0.40, 0.44, 0.47],
    'drivetrain': {'count': 4, 'layout': 'x_drive', 'wheel_radius_m': 0.04127,
                   # deliberately out of FL/FR/RL/RR order, as CAD order is arbitrary
                   'centres_m': [[0.11, -0.13, .041], [-0.11, 0.13, .041],
                                 [0.11, 0.13, .041], [-0.11, -0.13, .041]],
                   'axles': [[d, d, 0], [d, d, 0], [d, -d, 0], [d, -d, 0]]},
    'pivot_candidates': [{'teeth': 60, 'count': 2, 'axis': [1, 0, 0],
                          'origin_m': [-0.0017, 0.0979, 0.1862], 'span_m': 0.1656,
                          'component_ids': [267, 295]}],
}


def answers(**overrides):
    form = json.loads(json.dumps(SETUP.TEMPLATE))
    form['mass_kg'] = 8.0
    form['drivetrain'].update({'cartridge': 'blue', 'external_ratio': 2.0, 'motors': 4})
    form['mechanisms']['lift'].update({'motor': 'lift', 'cartridge': 'green', 'travel_m': 0.64,
                                       'carriage_mass_kg': 2.0, 'channels': 2, 'motors': 2})
    form['mechanisms']['intake'].update({'motor': 'intake'})
    form['mechanisms']['claw'].update({'motor': 'claw', 'cartridge': 'green', 'gear_ratio': 0.2,
                                       'pivot_from_proposal': [267, 295], 'min_angle_deg': -90,
                                       'max_angle_deg': 10, 'start_angle_deg': -90,
                                       'length_m': 0.129})
    for key, value in overrides.items():
        form[key] = value
    return form


def build(form=None, proposal=PROPOSAL, controls=parsed):
    state = SETUP.Build()
    profile = SETUP.build(form if form is not None else answers(), proposal, controls, state)
    return profile, state


profile, state = build()
if check(profile is not None, f'a filled form builds a profile, problems={state.problems}'):
    check(not state.problems, f'a filled form raises no problems, got {state.problems}')
    quadrants = [(w['y_m'] > 0, w['x_m'] < 0) for w in profile['wheels']]
    check(quadrants == [(True, True), (True, False), (False, True), (False, False)],
          f'wheels are ordered front-left, front-right, rear-left, rear-right, got {quadrants}')
    # Either mirror of an X-drive is valid, so the invariant is that each diagonal
    # shares a drive direction and the two diagonals are 90 degrees apart.
    fl, fr, rl, rr = (w['drive_angle_deg'] for w in profile['wheels'])
    check(fl == rr and fr == rl and abs(abs(fl-fr)-90) < 1e-6,
          f'each diagonal shares a drive direction, 90 degrees from the other, got '
          f'{[fl, fr, rl, rr]}')
    # And they must be the rolling direction, not the axle direction they came from.
    check(fl == 135.0, f'drive angle is perpendicular to the (+.707,+.707) axle, got {fl}')
    check(abs(profile['wheel_radius_m']-0.04127) < 1e-9, 'wheel radius comes from the proposal')
    check(profile['free_speed_rpm'] == 600, 'a blue drivetrain cartridge is 600 rpm')
    check(profile['external_ratio'] == 2.0, 'the external ratio is taken from the form')
    check(profile['mechanisms']['claw']['position_m'][1] == 0.0979,
          'the claw pivot is placed on the chosen CAD gear pair')
    check(profile['mechanisms']['lift']['travel_m'] == 0.64, 'lift travel comes from the form')
    check(profile['controls']['buttons']['lift_up'] == 'r1' and
          profile['controls']['buttons']['claw_down'] == 'l2',
          'buttons are derived from the program bindings')
    check(profile['controls']['buttons'].get('eject') == 'b',
          'an intake motor named in the form maps eject to its reverse button')
    check('height_m' in profile['provisional'],
          'an unmeasured drive-base height is recorded as provisional')
    check(profile['height_m'] < 0.2,
          f'the chassis box is the drive base, not the {PROPOSAL["envelope_m"][2]} m envelope')
    # The wheels must reach the floor while the chassis box clears it.
    floor_to_origin = profile['wheel_radius_m'] - profile['wheel_offset_z_m']
    check(abs(profile['start_z_m']-floor_to_origin) < 1e-6,
          'the chassis starts at the height that puts the wheels on the floor')
    check(profile['start_z_m']-profile['height_m']/2 > 0,
          'the chassis box bottom clears the tiles')

# --- refusals ----------------------------------------------------------------
_, state = build(form=json.loads(json.dumps(SETUP.TEMPLATE)))
check(any('cartridge' in p for p in state.problems),
      'a blank form is refused rather than filled with guesses')

form = answers()
form['mechanisms']['lift']['travel_m'] = None
_, state = build(form=form)
check(any('travel_m is required' in p for p in state.problems),
      'a lift with no measured travel is refused')

form = answers()
form['mechanisms']['claw']['min_angle_deg'] = None
_, state = build(form=form)
check(any('min_angle_deg and max_angle_deg are required' in p for p in state.problems),
      'a claw with no measured travel is refused: an axis does not state its range')

form = answers()
form['mechanisms']['claw']['pivot_from_proposal'] = [1, 2]
_, state = build(form=form)
check(any('not one of the proposal' in p for p in state.problems),
      'a pivot that is not in the proposal is refused')

bad = json.loads(json.dumps(PROPOSAL))
bad['drivetrain']['centres_m'] = [[0.11, 0.13, .04]]*4
_, state = build(proposal=bad)
check(any('four different quadrants' in p for p in state.problems),
      'four wheels stacked in one quadrant are refused')

_, state = build(proposal={'envelope_m': [0.4, 0.44, 0.47]})
check(any('wheel radius unknown' in p or 'drivetrain type unknown' in p for p in state.problems),
      'a proposal with no drivetrain is refused')

# --- the cartridge comes from the program when the form is silent ------------
form = answers()
form['drivetrain']['cartridge'] = None
profile, state = build(form=form)
if check(profile is not None, f'a silent cartridge is filled from the program, {state.problems}'):
    check(profile['free_speed_rpm'] == 600,
          'the drivetrain cartridge is read from the program motors that no mechanism claims')
    check(any('read from your program' in n for n in state.notes),
          'taking the cartridge from the program is stated, not silent')

# --- the generated profile has to actually load and drive --------------------
binary = ROOT/'build/vex-sim-headless'
if binary.exists():
    profile, _ = build()
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory)/'robot.json'
        path.write_text(json.dumps(profile, indent=2))
        result = subprocess.run([str(binary), str(path), 'forward', '2'],
                                capture_output=True, text=True, timeout=120)
        check(result.returncode == 0,
              f'the generated profile loads and runs: {result.stderr.strip()[:200]}')
        moved = 0.
        for line in result.stdout.splitlines():
            if line.startswith('time='):
                moved = abs(float(line.split('y=')[1].split('m')[0]))
        print(f'  generated profile drove {moved:.3f} m forward in 2 s')
        check(moved > 0.5, f'the generated profile actually drives, moved {moved:.4f} m')
        check('provisional parameters:' in result.stdout,
              'the simulator prints the provisional list the form left unmeasured')
else:
    print('  build/vex-sim-headless not built; skipping the load-and-drive check')

if failures:
    print(f'\n{len(failures)} import-pipeline test(s) failed')
    raise SystemExit(1)
print('\nPASS: program parsing, setup form, refusals, and a profile that loads and drives')
