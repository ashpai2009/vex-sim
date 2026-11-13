"""Two whole robots, imported from clean packages, driven, and reloaded.

Neither robot is a lift-and-claw, which is the point: the simulator's built-in
mechanism is the 1516X's, and an import pipeline that only works for robots shaped
like that one has not been proved at all.

  Scoop   a cascade slide carrying an arm that hangs off it -- a joint on a joint
  Tipper  a yaw turret carrying a tilting hopper -- a rotating parent, which is
          the case a pivot offset gets wrong silently

Everything is synthetic: the assemblies are built here from real VEX catalogue
names, so this runs on a clean checkout with nobody's private CAD. The 1516X
profile is loaded at the end unchanged, because the pipeline is not allowed to
cost the one robot that is actually calibrated.

    python3 tests/import_end_to_end_tests.py [path/to/vex-sim-headless]
"""
import json
import math
import os
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT / 'tools'
failures = []


def check(condition, why):
    if not condition:
        failures.append(why)
    print(('PASS ' if condition else 'FAIL ') + why)
    return condition


def run(command, expect=0, where=None):
    """expect=None accepts any exit code, for a tool whose refusals are its report."""
    result = subprocess.run([str(c) for c in command], capture_output=True, text=True, cwd=where)
    if expect is not None and result.returncode != expect:
        print(f'  --- {" ".join(str(c) for c in command)} exited {result.returncode}, '
              f'expected {expect} ---')
        print((result.stdout or '') + (result.stderr or ''))
    return result


# --------------------------------------------------------------------------- #
# synthetic assemblies, from the real VEX catalogue names the proposer reads
# --------------------------------------------------------------------------- #
OMNI = '3.25" Anti-Static Omni-Directional Wheel (260mm Travel) (276-8026)'
MOTOR6 = 'V5 Smart Motor (6:1) (276-4840)'
MOTOR18 = 'V5 Smart Motor (18:1) (276-4840)'
MOTOR36 = 'V5 Smart Motor (36:1) (276-4840)'
GEAR60 = '60T High Strength Gear V2 (276-7748)'
CHANNEL = '1 x 2 x 1 x 16 Aluminum C-Channel (276-2289)'
BEARING = 'Flat Bearing (276-1209)'


def frame_for(axle):
    up = (1., 0., 0.) if abs(axle[2]) > .9 else (0., 0., 1.)
    y = [up[1]*axle[2]-up[2]*axle[1], up[2]*axle[0]-up[0]*axle[2], up[0]*axle[1]-up[1]*axle[0]]
    length = math.sqrt(sum(v*v for v in y)) or 1
    y = [v/length for v in y]
    z = [axle[1]*y[2]-axle[2]*y[1], axle[2]*y[0]-axle[0]*y[2], axle[0]*y[1]-axle[1]*y[0]]
    return [tuple(axle), tuple(y), tuple(z)]


class Builder:
    def __init__(self):
        self.components = []

    def add(self, name, position, axes=None, size=.03):
        axes = axes or [(1., 0., 0.), (0., 1., 0.), (0., 0., 1.)]
        transform = [[axes[c][r] for c in range(3)] + [position[r]*1000] for r in range(3)]
        transform.append([0., 0., 0., 1.])
        half = size / 2
        self.components.append({
            'id': len(self.components), 'name': name, 'path': ['Robot', name], 'triangles': 200,
            'bounds_m': [[p - half for p in position], [p + half for p in position]],
            'transform_mm': transform})
        return len(self.components) - 1

    def wheels(self, reach, motor):
        # The roller direction must be perpendicular to the radius or the wheels
        # roll straight at the robot's own centre and it cannot turn at all.
        # Returned in the model's own FL/FR/RL/RR order so the manifest can put each
        # wheel's geometry on the wheel body that actually spins.
        placed = []
        for x, y, axle in ((-reach, reach, (1, -1, 0)), (reach, reach, (1, 1, 0)),
                           (-reach, -reach, (1, 1, 0)), (reach, -reach, (1, -1, 0))):
            unit = [v / math.sqrt(2) for v in axle]
            placed.append(self.add(OMNI, (x, y, .04138), frame_for(unit), .0826))
            self.add(motor, (x * .65, y * .65, .06))
        return placed

    def write(self, path):
        low = [min(c['bounds_m'][0][a] for c in self.components) for a in range(3)]
        high = [max(c['bounds_m'][1][a] for c in self.components) for a in range(3)]
        # One closed tetrahedron of real geometry per component, in one STL batch, so
        # the mesh packer has something to split by body and the compiled model has
        # something to render. A single triangle would not be a solid.
        records, spans = b'', []
        for component in self.components:
            centre = [(component['bounds_m'][0][a] + component['bounds_m'][1][a]) / 2
                      for a in range(3)]
            r = max(.004, min(component['bounds_m'][1][a] - component['bounds_m'][0][a]
                              for a in range(3)) / 3)
            corners = [[centre[0] + r, centre[1], centre[2] - r / 2],
                       [centre[0] - r, centre[1] + r, centre[2] - r / 2],
                       [centre[0] - r, centre[1] - r, centre[2] - r / 2],
                       [centre[0], centre[1], centre[2] + r]]
            faces = ((0, 2, 1), (0, 1, 3), (1, 2, 3), (2, 0, 3))
            if component['name'] == OMNI:
                # A wheel is a disc: 28 mm along its axle (local x), 82.6 mm across,
                # so the proposer can find the axle from its thin dimension.
                t = component['transform_mm']
                local = [[t[r][c] for r in range(3)] for c in range(3)]
                half = (.014, .0413, .0413)
                corners = [[centre[a] + sum((1 if k >> i & 1 else -1) * half[i] * local[i][a]
                                            for i in range(3)) for a in range(3)] for k in range(8)]
                faces = ((0, 2, 1), (1, 2, 3), (4, 5, 6), (5, 7, 6), (0, 1, 4), (1, 5, 4),
                         (2, 6, 3), (3, 6, 7), (0, 4, 2), (2, 4, 6), (1, 3, 5), (3, 7, 5))
            for face in faces:
                points = [corners[i] for i in face]
                records += struct.pack('<12fH', 0., 0., 1.,
                                       *points[0], *points[1], *points[2], 0)
            spans.append({'component': component['id'], 'material': 0, 'output_triangles': len(faces)})
            component['triangles'] = len(faces)
        (path.parent / (path.stem + '-shape.stl')).write_bytes(
            b'synthetic'.ljust(80, b'\0') + struct.pack('<I', len(records) // 50) + records)
        path.write_text(json.dumps({
            'schema_version': 1, 'source_file': path.stem + '.step', 'source_sha256': '0' * 64,
            'converter': 'synthetic test fixture', 'system_unit': 'mm', 'output_unit': 'm',
            'components': self.components, 'bounds_m': [low, high],
            'visual_meshes': [{'body': 'chassis', 'file': path.stem + '-shape.stl',
                               'rgba': [.6, .62, .66, 1]}],
            'optimization': {'components': spans},
            'triangles': sum(c['triangles'] for c in self.components)}, indent=1))
        return self.components


def scoop_assembly(path):
    """Four independently turning wheels, a two-stage lift, an arm, a wrist and a roller.

    Deliberately deeper than the built-in robot: the wrist hangs off the arm, which
    hangs off the lift carriage, and the roller hangs off the wrist. The intermediate
    lift stage is coupled to the carriage rather than driven, which is how a cascade
    behaves. Nothing about this shape is expressible in the fixed lift-and-claw model.
    """
    b = Builder()
    wheels = b.wheels(.13, MOTOR6)
    for i in range(14):
        b.add(CHANNEL, (-.15 + .022 * i, -.02, .03), size=.02)
    for i in range(10):
        b.add(BEARING, (-.1 + .02 * i, .12, .02), size=.012)
    for i in range(6):
        b.add(CHANNEL, (0, -.14, .10 + .05 * i), size=.04)      # tower, stays on the frame
    for i in range(3):
        b.add('Lift stage rail', (.07, -.09, .16 + .03 * i), size=.03)
    for i in range(5):
        b.add('Lift carriage plate', (0, .02 + .01 * i, .22 + .02 * i), size=.035)
    b.add(MOTOR6, (.05, -.11, .12))
    arm_pivot = (0., .06, .30)
    arm_gears = [b.add(GEAR60, arm_pivot, frame_for((1., 0., 0.)), .0762),
                 b.add(GEAR60, (arm_pivot[0] + .04, arm_pivot[1], arm_pivot[2]),
                       frame_for((1., 0., 0.)), .0762)]
    for i in range(4):
        b.add('Arm plate', (0, .09 + .03 * i, .30), size=.03)
    b.add(MOTOR18, (-.07, .04, .30))
    wrist_pivot = (0., .215, .30)
    wrist_gears = [b.add(GEAR60, (-.045, wrist_pivot[1], wrist_pivot[2]), frame_for((1., 0., 0.)), .0762),
                   b.add(GEAR60, (.045, wrist_pivot[1], wrist_pivot[2]), frame_for((1., 0., 0.)), .0762)]
    for i in range(3):
        b.add('Wrist plate', (-.02 + .02 * i, .245, .30), size=.028)
    b.add(MOTOR18, (0., .19, .34))
    for i in range(2):
        b.add('Intake roller', (-.02 + .04 * i, .285, .302), size=.024)
    b.add(MOTOR6, (.06, .27, .30))
    b.write(path)
    return wheels, arm_gears, wrist_gears


def tipper_assembly(path):
    """A yaw turret carrying a tilting hopper: a rotating parent."""
    b = Builder()
    b.wheels(.15, MOTOR18)
    _ = None
    for i in range(18):
        b.add(CHANNEL, (-.16 + .019 * i, -.05, .03), size=.02)
    for i in range(8):
        b.add(BEARING, (-.08 + .022 * i, .10, .025), size=.012)
    turret = [b.add(GEAR60, (0., 0., .14), frame_for((0., 0., 1.)), .0762),
              b.add(GEAR60, (0., 0., .18), frame_for((0., 0., 1.)), .0762)]
    for i in range(6):
        b.add('Turret ring plate', (.05 * math.cos(i), .05 * math.sin(i), .16), size=.03)
    b.add(MOTOR36, (.09, -.02, .13))
    hopper = [b.add(GEAR60, (-.05, .04, .26), frame_for((1., 0., 0.)), .0762),
              b.add(GEAR60, (.05, .04, .26), frame_for((1., 0., 0.)), .0762)]
    for i in range(7):
        b.add('Hopper wall', (-.06 + .02 * i, .10, .28), size=.04)
    b.add(MOTOR18, (0., -.02, .26))
    b.write(path)
    return turret, hopper


SCOOP_PROGRAM = '''#include "main.h"
pros::MotorGroup drive_left({1, 2}, pros::E_MOTOR_GEARSET_06);
pros::MotorGroup drive_right({-3, -4}, pros::E_MOTOR_GEARSET_06);
pros::Motor lift(11, pros::E_MOTOR_GEARSET_06);
pros::Motor lift_follower(-12, pros::E_MOTOR_GEARSET_06);
pros::Motor arm(9, pros::E_MOTOR_GEARSET_18, true);
pros::Motor wrist(13, pros::E_MOTOR_GEARSET_18);
pros::Motor intake(14, pros::E_MOTOR_GEARSET_06);
void opcontrol() {
  pros::Controller master(pros::E_CONTROLLER_MASTER);
  while (true) {
    drive_left.move(master.get_analog(ANALOG_LEFT_Y) + master.get_analog(ANALOG_RIGHT_X));
    drive_right.move(master.get_analog(ANALOG_LEFT_Y) - master.get_analog(ANALOG_RIGHT_X));
    if (master.get_digital(DIGITAL_R1)) lift.move(127);
    else if (master.get_digital(DIGITAL_R2)) lift.move(-127);
    if (master.get_digital(DIGITAL_L1)) arm.move(127);
    else if (master.get_digital(DIGITAL_L2)) arm.move(-127);
    if (master.get_digital(DIGITAL_X)) wrist.move(127);
    else if (master.get_digital(DIGITAL_B)) wrist.move(-127);
    if (master.get_digital(DIGITAL_A)) intake.move(127);
    else if (master.get_digital(DIGITAL_Y)) intake.move(-127);
    pros::delay(10);
  }
}
'''

TIPPER_PROGRAM = '''#include "vex.h"
motor driveFL = motor(PORT1, ratio18_1, false);
motor driveFR = motor(PORT2, ratio18_1, true);
motor driveBL = motor(PORT3, ratio18_1, false);
motor driveBR = motor(PORT4, ratio18_1, true);
motor turret = motor(PORT15, ratio36_1, false);
motor tipper = motor(PORT16, ratio18_1, false);
void usercontrol() {
  while (true) {
    driveFL.spin(forward, Controller1.Axis3.position(), percent);
    driveFR.spin(forward, Controller1.Axis1.position(), percent);
    if (Controller1.ButtonLeft.pressing()) turret.spin(forward, 100, percent);
    else if (Controller1.ButtonRight.pressing()) turret.spin(forward, -100, percent);
    if (Controller1.ButtonX.pressing()) tipper.spin(forward, 100, percent);
    else if (Controller1.ButtonY.pressing()) tipper.spin(forward, -100, percent);
    wait(10, msec);
  }
}
'''


# --------------------------------------------------------------------------- #
def stage(work, name, program, assembly_writer):
    package = work / name
    cad = work / f'{name}.json'
    ids = assembly_writer(cad)
    source = work / f'{name}.cpp'
    source.write_text(program)
    run([sys.executable, TOOLS / 'robot-package.py', 'new', package, '--name', name,
         '--cad', cad, '--program', source])
    shutil.copy2(cad, package / 'cad' / 'assembly.json')
    shutil.copy2(cad.parent / (cad.stem + '-shape.stl'), package / 'cad' / (cad.stem + '-shape.stl'))
    # The proposer exits non-zero whenever it could not derive something, which for
    # a synthetic assembly is the gear module. That is its report, not a failure.
    run([sys.executable, TOOLS / 'propose-mechanisms.py', package / 'cad' / 'assembly.json',
         '--out', package / 'proposal.json'], expect=None)
    run([sys.executable, TOOLS / 'parse-opcontrol.py', source, '--out', package / 'controls.json'])
    return package, ids


def import_package(package, assignments, answers):
    (package / 'assignments.json').write_text(json.dumps(assignments, indent=2))
    (package / 'setup.json').write_text(json.dumps(answers, indent=2))
    mapped = run([sys.executable, TOOLS / 'map-bodies.py', package / 'cad' / 'assembly.json',
                  '--assignments', package / 'assignments.json',
                  '--proposal', package / 'proposal.json', '--out', package / 'bodies.json'])
    built = run([sys.executable, TOOLS / 'setup-robot.py', '--answers', package / 'setup.json',
                 '--proposal', package / 'proposal.json', '--controls', package / 'controls.json',
                 '--bodies', package / 'bodies.json', '--out', package / 'robot.json'])
    return mapped, built


def drive_and_work(simulator, package, label):
    forward = run([simulator, package / 'robot.json', 'forward', '2'])
    distance = 0.
    for token in (forward.stdout or '').split():
        if token.startswith('y=') and token.endswith('m'):
            distance = abs(float(token[2:-1]))
    check(forward.returncode == 0 and distance > .5,
          f'{label}: drives {distance:.2f} m in two seconds from a clean import')
    mechanisms = run([simulator, package / 'robot.json', 'mechanisms', '2'])
    check(mechanisms.returncode == 0,
          f'{label}: every mechanism reaches both ends of its measured travel and holds there')
    for line in (mechanisms.stdout or '').splitlines():
        if line.startswith(('PASS', 'FAIL')):
            print('      ' + line)


def main(simulator):
    work = Path(tempfile.mkdtemp(prefix='vexsim-import-'))
    try:
        # ---------------- robot one: a joint carried by another joint ----------
        scoop, (wheels, arm_gears, wrist_gears) = stage(work, 'scoop', SCOOP_PROGRAM, scoop_assembly)
        mapped, built = import_package(scoop, {'bodies': [
            {'name': 'chassis', 'joint': 'fixed'},
            # Each drive wheel's own geometry rides on the wheel body the engine
            # spins, so the wheels turn on screen instead of being frozen into the
            # chassis mesh.
            {'name': 'wheel0', 'joint': 'builtin', 'components': [wheels[0]]},
            {'name': 'wheel1', 'joint': 'builtin', 'components': [wheels[1]]},
            {'name': 'wheel2', 'joint': 'builtin', 'components': [wheels[2]]},
            {'name': 'wheel3', 'joint': 'builtin', 'components': [wheels[3]]},
            {'name': 'lift', 'parent': 'chassis', 'joint': 'slide',
             'axis': [0, 0, 1], 'pivot_m': [0, .04, .26], 'min': 0, 'max': .45, 'start': 0,
             'command': 'lift', 'cartridge_rpm': 600, 'output_per_motor_rev': .0447,
             'damping': 4.0, 'name_patterns': ['^Lift carriage plate$']},
            # An intermediate cascade section: coupled to the carriage at half its
            # travel and driven by nothing of its own.
            {'name': 'stage', 'parent': 'chassis', 'joint': 'slide',
             'axis': [0, 0, 1], 'pivot_m': [.07, -.09, .19], 'min': 0, 'max': .45, 'start': 0,
             'linked_to': 'lift', 'link_ratio': .5, 'damping': 2.0,
             'name_patterns': ['^Lift stage rail$']},
            {'name': 'arm', 'parent': 'lift', 'joint': 'hinge',
             'pivot_from_proposal': arm_gears, 'min': -15, 'max': 100, 'start': 0,
             'command': 'arm', 'cartridge_rpm': 200, 'output_per_motor_rev': .2, 'damping': .4,
             'components': arm_gears, 'name_patterns': ['^Arm plate$']},
            {'name': 'wrist', 'parent': 'arm', 'joint': 'hinge',
             'pivot_from_proposal': wrist_gears, 'min': -80, 'max': 20, 'start': 0,
             'command': 'wrist', 'cartridge_rpm': 200, 'output_per_motor_rev': .1, 'damping': .3,
             'components': wrist_gears, 'name_patterns': ['^Wrist plate$']},
            {'name': 'roller', 'parent': 'wrist', 'joint': 'hinge',
             'axis': [1, 0, 0], 'pivot_m': [0, .285, .302], 'min': -360, 'max': 360, 'start': 0,
             'command': 'intake', 'cartridge_rpm': 600, 'output_per_motor_rev': 1.0,
             'damping': .01, 'hold': False, 'name_patterns': ['^Intake roller$']}]}, {
            'name': 'Scoop (synthetic import fixture)', 'mass_kg': 7.2, 'height_m': .11,
            'frame': {'forward_axis_in_cad': '+Y', 'up_axis_in_cad': '+Z'},
            'drivetrain': {'type': 'x_drive', 'cartridge': 'blue', 'external_ratio': 2.0},
            'mechanisms': {
                'lift': {'motor': ['lift', 'lift_follower'], 'mass_kg': 1.4,
                         'buttons': {'up': 'r1', 'down': 'r2'}, 'keys': {'up': 'I', 'down': 'K'}},
                'stage': {'mass_kg': .4},
                'arm': {'motor': 'arm', 'mass_kg': .9,
                        'buttons': {'up': 'l1', 'down': 'l2'}, 'keys': {'up': 'J', 'down': 'L'},
                        'presets': [{'buttons': ['l1', 'l2'], 'target': 90}]},
                'wrist': {'motor': 'wrist', 'mass_kg': .5,
                          'buttons': {'up': 'x', 'down': 'b'}},
                'roller': {'motor': 'intake', 'mass_kg': .15,
                           'buttons': {'up': 'a', 'down': 'y'}}}})
        check(mapped.returncode == 0 and built.returncode == 0,
              'scoop: CAD, program and measurements become a profile')
        profile = json.loads((scoop / 'robot.json').read_text())
        check({b['name'] for b in profile['bodies']} == {'lift', 'stage', 'arm', 'wrist', 'roller'},
              'scoop: every moving body is in the profile and the built-in wheels are not')
        parents = {b['name']: b['parent'] for b in profile['bodies']}
        check(parents['arm'] == 'lift' and parents['wrist'] == 'arm' and parents['roller'] == 'wrist',
              'scoop: the lift carries the arm, which carries the wrist, which carries the roller')
        stage_body = next(b for b in profile['bodies'] if b['name'] == 'stage')
        check(stage_body.get('linked_to') == 'lift' and not stage_body.get('command'),
              'scoop: the cascade stage follows the carriage and is driven by nothing')
        check(len(profile['motors']) == 9,
              'scoop: every motor in the program is wired -- four drive, two lift, arm, wrist, intake')
        # MotorGroup: drive_left is {1,2} and drive_right is {-3,-4}, so the drivetrain
        # is four ports from two declarations, and the lift is two separately named
        # motors. Both shapes have to end up as one wired port each.
        ports = sorted(m['port'] for m in profile['motors'])
        check(ports == [1, 2, 3, 4, 9, 11, 12, 13, 14],
              'scoop: grouped and separately named motors both land as one port each')
        check(len(set(ports)) == len(ports), 'scoop: no smart port is wired twice')
        lift_motors = [m for m in profile['motors'] if m['assignment'] == 'lift']
        check(len(lift_motors) == 2 and sorted(m['reversed'] for m in lift_motors) == [False, True],
              'scoop: the lift keeps the reversal its program declared on one of its two motors')
        by_body = {b['name']: b for b in profile['bodies']}
        check(all(by_body[m['assignment']]['motors'] ==
                  len([x for x in profile['motors'] if x['assignment'] == m['assignment']])
                  for m in profile['motors'] if m['assignment'] in by_body),
              'scoop: every body states exactly as many motors as are wired to it')
        check(all(m['assignment'].startswith('wheel') or m['assignment'] in by_body
                  for m in profile['motors']),
              'scoop: no motor is assigned to something that is not on the robot')
        # The parser is a proposal and says so, rather than being treated as truth.
        controls_json = json.loads((scoop / 'controls.json').read_text())
        check(controls_json.get('reviewed') is False,
              'scoop: the program parse is marked unreviewed, because a variable name is a hint')
        check(any(a.get('latch') and a['buttons'] == ['l1', 'l2'] for a in profile['controls']['actions']),
              'scoop: the two-button pose survives into the profile as a chord')
        drive_and_work(simulator, scoop, 'scoop')

        # Render meshes, split by the same body assignment the physics was built
        # from. Without this a moving body is simulated and drawn in the wrong
        # place: the arm swings and its picture stays bolted to the chassis.
        packed = run([sys.executable, TOOLS / 'pack-cad-meshes.py',
                      scoop / 'cad' / 'assembly.json', scoop / 'local-assets' / 'packed',
                      '--bodies', scoop / 'bodies.json'])
        check(packed.returncode == 0, 'scoop: the CAD splits into per-body render meshes')
        (scoop / 'robot.json').unlink()
        with_meshes = run([sys.executable, TOOLS / 'setup-robot.py',
                           '--answers', scoop / 'setup.json', '--proposal', scoop / 'proposal.json',
                           '--controls', scoop / 'controls.json', '--bodies', scoop / 'bodies.json',
                           '--meshes', scoop / 'local-assets' / 'packed',
                           '--out', scoop / 'robot.json'])
        check(with_meshes.returncode == 0, 'scoop: those meshes go into the profile')
        profile = json.loads((scoop / 'robot.json').read_text())
        attached = {mesh['body'] for mesh in profile.get('visual_meshes', [])}
        check({'chassis', 'lift', 'stage', 'arm', 'wrist', 'roller'} <= attached,
              'scoop: every body that moves has render geometry of its own')
        check({'wheel0', 'wheel1', 'wheel2', 'wheel3'} <= attached,
              'scoop: each drive wheel carries its own mesh, so the wheels turn on screen')
        check(all(not Path(mesh['file']).is_absolute() and '..' not in Path(mesh['file']).parts
                  for mesh in profile['visual_meshes']),
              'scoop: mesh paths stay relative and inside the package')
        drive_and_work(simulator, scoop, 'scoop with its render meshes')

        # Prepare the actual MuJoCo visual scene without GLFW. This proves each
        # imported mesh is attached to its named body and follows that body's
        # joint, even in a CI or terminal session with no macOS WindowServer.
        posed = run([simulator, scoop / 'robot.json', 'visual-poses'])
        check(posed.returncode == 0,
              'scoop: CAD meshes follow every moving body in the prepared visual scene')
        check(sum(line.startswith('PASS ') and 'changes pose' in line
                  for line in (posed.stdout or '').splitlines()) == 5,
              'scoop: lift, stage, arm, wrist and roller each move their own mesh')
        # Pixel output is an opt-in desktop audit: GLFW can block indefinitely
        # when a test runner has no GUI session. The always-on check above still
        # verifies the visual geometry and its transforms.
        renderer = Path(simulator).parent / 'vex-sim'
        if os.environ.get('VEXSIM_GUI_AUDIT') == '1' and renderer.exists():
            try:
                windowed = subprocess.run([str(renderer), str(scoop / 'robot.json'),
                                           '--audit-poses', str(work / 'scoop-poses')],
                                          capture_output=True, text=True, timeout=120)
                check(windowed.returncode == 0, 'scoop: graphical pose audit completes')
                frames = sorted(p.name for p in (work / 'scoop-poses').glob('*.ppm'))
                check(frames == ['at-maximum.ppm', 'at-minimum.ppm', 'combined.ppm',
                                 'halfway.ppm', 'rest.ppm'], 'scoop: five rendered pose frames')
            except subprocess.TimeoutExpired:
                check(False, 'scoop: graphical pose audit timed out after 120 seconds')
        # Meshes in the parent directory rather than in the package: the profile would
        # render here and nowhere else, so building it is refused outright.
        (scoop / 'robot.json').unlink()
        outside = run([sys.executable, TOOLS / 'setup-robot.py',
                       '--answers', scoop / 'setup.json', '--proposal', scoop / 'proposal.json',
                       '--controls', scoop / 'controls.json', '--bodies', scoop / 'bodies.json',
                       '--meshes', work, '--out', scoop / 'robot.json'], expect=1)
        check('outside the profile directory' in (outside.stdout or ''),
              'scoop: meshes outside the package are refused, because they would not travel with it')
        check(not (scoop / 'robot.json').exists(),
              'scoop: that refusal writes no profile at all, rather than a broken one')
        run([sys.executable, TOOLS / 'setup-robot.py', '--answers', scoop / 'setup.json',
             '--proposal', scoop / 'proposal.json', '--controls', scoop / 'controls.json',
             '--bodies', scoop / 'bodies.json', '--meshes', scoop / 'local-assets' / 'packed',
             '--out', scoop / 'robot.json'])

        # ---------------- robot two: a rotating parent -------------------------
        tipper, (turret_gears, hopper_gears) = stage(work, 'tipper', TIPPER_PROGRAM, tipper_assembly)
        # Left deliberately incomplete: no travel, no ratio, no motor named, nothing
        # weighed. This is what an import actually looks like before anyone reviews it.
        (tipper / 'assignments.json').write_text(json.dumps({'bodies': [
            {'name': 'chassis', 'joint': 'fixed'},
            {'name': 'turret', 'parent': 'chassis', 'joint': 'hinge',
             'pivot_from_proposal': turret_gears, 'min': None, 'max': None,
             'command': 'turret', 'cartridge_rpm': 100, 'output_per_motor_rev': None,
             'damping': .3, 'components': turret_gears, 'name_patterns': ['^Turret ring plate$']},
            {'name': 'hopper', 'parent': 'turret', 'joint': 'hinge',
             'pivot_from_proposal': hopper_gears, 'min': None, 'max': None,
             'command': 'hopper', 'cartridge_rpm': 200, 'output_per_motor_rev': None,
             'damping': .3, 'components': hopper_gears, 'name_patterns': ['^Hopper wall$']}]},
            indent=2))
        (tipper / 'setup.json').write_text(json.dumps({
            'name': 'Tipper (synthetic import fixture)', 'mass_kg': None, 'height_m': None,
            'frame': {'forward_axis_in_cad': '+Y', 'up_axis_in_cad': '+Z'},
            'drivetrain': {'type': 'x_drive', 'cartridge': 'green', 'external_ratio': None},
            'mechanisms': {}}, indent=2))
        refused = run([sys.executable, TOOLS / 'map-bodies.py', tipper / 'cad' / 'assembly.json',
                       '--assignments', tipper / 'assignments.json',
                       '--proposal', tipper / 'proposal.json'], expect=1)
        check('travel is not measured' in (refused.stdout or ''),
              'tipper: an unmeasured joint is refused before anything is written')

        # The guided review answers exactly those questions, driven from a script
        # here and from a person at a terminal in real use; the code path is one.
        answers = '\n'.join(['-170', '170', '0', '0.2',      # turret travel and ratio
                             '-5', '75', '-5', '0.1',        # hopper travel and ratio
                             '5', 'n',                       # turret motor
                             '5', 'n',                       # hopper motor
                             'y', '11', '12', 'n',           # turret on the d-pad
                             'y', '3', '4', 'y', '60',       # hopper on R1/R2, chord to 60 deg
                             '8.5', '0.12', '1.0',           # weighed, measured, geared
                             'n', 'n']) + '\n'               # no per-body weights
        review = subprocess.run(
            [sys.executable, str(TOOLS / 'import-review.py'), '--package', str(tipper)],
            input=answers, capture_output=True, text=True)
        check(review.returncode == 0, 'tipper: the guided review turns an incomplete import into '
                                      'a profile')
        if review.returncode:
            print(review.stdout[-3000:])
        check('where this robot\'s numbers come from' in (review.stdout or ''),
              'tipper: the review says which numbers were read, entered and left provisional')
        check('read from your CAD and your program' in (review.stdout or '')
              and 'you entered in this review' in (review.stdout or ''),
              'tipper: inferred and entered values are told apart')
        check('=== pack-cad-meshes.py ===' in (review.stdout or ''),
              'tipper: the review packs the render meshes against the manifest it just rebuilt')
        tipper_profile = json.loads((tipper / 'robot.json').read_text())
        check({m['body'] for m in tipper_profile.get('visual_meshes', [])} >= {'turret', 'hopper'},
              'tipper: the guided path produces per-body meshes with no JSON edited by hand')
        # A second review would rebuild a working robot, so it has to be asked for.
        again = subprocess.run(
            [sys.executable, str(TOOLS / 'import-review.py'), '--package', str(tipper)],
            input=answers, capture_output=True, text=True)
        check(again.returncode != 0 and 'already has' in (again.stdout or again.stderr or ''),
              'tipper: reviewing again refuses to overwrite the package without being told to')
        check((tipper / 'robot.json').exists(),
              'tipper: that refusal leaves the existing profile untouched')
        profile = json.loads((tipper / 'robot.json').read_text())
        check('drivetrain.reversed' in profile['provisional'],
              'tipper: a reversal the program states but the CAD cannot confirm is left provisional')
        check(all(m['cartridge_rpm'] == 200 for m in profile['motors']
                  if m['assignment'].startswith('wheel')),
              'tipper: each motor carries the cartridge its own program declared')
        check(next(m for m in profile['motors'] if m['assignment'] == 'turret')['cartridge_rpm'] == 100,
              'tipper: the red turret motor is not given the drivetrain cartridge')
        drive_and_work(simulator, tipper, 'tipper')

        # The documented order is mapper first, then review. A built-in wheel body has
        # no travel of its own, so the review must not stop and ask a drive wheel how
        # far it turns -- which is exactly what it did the first time the documented
        # order was followed.
        (scoop / 'robot.json').unlink()
        documented = subprocess.run(
            [sys.executable, str(TOOLS / 'import-review.py'), '--package', str(scoop),
             '--simulator', str(simulator)],
            input='\n' * 8, capture_output=True, text=True)
        check(documented.returncode == 0,
              'scoop: reviewing a package that already has a body manifest completes')
        asked = [line for line in (documented.stdout or '').splitlines()
                 if line.startswith('wheel') and ':' in line]
        check(not asked,
              'scoop: the review never asks a built-in drive wheel a question about itself')
        check((scoop / 'robot.json').exists(), 'scoop: and it rebuilds the profile')

        # ---------------- the package, and reloading it ------------------------
        for package, label in ((scoop, 'scoop'), (tipper, 'tipper')):
            verified = run([sys.executable, TOOLS / 'robot-package.py', 'verify', package,
                            '--refresh', '--simulator', simulator])
            check(verified.returncode == 0, f'{label}: the package verifies and drives')
            sealed = run([sys.executable, TOOLS / 'robot-package.py', 'seal', package,
                          '--reviewed-by', 'end-to-end test', '--accept-review'])
            check(sealed.returncode == 0, f'{label}: the package seals as reviewed')
            manifest = json.loads((package / 'package.json').read_text())
            check(manifest['review']['state'] == 'reviewed', f'{label}: the seal is recorded')
            check(all(not Path(a['path']).is_absolute()
                      for a in manifest['artifacts'].values()),
                  f'{label}: every recorded path is relative, so the package can be moved')
            # Moved to a different directory, which is what "portable" means.
            moved = package.parent / (package.name + '-moved')
            shutil.copytree(package, moved)
            again = run([sys.executable, TOOLS / 'robot-package.py', 'verify', moved,
                         '--simulator', simulator])
            check(again.returncode == 0, f'{label}: the same package works from a different path')
            # And the saved profile reloads to the same robot it was saved as.
            reloaded = run([simulator, moved / 'robot.json', 'mechanisms', '2'])
            check(reloaded.returncode == 0, f'{label}: the saved profile reloads and still works')
            (package / 'program' / (label + '.cpp')).write_text('// changed after the fact\n')
            drifted = run([sys.executable, TOOLS / 'robot-package.py', 'verify', package], expect=1)
            check('has changed since the profile was built' in (drifted.stdout or ''),
                  f'{label}: a source file edited after the import is caught by its hash')

        # ---------------- the robot that is actually calibrated ----------------
        # The import pipeline is not allowed to cost the one robot that is measured.
        # Its own scoring, Loader and field regressions are separate ctest targets;
        # these are the ones that exercise the shared code the import work touched.
        profile_1516x = ROOT / 'robots/1516X/robot.json'
        for mode, seconds, label in (('forward', '2', 'loads and drives'),
                                     ('score-route', '36', 'still scores its Skills route'),
                                     ('field-audit', None, 'still audits its field')):
            command = [simulator, profile_1516x, mode] + ([seconds] if seconds else [])
            regression = run(command)
            check(regression.returncode == 0, f'1516X {label}')
    finally:
        shutil.rmtree(work, ignore_errors=True)

    if failures:
        print(f'\n{len(failures)} end-to-end import test(s) failed')
        return 1
    print('\nPASS: two robots imported from clean packages, driven, worked, sealed and reloaded')
    return 0


if __name__ == '__main__':
    default = ROOT / 'build' / 'vex-sim-headless'
    raise SystemExit(main(Path(sys.argv[1]) if len(sys.argv) > 1 else default))
