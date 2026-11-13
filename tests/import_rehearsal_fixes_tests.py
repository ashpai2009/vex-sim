#!/usr/bin/env python3
"""Regressions for the six failures of the 99R blind-import rehearsal
(docs/BLIND_IMPORT_REHEARSAL.md, F1-F6) and the two warnings it showed were missing.

  F1  map-bodies.py printed a traceback instead of the assignment file's problem,
      and refused "continuous", which the import guide tells you to write.
  F2  a mechanism with two motors needed an undocumented motor list; without it the
      second motor fell into the drivetrain and the message did not say so.
  F3  propose-mechanisms.py chose a wheel axle by a tie between two horizontal local
      axes. It now measures the wheel's thin dimension and refuses when it cannot.
  F4/F5  a lone PROS source file (what a robot package keeps) could not build: no
      project.pros, no main.h. A package folder or a lone file now builds with the
      PROS template main.h, named as a stand-in.
  F6  team code reached a mechanism by its body name while the simulator moves it by
      its command; they only agreed when the two were the same.
  +   warnings for a CAD envelope over the 18 in start size (SG1) and for a declared
      motor that the CAD does not draw, printed apart from what cannot be established.

Everything is synthetic and public, so this runs on a clean checkout.

    python3 tests/import_rehearsal_fixes_tests.py [vex-sim-headless]
"""
import json
import math
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT / 'tools'
HEADLESS = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else ROOT / 'build' / 'vex-sim-headless'
failures = []


def check(condition, why):
    if not condition:
        failures.append(why)
    print(('PASS ' if condition else 'FAIL ') + why)
    return condition


def run(command, **kwargs):
    return subprocess.run([str(c) for c in command], capture_output=True, text=True, **kwargs)


OMNI = '3.25" Anti-Static Omni-Directional Wheel (260mm Travel) (276-8026)'
MOTOR6 = 'V5 Smart Motor (6:1) (276-4840)'
MOTOR18 = 'V5 Smart Motor (18:1) (276-4840)'
GEAR12 = '12T Gear (276-2169)'
GEAR60 = '60T Gear (276-2166)'


def component(identifier, name, centre, local_axes, half):
    """A part whose local axes are the columns of its transform, with an
    oriented box of half-sizes `half` along those axes."""
    transform = [[local_axes[c][r] for c in range(3)] + [centre[r] * 1000] for r in range(3)]
    corners = [[centre[a] + sum((1 if k >> i & 1 else -1) * half[i] * local_axes[i][a] for i in range(3))
                for a in range(3)] for k in range(8)]
    low = [min(c[a] for c in corners) for a in range(3)]
    high = [max(c[a] for c in corners) for a in range(3)]
    return {'id': identifier, 'name': name, 'path': ['Robot', name], 'triangles': 12,
            'bounds_m': [low, high], 'transform_mm': transform, '_corners': corners}


def write_assembly(folder, components, mesh=True):
    """assembly.json plus, optionally, an OBJ with one `g component_<id>` group per
    part -- the shape convert-step.py writes."""
    folder.mkdir(parents=True, exist_ok=True)
    lines = ['# synthetic']
    for c in components:
        lines.append(f'g component_{c["id"]}')
        lines += [f'v {p[0]:.6f} {p[1]:.6f} {p[2]:.6f}' for p in c['_corners']]
    if mesh:
        (folder / 'material-00.obj').write_text('\n'.join(lines) + '\n')
    clean = [{k: v for k, v in c.items() if k != '_corners'} for c in components]
    low = [min(c['bounds_m'][0][a] for c in clean) for a in range(3)]
    high = [max(c['bounds_m'][1][a] for c in clean) for a in range(3)]
    (folder / 'assembly.json').write_text(json.dumps({
        'schema_version': 1, 'source_file': 'synthetic.step', 'source_sha256': '0' * 64,
        'components': clean, 'bounds_m': [low, high],
        'visual_meshes': [{'body': 'chassis', 'file': 'material-00.obj', 'rgba': [.5, .5, .5, 1]}] if mesh else []}))
    return folder / 'assembly.json'


# Local frames. A real CAD wheel's local axes come in whatever order its author drew
# them; here the axle is deliberately the LAST column, where the old proposer's
# "most horizontal" tie-break picked the first horizontal axis (+Y) instead.
AXLE_X_LAST = [(0., 0., -1.), (0., 1., 0.), (1., 0., 0.)]
WHEEL_HALF = (.04127, .04127, .014)       # 82.5 mm across, 28 mm thick along the axle


def tank_components(width_y=.14, extra=()):
    parts = []
    for i, (x, y) in enumerate(((-.145, .14), (.145, .14), (-.145, -width_y), (.145, -width_y))):
        parts.append(component(i + 1, OMNI, (x, y, .04127), AXLE_X_LAST, WHEEL_HALF))
    identity = [(1., 0., 0.), (0., 1., 0.), (0., 0., 1.)]
    for i, (x, y) in enumerate(((-.075, .14), (.075, .14), (-.075, -.14), (.075, -.14))):
        parts.append(component(10 + i, MOTOR6, (x, y, .05), identity, (.0275, .0325, .0225)))
    parts += list(extra)
    return parts


# --------------------------------------------------------------------------- #
# F3: wheel axle from the thin dimension; ambiguity refused
# --------------------------------------------------------------------------- #
def test_axles(work):
    print('\n-- F3 wheel axles --')
    assembly = write_assembly(work / 'axle-mesh', tank_components())
    out = work / 'axle-mesh' / 'proposal.json'
    result = run([sys.executable, TOOLS / 'propose-mechanisms.py', assembly, '--out', out])
    proposal = json.loads(out.read_text()) if out.exists() else {}
    axles = (proposal.get('drivetrain') or {}).get('axles') or []
    check(len(axles) == 4 and all(a and abs(a[0]) > .99 for a in axles),
          f'axle taken from the 28 mm dimension along CAD X, not the first horizontal local axis (got {axles})')
    check('thinnest local axis of its mesh' in result.stdout, 'the proposal says where each axle came from')
    check((proposal.get('drivetrain') or {}).get('layout') == 'parallel', 'and the four wheels read as a tank')

    # Same parts, no mesh: the boxes are aligned with the assembly, so the box still
    # tells the thin dimension.
    assembly = write_assembly(work / 'axle-box', tank_components(), mesh=False)
    out = work / 'axle-box' / 'proposal.json'
    run([sys.executable, TOOLS / 'propose-mechanisms.py', assembly, '--out', out])
    axles = (json.loads(out.read_text()).get('drivetrain') or {}).get('axles') or []
    check(len(axles) == 4 and all(a and abs(a[0]) > .99 for a in axles),
          'without a mesh, an assembly-aligned wheel box still gives the axle')

    # A wheel turned 45 degrees in plan with no mesh: its box is square in plan
    # whatever its width. Refused, not guessed, and setup-robot refuses cleanly after.
    s = math.sqrt(.5)
    diagonal = [(0., 0., -1.), (-s, s, 0.), (s, s, 0.)]
    parts = [component(i + 1, OMNI, (x, y, .04127), diagonal, WHEEL_HALF)
             for i, (x, y) in enumerate(((-.145, .14), (.145, .14), (-.145, -.14), (.145, -.14)))]
    assembly = write_assembly(work / 'axle-ambiguous', parts, mesh=False)
    out = work / 'axle-ambiguous' / 'proposal.json'
    result = run([sys.executable, TOOLS / 'propose-mechanisms.py', assembly, '--out', out])
    proposal = json.loads(out.read_text()) if out.exists() else {}
    drivetrain = proposal.get('drivetrain') or {}
    check(result.returncode != 0 and 'axle not established' in result.stdout,
          'a rotated wheel with no mesh is refused with a reason, not guessed')
    check(drivetrain.get('axles_unresolved') == [1, 2, 3, 4] and drivetrain.get('layout') is None,
          'the proposal records which axles are unresolved and proposes no layout')
    form = work / 'axle-ambiguous' / 'setup.json'
    form.write_text(json.dumps({'mass_kg': 5, 'height_m': .07, 'drivetrain': {'type': 'tank', 'cartridge': 'blue'}}))
    result = run([sys.executable, TOOLS / 'setup-robot.py', '--answers', form, '--proposal', out])
    check(result.returncode == 1 and 'could not establish the axle' in result.stdout
          and 'Traceback' not in result.stderr, 'setup-robot then refuses by name instead of crashing')

    # The same diagonal wheels with a mesh are measured.
    assembly = write_assembly(work / 'axle-diagonal-mesh', parts)
    out = work / 'axle-diagonal-mesh' / 'proposal.json'
    run([sys.executable, TOOLS / 'propose-mechanisms.py', assembly, '--out', out])
    axles = (json.loads(out.read_text()).get('drivetrain') or {}).get('axles') or []
    check(len(axles) == 4 and all(a and abs(abs(a[0]) - s) < 1e-3 and abs(abs(a[1]) - s) < 1e-3
                                  and a[0] * a[1] > 0 for a in axles),
          f'a diagonal wheel with a mesh gets its true (+X+Y)/sqrt2 axle (got {axles})')

    # A cube is as thick as it is wide: no thin dimension, even with a mesh.
    parts = [component(i + 1, OMNI, (x, y, .04127), AXLE_X_LAST, (.04, .04, .04))
             for i, (x, y) in enumerate(((-.145, .14), (.145, .14), (-.145, -.14), (.145, -.14)))]
    assembly = write_assembly(work / 'axle-cube', parts)
    out = work / 'axle-cube' / 'proposal.json'
    result = run([sys.executable, TOOLS / 'propose-mechanisms.py', assembly, '--out', out])
    check(result.returncode != 0 and 'too close to say which one is the axle' in result.stdout,
          'a part with no thin dimension is refused even with a mesh')


# --------------------------------------------------------------------------- #
# F1: map-bodies refusals are printed; continuous is accepted
# --------------------------------------------------------------------------- #
ARM_AND_ROLLER = [
    {'name': 'chassis', 'joint': 'fixed'},
    {'name': 'wheel0', 'joint': 'builtin', 'components': [1]},
    {'name': 'wheel1', 'joint': 'builtin', 'components': [2]},
    {'name': 'wheel2', 'joint': 'builtin', 'components': [3]},
    {'name': 'wheel3', 'joint': 'builtin', 'components': [4]},
    {'name': 'arm', 'parent': 'chassis', 'joint': 'hinge', 'pivot_from_proposal': [20, 21],
     'min': -5, 'max': 90, 'start': 0, 'command': 'arm', 'motors': 2, 'cartridge_rpm': 200,
     'output_per_motor_rev': .2, 'components': [20, 21, 22]},
    {'name': 'roller', 'parent': 'arm', 'joint': 'hinge', 'axis': [1, 0, 0], 'pivot_m': [0, .24, .25],
     'min': -360, 'max': 360, 'start': 0, 'command': 'intake', 'motors': 1, 'cartridge_rpm': 600,
     'output_per_motor_rev': 1., 'hold': False, 'continuous': True, 'components': [23]},
]


def mechanism_parts():
    identity = [(1., 0., 0.), (0., 1., 0.), (0., 0., 1.)]
    side = [(0., 0., -1.), (0., 1., 0.), (1., 0., 0.)]        # gear axle along CAD X
    return [
        component(14, MOTOR18, (-.075, -.06, .2), identity, (.0275, .0325, .0225)),
        component(15, MOTOR18, (.075, -.06, .2), identity, (.0275, .0325, .0225)),
        component(20, GEAR60, (-.06, 0., .2), side, (.0386, .0386, .003)),
        component(21, GEAR60, (.06, 0., .2), side, (.0386, .0386, .003)),
        component(22, 'Arm C-Channel (276-2289)', (0., .12, .22), identity, (.07, .12, .01)),
        component(23, '2" Flexible Wheel (217-6447)', (0., .24, .25), side, (.0254, .0254, .0254)),
    ]


def build_package(work, name, bodies, motors_form, program=None):
    folder = work / name
    assembly = write_assembly(folder / 'cad', tank_components(width_y=.30, extra=mechanism_parts()))
    proposal = folder / 'proposal.json'
    run([sys.executable, TOOLS / 'propose-mechanisms.py', assembly, '--out', proposal])
    (folder / 'assignments.json').write_text(json.dumps({'bodies': bodies}))
    controls = {'schema_version': 1, 'reviewed': False, 'motors': [
        {'name': 'left_front', 'ports': [1], 'cartridge': 'blue', 'reversed': True, 'drive_side': 'left'},
        {'name': 'left_back', 'ports': [2], 'cartridge': 'blue', 'reversed': True, 'drive_side': 'left'},
        {'name': 'right_front', 'ports': [3], 'cartridge': 'blue', 'reversed': False, 'drive_side': 'right'},
        {'name': 'right_back', 'ports': [4], 'cartridge': 'blue', 'reversed': False, 'drive_side': 'right'},
        {'name': 'arm_left', 'ports': [5], 'cartridge': 'green', 'reversed': False},
        {'name': 'arm_right', 'ports': [6], 'cartridge': 'green', 'reversed': True},
        {'name': 'roller', 'ports': [7], 'cartridge': 'blue', 'reversed': False}],
        'bindings': [
            {'motor': 'arm_left', 'button': 'r1', 'direction': 1}, {'motor': 'arm_left', 'button': 'r2', 'direction': -1},
            {'motor': 'arm_right', 'button': 'r1', 'direction': 1}, {'motor': 'arm_right', 'button': 'r2', 'direction': -1},
            {'motor': 'roller', 'button': 'l1', 'direction': 1}, {'motor': 'roller', 'button': 'l2', 'direction': -1}]}
    (folder / 'controls.json').write_text(json.dumps(controls))
    (folder / 'setup.json').write_text(json.dumps({
        'name': f'{name} (synthetic rehearsal regression)', 'mass_kg': 5.5, 'height_m': .07,
        'drivetrain': {'external_ratio': 1.0}, 'frame': {'forward_axis_in_cad': '+Y', 'up_axis_in_cad': '+Z'},
        'mechanisms': motors_form}))
    return folder


def map_bodies(folder):
    return run([sys.executable, TOOLS / 'map-bodies.py', folder / 'cad' / 'assembly.json',
                '--assignments', folder / 'assignments.json', '--proposal', folder / 'proposal.json',
                '--out', folder / 'bodies.json'])


def setup_robot(folder):
    return run([sys.executable, TOOLS / 'setup-robot.py', '--answers', folder / 'setup.json',
                '--proposal', folder / 'proposal.json', '--controls', folder / 'controls.json',
                '--bodies', folder / 'bodies.json', '--out', folder / 'robot.json'])


def test_map_bodies(work):
    print('\n-- F1 map-bodies refusals and continuous --')
    good_form = {'arm': {'motor': ['arm_left', 'arm_right']}, 'roller': {'motor': 'roller'}}
    bad = json.loads(json.dumps(ARM_AND_ROLLER))
    bad[6]['spinning'] = True
    folder = build_package(work, 'f1-unknown', bad, good_form)
    result = map_bodies(folder)
    check(result.returncode == 1 and 'unknown key "spinning"' in result.stdout and 'Traceback' not in result.stderr,
          'an assignment-file problem is printed by name, with no traceback')
    check(not (folder / 'bodies.json').exists(), 'and no manifest is left behind')

    folder = build_package(work, 'f1-continuous', ARM_AND_ROLLER, good_form)
    result = map_bodies(folder)
    manifest = json.loads((folder / 'bodies.json').read_text()) if (folder / 'bodies.json').exists() else {}
    roller = next((b for b in manifest.get('bodies', []) if b['name'] == 'roller'), {})
    check(result.returncode == 0 and roller.get('continuous') is True,
          '"continuous": true, as the import guide documents, is accepted and kept in the manifest')

    held = json.loads(json.dumps(ARM_AND_ROLLER))
    del held[6]['hold']
    result = map_bodies(build_package(work, 'f1-continuous-hold', held, good_form))
    check(result.returncode == 1 and 'add "hold": false' in result.stdout,
          'a continuous hinge that would hold a pose is refused, naming the fix')
    slide = json.loads(json.dumps(ARM_AND_ROLLER))
    slide[6]['joint'] = 'slide'
    slide[6].update({'min': 0, 'max': .1})
    result = map_bodies(build_package(work, 'f1-continuous-slide', slide, good_form))
    check(result.returncode == 1 and 'continuous is for a spinning hinge' in result.stdout,
          'continuous on a slide is refused')
    return folder


# --------------------------------------------------------------------------- #
# F2: motor lists, and the warnings
# --------------------------------------------------------------------------- #
def test_motor_lists(work):
    print('\n-- F2 motor lists --')
    folder = build_package(work, 'f2-list', ARM_AND_ROLLER,
                           {'arm': {'motor': ['arm_left', 'arm_right']}, 'roller': {'motor': 'roller'}})
    map_bodies(folder)
    result = setup_robot(folder)
    profile = json.loads((folder / 'robot.json').read_text()) if (folder / 'robot.json').exists() else {}
    arm_ports = sorted(m['port'] for m in profile.get('motors', []) if m['assignment'] == 'arm')
    check(result.returncode == 0 and arm_ports == [5, 6],
          f'a motor list wires both arm motors to the arm (ports {arm_ports})')
    arm = next((b for b in profile.get('bodies', []) if b['name'] == 'arm'), {})
    check(arm.get('motors') == 2 and arm.get('cartridge_rpm') == 200, 'and the arm states 2 green motors')
    roller = next((b for b in profile.get('bodies', []) if b['name'] == 'roller'), {})
    check(roller.get('continuous') is True and roller.get('hold') is False,
          'continuous reaches the profile through setup-robot')

    print('\n-- SG1 size and missing CAD motor warnings --')
    check('warning: the CAD envelope' in result.stdout and 'exceeds the 18 in (457 mm) starting size' in result.stdout,
          'a CAD envelope over 457 mm warns about SG1')
    check('warning: your program declares 7 motor port(s) but the CAD draws 6' in result.stdout,
          'a declared motor missing from the CAD warns')
    check('1 600 rpm motor(s) in your program have no 600 rpm motor in the CAD' in result.stdout,
          'the warning names the cartridge that is short')
    check('cannot establish: which of left_front, left_back, right_front, right_back, roller is the one not drawn'
          in result.stdout, 'which motor is missing is reported as unknown, not guessed')
    check('cannot establish: whether the CAD is in the starting configuration' in result.stdout,
          'whether the CAD pose is the starting pose is reported as unknown')
    check(result.returncode == 0, 'warnings do not stop the profile being built')
    loads = run([HEADLESS, folder / 'robot.json', 'idle', '0.1'])
    check(loads.returncode == 0, 'the profile with a continuous roller loads in the simulator')

    folder = build_package(work, 'f2-single', ARM_AND_ROLLER,
                           {'arm': {'motor': 'arm_left'}, 'roller': {'motor': 'roller'}})
    map_bodies(folder)
    result = setup_robot(folder)
    check(result.returncode == 1 and 'motor "arm_right" is left over for the drivetrain' in result.stdout
          and 'mechanisms.arm.motor = ["arm_left", "arm_right"]' in result.stdout,
          'naming one of two arm motors names the stray motor and shows the list form')
    check('arm_right (green)' in result.stdout, 'the cartridge refusal lists each left-over motor and its cartridge')
    check(not (folder / 'robot.json').exists(), 'and no profile is written')

    folder = build_package(work, 'f2-count', ARM_AND_ROLLER,
                           {'arm': {'motor': 'arm_left'}, 'roller': {'motor': 'roller'}})
    controls = json.loads((folder / 'controls.json').read_text())
    for motor in controls['motors']:
        if motor['name'] == 'arm_right':
            motor['drive_side'] = 'unknown'           # not button-bound in this variant
    controls['bindings'] = [b for b in controls['bindings'] if b['motor'] != 'arm_right']
    controls['motors'] = [m for m in controls['motors'] if m['name'] != 'arm_right']
    (folder / 'controls.json').write_text(json.dumps(controls))
    map_bodies(folder)
    result = setup_robot(folder)
    check(result.returncode == 1 and 'the assignment file says 2 motor(s) drive it' in result.stdout,
          'a motor count that disagrees with the assignment file is refused')

    for label, motor, expect in (('list of numbers', [5, 6], 'must be a variable name or a list'),
                                 ('duplicate', ['arm_left', 'arm_left'], 'lists a motor twice')):
        folder = build_package(work, f'f2-{label.replace(" ", "-")}', ARM_AND_ROLLER,
                               {'arm': {'motor': motor}, 'roller': {'motor': 'roller'}})
        map_bodies(folder)
        result = setup_robot(folder)
        check(result.returncode == 1 and expect in result.stdout, f'a motor list with a {label} is refused')
    folder = build_package(work, 'f2-shared', ARM_AND_ROLLER,
                           {'arm': {'motor': ['arm_left', 'arm_right']}, 'roller': {'motor': ['roller', 'arm_left']}})
    map_bodies(folder)
    result = setup_robot(folder)
    check(result.returncode == 1 and 'is listed under both arm and roller' in result.stdout,
          'one motor listed under two mechanisms is refused')


# --------------------------------------------------------------------------- #
# F4-F6: a package's lone PROS file runs, and reaches a body whose command differs
# --------------------------------------------------------------------------- #
OPCONTROL = '''// synthetic rehearsal regression: a lone PROS file, as a robot package keeps it
#include "main.h"
pros::Controller master(pros::E_CONTROLLER_MASTER);
pros::Motor roller(7, pros::E_MOTOR_GEARSET_06, false);
pros::Motor arm_left(5, pros::E_MOTOR_GEARSET_18, false);
pros::Motor arm_right(6, pros::E_MOTOR_GEARSET_18, true);
void opcontrol() {
  while (true) {
    roller.move(master.get_digital(DIGITAL_L1) ? 127 : 0);
    const int arm = master.get_digital(DIGITAL_R1) ? 127 : 0;
    arm_left.move(arm);
    arm_right.move(arm);
    if (master.get_digital(DIGITAL_X)) break;
    pros::delay(10);
  }
}
'''


def test_team_code(work, folder):
    print('\n-- F4-F6 lone PROS file from a package; body command differs from its name --')
    profile = json.loads((folder / 'robot.json').read_text())
    roller = next(b for b in profile['bodies'] if b['name'] == 'roller')
    check(roller.get('command') == 'intake', 'fixture: the roller body is commanded as "intake"')
    (folder / 'program').mkdir(exist_ok=True)
    (folder / 'program' / 'opcontrol.cpp').write_text(OPCONTROL)
    (folder / 'package.json').write_text(json.dumps({'package_version': 1, 'source': {
        'program': {'path': 'program/opcontrol.cpp'}}}))
    sys.path.insert(0, str(TOOLS))
    import importlib.util
    spec = importlib.util.spec_from_file_location('build_pros', TOOLS / 'build-pros-program.py')
    builder = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(builder)
    header = builder.port_map(profile)
    ports = json.loads('[' + header.split('port_assignment[22]={')[1].split('};')[0] + ']')
    check(ports[7] == 'intake' and ports[5] == 'arm' and ports[6] == 'arm',
          f'the port map carries each mechanism\'s command (port 7 -> {ports[7]!r})')

    bridge = work / 'bridge.dylib'
    built = run([TOOLS / 'build-auton-plugin.sh', bridge, ROOT / 'src/pros_bridge.cpp'])
    if not check(built.returncode == 0, 'the PROS bridge builds'):
        print(built.stdout + built.stderr)
        return
    program = work / 'team-program'
    result = run([sys.executable, TOOLS / 'build-pros-program.py', folder / 'robot.json', folder,
                  '--output', program])
    check(result.returncode == 0, 'the package folder builds: its lone .cpp compiles without project.pros')
    if result.returncode:
        print(result.stdout + result.stderr)
        return
    check('"main.h" is the PROS template stand-in' in result.stdout,
          'the build says main.h is a template stand-in, not the team\'s own')
    script = work / 'team.script'
    script.write_text('0.2\n1.2 buttons=l1\n2.2 buttons=r1\n2.4 buttons=x\n2.6\n')
    drive = run([HEADLESS, folder / 'robot.json', 'driver-plugin', bridge, script],
                env={'VEXSIM_PROS_EXECUTABLE': str(program), 'PATH': '/usr/bin:/bin'}, timeout=120)
    log = drive.stdout + drive.stderr
    check(drive.returncode == 0 and 'unknown mechanism' not in log,
          'the original opcontrol() runs; the roller is reached although its command differs from its name')
    import re
    final = re.search(r'opcontrol\(\) returned at [\d.]+ s;.*?arm (-?[\d.e+-]+); roller (-?[\d.e+-]+)', log)
    arm, spun = (float(final[1]), float(final[2])) if final else (0., 0.)
    check(bool(final) and spun > 360 and arm > 30,
          f'L1 spun the roller past one turn and R1 raised the arm, in physics (arm {arm:.1f} deg, roller {spun:.0f} deg)')


def main():
    with tempfile.TemporaryDirectory(prefix='vexsim-rehearsal-fixes-') as directory:
        work = Path(directory)
        test_axles(work)
        test_map_bodies(work)
        test_motor_lists(work)
        test_team_code(work, work / 'f2-list')
    print(f'\n{len(failures)} failure(s)' if failures else '\nall rehearsal regressions pass')
    return 1 if failures else 0


if __name__ == '__main__':
    raise SystemExit(main())
