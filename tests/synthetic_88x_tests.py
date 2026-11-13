#!/usr/bin/env python3
"""The second import fixture, 88X: does the import generalize beyond 99R and 1516X?

88X is a LABELLED SYNTHETIC FIXTURE (tests/fixtures/synthetic_88x): no team, no
robot. It differs from 99R in everything the importer reads: an X-drive with its
drive ports out of numeric order, a two-motor slide lift written as a VEXcode
motor_group, a pneumatic clamp on the lift, and VEXcode driver code. The failures it
exposed are fixed at their cause and checked here:

  * parse-opcontrol.py: a VEXcode motor_group's buttons reach its member motors; a
    button read into a variable (`bool aPressed = ...ButtonA.pressing()`) counts as
    that button; `Clamp.set(clamped)` after `clamped = !clamped` is a toggle.
  * import-review.py asked a piston for a motor, a gear ratio and up/down buttons;
    it now asks which solenoid fires it (`BODY.piston`).
  * setup-robot.py gave X-drive ports to wheels in numeric order, which drives the
    wrong corners when the front-left motor is not the lowest port, and the only fix
    was editing controls.json; `drivetrain.wheels` in the setup form now states it.
  * team code could not fire a piston (pros::adi::DigitalOut threw, VEXcode
    digital_out was a stub); a pneumatic body's `adi_port` now connects them.
  * VEXcode spin(dir, velocity, percent) was sent open loop; it is now a velocity
    target, as VEXcode documents.

The STEP is generated with the optional CAD environment (.deps/cad-venv); without it
the parser and profile checks still run and the pipeline is reported as skipped.
Simulator results are about the fixture's profile, never about a real robot.

    python3 -B tests/synthetic_88x_tests.py [vex-sim-headless]
"""
import json
import math
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT / 'tools'
FIXTURE = ROOT / 'tests' / 'fixtures' / 'synthetic_88x'
CAD_PYTHON = ROOT / '.deps' / 'cad-venv' / 'bin' / 'python'
HEADLESS = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else ROOT / 'build' / 'vex-sim-headless'
failures = []


def check(condition, why):
    if not condition:
        failures.append(why)
    print(('PASS ' if condition else 'FAIL ') + why)
    return condition


def run(command, **kwargs):
    kwargs.setdefault('timeout', 600)
    # A macOS framework Python sets __PYVENV_LAUNCHER__; a venv interpreter (the CAD
    # environment) that inherits it loses its own site-packages.
    kwargs.setdefault('env', {k: v for k, v in os.environ.items() if k != '__PYVENV_LAUNCHER__'})
    return subprocess.run([str(c) for c in command], capture_output=True, text=True, **kwargs)


def test_parser(work):
    print('\n-- parse-opcontrol.py on VEXcode idioms --')
    out = work / 'controls.json'
    run([sys.executable, TOOLS / 'parse-opcontrol.py', FIXTURE / 'main.cpp', '--out', out])
    controls = json.loads(out.read_text())
    lift = sorted((b['motor'], b['button'], b['direction']) for b in controls['bindings'])
    check(lift == [('LiftLeft', 'r1', 1), ('LiftLeft', 'r2', -1), ('LiftRight', 'r1', 1), ('LiftRight', 'r2', -1)],
          f'buttons that move the motor_group reach both members (got {lift})')
    check(controls.get('groups') == {'Lift': ['LiftLeft', 'LiftRight']}, 'the group and its members are recorded')
    check(controls['piston_bindings'] == [{'button': 'a', 'piston': 'Clamp', 'action': 'toggle', 'on_press': True}]
          or [(b['button'], b['action']) for b in controls['piston_bindings']] == [('a', 'toggle')],
          f'a hand-written edge detector on A toggles the clamp (got {controls["piston_bindings"]})')
    check(not any('LiftLeft' in p or 'Lift"' in p or 'Clamp' in p for p in controls['problems']),
          'no false "not a declared motor" or "no button fires it" problems')
    # A bool that does not come from a button binds nothing.
    text = (FIXTURE / 'main.cpp').read_text().replace('bool aPressed = Controller1.ButtonA.pressing();',
                                                      'bool aPressed = Brain.Screen.pressing();')
    (work / 'screen.cpp').write_text(text)
    run([sys.executable, TOOLS / 'parse-opcontrol.py', work / 'screen.cpp', '--out', work / 'screen.json'])
    screen = json.loads((work / 'screen.json').read_text())
    check(not screen['piston_bindings'], 'a variable read from something other than a button binds no button')


def test_adi_validation(work):
    print('\n-- adi_port validation --')
    base = json.loads((ROOT / 'tests' / 'profiles' / 'ratchet_claw.json').read_text())
    if 'asset_root' not in base and not Path(base.get('field_file', 'x')).is_absolute():
        pass
    cases = [('pneumatic', 'claw', 'B', None),
             ('motor body', 'jaw', 'B', 'adi_port names the solenoid of a pneumatic body'),
             ('bad letter', 'claw', 'Z', 'adi_port must be one 3-wire port letter')]
    for label, body_name, port, expect in cases:
        profile = json.loads(json.dumps(base))
        for body in profile['bodies']:
            if body['name'] == body_name:
                body['adi_port'] = port
        path = ROOT / 'tests' / 'profiles' / f'.adi-{label.replace(" ", "-")}.tmp.json'
        path.write_text(json.dumps(profile))
        try:
            result = run([HEADLESS, path, 'idle', '0.05'])
        finally:
            path.unlink()
        if expect is None:
            check(result.returncode == 0, f'{label}: adi_port on a pneumatic body loads')
        else:
            check(result.returncode != 0 and expect in result.stdout + result.stderr, f'{label}: refused ("{expect}")')


def apply_answers(form, answers):
    for dotted, value in answers.items():
        if dotted.startswith('_'):
            continue
        holder = form
        *path, last = dotted.split('.')
        for key in path:
            holder = holder.setdefault(key, {})
        holder[last] = value
    return form


def segments(stdout, pattern):
    rows = {}
    for line in stdout.splitlines():
        match = re.search(pattern, line)
        if match:
            rows[match['label']] = {k: float(v) for k, v in match.groupdict().items() if k != 'label'}
    return rows


def test_pipeline(work):
    print('\n-- 88X through the whole import --')
    if not CAD_PYTHON.exists():
        print('SKIP the STEP pipeline: no .deps/cad-venv (the parser and profile checks above still ran)')
        return
    step = work / 'in' / '88x.step'
    step.parent.mkdir()
    result = run([CAD_PYTHON, FIXTURE / 'make_step.py', step])
    if not check(result.returncode == 0 and step.exists(), 'the fixture STEP is generated'):
        return
    package = work / 'pkg'
    run([sys.executable, TOOLS / 'robot-package.py', 'new', package, '--name', '88X synthetic (labelled fixture)',
         '--cad', step, '--program', FIXTURE / 'main.cpp'])
    run([CAD_PYTHON, TOOLS / 'convert-step.py', package / 'cad' / '88x.step', package / 'cad'])
    result = run([sys.executable, TOOLS / 'propose-mechanisms.py', package / 'cad' / 'assembly.json',
                  '--out', package / 'proposal.json'])
    proposal = json.loads((package / 'proposal.json').read_text())
    check(proposal['drivetrain']['layout'] == 'x_drive' and 'thinnest local axis of its mesh' in result.stdout,
          'the proposer reads an X-drive from the wheel meshes')
    run([sys.executable, TOOLS / 'parse-opcontrol.py', package / 'program' / 'main.cpp', '--out', package / 'controls.json'])
    (package / 'assignments.json').write_text((FIXTURE / 'assignments.json').read_text())
    result = run([sys.executable, TOOLS / 'map-bodies.py', package / 'cad' / 'assembly.json', '--assignments',
                  package / 'assignments.json', '--proposal', package / 'proposal.json', '--out', package / 'bodies.json'])
    check(result.returncode == 0 and '21 of 21 component(s) assigned across 7 bodies' in result.stdout,
          'every part is placed on the seven bodies')
    run([sys.executable, TOOLS / 'setup-robot.py', '--template', package / 'setup.json', '--bodies',
         package / 'bodies.json', '--controls', package / 'controls.json'])
    form = json.loads((package / 'setup.json').read_text())
    check(sorted(form['mechanisms']) == ['clamp', 'lift'] and 'piston' in form['mechanisms']['clamp']
          and 'motor' not in form['mechanisms']['clamp'], 'the form asks the clamp for its piston, the lift for motors')
    check(any(line.startswith('Clamp: port A') for line in form.get('_program_pistons', [])),
          'the program\'s piston is listed with its port')
    answers = json.loads((FIXTURE / 'setup-answers.json').read_text())
    (package / 'setup.json').write_text(json.dumps(apply_answers(form, answers)))
    typed = [k for k in answers if not k.startswith('_')]

    template = work / 'review.json'
    run([sys.executable, TOOLS / 'import-review.py', '--package', package, '--answers-template', template])
    names = json.loads(template.read_text())['answers']
    check(not any(k.startswith('clamp.') and k.split('.')[1] in ('motor', 'output_per_motor_rev', 'buttons')
                  for k in names), f'a piston is never asked for a motor, gear ratio or up/down buttons ({sorted(names)})')
    check(all(value is not None for value in names.values()),
          'with the form filled, every remaining review question has a default')
    result = run([sys.executable, TOOLS / 'import-review.py', '--package', package, '--answers', template,
                  '--simulator', HEADLESS], timeout=900)
    check(result.returncode == 0 and 'reached both ends' in result.stdout,
          'the unattended review builds the profile and both mechanisms reach both ends')
    check('exceeds the 18 in' not in result.stdout, 'a 398 mm envelope raises no SG1 warning')
    profile = json.loads((package / 'robot.json').read_text())
    wheels = {m['assignment']: m['port'] for m in profile['motors'] if m['assignment'].startswith('wheel')}
    check(wheels == {'wheel0': 11, 'wheel1': 2, 'wheel2': 13, 'wheel3': 4},
          f'drivetrain.wheels puts each program motor on its own corner (got {wheels})')
    clamp = next(b for b in profile['bodies'] if b['name'] == 'clamp')
    check(clamp.get('adi_port') == 'A' and 'bodies.clamp.adi_polarity' in profile['provisional']
          and 'bodies.clamp.reflected_inertia' not in profile['provisional'],
          'the clamp records its 3-wire port, its polarity is provisional, and it has no rotor inertia flag')
    print(f'  the operator typed {len(typed)} value(s) into the generated form; the review answers and the '
          'controller script were generated and used unedited')

    script = work / 'check.script'
    result = run([sys.executable, TOOLS / 'controller-check.py', package / 'robot.json', '--out', script,
                  '--run', HEADLESS])
    check(result.returncode == 0 and 'PASS strafe_right' in result.stdout and 'PASS clamp_toggled' in result.stdout
          and 'PASS lift_up' in result.stdout, 'the generated script drives, strafes, lifts and toggles the clamp')

    bridge = work / 'bridge.dylib'
    if not check(run([TOOLS / 'build-auton-plugin.sh', bridge, ROOT / 'src' / 'pros_bridge.cpp']).returncode == 0,
                 'the bridge builds'):
        return
    program = work / 'team-program'
    result = run([sys.executable, TOOLS / 'build-pros-program.py', '--sdk', 'vexcode', package / 'robot.json',
                  package, '--output', program], timeout=900)
    if not check(result.returncode == 0, 'the original VEXcode usercontrol() builds from the package folder'):
        print(result.stdout[-1500:] + result.stderr[-1500:])
        return
    drive = run([HEADLESS, package / 'robot.json', 'driver-plugin', bridge, script],
                env={'VEXSIM_PROS_EXECUTABLE': str(program), 'PATH': '/usr/bin:/bin'}, timeout=300)
    rows = segments(drive.stdout, r'\[(?:\S+=\S+ )*label=(?P<label>\S+)\] until \S+ s; robot at (?P<x>\S+), (?P<y>\S+) m, '
                                  r'heading (?P<h>\S+) deg;.*?lift (?P<lift>-?[\d.e+-]+); clamp (?P<clamp>-?[\d.e+-]+)')
    if not check(drive.returncode == 0 and 'clamp_restored' in rows, 'the team program runs the whole script'):
        print(drive.stdout[-1500:] + drive.stderr[-1500:])
        return
    turned = rows['turn_right']['h'] - rows['drive_back_settle']['h']
    check(turned < -30, f'the team\'s own X-drive mixing turns clockwise on a right stick ({turned:+.1f} deg)')
    h = math.radians(rows['turn_right_settle']['h'])
    dx = rows['strafe_right']['x'] - rows['turn_right_settle']['x']
    dy = rows['strafe_right']['y'] - rows['turn_right_settle']['y']
    right = dx * math.cos(h) + dy * math.sin(h)
    check(right > .3, f'and strafes to the robot\'s right ({right:+.2f} m)')
    check(rows['lift_up']['lift'] > .15 and abs(rows['lift_down']['lift']) < .01, 'R1/R2 run the lift motor_group up and down')
    check(rows['clamp_toggle']['clamp'] > 50 and abs(rows['clamp_restored']['clamp']) < 2,
          'A fires the clamp through digital_out on port A, and fires it back')


def test_pros_piston(work):
    print('\n-- PROS adi::DigitalOut fires a profile piston --')
    profile = json.loads((ROOT / 'tests' / 'profiles' / 'ratchet_claw.json').read_text())
    for body in profile['bodies']:
        if body['name'] == 'claw':
            body['adi_port'] = 'B'
    path = ROOT / 'tests' / 'profiles' / '.pros-piston.tmp.json'
    path.write_text(json.dumps(profile))
    try:
        bridge = work / 'bridge.dylib'
        run([TOOLS / 'build-auton-plugin.sh', bridge, ROOT / 'src' / 'pros_bridge.cpp'])
        script = work / 'piston.script'
        script.write_text('0.3\n0.4 buttons=a\n1.2\n1.3 buttons=a\n2.1\n2.2 buttons=x\n2.4\n')
        results = {}
        for label, flags in (('mapped', []), ('unmapped', ['-DPISTON_UNMAPPED_PORT'])):
            program = work / f'piston-{label}'
            built = run([sys.executable, TOOLS / 'build-pros-program.py', path, ROOT / 'tests' / 'fixtures' / 'pros_piston.cpp',
                         *flags, '--output', program], timeout=900)
            if not check(built.returncode == 0, f'the {label} PROS piston fixture builds'):
                print(built.stdout[-800:] + built.stderr[-800:])
                return
            results[label] = run([HEADLESS, path, 'driver-plugin', bridge, script],
                                 env={'VEXSIM_PROS_EXECUTABLE': str(program), 'PATH': '/usr/bin:/bin'}, timeout=300)
        claw = [float(v) for v in re.findall(r'; claw (-?[\d.e+-]+)(?! deg)', results['mapped'].stdout)]
        check(results['mapped'].returncode == 0 and len(claw) >= 5 and claw[2] > claw[0] + 30 and abs(claw[4] - claw[0]) < 3,
              f'set_value(true) on port B extends the piston and false retracts it (claw {claw[:5]})')
        log = results['unmapped'].stdout + results['unmapped'].stderr
        check(results['unmapped'].returncode != 0 and 'ADI digital output on port C' in log
              and 'no piston in the profile states this adi_port' in log,
              'a port no profile piston claims is refused by name, not silently ignored')
    finally:
        path.unlink()


def main():
    with tempfile.TemporaryDirectory(prefix='vexsim-88x-') as directory:
        work = Path(directory)
        test_parser(work)
        test_adi_validation(work)
        test_pros_piston(work)
        test_pipeline(work)
    print(f'\n{len(failures)} failure(s)' if failures else '\nall 88X import regressions pass (synthetic fixture)')
    return 1 if failures else 0


if __name__ == '__main__':
    raise SystemExit(main())
