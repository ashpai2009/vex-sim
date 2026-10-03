#!/usr/bin/env python3
"""The new-CAD acceptance procedure, proved on synthetic robots before real CAD.

1. A synthetic mated Onshape tank (tests/onshape_fixture.py) imported offline,
   with a synthetic team program (tests/fixtures/acceptance_tank): every
   simulation check passes, the original autonomous() and opcontrol() run, each
   bound button moves its mechanism, and unverified values stay REVIEW.
2. Negative controls: the same import with its drive sides swapped, and with a
   button bound to the wrong mechanism, must FAIL or be flagged.
3. A STEP quick-drive robot is labelled rigid and provisional, never accepted.

Synthetic evidence only: none of this measures a real robot.

    python3 tests/acceptance_check_tests.py path/to/vex-sim-headless
"""
import importlib.util
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tests'))
import onshape_fixture  # noqa: E402
from quick_step_tests import write_box  # noqa: E402

headless = Path(sys.argv[1]).resolve()
failures = []


def check(okay, why):
    print(('PASS ' if okay else 'FAIL ') + why)
    if not okay:
        failures.append(why)


def accept(robot, *extra):
    run = subprocess.run([sys.executable, str(ROOT / 'tools/acceptance-check.py'), str(robot),
                          '--headless', str(headless), *map(str, extra)], capture_output=True, text=True,
                         timeout=1200)
    rows = {}
    for line in run.stdout.splitlines():
        found = re.match(r'(PASS|FAIL|REVIEW|N/A)\s+([^:]+): (.*)', line)
        if found:
            rows[found[2]] = (found[1], found[3])
    return run, rows


with tempfile.TemporaryDirectory(prefix='vexsim-acceptance-test-') as directory:
    work = Path(directory)
    onshape_fixture.tank_robot(work / 'onshape')
    imported = subprocess.run([sys.executable, str(ROOT / 'tools/import-onshape.py'), str(work / 'tank'),
                               '--fetched', str(work / 'onshape'), '--program', str(work / 'onshape/program.cpp'),
                               '--simulator', str(headless)], capture_output=True, text=True, timeout=1200)
    check(imported.returncode == 0, 'the synthetic mated tank imports and passes its own physics proof')
    program = ROOT / 'tests/fixtures/acceptance_tank'

    run, rows = accept(work / 'tank', '--program', program)
    print(run.stdout[-4000:])
    status = {name: value[0] for name, value in rows.items()}
    check(run.returncode == 0 and 'FAIL' not in status.values(), 'the synthetic tank has no failing check')
    for name in ('settle', 'forward', 'turn', 'bindings', 'autonomous', 'driver forward', 'driver turn',
                 'mechanism lift', 'mechanism claw_pivot', 'mechanism intake_roller'):
        check(status.get(name) == 'PASS', f'{name} passes')
    for button in ('r1', 'r2', 'l1', 'l2', 'y', 'b'):
        check(status.get(f'driver button {button}') == 'PASS', f'original opcontrol() button {button} moves its mechanism')
    check(status.get('game pieces') == 'REVIEW', 'game-piece handling is never presented as inferred from mates')
    check(any(name.startswith('review') and value == 'REVIEW' for name, value in status.items()),
          'unverified ports, mass or estimates remain REVIEW, not PASS')
    report = (work / 'tank' / 'ACCEPTANCE.md').read_text()
    check('does not mean the simulator matches the real robot' in report and
          'Not yet validated against the real robot' in report,
          'the written report says it is simulation-only evidence')
    strict = subprocess.run([sys.executable, str(ROOT / 'tools/acceptance-check.py'), str(work / 'tank'),
                             '--headless', str(headless), '--strict'], capture_output=True, text=True, timeout=1200)
    check(strict.returncode != 0, '--strict refuses a robot with unreviewed values')

    # Negative control: left and right drive motors swapped in the profile.
    swapped = work / 'swapped'
    shutil.copytree(work / 'tank', swapped)
    profile = json.loads((swapped / 'robot.json').read_text())
    sides = {'wheel0': 'wheel3', 'wheel3': 'wheel0'}
    for motor in profile['motors']:
        motor['assignment'] = sides.get(motor['assignment'], motor['assignment'])
    (swapped / 'robot.json').write_text(json.dumps(profile, indent=1))
    run, rows = accept(swapped, '--program', program)
    check(rows.get('driver turn', ('',))[0] == 'FAIL',
          f'swapped drive sides are caught: the right stick turns the wrong way ({rows.get("driver turn")})')

    # Negative control: R1 bound to the claw although the program raises the lift.
    rebound = work / 'rebound'
    shutil.copytree(work / 'tank', rebound)
    profile = json.loads((rebound / 'robot.json').read_text())
    for action in profile['controls']['actions']:
        if action['buttons'] == ['r1']:
            action['action'] = 'claw_pivot'
        elif action['buttons'] == ['l1']:
            action['action'] = 'lift'
    (rebound / 'robot.json').write_text(json.dumps(profile, indent=1))
    run, rows = accept(rebound, '--program', program)
    check(rows.get('driver button r1', ('',))[0] == 'FAIL',
          f'a button bound to the wrong mechanism is flagged ({rows.get("driver button r1")})')

    # STEP quick-drive: rigid, provisional, never accepted.
    spec = importlib.util.spec_from_file_location('quick_step', ROOT / 'tools/quick-step.py')
    quick = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(quick)
    source = work / 'step'
    source.mkdir()
    write_box(source / 'body.stl')
    (source / 'assembly.json').write_text(json.dumps({
        'schema_version': 1, 'native_loadable': True, 'bounds_m': [[-.17, -.17, 0], [.17, .17, .16]],
        'visual_meshes': [{'body': 'chassis', 'file': 'body.stl', 'rgba': [.5, .6, .7, 1]}]}))
    quick.import_step(work / 'quick', assembly=source / 'assembly.json', name='Quick tank', drive='tank',
                      forward='+Y', wheel_radius_mm=50.8, mass_kg=8, cartridge='blue', external_ratio=2)
    run, rows = accept(work / 'quick')
    check(rows.get('coverage', ('', ''))[0] == 'REVIEW' and 'RIGID' in rows.get('coverage', ('', ''))[1],
          'a STEP quick-drive robot is labelled rigid and provisional')
    check(rows.get('mechanisms', ('',))[0] == 'N/A', 'a STEP quick-drive robot claims no mechanisms')
    check(rows.get('forward', ('',))[0] == 'PASS', 'a STEP quick-drive robot still drives forward')

if failures:
    print(f'{len(failures)} check(s) failed')
    sys.exit(1)
print('PASS: acceptance procedure accepts the synthetic robot, catches planted mistakes, '
      'and labels STEP quick-drive rigid (synthetic evidence only)')
