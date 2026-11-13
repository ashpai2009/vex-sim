#!/usr/bin/env python3
"""Regressions for an unattended import of an unfamiliar robot.

  1. setup-robot.py --template --bodies keys its mechanisms by the manifest's body
     names, says what each body is, leaves every decision null, and lists the
     program's motors; without --bodies the generic form is unchanged.
  2. A driven body with no motor named is refused by its own name, before the
     drivetrain refusals it causes.
  3. import-review.py asks named questions: --answers-template writes them with their
     defaults; a JSON answer file with a missing, invalid or unknown answer is reported
     by name and nothing is written; a complete one builds the profile. Typed answers
     on stdin still work.
  4. controller-check.py writes a sanity script from the profile's own bindings,
     checks it in the simulator, and lists a mechanism with no binding as NOT TESTED
     instead of inventing one.

Synthetic and public (the 99R-shaped arm-and-roller fixture of
tests/import_rehearsal_fixes_tests.py), so it runs on a clean checkout. Simulator
results here are about the profile, never about a real robot.

    python3 -B tests/import_unattended_tests.py [vex-sim-headless]
"""
import hashlib
import importlib.util
import json
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT / 'tools'
spec = importlib.util.spec_from_file_location('rehearsal', ROOT / 'tests' / 'import_rehearsal_fixes_tests.py')
R = importlib.util.module_from_spec(spec)
spec.loader.exec_module(R)
HEADLESS = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else ROOT / 'build' / 'vex-sim-headless'
failures = []
run = R.run


def check(condition, why):
    if not condition:
        failures.append(why)
    print(('PASS ' if condition else 'FAIL ') + why)
    return condition


def digest(folder):
    return {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(folder.iterdir()) if p.is_file()}


def package(work, name, form, bodies=None):
    folder = R.build_package(work, name, bodies or R.ARM_AND_ROLLER, form)
    # No render mesh: the review would otherwise run the optional CAD optimizer.
    assembly = json.loads((folder / 'cad' / 'assembly.json').read_text())
    assembly['visual_meshes'] = []
    (folder / 'cad' / 'assembly.json').write_text(json.dumps(assembly))
    R.map_bodies(folder)
    return folder


def test_template(work):
    print('\n-- setup-robot.py --template --bodies --')
    folder = package(work, 'template', {})
    out = folder / 'form.json'
    result = run([sys.executable, TOOLS / 'setup-robot.py', '--template', out, '--bodies', folder / 'bodies.json',
                  '--controls', folder / 'controls.json'])
    form = json.loads(out.read_text()) if out.exists() else {}
    mechanisms = form.get('mechanisms') or {}
    check(result.returncode == 0 and sorted(mechanisms) == ['arm', 'roller'],
          f'mechanisms are keyed by the body names (got {sorted(mechanisms)})')
    check(not {'lift', 'intake', 'claw'} & set(mechanisms) and 'roles' not in form,
          'no generic lift/intake/claw entries or roles are offered for a body manifest')
    check(all(entry.get('motor') is None and entry.get('mass_kg') is None for entry in mechanisms.values()),
          'every motor and weight is left null: nothing is filled in from a guess')
    check('driven as "intake"' in mechanisms.get('roller', {}).get('_body', '')
          and '2 motor(s)' in mechanisms.get('arm', {}).get('_body', ''),
          'each entry says what the manifest states (command, motor count)')
    check(any(line.startswith('arm_left: port 5, green') for line in form.get('_program_motors', [])),
          'the program\'s declared motors are listed so their names can be copied exactly')
    generic = folder / 'generic.json'
    run([sys.executable, TOOLS / 'setup-robot.py', '--template', generic])
    plain = json.loads(generic.read_text())
    check(sorted(plain['mechanisms']) == ['claw', 'intake', 'lift'],
          'without --bodies the generic lift/intake/claw form is unchanged')

    print('\n-- a driven body with no motor named --')
    form['mass_kg'], form['height_m'] = 5.5, .07
    out.write_text(json.dumps(form))
    result = run([sys.executable, TOOLS / 'setup-robot.py', '--answers', out, '--proposal', folder / 'proposal.json',
                  '--controls', folder / 'controls.json', '--bodies', folder / 'bodies.json'])
    problems = [line for line in result.stdout.splitlines() if line.startswith('  - ')]
    check(result.returncode == 1 and problems and problems[0].startswith('  - arm is driven but the form does not say'),
          'refused, and the first problem names the body whose motor is missing')
    check(len(problems) == len(set(problems)), 'no problem is printed twice')
    form['mechanisms']['arm']['motor'] = ['arm_left', 'arm_right']
    form['mechanisms']['roller']['motor'] = 'roller'
    out.write_text(json.dumps(form))
    result = run([sys.executable, TOOLS / 'setup-robot.py', '--answers', out, '--proposal', folder / 'proposal.json',
                  '--controls', folder / 'controls.json', '--bodies', folder / 'bodies.json',
                  '--out', folder / 'from-template.json'])
    check(result.returncode == 0, 'the filled body template builds a profile; its note keys are ignored')


def review(folder, *extra, stdin=None):
    return run([sys.executable, TOOLS / 'import-review.py', '--package', folder, *extra],
               input=stdin, timeout=300)


def test_named_answers(work):
    print('\n-- import-review.py named answers --')
    bodies = json.loads(json.dumps(R.ARM_AND_ROLLER))
    for key in ('min', 'max', 'start', 'output_per_motor_rev'):
        del bodies[5][key]                      # arm: travel and ratio not yet measured
    folder = package(work, 'named', {}, bodies)
    form = json.loads((folder / 'setup.json').read_text())
    del form['mass_kg']
    (folder / 'setup.json').write_text(json.dumps(form))
    template = work / 'named-answers.json'
    before = digest(folder)
    result = review(folder, '--answers-template', template)
    answers = json.loads(template.read_text()) if template.exists() else {}
    names = answers.get('answers', {})
    expected = {'arm.travel', 'arm.output_per_motor_rev', 'arm.motor', 'roller.motor',
                'arm.buttons', 'roller.buttons', 'mass_kg', 'arm.mass_kg', 'roller.mass_kg'}
    check(result.returncode == 0 and expected <= set(names),
          f'--answers-template names every question this package asks (missing {sorted(expected - set(names))})')
    check(names.get('arm.motor') is None and names.get('arm.travel') is None and names.get('mass_kg') is None
          and names.get('arm.buttons') == 'program' and names.get('arm.mass_kg') == 'skip',
          'decisions and measurements have no default; optional ones carry the interactive default')
    check(all(key in answers.get('_questions', {}) for key in names), 'every name comes with its question')
    check(digest(folder) == before, 'writing the template changes nothing in the package')

    print('\n-- missing, invalid and unknown answers --')
    partial = {'answers': {'arm.travel': {'min': 90, 'max': -5}, 'arm.motor': ['arm_left', 'no_such_motor'],
                           'roller.motor': 'roller', 'arm.buttons': 'program', 'roller.buttons': 'program',
                           'mass_kg': 5.5, 'arm.mass_kg': 'skip', 'roller.mass_kg': 'skip', 'arm.ratio': .2}}
    path = work / 'partial.json'
    path.write_text(json.dumps(partial))
    result = review(folder, '--answers', path)
    out = result.stdout
    check(result.returncode == 1 and 'missing: arm.output_per_motor_rev' in out,
          'an unanswered question is reported by name')
    check('invalid: arm.travel' in out and 'invalid: arm.motor' in out and 'no_such_motor' in out,
          'an answer that does not check out is reported by name, with the reason')
    check('not asked: arm.ratio' in out, 'a name the package does not ask is reported, not silently ignored')
    check('nothing was written' in out and digest(folder) == before and not (folder / 'robot.json').exists(),
          'nothing is written: no partial profile, assignments or form')

    print('\n-- a complete answer file --')
    names.update({'arm.travel': {'min': -5, 'max': 90, 'start': 0}, 'arm.output_per_motor_rev': .2,
                  'arm.motor': ['arm_left', 'arm_right'], 'roller.motor': 'roller', 'mass_kg': 5.5})
    path.write_text(json.dumps(answers))
    result = review(folder, '--answers', path, '--simulator', HEADLESS)
    profile = json.loads((folder / 'robot.json').read_text()) if (folder / 'robot.json').exists() else {}
    arm = next((b for b in profile.get('bodies', []) if b['name'] == 'arm'), {})
    check(result.returncode == 0 and arm.get('max') == 90 and arm.get('motors') == 2,
          'a complete answer file builds and drives the profile with the answers given')
    check('mechanisms' in result.stdout and 'reached both ends' in result.stdout,
          'the review drives every mechanism to both ends afterwards')

    print('\n-- typed answers still work --')
    typed = package(work, 'typed', {'arm': {'motor': ['arm_left', 'arm_right']}, 'roller': {'motor': 'roller'}})
    result = review(typed, stdin='\n' * 12)
    check(result.returncode == 0 and (typed / 'robot.json').exists(),
          'an interactive review fed on stdin still builds the profile')
    result = review(package(work, 'typed-short', {'arm': {'motor': ['arm_left', 'arm_right']},
                                                  'roller': {'motor': 'roller'}}), stdin='\n')
    check(result.returncode == 1 and '--answers-template' in result.stdout + result.stderr,
          'typed input that ends early says how to review unattended')
    return folder


def test_controller_check(work, folder):
    print('\n-- controller-check.py --')
    profile = folder / 'robot.json'
    script = work / 'check.script'
    result = run([sys.executable, TOOLS / 'controller-check.py', profile, '--out', script, '--run', HEADLESS],
                 timeout=600)
    out = result.stdout
    check(result.returncode == 0 and 'PASS drive_forward' in out and 'PASS turn_right' in out
          and 'PASS arm_up' in out and 'PASS arm_down' in out and 'PASS roller_up' in out,
          'the generated script drives, turns and works each bound mechanism both ways')
    text = script.read_text() if script.exists() else ''
    check('buttons=r1' in text and 'buttons=l2' in text and 'label=arm_up' in text,
          'the script uses the buttons the profile binds')

    data = json.loads(profile.read_text())
    data['controls']['actions'] = [a for a in data['controls']['actions'] if a['action'] != 'intake']
    unbound = work / 'unbound.json'
    unbound.write_text(json.dumps(data))
    result = run([sys.executable, TOOLS / 'controller-check.py', unbound, '--out', work / 'unbound.script',
                  '--run', HEADLESS], timeout=600)
    check('NOT TESTED: roller' in result.stdout and 'roller_up' not in result.stdout
          and 'buttons=l1' not in (work / 'unbound.script').read_text(),
          'a mechanism with no binding is listed NOT TESTED, with no invented button')

    data = json.loads(profile.read_text())
    for action in data['controls']['actions']:
        if action['action'] == 'arm':
            action['value'] = -action['value']   # bindings that drive the arm the wrong way
    swapped = work / 'swapped.json'
    swapped.write_text(json.dumps(data))
    result = run([sys.executable, TOOLS / 'controller-check.py', swapped, '--out', work / 'swapped.script',
                  '--run', HEADLESS], timeout=600)
    check(result.returncode == 0 and 'FAIL arm_up' not in result.stdout and 'PASS arm_up' in result.stdout,
          'a reversed binding is still consistent with itself (R2 now asks for up and gets it)')
    data['controls']['turn']['invert'] = not data['controls']['turn']['invert']
    swapped.write_text(json.dumps(data))
    result = run([sys.executable, TOOLS / 'controller-check.py', swapped, '--out', work / 'swapped.script',
                  '--force', '--run', HEADLESS], timeout=600)
    check(result.returncode == 1 and 'FAIL turn_right' in result.stdout,
          'a turn stick mapped the wrong way round fails the turn check')


def test_warning_actions(work):
    print('\n-- every import warning says what is known and what to do next --')
    folder = package(work, 'warnings', {'arm': {'motor': ['arm_left', 'arm_right']}, 'roller': {'motor': 'roller'}})
    result = run([sys.executable, TOOLS / 'setup-robot.py', '--answers', folder / 'setup.json', '--proposal',
                  folder / 'proposal.json', '--controls', folder / 'controls.json', '--bodies', folder / 'bodies.json',
                  '--out', folder / 'robot.json'])
    warnings = [line for line in result.stdout.splitlines() if line.startswith('  warning: ')]
    check(warnings and all('Next:' in line for line in warnings),
          f'each of {len(warnings)} setup warning(s) ends with the next action')
    check('Not established: which one' in result.stdout and 'cannot establish: which of' in result.stdout,
          'the missing-motor warning separates what is known from what is not')
    check('are guesses, shares or readings from CAD or code, not measurements. Next:' in result.stdout,
          'the provisional list says these are not measurements and how to clear them')
    bodies = json.loads(json.dumps(R.ARM_AND_ROLLER))
    del bodies[5]['max']
    del bodies[5]['output_per_motor_rev']
    folder = package(work, 'no-travel', {}, bodies)
    result = R.map_bodies(folder)
    check('travel is not measured. Established: where the joint is' in result.stdout and 'arm.travel' in result.stdout,
          'unknown travel says what the CAD established and names the review question that settles it')
    check('Next: count the teeth' in result.stdout and 'arm.output_per_motor_rev' in result.stdout,
          'unknown gearing says how to measure it and where to give it')


def main():
    with tempfile.TemporaryDirectory(prefix='vexsim-unattended-') as directory:
        work = Path(directory)
        test_warning_actions(work)
        test_template(work)
        folder = test_named_answers(work)
        test_controller_check(work, folder)
    print(f'\n{len(failures)} failure(s)' if failures else '\nall unattended-import regressions pass')
    return 1 if failures else 0


if __name__ == '__main__':
    raise SystemExit(main())
