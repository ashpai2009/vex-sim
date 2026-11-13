#!/usr/bin/env python3
"""Step 4 workflow: tools/contact-eval.py fit / validate / synth / split.

    python3 tests/contact_fit_tests.py build/vex-sim-headless

Synthetic bench tests and runs come from the synthetic contact tank
(tests/profiles/contact_tank.json) with deliberately changed contact_response
values. Recovering them checks the fitting software only; it says nothing about how
any real robot grips a real tile.
"""
import argparse
import hashlib
import importlib.util
import json
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

root = Path(__file__).resolve().parents[1]
headless = str(Path(sys.argv[1]).resolve())
spec = importlib.util.spec_from_file_location('contact_eval', root / 'tools/contact-eval.py')
ce = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ce)
profile = root / 'tests/profiles/contact_tank.json'
base = json.loads(profile.read_text())
failures = []


def check(okay, why):
    print(('PASS ' if okay else 'FAIL ') + why)
    if not okay:
        failures.append(why)


def refused(call):
    try:
        call()
    except SystemExit as error:
        return str(error)
    return None


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def leftovers():
    return sorted(p.name for p in profile.parent.iterdir() if p.name.startswith(('.contact-fit-', '.driver-fit-', '.tmp-')))


def manifest(directory, tests, mass=None):
    path = Path(directory) / 'tests.json'
    path.write_text(json.dumps({'format': ce.TESTS_FORMAT, 'source': 'real', 'mass_kg': base['mass_kg'] if mass is None else mass,
                                'tests': tests}))
    return path


def fit_args(tests, output, **extra):
    values = dict(tests=str(tests), profile=str(profile), output=str(output), runs=None, params=None, iterations=15,
                  jobs=8, headless=headless)
    values.update(extra)
    return argparse.Namespace(**values)


def pull(tid, rep, split, force=20.0, speed=.05):
    entry = {'id': tid, 'test': 'pull_locked_forward', 'repetition': rep, 'speed_m_s': speed, 'force_n': force}
    if split:
        entry['split'] = split
    return entry


# ---- bounds agree with the simulator ------------------------------------------------
source = (root / 'src/config.cpp').read_text()
cpp = {m.group(1): (float(m.group(2)), float(m.group(3))) for m in re.finditer(r'bounded\(k\.(\w+),([-.\d]+),([-.\d]+),', source)}
check(set(cpp) == set(ce.PARAMS), f'the contact fitter and src/config.cpp name the same parameters ({sorted(cpp)})')
check(all(abs(cpp[n][0] - p['lo']) < 1e-12 and abs(cpp[n][1] - p['hi']) < 1e-12 for n, p in ce.PARAMS.items() if n in cpp),
      'every contact bound equals the simulator bound')
check(all(p['lo'] <= p['standard'] <= p['hi'] for p in ce.PARAMS.values()), 'every shared default lies inside its bounds')

# ---- the simulator refuses bad contact_response blocks ------------------------------
for why, block in {'an unknown key': {'source': 's', 'drive_frction': .8}, 'a value given as text': {'source': 's', 'drive_friction': '.8'},
                   'a missing source': {'drive_friction': .8}, 'drive friction above its bound': {'source': 's', 'drive_friction': 2.0},
                   'negative wall friction': {'source': 's', 'wall_friction': -.1},
                   'a slip speed in mm/s': {'source': 's', 'slip_speed_m_s': 80}}.items():
    path = profile.parent / '.tmp-contact-bad.json'
    path.write_text(json.dumps(dict(base, contact_response=block)))
    result = subprocess.run([headless, str(path), 'forward', '.05'], capture_output=True, text=True)
    path.unlink()
    check(result.returncode != 0 and 'contact_response' in result.stderr, f'the simulator refuses {why}')

# ---- guards (no fitting) ------------------------------------------------------------
with tempfile.TemporaryDirectory() as directory:
    d = Path(directory)
    for why, tests in {'an unassigned test': [pull('a', 1, None), pull('b', 3, 'holdout')],
                       'repetition 3 marked fit': [pull('a', 1, 'fit'), pull('b', 3, 'fit')],
                       'a fit test repeating a held-out test exactly': [pull('a', 1, 'fit', 20.0), dict(pull('b', 3, 'holdout', 20.0), repetition=1)],
                       'no fit tests': [pull('b', 3, 'holdout')]}.items():
        path = manifest(d, tests)
        check('fit refused' in (refused(lambda: ce.fit(fit_args(path, d / 'out'))) or ''), f'fit refuses {why}')
    path = manifest(d, [pull('a', 1, 'fit'), pull('b', 3, 'holdout')], mass=base['mass_kg'] * 1.1)
    check('differs from the measured' in (refused(lambda: ce.fit(fit_args(path, d / 'out'))) or ''),
          'fit refuses a profile whose mass disagrees with the measured mass')
    path = manifest(d, [pull('a', 1, 'fit'), pull('b', 3, 'holdout')])
    check('will not overwrite' in (refused(lambda: ce.fit(fit_args(path, profile))) or ''), 'fit refuses to write over the profile')
    held = pull('b', 3, 'holdout')
    patch = {'format': ce.PATCH_FORMAT, 'profile_sha256': sha(profile), 'contact_response': {'source': 'x'},
             'fit_tests': ['a'], 'fit_test_sha256': {'a': ce.entry_hash(pull('a', 1, 'fit'))}}
    for why, bad in {'a held-out test among its fit tests': dict(patch, fit_tests=['a', 'b']),
                     'a held-out test among its fitted hashes': dict(patch, fit_test_sha256={'z': ce.entry_hash(held)}),
                     'a profile changed since the fit': dict(patch, profile_sha256='0' * 64)}.items():
        (d / 'patch.json').write_text(json.dumps(bad))
        args = argparse.Namespace(tests=str(path), profile=str(profile), patch=str(d / 'patch.json'), output=str(d / 'val'),
                                  runs=None, tolerances=None, allow_profile_change=False, jobs=2, headless=headless)
        check('validation refused' in (refused(lambda: ce.validate(args)) or ''), f'validate refuses {why}')

# ---- recovery of deliberately changed coefficients ----------------------------------
truth = {'drive_friction': .7, 'slip_speed_m_s': .08, 'roller_friction': .06, 'roller_slip_speed_m_s': .04,
         'rolling_resistance': .02, 'wall_friction': .25}
tolerance = {'drive_friction': .04, 'slip_speed_m_s': .015, 'roller_friction': .008, 'roller_slip_speed_m_s': .015,
             'rolling_resistance': .003, 'wall_friction': .05}
work = Path(tempfile.mkdtemp(prefix='vexsim-contact-fit-'))
try:
    truth_path = profile.parent / '.tmp-contact-truth.json'
    truth_path.write_text(json.dumps(dict(base, contact_response=dict(truth, source='synthetic truth'))))
    roller_truth = profile.parent / '.tmp-contact-roller.json'
    roller_truth.write_text(json.dumps(dict(base, contact_response={'source': 'synthetic truth', 'roller_friction': .06})))
    try:
        for cmd in (['tools/contact-eval.py', 'synth', str(truth_path), str(work / 'data')],
                    ['tools/driver-eval.py', 'synth', str(roller_truth), str(work / 'runs'), '--only',
                     'point_turn_100_down,point_turn_50_down,straight_100_down']):
            result = subprocess.run([sys.executable, str(root / cmd[0])] + cmd[1:] + ['--headless', headless],
                                    capture_output=True, text=True)
            check(result.returncode == 0, f'{cmd[0]} {cmd[1]} writes synthetic data ' + result.stderr[-200:])
    finally:
        truth_path.unlink()
        roller_truth.unlink()
    data = json.loads((work / 'data/tests.json').read_text())
    check(data['source'] == 'synthetic' and 'contact_response' not in json.dumps(data), 'synthetic tests are labelled and carry no truth')
    before = sha(profile)
    ce.fit(fit_args(work / 'data/tests.json', work / 'fit'))
    report = json.loads((work / 'fit/contact-fit-report.json').read_text())
    patch = json.loads((work / 'fit/contact-response-patch.json').read_text())
    for name, value in truth.items():
        got = report['parameters'][name]['value']
        check(abs(got - value) <= tolerance[name] and report['parameters'][name]['status'].startswith('fitted'),
              f'recovers {name} = {value:g} (got {got:.4g}, within {tolerance[name]:g})')
    check(sha(profile) == before and leftovers() == [], 'fit left the profile unchanged and removed its temporary profiles')
    check(set(patch['holdout_tests_excluded']) == {t['id'] for t in data['tests'] if t['split'] == 'holdout'},
          'the patch records the held-out tests it excluded')
    check('not evidence about a robot' in (work / 'fit/contact-fit-report.md').read_text(), 'the report says it is synthetic')
    args = argparse.Namespace(tests=str(work / 'data/tests.json'), profile=str(profile), patch=str(work / 'fit/contact-response-patch.json'),
                              output=str(work / 'val'), runs=None, tolerances=None, allow_profile_change=False, jobs=8, headless=headless)
    ce.validate(args)
    validation = json.loads((work / 'val/contact-validation-report.json').read_text())
    proposed = sum(e['pass'] for e in validation['variants']['proposed']['tests'])
    current = sum(e['pass'] for e in validation['variants']['current']['tests'])
    total = len(validation['variants']['proposed']['tests'])
    check(proposed >= .8 * total and proposed > current,
          f'the patch passes {proposed} of {total} held-out tests; the uncalibrated profile passes {current}')
    check(validation['variants']['proposed']['static_verdict'].startswith('SYNTHETIC') and
          'not validated' in validation['variants']['proposed']['runs_verdict'],
          'without held-out runs the report says drift, scrub and arcs are not validated')
    # Runs only: turns cannot separate roller friction from rolling resistance.
    empty = work / 'empty.json'
    empty.write_text(json.dumps({'format': ce.TESTS_FORMAT, 'source': 'synthetic', 'mass_kg': base['mass_kg'], 'tests': []}))
    runs = json.loads((work / 'runs/runs.json').read_text())
    held_runs = {r['id'] for r in runs['runs'] if r['split'] == 'holdout'}
    ce.parsed_runs.clear()
    ce.fitlib.parsed_paths.clear()
    ce.fit(fit_args(empty, work / 'fit-runs', runs=str(work / 'runs/runs.json'), params='roller_friction,rolling_resistance'))
    both = json.loads((work / 'fit-runs/contact-fit-report.json').read_text())['parameters']
    check(both['roller_friction']['status'].startswith('ambiguous') and both['rolling_resistance']['status'].startswith('ambiguous'),
          'turns alone leave roller friction and rolling resistance both provisional (inseparable)')
    check(not held_runs & set(ce.parsed_runs) and not any(Path(p).stem in held_runs for p in ce.fitlib.parsed_paths),
          'the run fit read no held-out run')
    ce.fit(fit_args(empty, work / 'fit-roller', runs=str(work / 'runs/runs.json'), params='roller_friction'))
    alone = json.loads((work / 'fit-roller/contact-fit-report.json').read_text())['parameters']['roller_friction']
    check(abs(alone['value'] - .06) < .005 and alone['status'] == 'fitted',
          f'with rolling resistance known, turning scrub recovers roller friction ({alone["value"]:.4f})')
    # A wall push the simulator says is motor-limited is excluded from the grip fit.
    gentle = manifest(work, [dict(id=f'push{r}', test='wall_push', repetition=r, effort=.15, force_n=9.0, split='fit') for r in (1, 2)]
                      + [pull(f'p{r}', r, 'fit', 21.0) for r in (1, 2)])
    ce.fit(fit_args(gentle, work / 'fit-gentle', params='drive_friction'))
    gentle_report = json.loads((work / 'fit-gentle/contact-fit-report.json').read_text())
    check(not any(t['used'] for t in gentle_report['tests'] if t['test'] == 'wall_push') and
          any('motor-limited' in n for n in gentle_report['notes']), 'a motor-limited wall push is reported and not used for grip')
finally:
    shutil.rmtree(work, ignore_errors=True)
    for name in leftovers():
        (profile.parent / name).unlink(missing_ok=True)

if failures:
    print(f'{len(failures)} contact-fit check(s) failed')
    sys.exit(1)
print('contact-fit checks passed')
