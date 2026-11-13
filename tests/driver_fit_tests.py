#!/usr/bin/env python3
"""Step 3 fitting workflow: tools/driver-eval.py fit / validate / synth.

    python3 tests/driver_fit_tests.py build/vex-sim-headless

The recovery check makes synthetic runs from the synthetic test tank
(tests/profiles/ratchet_claw.json) with deliberately changed drive_response values,
fits from the default values, and requires the known values back. The data come
from the same simulator, with encoder and IMU noise and per-repetition battery
voltage, so this checks the fitting software, never the physics against a robot.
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
headless = Path(sys.argv[1]).resolve()
spec = importlib.util.spec_from_file_location('driver_eval', root / 'tools/driver-eval.py')
de = importlib.util.module_from_spec(spec)
spec.loader.exec_module(de)
fit_mod = de.fitting()
module = de.this_module()
profile = root / 'tests/profiles/ratchet_claw.json'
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


def temp_profiles():
    return sorted(p.name for p in profile.parent.iterdir() if p.name.startswith('.driver-fit-') or p.name.startswith('.tmp-'))


TRACE_HEADER = '# vexsim-driver-trace/1 source=real\n' + ','.join(de.REQUIRED) + '\n'


def tiny_trace(path, marker='0'):
    rows = [','.join(f'{t * .01:.2f}' if name == 'time_s' else ('drive' if name == 'segment' else
                     ('brake' if name == 'stop' else marker)) for name in de.REQUIRED) for t in range(12)]
    Path(path).write_text(TRACE_HEADER + '\n'.join(rows) + '\n')


def manifest(directory, runs):
    data = {'format': de.RUNS_FORMAT, 'source': 'real', 'runs': runs}
    path = Path(directory) / 'runs.json'
    path.write_text(json.dumps(data))
    return de.load_runs(path)


def run(rid, rep, split, maneuver='straight', trace=None, pose=None):
    out = {'id': rid, 'maneuver': maneuver, 'input_pct': 50, 'lift': 'down', 'repetition': rep,
           'trace': trace or f'{rid}.csv'}
    if split:
        out['split'] = split
    if pose:
        out['pose_trace'] = pose
    return out


# ---- bounds agree with the simulator's validator -----------------------------------
source = (root / 'src/config.cpp').read_text()
cpp = {m.group(1): (float(m.group(2)), float(m.group(3)))
       for m in re.finditer(r'bounded\(d\.(\w+),([-.\d]+),([-.\d]+),', source)}
check(set(cpp) == set(fit_mod.PARAMS), f'the fitter and src/config.cpp name the same parameters ({sorted(cpp)})')
check(all(abs(cpp[n][0] - p['lo']) < 1e-12 and abs(cpp[n][1] - p['hi']) < 1e-12 for n, p in fit_mod.PARAMS.items() if n in cpp),
      'every fitter bound equals the simulator bound')
check(all(p['lo'] <= p['default'] <= p['hi'] and p['unit'] for p in fit_mod.PARAMS.values()),
      'every default lies inside its bounds and every parameter states its unit')

# ---- holdout leakage guards (no simulator) ------------------------------------------
with tempfile.TemporaryDirectory() as directory:
    d = Path(directory)
    for name in ('a1', 'a2', 'a3', 'b1', 'copy'):
        tiny_trace(d / f'{name}.csv', marker='1' if name in ('a3', 'copy') else '0')
    (d / 'pose3.csv').write_text('time_s,x_m,y_m,heading_deg\n0,0,0,90\n')
    ok = manifest(d, [run('a1', 1, 'fit'), run('a2', 2, 'fit'), run('a3', 3, 'holdout')])
    fit_runs, held = fit_mod.guard_split(ok)
    check([r['id'] for r in fit_runs] == ['a1', 'a2'] and [r['id'] for r in held] == ['a3'], 'a clean split passes')
    cases = {
        'an unassigned run': [run('a1', 1, None), run('a3', 3, 'holdout')],
        'repetition 3 marked fit': [run('a1', 1, 'fit'), run('a3', 3, 'fit')],
        'an arc marked fit': [run('a1', 1, 'fit'), run('b1', 1, 'fit', maneuver='arc')],
        'a fit run reusing a held-out trace path': [run('a1', 1, 'fit', trace='a3.csv'), run('a3', 3, 'holdout')],
        'a fit run whose trace is a copy of a held-out trace': [run('a1', 1, 'fit', trace='copy.csv'), run('a3', 3, 'holdout')],
        'a fit run reusing a held-out pose file': [run('a1', 1, 'fit', pose='pose3.csv'), run('a3', 3, 'holdout', pose='pose3.csv')],
        'no fit runs at all': [run('a3', 3, 'holdout')],
    }
    for why, runs in cases.items():
        data = manifest(d, runs)
        message = refused(lambda: fit_mod.guard_split(data))
        check(message is not None and 'fit refused' in message, f'fit refuses {why}')
    # validate refuses a patch that saw a held-out trace.
    data = manifest(d, [run('a1', 1, 'fit'), run('a3', 3, 'holdout')])
    base = {'format': fit_mod.PATCH_FORMAT, 'profile_sha256': sha(profile), 'drive_response': {'source': 'x'},
            'fit_runs': ['a1'], 'fit_trace_sha256': {'a1': sha(d / 'a1.csv')}}
    for why, patch in (('a held-out run among its fit runs', dict(base, fit_runs=['a1', 'a3'])),
                       ('a held-out trace among its fitted hashes', dict(base, fit_trace_sha256={'x': sha(d / 'a3.csv')})),
                       ('a profile changed since the fit', dict(base, profile_sha256='0' * 64))):
        (d / 'patch.json').write_text(json.dumps(patch))
        args = argparse.Namespace(runs=str(d / 'runs.json'), profile=str(profile), patch=str(d / 'patch.json'),
                                  output=str(d / 'val'), tolerances=None, allow_profile_change=False, jobs=2,
                                  headless=str(headless))
        message = refused(lambda: fit_mod.validate(module, args))
        check(message is not None and 'validation refused' in message, f'validate refuses {why}')
    args = argparse.Namespace(runs=str(d / 'runs.json'), profile=str(profile), output=str(profile), params=None,
                              iterations=2, jobs=2, headless=str(headless))
    check('will not overwrite the profile' in (refused(lambda: fit_mod.fit(module, args)) or ''),
          'fit refuses an output path that is the profile')

# ---- identifiability analysis on known Jacobians ------------------------------------
residual = [((i * 7919) % 13 - 6) / 600 for i in range(400)]
independent = [[(i % 5) / 5, ((i * 3) % 7) / 7] for i in range(400)]
collinear = [[(i % 5) / 5, 2 * (i % 5) / 5 + 1e-6 * (i % 3)] for i in range(400)]
_, pairs = fit_mod.identifiability(independent, residual, ['a', 'b'])
check(pairs == [], 'independent parameters are not flagged')
_, pairs = fit_mod.identifiability(collinear, residual, ['a', 'b'])
check(len(pairs) == 1 and abs(pairs[0][2]) > .95, 'collinear parameters are reported as an ambiguous pair')
report, _ = fit_mod.identifiability([[r[0], 0.0] for r in independent], residual, ['a', 'b'])
check(report['b']['sensitivity'] == 0, 'a parameter that moves nothing has zero sensitivity')

# ---- the simulator refuses bad drive_response blocks --------------------------------
base_profile = json.loads(profile.read_text())
example = json.loads((root / 'robots/example/robot.json').read_text())
bad = {
    'an unknown key': {'source': 's', 'torque_scael': 1},
    'a value given as text': {'source': 's', 'torque_scale': '0.9'},
    'a missing source': {'torque_scale': .9},
    'torque_scale below its bound': {'source': 's', 'torque_scale': .1},
    'a delay written in milliseconds': {'source': 's', 'command_delay_s': 12},
    'a delay off the physics step': {'source': 's', 'command_delay_s': .005},
    'negative friction': {'source': 's', 'friction_torque_nm': -.01},
}
for why, block in bad.items():
    path = profile.parent / '.tmp-drive-response.json'
    path.write_text(json.dumps(dict(base_profile, drive_response=block)))
    result = subprocess.run([str(headless), str(path), 'forward', '0.05'], capture_output=True, text=True)
    path.unlink()
    check(result.returncode != 0 and 'drive_response' in result.stderr, f'the simulator refuses {why}')
path = root / 'robots/example/.tmp-drive-response.json'
path.write_text(json.dumps(dict(example, drive_response={'source': 's', 'side_balance': .05})))
result = subprocess.run([str(headless), str(path), 'forward', '0.05'], capture_output=True, text=True)
path.unlink()
check(result.returncode != 0 and 'tank drives only' in result.stderr, 'the simulator refuses side_balance on an X-drive')
path = profile.parent / '.tmp-drive-response.json'
path.write_text(json.dumps(dict(base_profile, drive_response={'source': 'defaults'})))
pose = lambda out: [line.split(' wall=')[0] for line in out.splitlines() if line.startswith('time=')]
plain = pose(subprocess.run([str(headless), str(profile), 'forward', '1'], capture_output=True, text=True).stdout)
block = pose(subprocess.run([str(headless), str(path), 'forward', '1'], capture_output=True, text=True).stdout)
path.unlink()
check(plain and plain == block, 'a drive_response block at its defaults changes nothing')

# ---- recovery of deliberately changed parameters ------------------------------------
truth = {'torque_scale': .8, 'free_speed_scale': .92, 'friction_torque_nm': .03, 'viscous_drag_nm_per_rad_s': .0,
         'brake_scale': 1.6, 'command_delay_s': .012, 'side_balance': .04, 'yaw_inertia_scale': 1.4}
tolerance = {'torque_scale': .03, 'free_speed_scale': .01, 'friction_torque_nm': .004, 'viscous_drag_nm_per_rad_s': .0005,
             'brake_scale': .1, 'command_delay_s': .0041, 'side_balance': .005, 'yaw_inertia_scale': .1}
work = Path(tempfile.mkdtemp(prefix='vexsim-driver-fit-'))
try:
    truth_path = profile.parent / '.tmp-truth.json'
    truth_path.write_text(json.dumps(dict(base_profile, drive_response=dict(truth, source='synthetic truth'))))
    try:
        keys = 'straight_25_down,straight_100_down,coast_100,reverse_100,point_turn_100_down'
        result = subprocess.run([sys.executable, str(root / 'tools/driver-eval.py'), 'synth', str(truth_path), str(work / 'data'),
                                 '--only', keys, '--headless', str(headless)], capture_output=True, text=True)
        check(result.returncode == 0, 'synth writes a run set: ' + result.stderr[-300:])
        result = subprocess.run([sys.executable, str(root / 'tools/driver-eval.py'), 'synth', str(truth_path), str(work / 'flat'),
                                 '--only', 'straight_50_down,straight_100_down', '--headless', str(headless)],
                                capture_output=True, text=True)
        result = subprocess.run([sys.executable, str(root / 'tools/driver-eval.py'), 'synth', str(truth_path), str(work / 'nopose'),
                                 '--only', 'straight_50_down,point_turn_100_down', '--no-pose', '--headless', str(headless)],
                                capture_output=True, text=True)
        check(result.returncode == 0, 'synth writes an untracked run set')
    finally:
        truth_path.unlink()
    data = json.loads((work / 'data/runs.json').read_text())
    check(data['source'] == 'synthetic' and 'never read' not in json.dumps(data) and
          'drive_response' not in json.dumps(data), 'the synthetic manifest is labelled and carries no truth values')
    holdout_paths = {str((work / 'data' / r['trace']).resolve()) for r in data['runs'] if r['split'] == 'holdout'}
    check(len(holdout_paths) == 5, 'every third repetition is held out')
    before = sha(profile)
    fit_mod.parsed_paths.clear()
    args = argparse.Namespace(runs=str(work / 'data/runs.json'), profile=str(profile), output=str(work / 'fit'),
                              params=None, iterations=15, jobs=8, headless=str(headless))
    fit_mod.fit(module, args)
    check(not holdout_paths & set(fit_mod.parsed_paths), 'fit parsed no held-out trace')
    check(len(set(fit_mod.parsed_paths)) == 10, 'fit parsed exactly the ten fit traces')
    check(sha(profile) == before, 'fit left the active profile byte-for-byte unchanged')
    check(temp_profiles() == [], 'fit removed its temporary candidate profiles')
    report = json.loads((work / 'fit/fit-report.json').read_text())
    patch = json.loads((work / 'fit/drive-response-patch.json').read_text())
    for name, value in truth.items():
        got = report['parameters'][name]['value']
        check(abs(got - value) <= tolerance[name] and report['parameters'][name]['status'].startswith('fitted'),
              f'recovers {name} = {value:g} (got {got:.5g}, within {tolerance[name]:g})')
    check(set(patch['fit_runs']) == {r['id'] for r in data['runs'] if r['split'] == 'fit'} and
          set(patch['holdout_runs_excluded']) == {r['id'] for r in data['runs'] if r['split'] == 'holdout'},
          'the patch records which runs it used and which it excluded')
    check(all('motor-reported voltage' in r['voltage_source'] for r in report['runs']),
          'every fit run is replayed at the voltage its motors reported')
    check((work / 'fit/fit-report.md').read_text().startswith('# Drive response fit') and
          'not evidence about a robot' in (work / 'fit/fit-report.md').read_text(), 'the readable report says it is synthetic')
    # Held-out validation: the fitted patch passes, the uncalibrated profile does not.
    args = argparse.Namespace(runs=str(work / 'data/runs.json'), profile=str(profile), patch=str(work / 'fit/drive-response-patch.json'),
                              output=str(work / 'val'), tolerances=None, allow_profile_change=False, jobs=8, headless=str(headless))
    fit_mod.validate(module, args)
    validation = json.loads((work / 'val/validation-report.json').read_text())
    proposed, current = validation['variants']['proposed']['verdict'], validation['variants']['current']['verdict']
    check(proposed.startswith('SYNTHETIC') and 'PASS' in proposed, f'the fitted patch passes held-out runs ({proposed})')
    check('FAIL' in current, f'the uncalibrated profile fails the same held-out runs ({current})')
    check(any(e['id'].startswith('reverse') and e['metrics']['t90_s']['pass'] for e in validation['variants']['proposed']['runs']),
          'a reverse run with command delay gets the right direction for its rise time')
    # Without tracked pose no verdict can be a pass.
    (work / 'truth-patch.json').write_text(json.dumps(dict(patch, fit_runs=[], fit_trace_sha256={},
                                                          drive_response=dict(truth, source='truth'))))
    args = argparse.Namespace(runs=str(work / 'nopose/runs.json'), profile=str(profile), patch=str(work / 'truth-patch.json'),
                              output=str(work / 'val-nopose'), tolerances=None, allow_profile_change=False, jobs=8,
                              headless=str(headless))
    fit_mod.validate(module, args)
    verdict = json.loads((work / 'val-nopose/validation-report.json').read_text())['variants']['proposed']['verdict']
    check(('INDICATIVE ONLY' in verdict or 'NOT VALIDATED' in verdict) and 'PASS:' not in verdict,
          f'untracked held-out runs can only be indicative ({verdict})')
    # Straight runs only: yaw inertia cannot be identified and is not proposed.
    args = argparse.Namespace(runs=str(work / 'flat/runs.json'), profile=str(profile), output=str(work / 'fit-flat'),
                              params='torque_scale,yaw_inertia_scale', iterations=10, jobs=8, headless=str(headless))
    fit_mod.fit(module, args)
    flat = json.loads((work / 'fit-flat/fit-report.json').read_text())
    flat_patch = json.loads((work / 'fit-flat/drive-response-patch.json').read_text())
    status = flat['parameters']['yaw_inertia_scale']['status']
    check(status.startswith('not identifiable') or status.startswith('poorly') or status.startswith('ambiguous'),
          f'yaw inertia from straight runs alone is reported unidentifiable ({status})')
    check('yaw_inertia_scale' not in flat_patch['drive_response'] and 'torque_scale' in flat_patch['drive_response'],
          'an unidentifiable parameter is kept out of the patch; an identified one is in it')
finally:
    shutil.rmtree(work, ignore_errors=True)
    for name in temp_profiles():
        (profile.parent / name).unlink(missing_ok=True)

if failures:
    print(f'{len(failures)} driver-fit check(s) failed')
    sys.exit(1)
print('driver-fit checks passed')
