#!/usr/bin/env python3
"""Step 4: wheel-tile grip, omni slip, turning scrub and wall pressure.

    python3 tools/contact-eval.py measure PROFILE [--json OUT]                 the standard tests, simulated
    python3 tools/contact-eval.py split TESTS.json                             assign held-out tests by the fixed rule
    python3 tools/contact-eval.py fit TESTS.json PROFILE OUT_DIR [--runs RUNS.json] [--params a,b]
    python3 tools/contact-eval.py validate TESTS.json PROFILE PATCH.json OUT_DIR [--runs RUNS.json] [--tolerances F]
    python3 tools/contact-eval.py synth TRUTH_PROFILE OUT_DIR [--reps N]        known-parameter test data

Bench tests (a `vexsim-contact-tests/1` manifest, docs/CONTACT_CALIBRATION.md) are
spring-scale pulls with the wheels locked and free, forward and sideways, a sideways
glide, a full-power wall push and a wall slide. Each is reproduced by
`vex-sim-headless PROFILE contact-test TEST`. Step 1 runs with tracked pose
(`vexsim-driver-runs/1`: straight drift, point turns, coast, brake) can be added with
`--runs`; they are replayed at their measured motor voltage, with the profile's Step 3
`drive_response` held fixed.

`fit` adjusts the profile's `contact_response` block on **fit** tests and runs only and
writes a patch and a report; the profile is never written. It refuses a run set or
test set that could leak held-out data, and refuses a profile whose mass disagrees with
the measured mass: friction must not absorb a mass error. Motor response (Step 3), mass
and yaw inertia are never fitted here. `validate` judges a patch on held-out tests and
runs only. `synth` makes labelled synthetic data for software checks.
No third-party dependencies.
"""
import argparse
import concurrent.futures
import copy
import datetime
import hashlib
import importlib.util
import json
import math
import os
import random
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('driver_eval', ROOT / 'tools/driver-eval.py')
de = importlib.util.module_from_spec(spec)
spec.loader.exec_module(de)
fitlib = de.fitting()
DE = de.this_module()

TESTS_FORMAT = 'vexsim-contact-tests/1'
PATCH_FORMAT = 'vexsim-contact-response-patch/1'
# Bounds must equal Config::validate() in src/config.cpp (tests/contact_fit_tests.py checks).
PARAMS = {
    'drive_friction': {'unit': '-', 'lo': .2, 'hi': 1.6, 'base': 'drive_friction', 'standard': .9,
                       'from': 'locked-wheel forward pulls (two speeds separate it from slip speed); wall push'},
    'slip_speed_m_s': {'unit': 'm/s', 'lo': .01, 'hi': .5, 'base': 'slip_speed_m_s', 'standard': .12,
                       'from': 'locked-wheel forward pulls at two or more speeds'},
    'roller_friction': {'unit': '-', 'lo': .002, 'hi': .3, 'base': 'roller_friction', 'standard': .035,
                        'from': 'free sideways pulls (minus the free forward pull); sideways glide; point-turn scrub'},
    'roller_slip_speed_m_s': {'unit': 'm/s', 'lo': .005, 'hi': .5, 'base': 'roller_slip_speed_m_s', 'standard': .06,
                              'from': 'free sideways pulls at two or more speeds'},
    'rolling_resistance': {'unit': '-', 'lo': 0.0, 'hi': .08, 'base': 'rolling_resistance', 'standard': .012,
                           'from': 'free forward glide distance and free forward pulls, after the Step 3 drivetrain losses'},
    'wall_friction': {'unit': '-', 'lo': 0.0, 'hi': 1.2, 'base': 'collision_friction', 'standard': .4,
                      'from': 'wall slide: robot driven into the wall and pulled along it'},
}
# Test type -> (measured field in the manifest, field in the simulator output).
TESTS = {'pull_locked_forward': ('force_n', 'force_n'), 'pull_free_forward': ('force_n', 'force_n'),
         'pull_locked_lateral': ('force_n', 'force_n'), 'pull_free_lateral': ('force_n', 'force_n'),
         'lateral_glide': ('distance_m', 'distance_m'), 'forward_glide': ('distance_m', 'distance_m'), 'wall_push': ('force_n', 'wall_force_n'),
         'wall_slide': ('force_n', 'force_n')}
OPTIONS = {'speed_m_s': 'speed', 'height_m': 'height', 'v0_m_s': 'v0', 'effort': 'effort'}
# The standard bench set: two pull speeds separate a friction coefficient from its slip speed.
STANDARD_SET = [('pull_locked_forward', {'speed_m_s': .05}), ('pull_locked_forward', {'speed_m_s': .2}),
                ('pull_free_forward', {'speed_m_s': .05}), ('pull_free_lateral', {'speed_m_s': .05}),
                ('pull_free_lateral', {'speed_m_s': .2}), ('pull_locked_lateral', {'speed_m_s': .05}),
                ('lateral_glide', {'v0_m_s': .5}), ('forward_glide', {'v0_m_s': .5}), ('wall_push', {'effort': 1.0}), ('wall_slide', {'speed_m_s': .05})]
TOLERANCES = {'force_n': {'abs': 1.0, 'rel': .10}, 'distance_m': {'abs': .03, 'rel': .15}}  # proposals
MOTOR_LIMITED_SLIP_M_S = .02
RUN_WEIGHT_SAMPLES = 20     # each tracked run counts like about this many independent residuals
parsed_runs = []            # driver runs whose pose this module read, for leakage tests


def rule_split(test):
    return 'holdout' if int(test.get('repetition', 1)) % 3 == 0 else 'fit'


def entry_hash(test):
    body = {k: v for k, v in test.items() if k not in ('split', 'id')}
    return hashlib.sha256(json.dumps(body, sort_keys=True).encode()).hexdigest()


def load_tests(path):
    path = Path(path)
    data = json.loads(path.read_text())
    if data.get('format') != TESTS_FORMAT:
        raise SystemExit(f'{path}: format must be {TESTS_FORMAT}')
    ids = [t.get('id') for t in data.get('tests', [])]
    if len(ids) != len(set(ids)) or None in ids:
        raise SystemExit(f'{path}: every test needs a unique id')
    for test in data['tests']:
        if test.get('test') not in TESTS:
            raise SystemExit(f'{path}: test {test["id"]}: unknown type {test.get("test")!r}; one of {", ".join(TESTS)}')
        field = TESTS[test['test']][0]
        if not isinstance(test.get(field), (int, float)) or not math.isfinite(test[field]):
            raise SystemExit(f'{path}: test {test["id"]} needs a finite {field}')
        for key in test:
            if key.endswith(('_m_s', '_m')) and key in OPTIONS and not (0 <= test[key] <= 2):
                raise SystemExit(f'{path}: test {test["id"]}: {key} out of range (metres and m/s)')
    data['_dir'] = path.parent
    return data


def spec_of(test):
    """Headless option string for one test's conditions."""
    parts = [f'{OPTIONS[k]}={test[k]:g}' for k in sorted(OPTIONS) if k in test]
    return test['test'], ','.join(parts)


def profile_facts(path):
    profile = json.loads(Path(path).read_text())
    standard = profile.get('physics', 'detailed') == 'standard'
    block = profile.get('contact_response', {})
    start = {}
    for name, p in PARAMS.items():
        start[name] = float(block.get(name, p['standard'] if standard else profile.get(p['base'], p['standard'])))
    return profile, start


class ContactSimulator:
    """contact-test runs for candidate contact_response values, cached and parallel."""

    def __init__(self, profile_path, headless, jobs):
        self.profile_path = Path(profile_path).resolve()
        self.base = json.loads(self.profile_path.read_text())
        self.headless, self.jobs, self.cache, self.count = str(headless), max(1, jobs), {}, 0

    def key(self, values):
        return json.dumps({k: round(float(v), 9) for k, v in values.items()}, sort_keys=True)

    def prefetch(self, candidates, specs, source='contact-eval fit candidate'):
        temps, tasks = [], []
        for values in candidates:
            key = self.key(values)
            missing = [s for s in specs if (key, s) not in self.cache and (key, s) not in {(t[1], t[2]) for t in tasks}]
            if not missing:
                continue
            self.count += 1
            temp = self.profile_path.parent / f'.contact-fit-{os.getpid()}-{self.count}.json'
            profile = copy.deepcopy(self.base)
            profile['contact_response'] = dict({'source': source}, **json.loads(key))
            temp.write_text(json.dumps(profile))
            temps.append(temp)
            tasks += [(temp, key, s) for s in missing]

        def one(task):
            temp, key, (test, options) = task
            result = subprocess.run([self.headless, str(temp), 'contact-test', test] + ([options] if options else []),
                                    capture_output=True, text=True)
            if result.returncode:
                raise SystemExit(f'contact-test {test} failed for {key}:\n{result.stderr.strip()[-500:]}')
            return key, (test, options), json.loads(result.stdout)
        try:
            with concurrent.futures.ThreadPoolExecutor(self.jobs) as pool:
                for key, s, result in pool.map(one, tasks):
                    self.cache[(key, s)] = result
        finally:
            for temp in temps:
                temp.unlink(missing_ok=True)

    def run(self, values, specs, source='contact-eval fit candidate'):
        self.prefetch([values], specs, source)
        key = self.key(values)
        return {s: self.cache[(key, s)] for s in specs}


def uncertainty(test):
    field = TESTS[test['test']][0]
    value = abs(test[field])
    if field == 'force_n':
        return float(test.get('uncertainty_n', max(.5, .03 * value)))
    return float(test.get('uncertainty_m', max(.02, .05 * value)))


def pose_series(trace):
    times, along, lateral, heading, onset = de.local_frame(trace)
    return {'t': times, 'along': along, 'lateral': lateral, 'heading': heading}


def pose_residuals(real, sim):
    out, end = [], min(real['t'][-1], sim['t'][-1])
    n = int(end / .05) + 1
    weight = math.sqrt(RUN_WEIGHT_SAMPLES / max(1, 3 * n))
    for i in range(n):
        t = i * .05
        for name, unit in (('along', .02), ('lateral', .02), ('heading', 2.0)):
            out.append(weight * (fitlib.at(real['t'], real[name], t) - fitlib.at(sim['t'], sim[name], t)) / unit)
    return out


class ContactProblem(fitlib.Problem):
    space = PARAMS
    initial_damping = 1.0   # bench tests couple several coefficients; start near gradient descent

    def __init__(self, sim, tests, runs, run_sim, excluded):
        self.sim, self.tests, self.runs, self.run_sim, self.excluded = sim, tests, runs, run_sim, excluded
        self.specs = sorted({spec_of(t) for t in tests})
        self.scripts = sorted({r['script'] for r in runs})

    def prefetch(self, candidates):
        self.sim.prefetch(candidates, self.specs)
        if self.runs:
            self.run_sim.prefetch(candidates, self.scripts)

    def residual(self, values):
        results = self.sim.run(values, self.specs)
        out = []
        for test in self.tests:
            if test['id'] in self.excluded:
                continue
            measured, simulated = TESTS[test['test']]
            out.append((test[measured] - results[spec_of(test)][simulated]) / uncertainty(test))
        if self.runs:
            traces = self.run_sim.run(values, self.scripts)
            for run in self.runs:
                out += pose_residuals(run['series'], traces[run['script']])
        return out


def guard(data, runs_data):
    problems, fit, held = [], [], []
    for test in data['tests']:
        split = test.get('split')
        if split not in ('fit', 'holdout'):
            problems.append(f'test {test["id"]} has no split; run `contact-eval.py split TESTS.json` first')
        elif split == 'fit' and rule_split(test) == 'holdout':
            problems.append(f'test {test["id"]} is marked fit but repetition {test.get("repetition")} is held out by rule')
        else:
            (fit if split == 'fit' else held).append(test)
    held_hashes = {entry_hash(t): t['id'] for t in held}
    for test in fit:
        if entry_hash(test) in held_hashes:
            problems.append(f'fit test {test["id"]} repeats held-out test {held_hashes[entry_hash(test)]} exactly')
    if problems:
        raise fitlib.FitRefused('fit refused:\n  ' + '\n  '.join(problems))
    fit_runs, held_runs = fitlib.guard_split(runs_data) if runs_data else ([], [])
    if not fit and not fit_runs:
        raise fitlib.FitRefused('fit refused:\n  no fit tests or runs')
    return fit, held, fit_runs, held_runs


def mass_check(data, profile):
    measured = data.get('mass_kg')
    if not isinstance(measured, (int, float)):
        raise fitlib.FitRefused('fit refused: the test manifest needs the measured robot mass_kg')
    if abs(measured - profile['mass_kg']) > .02 * profile['mass_kg']:
        raise fitlib.FitRefused(f'fit refused: the profile mass {profile["mass_kg"]} kg differs from the measured '
                                f'{measured} kg by more than 2%; put the measured mass in the profile first, so friction '
                                'does not absorb a mass error')


def fit(args):
    data = load_tests(args.tests)
    if data.get('source') not in ('real', 'synthetic'):
        raise fitlib.FitRefused('fit needs source real or synthetic')
    runs_data = de.load_runs(args.runs) if args.runs else None
    fit_tests, held_tests, fit_runs, held_runs = guard(data, runs_data)
    profile_path = Path(args.profile).resolve()
    out = Path(args.output).resolve()
    if out == profile_path or profile_path in {out / 'contact-response-patch.json', out / 'contact-fit-report.json'}:
        raise fitlib.FitRefused('fit writes a patch and a report; it will not overwrite the profile')
    profile, start = profile_facts(profile_path)
    mass_check(data, profile)
    out.mkdir(parents=True, exist_ok=True)
    names = args.params.split(',') if args.params else list(PARAMS)
    bad = [n for n in names if n not in PARAMS]
    if bad:
        raise SystemExit(f'unknown parameter(s) {", ".join(bad)}; choose from {", ".join(PARAMS)}')
    notes, log_lines = [], []

    def log(text):
        log_lines.append(text)
        print(text)
    if not profile.get('drive_response') and (any(t['test'].startswith('wall') for t in fit_tests) or fit_runs):
        notes.append('the profile has no Step 3 drive_response: wall tests and driven runs depend on motor torque, '
                     'so fit Step 3 first or these values may absorb a motor error')
    headless = Path(args.headless or ROOT / 'build/vex-sim-headless')
    sim = ContactSimulator(profile_path, headless, args.jobs)
    runs, run_sim = [], None
    if fit_runs:
        facts = fitlib.profile_facts(profile_path, DE)
        run_sim = fitlib.Simulator(profile_path, headless, Path(tempfile.mkdtemp(prefix='contact-fit-')), args.jobs,
                                   profile.get('timestep_s', .002), block='contact_response',
                                   parse=lambda trace, path: pose_series(de.load_trace(path)))
        for run in fit_runs:
            real = de.run_trace(runs_data, run)
            parsed_runs.append(run['id'])
            if real['pose_source'] != 'tracked':
                notes.append(f'run {run["id"]} has no tracked pose and was not used: drift and scrub need tracked pose')
                continue
            trace = fitlib.read_trace(runs_data['_dir'] / run['trace'])
            script, _ = fitlib.replay(de, runs_data, run, trace, facts)
            runs.append({'id': run['id'], 'script': script, 'series': pose_series(real),
                         'sha256': fitlib.sha256(runs_data['_dir'] / run['trace'])})
    # Wall pushes that the simulator says are motor-limited measure motor torque, not grip.
    excluded = set()
    first = sim.run(start, sorted({spec_of(t) for t in fit_tests}))
    for test in fit_tests:
        if test['test'] == 'wall_push' and first[spec_of(test)]['mean_wheel_slip_m_s'] < MOTOR_LIMITED_SLIP_M_S:
            excluded.add(test['id'])
            notes.append(f'{test["id"]}: the wheels do not slip in the simulator, so the push is motor-limited and '
                         'measures Step 3 torque, not grip; not used')
    problem = ContactProblem(sim, fit_tests, runs, run_sim, excluded)
    values = dict(start)
    initial = problem.residual(values)
    status = {n: 'fitted' for n in names}
    neff = 1.0 if not runs else .5
    jac0, _ = problem.jacobian(values, names)
    screen, _ = fitlib.identifiability(jac0, initial, names, neff)
    for name in names:
        if screen[name]['sensitivity'] < 1e-3:
            status[name] = 'not identifiable: no fit test or run responds to it'
    log(f'fitting {", ".join(names)} on {len(fit_tests) - len(excluded)} fit test(s) and {len(runs)} tracked run(s); '
        f'{len(held_tests)} held-out test(s) and {len(held_runs)} held-out run(s) excluded and not read')
    ident = {}
    for attempt in range(len(names) + 1):
        active = [n for n in names if status[n] == 'fitted']
        for name in names:
            if status[name] != 'fitted':
                values[name] = start[name]
        values = fitlib.levenberg_marquardt(problem, values, active, args.iterations, log)
        jac, res = problem.jacobian(values, active)
        ident, pairs = fitlib.identifiability(jac, res, active, neff)
        dropped = False
        for a, b, rho in sorted(pairs, key=lambda p: -abs(p[2])):
            # Neither member of an inseparable pair is fitted: fitting one would make it
            # absorb the other's error. Both stay provisional; the rest are refitted.
            for name, other in ((a, b), (b, a)):
                status[name] = (f'ambiguous with {other} (correlation {rho:+.2f}): left provisional at its current value')
            dropped = True
            break
        if not dropped:
            poor = [n for n in active if ident[n].get('singular') or ident[n].get('sigma_fraction_of_range') is None
                    or ident[n]['sigma_fraction_of_range'] > fitlib.POOR_SIGMA]
            if poor:  # leave only the worst one provisional per pass, then refit the rest
                name = max(poor, key=lambda n: ident[n].get('sigma_fraction_of_range') or math.inf)
                sigma = ident[name].get('sigma_fraction_of_range')
                status[name] = ('not identifiable: singular' if sigma is None else
                                f'poorly determined (1 sigma = {sigma * 100:.0f}% of its range): left provisional')
                dropped = True
        if not dropped:
            break
    final = problem.residual(values)
    proposed = {n: values[n] for n in names if status[n] == 'fitted'}
    for name, value in proposed.items():
        x = fitlib.to_unit(name, value, PARAMS)
        if (x < .01 and PARAMS[name]['lo'] != 0) or x > .99:
            status[name] = 'fitted, AT ITS BOUND: the model may be missing physics or the data disagree'
    results0, results1 = sim.run(start, problem.specs), sim.run(values, problem.specs)
    per_test = []
    for test in fit_tests:
        measured, simulated = TESTS[test['test']]
        s0, s1 = results0[spec_of(test)], results1[spec_of(test)]
        per_test.append({'id': test['id'], 'test': test['test'], 'conditions': spec_of(test)[1], 'measured': test[measured],
                         'start': s0[simulated], 'fitted': s1[simulated], 'unit': measured.split('_')[-1],
                         'used': test['id'] not in excluded, 'peak_rise_m': s1['peak_rise_m'],
                         'wheel_slip_m_s': s1.get('mean_wheel_slip_m_s')})
    commit = subprocess.run(['git', '-C', str(ROOT), 'rev-parse', '--short', 'HEAD'], capture_output=True, text=True).stdout.strip()
    today = datetime.date.today().isoformat()
    source = (f'fit by tools/contact-eval.py on {len(fit_tests) - len(excluded)} fit test(s) and {len(runs)} run(s) of '
              f'{Path(args.tests).name} ({data.get("source")}), {today}; report {out.name}/contact-fit-report.md')
    patch = {'format': PATCH_FORMAT, 'profile': str(profile_path), 'profile_sha256': fitlib.sha256(profile_path),
             'tests': str(Path(args.tests).resolve()), 'test_source': data.get('source'), 'simulator_commit': commit,
             'contact_response': dict({'source': source[:300]}, **{k: round(v, 6) for k, v in proposed.items()}),
             'provisional': {n: start[n] for n in names if not status[n].startswith('fitted')},
             'fit_tests': [t['id'] for t in fit_tests], 'fit_test_sha256': {t['id']: entry_hash(t) for t in fit_tests},
             'fit_runs': [r['id'] for r in runs], 'fit_trace_sha256': {r['id']: r['sha256'] for r in runs},
             'holdout_tests_excluded': [t['id'] for t in held_tests], 'holdout_runs_excluded': [r['id'] for r in held_runs]}
    report = {'format': 'vexsim-contact-fit/1', 'date': today, 'patch': patch, 'notes': notes, 'tests': per_test,
              'cost': {'initial': .5 * sum(r * r for r in initial), 'final': .5 * sum(r * r for r in final),
                       'residuals': len(final)}, 'simulations': sim.count + (run_sim.count if run_sim else 0),
              'log': log_lines, 'parameters': {},
              'never_fitted_here': {'motor torque and response': 'Step 3 drive_response, held fixed',
                                    'mass and centre of mass': 'Step 2 measurements', 'yaw inertia': 'Step 3 / bifilar pendulum',
                                    'resistance_speed_m_s': 'smoothing constant, fixed at 0.05 m/s'}}
    for name, p in PARAMS.items():
        entry = {'unit': p['unit'], 'bounds': [p['lo'], p['hi']], 'start': start[name],
                 'value': values[name] if name in names else start[name], 'status': status.get(name, 'not requested'),
                 'identified_by': p['from']}
        info = ident.get(name, {})
        if 'sigma_fraction_of_range' in info:
            entry['sigma'] = info['sigma_fraction_of_range'] * (p['hi'] - p['lo'])
            entry['correlation'] = {k: round(v, 3) for k, v in info['correlation'].items()}
        if name in screen:
            entry['sensitivity'] = screen[name]['sensitivity']
        report['parameters'][name] = entry
    (out / 'contact-response-patch.json').write_text(json.dumps(patch, indent=1) + '\n')
    (out / 'contact-fit-report.json').write_text(json.dumps(report, indent=1) + '\n')
    (out / 'contact-fit-report.md').write_text(markdown(report))
    print(f'\ncost {report["cost"]["initial"]:.5g} -> {report["cost"]["final"]:.5g} over {len(final)} residuals')
    for name, p in report['parameters'].items():
        if p['status'] != 'not requested':
            sigma = f' ± {fitlib.fmt(p["sigma"], 2)}' if 'sigma' in p else ''
            print(f'  {name:<22} {fitlib.fmt(p["value"]):>9}{sigma:<12} [{p["bounds"][0]:g}, {p["bounds"][1]:g}]  {p["status"]}')
    for note in notes:
        print(f'  note: {note}')
    print(f'\nwrote {out / "contact-response-patch.json"} and contact-fit-report.md; the profile was not changed')
    return 0


def markdown(report):
    patch = report['patch']
    synthetic = patch['test_source'] == 'synthetic'
    lines = [f'# Contact response fit ({report["date"]})', '',
             ('**Synthetic tests: a software check with known parameters, not evidence about a robot.**' if synthetic else
              '**Fitted on fit tests and runs only. Not validation: run `contact-eval.py validate` on the held-out ones.**'), '',
             f'- Tests: `{patch["tests"]}` ({len(patch["fit_tests"])} fit, {len(patch["holdout_tests_excluded"])} held out); '
             f'runs: {len(patch["fit_runs"])} fit, {len(patch["holdout_runs_excluded"])} held out',
             f'- Profile `{patch["profile"]}` (sha256 `{patch["profile_sha256"][:12]}`), not modified; simulator `{patch["simulator_commit"]}`',
             f'- Cost (½ Σ (error / uncertainty)²): {report["cost"]["initial"]:.5g} → {report["cost"]["final"]:.5g}', '',
             '## Parameters', '', '| Parameter | Value | 1σ | Unit | Bounds | Start | Status | Identified by |',
             '| --- | --- | --- | --- | --- | --- | --- | --- |']
    for name, p in report['parameters'].items():
        lines.append(f'| `{name}` | {fitlib.fmt(p["value"])} | {fitlib.fmt(p.get("sigma"), 2)} | {p["unit"]} | '
                     f'[{p["bounds"][0]:g}, {p["bounds"][1]:g}] | {fitlib.fmt(p["start"])} | {p["status"]} | {p["identified_by"]} |')
    lines += ['', '## Fit tests', '', '| Test | Conditions | Measured | Start sim | Fitted sim | Wheel slip m/s | Used |',
              '| --- | --- | --- | --- | --- | --- | --- |']
    for t in report['tests']:
        lines.append(f'| {t["id"]} | {t["conditions"] or "—"} | {fitlib.fmt(t["measured"])} {t["unit"]} | '
                     f'{fitlib.fmt(t["start"])} | {fitlib.fmt(t["fitted"])} | {fitlib.fmt(t["wheel_slip_m_s"], 3)} | '
                     f'{"yes" if t["used"] else "no"} |')
    lines += ['', '## Never fitted here', ''] + [f'- {k}: {v}' for k, v in report['never_fitted_here'].items()]
    if report['notes']:
        lines += ['', '## Notes', ''] + [f'- {n}' for n in report['notes']]
    lines += ['', '## Proposed patch', '', 'Merge by hand only after `validate` passes on held-out tests and tracked runs:',
              '', '```json', json.dumps({'contact_response': patch['contact_response']}, indent=1), '```', '']
    return '\n'.join(lines)


def validate(args):
    data = load_tests(args.tests)
    patch = json.loads(Path(args.patch).read_text())
    if patch.get('format') != PATCH_FORMAT:
        raise SystemExit(f'{args.patch}: not a {PATCH_FORMAT} patch')
    held = [t for t in data['tests'] if t.get('split') == 'holdout']
    runs_data = de.load_runs(args.runs) if args.runs else None
    held_runs = [r for r in runs_data['runs'] if r.get('split') == 'holdout'] if runs_data else []
    problems = []
    fitted_hashes = set(patch.get('fit_test_sha256', {}).values())
    for test in held:
        if test['id'] in patch.get('fit_tests', []):
            problems.append(f'held-out test {test["id"]} was a fit test of this patch')
        if entry_hash(test) in fitted_hashes:
            problems.append(f'held-out test {test["id"]} was fitted on (same content)')
    for run in held_runs:
        if run['id'] in patch.get('fit_runs', []):
            problems.append(f'held-out run {run["id"]} was a fit run of this patch')
        trace = runs_data['_dir'] / run['trace']
        if trace.exists() and fitlib.sha256(trace) in set(patch.get('fit_trace_sha256', {}).values()):
            problems.append(f'held-out run {run["id"]}\'s trace was fitted on')
    profile_path = Path(args.profile).resolve()
    if patch.get('profile_sha256') != fitlib.sha256(profile_path) and not args.allow_profile_change:
        problems.append('the profile changed since the fit; refit, or pass --allow-profile-change')
    if problems:
        raise fitlib.FitRefused('validation refused:\n  ' + '\n  '.join(problems))
    out = Path(args.output).resolve()
    out.mkdir(parents=True, exist_ok=True)
    tolerances = dict(TOLERANCES)
    run_tolerances = dict(de.TOLERANCES)
    if args.tolerances:
        given = json.loads(Path(args.tolerances).read_text())
        tolerances.update({k: v for k, v in given.items() if k in TOLERANCES})
        run_tolerances.update({k: v for k, v in given.items() if k not in TOLERANCES})
    profile, start = profile_facts(profile_path)
    headless = Path(args.headless or ROOT / 'build/vex-sim-headless')
    synthetic = data.get('source') == 'synthetic' or patch.get('test_source') == 'synthetic'
    proposed = dict(start, **{k: v for k, v in patch['contact_response'].items() if k != 'source'})
    report = {'format': 'vexsim-contact-validation/1', 'tests_file': str(Path(args.tests).resolve()), 'tolerances': tolerances,
              'synthetic': synthetic, 'variants': {}}
    real_metrics = scatter = None
    if held_runs:
        real_metrics, scatter = fitlib.real_run_metrics(de, runs_data)
    for variant, values in (('proposed', proposed), ('current', start)):
        sim = ContactSimulator(profile_path, headless, args.jobs)
        results = sim.run(values, sorted({spec_of(t) for t in held}), source=patch['contact_response'].get('source', 'validation'))
        entries = []
        for test in held:
            measured, simulated = TESTS[test['test']]
            value, real = results[spec_of(test)][simulated], test[measured]
            rule = tolerances[measured]
            ok = abs(value - real) <= max(rule.get('abs', 0), rule.get('rel', 0) * abs(real))
            entries.append({'id': test['id'], 'test': test['test'], 'measured': real, 'sim': value, 'pass': ok})
        static = ('NOT VALIDATED: no held-out tests' if not entries else
                  f'PASS: {len(entries)} held-out test(s) within tolerance' if all(e['pass'] for e in entries) else
                  f'FAIL: {sum(not e["pass"] for e in entries)} of {len(entries)} held-out test(s) outside tolerance')
        runs_entries, runs_verdict = [], 'no held-out runs supplied: drift, turning scrub and arcs are not validated'
        if held_runs:
            facts = fitlib.profile_facts(profile_path, DE)
            runs_entries = fitlib.judge_held_runs(de, runs_data, held_runs, profile_path, facts, 'contact_response',
                                                  values, 'validation', out / f'sim-{variant}' / 'traces', run_tolerances,
                                                  args.jobs, headless, real_metrics, scatter)
            runs_verdict = de.verdict_of(runs_entries)
        prefix = 'SYNTHETIC (software check, not evidence about a robot): ' if synthetic else ''
        report['variants'][variant] = {'values': values, 'tests': entries, 'static_verdict': prefix + static,
                                       'runs': runs_entries, 'runs_verdict': prefix + runs_verdict}
        print(f'\n{variant.upper()} contact_response {json.dumps({k: round(v, 5) for k, v in values.items()}, sort_keys=True)}')
        for e in entries:
            print(f'  {e["id"]:<30} {"pass" if e["pass"] else "FAIL"}  measured {fitlib.fmt(e["measured"])}  sim {fitlib.fmt(e["sim"])}')
        print(f'  tests: {prefix}{static}\n  runs:  {prefix}{runs_verdict}')
    (out / 'contact-validation-report.json').write_text(json.dumps(report, indent=1, default=str) + '\n')
    return 0


def measure(args):
    sim = ContactSimulator(args.profile, Path(args.headless or ROOT / 'build/vex-sim-headless'), args.jobs)
    _, start = profile_facts(args.profile)
    specs = [spec_of(dict(options, test=test)) for test, options in STANDARD_SET]
    own = {k: v for k, v in json.loads(Path(args.profile).read_text()).get('contact_response', {}).items() if k in PARAMS}
    results = sim.run(own, specs)  # the profile's own contact_response, if it has one
    print(f'{Path(args.profile).name}: simulated bench tests (model output, not measurements)')
    rows = []
    for spec in specs:
        r = results[spec]
        field = TESTS[spec[0]][1]
        print(f'  {spec[0]:<20} {spec[1]:<14} {field:<13} {r[field]:9.3f}   ({r[field] / r["weight_n"]:.4f} W)'
              if field != 'distance_m' else f'  {spec[0]:<20} {spec[1]:<14} {field:<13} {r[field]:9.3f} m', end='')
        print(f'  rise {r["peak_rise_m"] * 1000:.1f} mm  wall {r["wall_geoms"] or "-"}')
        rows.append(dict(r, conditions=spec[1]))
    if args.json:
        Path(args.json).write_text(json.dumps({'profile': str(args.profile), 'values': start, 'tests': rows}, indent=1) + '\n')
    return 0


def split(args):
    path = Path(args.tests)
    data = json.loads(path.read_text())
    changed = 0
    for test in data['tests']:
        rule = rule_split(test)
        if test.get('split') and test['split'] != rule and not args.force:
            print(f'keep {test["id"]}: already {test["split"]} (rule says {rule}; --force to change)')
            continue
        changed += test.get('split') != rule
        test['split'] = rule
    data['split_rule'] = 'holdout = repetition % 3 == 0'
    path.write_text(json.dumps(data, indent=1) + '\n')
    print(f'{changed} test(s) assigned; {sum(t["split"] == "holdout" for t in data["tests"])} held out of {len(data["tests"])}')
    return 0


def synth(args):
    profile = json.loads(Path(args.profile).read_text())
    sim = ContactSimulator(args.profile, Path(args.headless or ROOT / 'build/vex-sim-headless'), args.jobs)
    specs = [(test, options) for test, options in STANDARD_SET if not args.only or any(w in test for w in args.only.split(','))]
    truth = {k: v for k, v in profile.get('contact_response', {}).items() if k in PARAMS}
    results = sim.run(truth, [spec_of(dict(o, test=t)) for t, o in specs], source='synthetic truth')
    tests = []
    for rep in range(1, args.reps + 1):
        for test, options in specs:
            r = results[spec_of(dict(options, test=test))]
            measured, simulated = TESTS[test]
            noise = random.Random(f'{args.seed}-{test}-{options}-{rep}')
            value = r[simulated]
            # A 0.1 N digital spring scale and a tape measure read to about 1 cm, plus 2% repeatability.
            value += noise.gauss(0, .1 + .02 * abs(value)) if measured == 'force_n' else noise.gauss(0, .01 + .02 * abs(value))
            entry = dict(options, id=f'{test}_{spec_of(dict(options, test=test))[1].replace("=", "").replace(",", "_")}_r{rep}',
                         test=test, repetition=rep, **{measured: round(value, 4)})
            entry['split'] = rule_split(entry)
            tests.append(entry)
    out = Path(args.output)
    out.mkdir(parents=True, exist_ok=True)
    (out / 'tests.json').write_text(json.dumps({
        'format': TESTS_FORMAT, 'source': 'synthetic', 'robot': profile.get('name', ''), 'mass_kg': profile['mass_kg'],
        'split_rule': 'holdout = repetition % 3 == 0',
        'conditions': {'note': 'SYNTHETIC: simulator output with known parameters and added noise; not a measurement'},
        'tests': tests}, indent=1) + '\n')
    (out / 'truth.json').write_text(json.dumps({'profile': str(args.profile),
                                                'contact_response': profile.get('contact_response', {})}, indent=1) + '\n')
    print(f'wrote {len(tests)} synthetic tests to {out / "tests.json"} (truth in truth.json, never read by fit)')
    return 0


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='command', required=True)
    jobs = max(1, min(8, os.cpu_count() or 1))
    p = sub.add_parser('measure')
    p.add_argument('profile')
    p.add_argument('--json')
    p.add_argument('--jobs', type=int, default=jobs)
    p.add_argument('--headless')
    p = sub.add_parser('split')
    p.add_argument('tests')
    p.add_argument('--force', action='store_true')
    p = sub.add_parser('fit')
    p.add_argument('tests')
    p.add_argument('profile')
    p.add_argument('output')
    p.add_argument('--runs', help='a vexsim-driver-runs/1 manifest with tracked pose (Step 1 runs)')
    p.add_argument('--params')
    p.add_argument('--iterations', type=int, default=15)
    p.add_argument('--jobs', type=int, default=jobs)
    p.add_argument('--headless')
    p = sub.add_parser('validate')
    p.add_argument('tests')
    p.add_argument('profile')
    p.add_argument('patch')
    p.add_argument('output')
    p.add_argument('--runs')
    p.add_argument('--tolerances')
    p.add_argument('--allow-profile-change', action='store_true')
    p.add_argument('--jobs', type=int, default=jobs)
    p.add_argument('--headless')
    p = sub.add_parser('synth')
    p.add_argument('profile')
    p.add_argument('output')
    p.add_argument('--reps', type=int, default=3)
    p.add_argument('--only', help='comma-separated substrings of test types')
    p.add_argument('--seed', type=int, default=1)
    p.add_argument('--jobs', type=int, default=jobs)
    p.add_argument('--headless')
    args = parser.parse_args(argv)
    return {'measure': measure, 'split': split, 'fit': fit, 'validate': validate, 'synth': synth}[args.command](args)


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
