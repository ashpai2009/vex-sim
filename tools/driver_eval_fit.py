"""Step 3 drivetrain response fitting and held-out validation for tools/driver-eval.py.

    driver-eval.py fit RUNS.json PROFILE OUT_DIR [--params a,b,...] [--jobs N]
    driver-eval.py validate RUNS.json PROFILE PATCH.json OUT_DIR [--tolerances FILE]
    driver-eval.py synth TRUTH_PROFILE OUT_DIR [--only KEYS] [--reps N] [--battery V,V,...]

`fit` adjusts the profile's `drive_response` block (docs/ROBOT_CONFIG.md) so the
simulator reproduces the motor side of the team's **fit** runs: left and right
encoder speed and IMU yaw rate, with each run replayed at the voltage its motors
reported (or its measured battery voltage). It drives the real simulator
(`vex-sim-headless drive-trace`) for every candidate, so the proposal is exactly
what the simulator will do; there is no separate reduced model to drift. Tracked
pose is never read: slip and grip are Step 4. Output is a patch and a report; the
active profile is never written.

`validate` applies a patch, replays only the **held-out** runs, and judges them with
the comparison metrics and tolerances of `compare`. Without tracked pose the best
possible verdict is INDICATIVE ONLY.

`synth` makes a run set from a profile with known parameters (deliberately changed
ones, for tests and dry runs). It is labelled synthetic everywhere and is never
evidence about a robot.

Holdout protection: fitting refuses a run set that has an unassigned run, a fit run
the fixed split rule would hold out, or a fit run whose trace or pose file is (by
path or by content) a held-out file. Held-out files are hashed to detect such a copy
but never parsed. The patch records the SHA-256 of every trace it was fitted on, and
`validate` refuses a patch that saw any held-out trace.
No third-party dependencies.
"""
import concurrent.futures
import copy
import csv
import datetime
import hashlib
import json
import math
import os
import random
import statistics
import subprocess
import tempfile
from pathlib import Path

PATCH_FORMAT = 'vexsim-drive-response-patch/1'
# Parameters, units, bounds and defaults. The bounds must equal Config::validate()
# in src/config.cpp (tests/driver_fit_tests.py checks they do).
PARAMS = {
    'torque_scale': {'unit': '-', 'lo': .3, 'hi': 1.5, 'default': 1.0,
                     'from': 'straight-run acceleration; scales with measured mass and rolling radius'},
    'free_speed_scale': {'unit': '-', 'lo': .7, 'hi': 1.15, 'default': 1.0,
                         'from': 'steady encoder speed at several voltages'},
    'friction_torque_nm': {'unit': 'N m per motor', 'lo': 0.0, 'hi': .15, 'default': 0.0,
                           'from': 'speed offset at low voltage, coast deceleration'},
    'viscous_drag_nm_per_rad_s': {'unit': 'N m s/rad per motor', 'lo': 0.0, 'hi': .01, 'default': 0.0,
                                  'from': 'speed-dependent loss: coast shape, steady speed at several voltages'},
    'brake_scale': {'unit': '-', 'lo': 0.0, 'hi': 3.0, 'default': 1.0, 'from': 'brake-stop deceleration'},
    'command_delay_s': {'unit': 's', 'lo': 0.0, 'hi': .1, 'default': 0.0, 'from': 'lag from command step to encoder motion'},
    'side_balance': {'unit': '-', 'lo': -.2, 'hi': .2, 'default': 0.0,
                     'from': 'left/right speed difference and heading drift on straight runs'},
    'yaw_inertia_scale': {'unit': '-', 'lo': .5, 'hi': 3.0, 'default': 1.0,
                          'from': 'point-turn yaw acceleration (IMU); confounded with turn scrub, a Step 4 parameter'},
}
# Command delay is quantized to physics steps; it is fitted like the others with a wide
# difference step (DELAY_STEP of its range) and every candidate rounded to a whole step.
DELAY_STEP = 0.1
HOLDOUT_RULE = 'holdout = repetition % 3 == 0, plus every arc run'
GRID_S = 0.02            # residual sampling
CORRELATION_S = 0.2      # assumed residual correlation time, for parameter uncertainty
SENSITIVITY_FLOOR = 0.002  # a full-range change moving the RMS residual less than this (of free speed) is unidentifiable
AMBIGUOUS_CORRELATION = 0.95
DELAY_SIGMA_FLOOR_S = 0.005  # delay cannot be resolved finer than half a 100 Hz sample
POOR_SIGMA = 0.15        # one-sigma uncertainty above this fraction of the bound range: poorly determined
parsed_paths = []        # every trace this module parsed, for leakage tests


class FitRefused(SystemExit):
    pass


def rule_split(run):
    return 'holdout' if run['maneuver'] == 'arc' or int(run.get('repetition', 1)) % 3 == 0 else 'fit'


def sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for block in iter(lambda: handle.read(1 << 16), b''):
            digest.update(block)
    return digest.hexdigest()


def run_files(data, run):
    files = [data['_dir'] / run['trace']]
    if run.get('pose_trace'):
        files.append(data['_dir'] / run['pose_trace'])
    return files


def guard_split(data):
    """Refuse a run set from which a fit could see held-out data. Returns (fit, holdout)."""
    fit, held, problems = [], [], []
    for run in data['runs']:
        split = run.get('split')
        if split not in ('fit', 'holdout'):
            problems.append(f'run {run["id"]} has no split; run `driver-eval.py split RUNS.json` before fitting')
        elif split == 'fit' and rule_split(run) == 'holdout':
            problems.append(f'run {run["id"]} is marked fit but the fixed rule ({HOLDOUT_RULE}) holds it out')
        (fit if split == 'fit' else held if split == 'holdout' else []).append(run)
    held_paths, held_hashes = {}, {}
    for run in held:
        for path in run_files(data, run):
            held_paths[path.resolve()] = run['id']
            if path.exists():
                held_hashes[sha256(path)] = run['id']
    for run in fit:
        for path in run_files(data, run):
            if path.resolve() in held_paths:
                problems.append(f'fit run {run["id"]} uses {path.name}, a file of held-out run {held_paths[path.resolve()]}')
            elif path.exists() and sha256(path) in held_hashes:
                problems.append(f'fit run {run["id"]} file {path.name} has the same content as held-out run '
                                f'{held_hashes[sha256(path)]}')
    if not fit and not problems:
        problems.append('no fit runs')
    if problems:
        raise FitRefused('fit refused:\n  ' + '\n  '.join(problems))
    return fit, held


# ------------------------------------------------------------------ traces ---

def read_trace(path, record=True):
    """Motor-side columns only (no pose): time, segments, voltages, battery, encoders, IMU."""
    path = Path(path)
    with open(path, newline='') as handle:
        first = handle.readline()
        if not first.startswith('# vexsim-driver-trace/1'):
            raise SystemExit(f'{path}: not a vexsim-driver-trace/1 file')
        rows = list(csv.DictReader(handle))
    if record:
        parsed_paths.append(str(path.resolve()))
    need = ('time_s', 'segment', 'cmd_left', 'cmd_right', 'left_voltage_v', 'right_voltage_v',
            'left_encoder_deg', 'right_encoder_deg', 'imu_rotation_deg', 'battery_v')
    missing = [n for n in need if rows and n not in rows[0]]
    if not rows or missing:
        raise SystemExit(f'{path}: missing column(s) {", ".join(missing) or "(no rows)"}')
    num = lambda text: float(text) if text not in ('', None) else math.nan
    out = {'segment': [r['segment'] for r in rows]}
    for name in need[2:] + ('time_s', 'heading_deg'):
        out[name] = [num(r.get(name)) for r in rows]
    times = out['time_s']
    if any(b <= a for a, b in zip(times, times[1:])):
        raise SystemExit(f'{path}: time_s must increase')
    if 'drive' not in out['segment']:
        raise SystemExit(f'{path}: no drive segment')
    return out


def blocks(segment):
    """(label, first, last) for each contiguous run of one label."""
    result, start = [], 0
    for i in range(1, len(segment) + 1):
        if i == len(segment) or segment[i] != segment[start]:
            result.append((segment[start], start, i - 1))
            start = i
    return result


def finite_median(values):
    values = [v for v in values if math.isfinite(v)]
    return statistics.median(values) if values else math.nan


def applied_voltage(trace, label, first, last, side, commanded_pct, nominal_v):
    """Voltage the motors actually got for one step, and where that figure came from."""
    if commanded_pct == 0:
        return 0.0, 'zero'
    half = range((first + last) // 2, last + 1)
    reported = finite_median(trace[f'{side}_voltage_v'][i] for i in half)
    if math.isfinite(reported) and abs(reported) > .05:
        return reported, 'motor-reported voltage'
    battery = finite_median(trace['battery_v'][i] for i in half)
    wanted = commanded_pct / 100 * nominal_v
    if math.isfinite(battery) and battery > 0:
        return math.copysign(min(abs(wanted), battery), wanted), 'command capped at measured battery voltage'
    return wanted, 'commanded voltage (no motor voltage or battery reading)'


def replay(de, data, run, trace, profile_info):
    """The standard maneuver with each step at the voltage the real motors received."""
    plan = {de.key_of(m): m for m in de.maneuvers()}.get(de.key_of(run))
    if plan is None:
        raise SystemExit(f'run {run["id"]}: {de.key_of(run)} is not a standard maneuver')
    plan = copy.deepcopy(plan)
    found = {label: (first, last) for label, first, last in reversed(blocks(trace['segment']))}
    sources, steps = set(), []
    for seconds, label, left, right, stop in plan['steps']:
        if label in found and (left or right):
            first, last = found[label]
            vl, sl = applied_voltage(trace, label, first, last, 'left', left, profile_info['supply_v'])
            vr, sr = applied_voltage(trace, label, first, last, 'right', right, profile_info['supply_v'])
            sources |= {sl, sr}
            clamp = lambda v: max(-100.0, min(100.0, round(100 * v / profile_info['supply_v'], 1)))
            left, right = clamp(vl), clamp(vr)
        steps.append((seconds, label, left, right, stop))
    plan['steps'] = steps
    return de.script_for(plan, profile_info['lift_button']), sorted(sources - {'zero'})


def centred_rate(times, values, half=0.03):
    out = []
    n = len(times)
    lo = hi = 0
    for i, t in enumerate(times):
        while times[lo] < t - half:
            lo += 1
        while hi + 1 < n and times[hi + 1] <= t + half:
            hi += 1
        a, b = min(lo, i), max(hi, i)
        out.append((values[b] - values[a]) / (times[b] - times[a]) if b > a and math.isfinite(values[a])
                   and math.isfinite(values[b]) else math.nan)
    return out


def series(trace, sim):
    """Side speeds (rpm) and counter-clockwise yaw rate (deg/s) from the drive onset."""
    onset = trace['segment'].index('drive')
    t = [x - trace['time_s'][onset] for x in trace['time_s']]
    left = [v / 6 for v in centred_rate(t, trace['left_encoder_deg'])]
    right = [v / 6 for v in centred_rate(t, trace['right_encoder_deg'])]
    if sim:  # simulated truth heading: counter-clockwise already
        yaw = centred_rate(t, trace['heading_deg'])
    else:    # PROS get_rotation is clockwise-positive
        yaw = [-v for v in centred_rate(t, trace['imu_rotation_deg'])]
    return {'t': t, 'left': left, 'right': right, 'yaw': yaw, 'end': t[-1]}


def at(xs, ys, x):
    if x <= xs[0]:
        return ys[0]
    if x >= xs[-1]:
        return ys[-1]
    lo, hi = 0, len(xs) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if xs[mid] <= x:
            lo = mid
        else:
            hi = mid
    f = (x - xs[lo]) / (xs[hi] - xs[lo])
    return ys[lo] + f * (ys[hi] - ys[lo])


def residual_parts(real, sim, scale):
    """Normalized side-speed and yaw-rate errors on a common clock from 0.1 s before
    the drive onset, as fractions of free speed. Yaw is skipped without a real IMU."""
    speed, yaw, end = [], [], min(real['end'], sim['end'])
    has_yaw = all(math.isfinite(v) for v in real['yaw'][len(real['yaw']) // 4:-3])
    steps = int(math.floor((end + 0.1) / GRID_S + 1e-9)) + 1
    for i in range(steps):
        t = -0.1 + i * GRID_S
        for name in ('left', 'right'):
            r, s = at(real['t'], real[name], t), at(sim['t'], sim[name], t)
            speed.append((r - s) / scale['rpm'] if math.isfinite(r) and math.isfinite(s) else 0.0)
        if has_yaw:
            r, s = at(real['t'], real['yaw'], t), at(sim['t'], sim['yaw'], t)
            yaw.append((r - s) / scale['yaw'] if math.isfinite(r) and math.isfinite(s) else 0.0)
    return speed, (yaw if has_yaw else None)


def residuals(real, sim, scale):
    speed, yaw = residual_parts(real, sim, scale)
    return speed + (yaw or [])


# --------------------------------------------------------------- simulator ---

def profile_facts(path, de):
    profile = json.loads(Path(path).read_text())
    standard = profile.get('physics', 'detailed') == 'standard'
    drive = [m for m in profile.get('motors', []) if str(m.get('assignment', '')).startswith('wheel')]
    free = profile.get('free_speed_rpm') or (drive[0]['cartridge_rpm'] if drive else None)
    if not free:
        raise SystemExit(f'{path}: cannot tell the drive free speed')
    xs = [w['x_m'] for w in profile['wheels']]
    track = max(xs) - min(xs)
    surface = free / profile['external_ratio'] * 2 * math.pi / 60 * profile['wheel_radius_m']
    return {'profile': profile, 'supply_v': 12.0 if standard else float(profile['supply_voltage_v']),
            'free_rpm': float(free), 'tank': profile.get('drivetrain_type') == 'tank',
            'lift_button': de.lift_button_of(path),
            'scale': {'rpm': float(free), 'yaw': math.degrees(2 * surface / track) if track > 0 else 360.0},
            'drive_response': dict(profile.get('drive_response', {}))}


class Simulator:
    """Runs drive-trace for parameter sets, writing each candidate profile beside the
    original (relative asset paths must resolve) and deleting it afterwards."""

    def __init__(self, profile_path, headless, work, jobs, timestep=.002, block='drive_response', parse=None):
        self.timestep, self.block = timestep, block
        self.parse = parse or (lambda trace, path: series(trace, sim=True))
        self.profile_path = Path(profile_path).resolve()
        self.base = json.loads(self.profile_path.read_text())
        self.headless, self.work, self.jobs = str(headless), Path(work), max(1, jobs)
        self.cache, self.count = {}, 0
        self.work.mkdir(parents=True, exist_ok=True)

    def profile_with(self, values, source):
        profile = copy.deepcopy(self.base)
        block = {'source': source}
        block.update({k: v for k, v in values.items()})
        profile[self.block] = block
        return profile

    def key(self, values):
        rounded = {k: round(float(v), 9) for k, v in values.items()}
        if 'command_delay_s' in rounded:
            rounded['command_delay_s'] = round(round(rounded['command_delay_s'] / self.timestep) * self.timestep, 9)
        return json.dumps(rounded, sort_keys=True)

    def prefetch(self, candidates, scripts, source='driver-eval fit candidate', keep=None):
        """Simulate every (candidate, script) pair not yet cached, all in one worker pool."""
        temps, tasks = [], []
        for values in candidates:
            key = self.key(values)
            missing = [s for s in scripts if (key, s) not in self.cache and (key, s) not in {t[1:3] for t in tasks}]
            if not missing:
                continue
            self.count += 1
            temp = self.profile_path.parent / f'.driver-fit-{os.getpid()}-{self.count}.json'
            temp.write_text(json.dumps(self.profile_with(json.loads(key), source)))
            temps.append(temp)
            tasks += [(temp, key, script, f'c{self.count}_{i}') for i, script in enumerate(missing)]

        def one(task):
            temp, key, script, stem_name = task
            stem = self.work / stem_name
            stem.with_suffix('.script').write_text(script)
            out = keep(script) if keep else stem.with_suffix('.csv')
            result = subprocess.run([self.headless, str(temp), 'drive-trace', str(stem.with_suffix('.script')), str(out)],
                                    capture_output=True, text=True)
            if result.returncode:
                raise SystemExit(f'drive-trace failed for {key}:\n{result.stderr.strip()[-600:]}')
            trace = read_trace(out, record=False)  # simulator output, not a run-set file
            parsed = self.parse(trace, out)
            if not keep:
                out.unlink()
            stem.with_suffix('.script').unlink()
            return key, script, parsed
        try:
            with concurrent.futures.ThreadPoolExecutor(self.jobs) as pool:
                for key, script, result in pool.map(one, tasks):
                    self.cache[(key, script)] = result
        finally:
            for temp in temps:
                temp.unlink(missing_ok=True)

    def run(self, values, scripts, source='driver-eval fit candidate', keep=None):
        """{script_text: parsed sim trace} for these drive_response values."""
        self.prefetch([values], scripts, source, keep)
        key = self.key(values)
        return {s: self.cache[(key, s)] for s in scripts}


# ------------------------------------------------------------- linear algebra ---

def solve(matrix, vector):
    n = len(vector)
    a = [row[:] + [vector[i]] for i, row in enumerate(matrix)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(a[r][c]))
        if abs(a[p][c]) < 1e-300:
            raise ZeroDivisionError('singular')
        a[c], a[p] = a[p], a[c]
        for r in range(n):
            if r != c:
                f = a[r][c] / a[c][c]
                for k in range(c, n + 1):
                    a[r][k] -= f * a[c][k]
    return [a[i][n] / a[i][i] for i in range(n)]


def inverse(matrix):
    n = len(matrix)
    columns = [solve(matrix, [1.0 if i == j else 0.0 for i in range(n)]) for j in range(n)]
    return [[columns[j][i] for j in range(n)] for i in range(n)]


def identifiability(jacobian, residual, names, neff_factor=GRID_S / CORRELATION_S):
    """Uncertainty, correlation and flags from a Jacobian in normalized (0..1 of bound
    range) coordinates. Returns {name: {...}} plus a list of ambiguous pairs."""
    n, p = len(residual), len(names)
    report = {name: {} for name in names}
    if p == 0:
        return report, []
    columns = [[row[k] for row in jacobian] for k in range(p)]
    for k, name in enumerate(names):
        report[name]['sensitivity'] = math.sqrt(sum(v * v for v in columns[k]) / max(1, n))
    # Residual variance, inflated for samples that are correlated over CORRELATION_S.
    neff = max(p + 1.0, n * neff_factor)
    s2 = sum(r * r for r in residual) / max(1.0, n - p) * (n / neff)
    fisher = [[sum(a * b for a, b in zip(columns[i], columns[j])) for j in range(p)] for i in range(p)]
    try:
        cov = inverse(fisher)
    except ZeroDivisionError:
        for name in names:
            report[name]['singular'] = True
        return report, []
    pairs = []
    for i, name in enumerate(names):
        sigma = math.sqrt(max(cov[i][i], 0) * s2)
        report[name]['sigma_fraction_of_range'] = sigma
        report[name]['correlation'] = {}
        for j, other in enumerate(names):
            if i != j:
                rho = cov[i][j] / math.sqrt(max(cov[i][i] * cov[j][j], 1e-300))
                report[name]['correlation'][other] = rho
                if j > i and abs(rho) > AMBIGUOUS_CORRELATION:
                    pairs.append((name, other, rho))
    return report, pairs


# --------------------------------------------------------------------- fit ---

def to_unit(name, value, space=None):
    spec = (space or PARAMS)[name]
    return (value - spec['lo']) / (spec['hi'] - spec['lo'])


def from_unit(name, x, space=None):
    spec = (space or PARAMS)[name]
    return spec['lo'] + min(1.0, max(0.0, x)) * (spec['hi'] - spec['lo'])


class Problem:
    def __init__(self, sim, runs, facts):
        self.sim, self.runs, self.facts = sim, runs, facts
        self.scripts = sorted({r['script'] for r in runs})

    def prefetch(self, candidates):
        self.sim.prefetch(candidates, self.scripts)

    def residual(self, values):
        traces = self.sim.run(values, self.scripts)
        out = []
        for run in self.runs:
            out += residuals(run['series'], traces[run['script']], self.facts['scale'])
        return out

    def cost(self, values):
        return 0.5 * sum(r * r for r in self.residual(values))

    def jacobian(self, values, names, step=0.02):
        space = getattr(self, 'space', PARAMS)
        moves = []
        for name in names:
            x = to_unit(name, values[name], space)
            size = DELAY_STEP if name == 'command_delay_s' else step
            h = size if x + size <= 1 else -size
            moves.append((h, dict(values, **{name: from_unit(name, x + h, space)})))
        self.prefetch([values] + [m for _, m in moves])
        base = self.residual(values)
        columns = []
        for h, moved in moves:
            r = self.residual(moved)
            columns.append([(b - a) / h for a, b in zip(base, r)])
        return [[columns[k][i] for k in range(len(names))] for i in range(len(base))], base


def levenberg_marquardt(problem, values, names, iterations, log):
    space = getattr(problem, 'space', PARAMS)
    values = dict(values)
    if not names:
        return values
    lam, cost = getattr(problem, 'initial_damping', 1e-2), problem.cost(values)
    for iteration in range(iterations):
        jac, r = problem.jacobian(values, names)
        p = len(names)
        jtj = [[sum(row[i] * row[j] for row in jac) for j in range(p)] for i in range(p)]
        jtr = [sum(row[i] * ri for row, ri in zip(jac, r)) for i in range(p)]
        improved = False
        for _ in range(6):
            damped = [[jtj[i][j] + (lam * (jtj[i][i] + 1e-9) if i == j else 0) for j in range(p)] for i in range(p)]
            try:
                step = solve(damped, [-v for v in jtr])
            except ZeroDivisionError:
                lam *= 10
                continue
            trial = dict(values)
            for name, d in zip(names, step):
                trial[name] = from_unit(name, to_unit(name, values[name], space) + d, space)
            trial_cost = problem.cost(trial)
            if trial_cost < cost:
                gain = (cost - trial_cost) / max(cost, 1e-300)
                values, cost, lam, improved = trial, trial_cost, max(lam / 3, 1e-7), True
                log(f'  iteration {iteration + 1}: cost {cost:.6g} ' +
                    ' '.join(f'{n}={values[n]:.4g}' for n in names))
                break
            lam *= 4
        if not improved or gain < 1e-3:
            break
    return values


def delay_polish(problem, values, timestep, log):
    """Whole-step neighbours of the fitted delay: the cost is piecewise in physics steps."""
    centre = int(round(values['command_delay_s'] / timestep))
    hi = int(round(PARAMS['command_delay_s']['hi'] / timestep))
    ticks = [t for t in range(centre - 2, centre + 3) if 0 <= t <= hi]
    options = [dict(values, command_delay_s=round(t * timestep, 9)) for t in ticks]
    problem.sim.prefetch(options, problem.scripts)
    costs = {t: problem.cost(o) for t, o in zip(ticks, options)}
    best = min(costs, key=costs.get)
    log(f'  command delay {best * timestep * 1000:.0f} ms (neighbours {", ".join(f"{t * timestep * 1000:.0f}" for t in ticks)} ms)')
    return round(best * timestep, 9), best != centre


def speed_summary(s, plan_steps):
    """Steady side speed, 90% rise time and stop time from a speed series."""
    t, speed = s['t'], [(a + b) / 2 for a, b in zip(s['left'], s['right'])]
    drive_end = next(sec for sec, label, *_ in plan_steps if label == 'drive')
    window = [v for x, v in zip(t, speed) if .75 * drive_end <= x <= drive_end and math.isfinite(v)]
    steady = statistics.median(window) if window else math.nan
    t90 = next((x for x, v in zip(t, speed) if 0 <= x <= drive_end and math.isfinite(v)
                and abs(v) >= .9 * abs(steady)), None) if math.isfinite(steady) and abs(steady) > 1 else None
    stop = next((x - drive_end for x, v in zip(t, speed) if x > drive_end and math.isfinite(v)
                 and abs(v) < max(2.0, .05 * abs(steady))), None)
    return {'steady_rpm': steady, 't90_s': t90, 'stop_time_s': stop}


def fit(de, args):
    data = de.load_runs(args.runs)
    if data.get('source') not in ('real', 'synthetic'):
        raise FitRefused(f'fit needs a run set with source real or synthetic, not {data.get("source")!r}')
    fit_runs, held = guard_split(data)
    profile_path = Path(args.profile).resolve()
    out = Path(args.output).resolve()
    outputs = [out / 'drive-response-patch.json', out / 'fit-report.json', out / 'fit-report.md']
    if out == profile_path or profile_path in outputs:
        raise FitRefused('fit writes a patch and a report; it will not overwrite the profile')
    out.mkdir(parents=True, exist_ok=True)
    facts = profile_facts(profile_path, de)
    names = args.params.split(',') if args.params else list(PARAMS)
    unknown = [n for n in names if n not in PARAMS]
    if unknown:
        raise SystemExit(f'unknown parameter(s) {", ".join(unknown)}; choose from {", ".join(PARAMS)}')
    notes = []
    if not facts['tank'] and 'side_balance' in names:
        names.remove('side_balance')
        notes.append('side_balance skipped: tank drives only')
    log_lines = []

    def log(text):
        log_lines.append(text)
        print(text)
    log(f'fitting {", ".join(names)} on {len(fit_runs)} fit run(s); {len(held)} held-out run(s) excluded and not parsed')
    runs, sources = [], {}
    for run in fit_runs:
        trace = read_trace(data['_dir'] / run['trace'])
        script, used = replay(de, data, run, trace, facts)
        sources[run['id']] = used
        runs.append({'id': run['id'], 'key': de.key_of(run), 'script': script, 'series': series(trace, sim=False),
                     'sha256': sha256(data['_dir'] / run['trace']), 'run': run})
    if any('commanded voltage' in s for used in sources.values() for s in used):
        notes.append('some runs had neither motor voltage nor battery readings; their commanded voltage was used')
    timestep = facts['profile'].get('timestep_s', .002)
    headless = Path(args.headless or de.ROOT / 'build/vex-sim-headless')
    sim = Simulator(profile_path, headless, Path(tempfile.mkdtemp(prefix='driver-fit-')), args.jobs, timestep)
    problem = Problem(sim, runs, facts)
    start = {name: float(facts['drive_response'].get(name, PARAMS[name]['default'])) for name in PARAMS}
    values = dict(start)
    initial_residual = problem.residual(values)
    continuous = list(names)
    status = {n: 'fitted' for n in names}
    # Sensitivity screen: a parameter the data barely moves cannot be fitted.
    jac0, _ = problem.jacobian(values, continuous)
    screen, _ = identifiability(jac0, initial_residual, continuous)
    for name in continuous:
        if screen[name]['sensitivity'] < SENSITIVITY_FLOOR:
            status[name] = 'not identifiable: these runs barely respond to it'
    for attempt in range(len(continuous) + 1):
        active = [n for n in continuous if status[n] == 'fitted']
        for name in continuous:
            if status[name] != 'fitted':
                values[name] = start[name]
        log(f'pass {attempt + 1}: fitting {", ".join(active) or "(nothing continuous)"}')
        values = levenberg_marquardt(problem, values, active, args.iterations, log)
        if 'command_delay_s' in active:
            values['command_delay_s'] = round(round(values['command_delay_s'] / timestep) * timestep, 9)
            values['command_delay_s'], moved = delay_polish(problem, values, timestep, log)
            if moved:
                values = levenberg_marquardt(problem, values, [n for n in active if n != 'command_delay_s'],
                                             args.iterations, log)
        jac, res = problem.jacobian(values, active)
        ident, pairs = identifiability(jac, res, active)
        dropped = False
        for a, b, rho in sorted(pairs, key=lambda p: -abs(p[2])):
            if status[a] == 'fitted' and status[b] == 'fitted':
                loser = max((a, b), key=lambda n: ident[n].get('sigma_fraction_of_range', 1))
                other = b if loser == a else a
                status[loser] = f'ambiguous with {other} (correlation {rho:+.2f}): kept at current value'
                dropped = True
                break
        if not dropped:
            for name in active:
                sigma = ident[name].get('sigma_fraction_of_range')
                if ident[name].get('singular') or sigma is None or sigma > POOR_SIGMA:
                    status[name] = (f'poorly determined (1 sigma = {sigma * 100:.0f}% of its range): kept at current value'
                                    if sigma is not None else 'not identifiable: singular fit')
                    dropped = True
                    break
        if not dropped:
            break
    final_residual = problem.residual(values)
    active = [n for n in continuous if status[n] == 'fitted']
    jac, res = problem.jacobian(values, active)
    ident, _ = identifiability(jac, res, active)
    if 'sigma_fraction_of_range' in ident.get('command_delay_s', {}):
        # Half the 10 ms trace interval is the finest a delay can honestly be resolved.
        floor = DELAY_SIGMA_FLOOR_S / PARAMS['command_delay_s']['hi']
        ident['command_delay_s']['sigma_fraction_of_range'] = max(ident['command_delay_s']['sigma_fraction_of_range'], floor)
    proposed = {n: values[n] for n in names if status[n] == 'fitted'}
    for name, value in proposed.items():
        x = to_unit(name, value)
        if (x < .01 and PARAMS[name]['lo'] != 0) or x > .99:
            status[name] = 'fitted, AT ITS BOUND: the model may be missing physics or the data disagree'
    mass_note = None
    provisional = facts['profile'].get('provisional', [])
    if any('mass' in str(p) for p in provisional) or any('rolling radius' in str(p) for p in provisional):
        mass_note = ('torque_scale and yaw_inertia_scale are fitted against the profile\'s mass and wheel radius, '
                     'which it marks provisional; refit after Step 2 measures them')
    final_values = problem.sim.run(values, problem.scripts)
    initial_values = problem.sim.run(start, problem.scripts)
    per_run = []
    plans = {de.key_of(m): m for m in de.maneuvers()}
    for run in runs:
        steps = plans[run['key']]['steps']
        steps = [s for s in steps if s[1] not in ('settle', 'lift')]
        entry = {'id': run['id'], 'key': run['key'], 'voltage_source': sources[run['id']]}
        for label, traces in (('initial', initial_values), ('fitted', final_values)):
            speed, yaw = residual_parts(run['series'], traces[run['script']], facts['scale'])
            entry[f'{label}_speed_rms_rpm'] = math.sqrt(statistics.fmean(v * v for v in speed)) * facts['scale']['rpm']
            entry[f'{label}_yaw_rms_deg_s'] = (math.sqrt(statistics.fmean(v * v for v in yaw)) * facts['scale']['yaw']
                                              if yaw else None)
        entry['real'] = speed_summary(run['series'], steps)
        entry['fitted_sim'] = speed_summary(final_values[run['script']], steps)
        per_run.append(entry)
    commit = subprocess.run(['git', '-C', str(de.ROOT), 'rev-parse', '--short', 'HEAD'], capture_output=True,
                            text=True).stdout.strip()
    today = datetime.date.today().isoformat()
    source = (f'fit by tools/driver-eval.py fit on {len(runs)} fit run(s) of {Path(args.runs).name} ({data.get("source")}), '
              f'{today}; report {out.name}/fit-report.md')
    patch = {'format': PATCH_FORMAT, 'profile': str(profile_path), 'profile_sha256': sha256(profile_path),
             'runs': str(Path(args.runs).resolve()), 'run_source': data.get('source'), 'simulator_commit': commit,
             'drive_response': dict({'source': source[:300]}, **{k: round(v, 6) for k, v in proposed.items()}),
             'kept_at_current_value': {n: start[n] for n in names if not status[n].startswith('fitted')},
             'fit_runs': [r['id'] for r in runs], 'fit_trace_sha256': {r['id']: r['sha256'] for r in runs},
             'holdout_runs_excluded': [r['id'] for r in held]}
    # A parameter flagged at its bound is still proposed; its status says why to doubt it.
    for name in names:
        if status[name].startswith('fitted') and name not in patch['drive_response']:
            patch['drive_response'][name] = round(values[name], 6)
    report = {'format': 'vexsim-drive-response-fit/1', 'date': today, 'patch': patch, 'notes': notes + ([mass_note] if mass_note else []),
              'parameters': {}, 'cost': {'initial': 0.5 * sum(r * r for r in initial_residual),
                                         'final': 0.5 * sum(r * r for r in final_residual), 'samples': len(final_residual)},
              'runs': per_run, 'simulations': sim.count, 'log': log_lines,
              'not_fitted_here': {'wheel-tile grip, omni roller slip, turn scrub, rolling resistance': 'Step 4 (needs tracked pose)',
                                  'current draw': 'the simulator current is modeled, not a law fitted to measured current',
                                  'hold (encoder position hold)': 'no standard maneuver exercises it'}}
    for name in PARAMS:
        spec = PARAMS[name]
        entry = {'unit': spec['unit'], 'bounds': [spec['lo'], spec['hi']], 'default': spec['default'],
                 'start': start[name], 'value': values.get(name, start[name]) if name in names else start[name],
                 'status': status.get(name, 'not requested'), 'identified_by': spec['from']}
        info = ident.get(name, {})
        if 'sigma_fraction_of_range' in info:
            entry['sigma'] = info['sigma_fraction_of_range'] * (spec['hi'] - spec['lo'])
            entry['correlation'] = {k: round(v, 3) for k, v in info['correlation'].items()}
        if name in screen:
            entry['sensitivity'] = screen[name]['sensitivity']
        report['parameters'][name] = entry
    (out / 'drive-response-patch.json').write_text(json.dumps(patch, indent=1) + '\n')
    (out / 'fit-report.json').write_text(json.dumps(report, indent=1) + '\n')
    (out / 'fit-report.md').write_text(markdown_report(report))
    print_summary(report)
    print(f'\nwrote {out / "drive-response-patch.json"}, fit-report.md and fit-report.json; the profile was not changed')
    return 0


def fmt(value, digits=4):
    if value is None or (isinstance(value, float) and not math.isfinite(value)):
        return '—'
    return f'{value:.{digits}g}'


def print_summary(report):
    print(f'\ncost {report["cost"]["initial"]:.5g} -> {report["cost"]["final"]:.5g} over {report["cost"]["samples"]} samples '
          f'({report["simulations"]} simulator evaluations)')
    for name, p in report['parameters'].items():
        if p['status'] == 'not requested':
            continue
        sigma = f' ± {fmt(p["sigma"], 2)}' if 'sigma' in p else ''
        print(f'  {name:<26} {fmt(p["value"]):>9}{sigma:<12} {p["unit"]:<20} [{p["bounds"][0]:g}, {p["bounds"][1]:g}]  {p["status"]}')
    for note in report['notes']:
        print(f'  note: {note}')


def markdown_report(report):
    patch = report['patch']
    synthetic = patch['run_source'] == 'synthetic'
    lines = [f'# Drive response fit ({report["date"]})', '',
             ('**Synthetic run set: this fit is a software check with known parameters, not evidence about a robot.**'
              if synthetic else '**Fitted on fit runs only. This is not validation: run `driver-eval.py validate` '
              'on the held-out runs.**'), '',
             f'- Run set: `{patch["runs"]}` ({len(patch["fit_runs"])} fit runs used; '
             f'{len(patch["holdout_runs_excluded"])} held-out runs excluded and not parsed)',
             f'- Profile: `{patch["profile"]}` (sha256 `{patch["profile_sha256"][:12]}`), not modified',
             f'- Simulator commit `{patch["simulator_commit"]}`, {report["simulations"]} evaluations',
             f'- Cost (½ Σ residual², residual = error / free speed): {report["cost"]["initial"]:.5g} → '
             f'{report["cost"]["final"]:.5g} over {report["cost"]["samples"]} samples', '',
             '## Parameters', '', '| Parameter | Value | 1σ | Unit | Bounds | Start | Status | Identified by |',
             '| --- | --- | --- | --- | --- | --- | --- | --- |']
    for name, p in report['parameters'].items():
        lines.append(f'| `{name}` | {fmt(p["value"])} | {fmt(p.get("sigma"), 2)} | {p["unit"]} | '
                     f'[{p["bounds"][0]:g}, {p["bounds"][1]:g}] | {fmt(p["start"])} | {p["status"]} | {p["identified_by"]} |')
    lines += ['', 'σ assumes residuals are correlated over 0.2 s; treat it as approximate. Correlations above '
              f'{AMBIGUOUS_CORRELATION} make a pair ambiguous, and the less certain one is kept at its current value.', '']
    corr = {n: p['correlation'] for n, p in report['parameters'].items() if p.get('correlation')}
    if corr:
        names = list(corr)
        lines += ['### Correlations', '', '| | ' + ' | '.join(f'`{n}`' for n in names) + ' |',
                  '| --- |' + ' --- |' * len(names)]
        for a in names:
            lines.append(f'| `{a}` | ' + ' | '.join('1' if a == b else f'{corr[a].get(b, 0):+.2f}' for b in names) + ' |')
        lines.append('')
    lines += ['## Fit runs', '', '| Run | Voltage used | Speed RMS rpm (start → fitted) | Yaw RMS °/s | '
              'Steady rpm real / sim | t90 s real / sim | Stop s real / sim |', '| --- | --- | --- | --- | --- | --- | --- |']
    for r in report['runs']:
        yaw = (f'{fmt(r["initial_yaw_rms_deg_s"], 3)} → {fmt(r["fitted_yaw_rms_deg_s"], 3)}'
               if r['fitted_yaw_rms_deg_s'] is not None else 'no IMU')
        lines.append(f'| {r["id"]} | {"; ".join(r["voltage_source"]) or "—"} | {fmt(r["initial_speed_rms_rpm"], 3)} → '
                     f'{fmt(r["fitted_speed_rms_rpm"], 3)} | {yaw} | {fmt(r["real"]["steady_rpm"], 4)} / '
                     f'{fmt(r["fitted_sim"]["steady_rpm"], 4)} | {fmt(r["real"]["t90_s"], 3)} / {fmt(r["fitted_sim"]["t90_s"], 3)} | '
                     f'{fmt(r["real"]["stop_time_s"], 3)} / {fmt(r["fitted_sim"]["stop_time_s"], 3)} |')
    lines += ['', '## Not fitted here', '']
    lines += [f'- {k}: {v}' for k, v in report['not_fitted_here'].items()]
    if report['notes']:
        lines += ['', '## Notes', ''] + [f'- {n}' for n in report['notes']]
    lines += ['', '## Proposed patch', '', 'Merge `drive_response` into the profile by hand (for the tank, in '
              '`build_tank.py`) only after `validate` on the held-out runs:', '', '```json',
              json.dumps({'drive_response': patch['drive_response']}, indent=1), '```', '']
    return '\n'.join(lines)


# ---------------------------------------------------------------- validate ---

def validate(de, args):
    data = de.load_runs(args.runs)
    patch = json.loads(Path(args.patch).read_text())
    if patch.get('format') != PATCH_FORMAT:
        raise SystemExit(f'{args.patch}: not a {PATCH_FORMAT} patch')
    held = [r for r in data['runs'] if r.get('split') == 'holdout']
    problems = []
    for run in held:
        if run['id'] in patch.get('fit_runs', []):
            problems.append(f'held-out run {run["id"]} was a fit run of this patch')
        trace = data['_dir'] / run['trace']
        if trace.exists() and sha256(trace) in set(patch.get('fit_trace_sha256', {}).values()):
            problems.append(f'held-out run {run["id"]}\'s trace was fitted on (same content)')
    profile_path = Path(args.profile).resolve()
    if patch.get('profile_sha256') and patch['profile_sha256'] != sha256(profile_path) and not args.allow_profile_change:
        problems.append('the profile changed since the fit (sha256 differs); refit, or pass --allow-profile-change')
    if problems:
        raise FitRefused('validation refused:\n  ' + '\n  '.join(problems))
    out = Path(args.output).resolve()
    out.mkdir(parents=True, exist_ok=True)
    tolerances = dict(de.TOLERANCES)
    if args.tolerances:
        tolerances.update(json.loads(Path(args.tolerances).read_text()))
    facts = profile_facts(profile_path, de)
    headless = Path(args.headless or de.ROOT / 'build/vex-sim-headless')
    variants = {'proposed': {k: v for k, v in patch['drive_response'].items() if k != 'source'},
                'current': {k: v for k, v in facts['drive_response'].items() if k in PARAMS}}
    report = {'format': 'vexsim-drive-response-validation/1', 'runs_file': str(Path(args.runs).resolve()),
              'profile': str(profile_path), 'patch': str(Path(args.patch).resolve()), 'tolerances': tolerances,
              'synthetic': data.get('source') == 'synthetic' or patch.get('run_source') == 'synthetic', 'variants': {}}
    real_metrics, scatter = real_run_metrics(de, data)
    for variant, values in variants.items():
        merged = dict(values)
        if variant == 'proposed':
            merged = dict({k: v for k, v in facts['drive_response'].items() if k in PARAMS}, **values)
        entries = judge_held_runs(de, data, held, profile_path, facts, 'drive_response', merged,
                                  patch['drive_response'].get('source', 'validation'), out / f'sim-{variant}' / 'traces',
                                  tolerances, args.jobs, headless, real_metrics, scatter)
        verdict = de.verdict_of(entries)
        if report['synthetic']:
            verdict = 'SYNTHETIC (software check, not evidence about a robot): ' + verdict
        report['variants'][variant] = {'verdict': verdict, 'runs': entries, 'values': merged}
    print_validation(report)
    (out / 'validation-report.json').write_text(json.dumps(report, indent=1, default=str) + '\n')
    return 0


def real_run_metrics(de, data):
    """Metrics of every real run that can be loaded, and the run-to-run spread per key."""
    real_metrics = {}
    for run in data['runs']:
        try:
            real_metrics[run['id']] = de.metrics(de.run_trace(data, run), run)
        except SystemExit:
            pass
    scatter = {}
    for key in {de.key_of(r) for r in data['runs']}:
        reps = [real_metrics[r['id']] for r in data['runs'] if de.key_of(r) == key and r['id'] in real_metrics]
        if len(reps) >= 2:
            scatter[key] = {n: statistics.stdev(m[n] for m in reps) for n in de.SUMMARY if all(m.get(n) is not None for m in reps)}
    return real_metrics, scatter


def judge_held_runs(de, data, held, profile_path, facts, block, values, source, directory, tolerances, jobs, headless,
                    real_metrics, scatter):
    """Replay held-out runs at their measured voltage with one profile block set to
    `values`, and judge each with the `compare` metrics and tolerances."""
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    sim = Simulator(profile_path, headless, Path(tempfile.mkdtemp(prefix='driver-validate-')), jobs,
                    facts['profile'].get('timestep_s', .002), block=block)
    scripts = {}
    for run in held:
        trace = read_trace(data['_dir'] / run['trace'])
        scripts[run['id']], _ = replay(de, data, run, trace, facts)
    by_script = {}
    for run_id, script in scripts.items():
        by_script.setdefault(script, run_id)
    sim.run(values, list(by_script), source=source, keep=lambda script: directory / f'{by_script[script]}.csv')
    entries = []
    for run in held:
        if run['id'] not in real_metrics:
            entries.append({'id': run['id'], 'pass': False, 'pose_source': None,
                            'error': 'real trace has neither tracked pose nor encoder_m_per_deg for dead reckoning'})
            continue
        sim_trace = de.load_trace(directory / f'{by_script[scripts[run["id"]]]}.csv')
        r, s = real_metrics[run['id']], de.metrics(sim_trace, run)
        entry = {'id': run['id'], 'key': de.key_of(run), 'split': 'holdout', 'pose_source': r['pose_source'],
                 'metrics': {}, 'error_over_time': de.error_over_time(r, s)}
        for name in de.SUMMARY:
            entry['metrics'][name] = {'real': r.get(name), 'sim': s.get(name),
                                      'error': None if r.get(name) is None or s.get(name) is None else s[name] - r[name],
                                      'real_scatter': scatter.get(de.key_of(run), {}).get(name),
                                      'pass': de.within(name, r.get(name), s.get(name), tolerances)}
        for name in ('position_rms_m', 'heading_rms_deg'):
            entry['metrics'][name] = {'error': entry['error_over_time'][name],
                                      'pass': entry['error_over_time'][name] <= tolerances[name]['abs']}
        entry['pass'] = all(m['pass'] is not False for m in entry['metrics'].values())
        entries.append(entry)
    return entries


def print_validation(report):
    for variant, result in report['variants'].items():
        print(f'\n{variant.upper()} drive_response {json.dumps(result["values"], sort_keys=True)}')
        for entry in result['runs']:
            if 'error_over_time' not in entry:
                print(f'  {entry["id"]:<26} FAIL  {entry.get("error")}')
                continue
            e = entry['error_over_time']
            print(f'  {entry["id"]:<26} {"pass" if entry["pass"] else "FAIL"}  pose {entry["pose_source"]}; position rms '
                  f'{e["position_rms_m"]:.3f} m, heading rms {e["heading_rms_deg"]:.1f} deg')
            for name, m in entry['metrics'].items():
                if m.get('real') is None or m['pass'] is not False:
                    continue
                print(f'      OUT {name:<22} real {fmt(m["real"])}  sim {fmt(m["sim"])}')
        print(f'  {result["verdict"]}')


# ------------------------------------------------------------------- synth ---

def synth(de, args):
    """A run set from known parameters, labelled synthetic. Noise is added to encoders and
    IMU; each repetition uses its own battery voltage so voltage replay is exercised."""
    rng = random.Random(args.seed)
    out = Path(args.output)
    (out / 'traces').mkdir(parents=True, exist_ok=True)
    facts = profile_facts(args.profile, de)
    batteries = [float(v) for v in args.battery.split(',')]
    headless = Path(args.headless or de.ROOT / 'build/vex-sim-headless')
    profile = facts['profile']
    nominal = facts['supply_v']
    runs, jobs = [], []
    for plan in de.maneuvers():
        key = de.key_of(plan)
        if args.only and not any(word in key for word in args.only.split(',')):
            continue
        if plan['lift'] == 'up' and not facts['lift_button']:
            continue
        for rep in range(1, args.reps + 1):
            battery = batteries[(rep - 1) % len(batteries)]
            capped = copy.deepcopy(plan)
            capped['steps'] = [(sec, label, round(100 * math.copysign(min(abs(l) / 100 * nominal, battery), l) / nominal, 3) if l else 0,
                                round(100 * math.copysign(min(abs(r) / 100 * nominal, battery), r) / nominal, 3) if r else 0, stop)
                               for sec, label, l, r, stop in plan['steps']]
            jobs.append((plan, capped, key, rep, battery))

    def one(job):
        plan, capped, key, rep, battery = job
        name = f'{key}_r{rep}'
        script = out / 'traces' / f'{name}.script'
        script.write_text(de.script_for(capped, facts['lift_button']))
        raw = out / 'traces' / f'{name}.raw.csv'
        result = subprocess.run([str(headless), str(args.profile), 'drive-trace', str(script), str(raw)],
                                capture_output=True, text=True)
        if result.returncode:
            raise SystemExit(f'{name}: drive-trace failed\n{result.stderr}')
        commanded = {label: (l, r) for _, label, l, r, _ in plan['steps']}
        noise = random.Random(f'{args.seed}-{name}')
        with open(raw, newline='') as handle:
            handle.readline()
            reader = csv.DictReader(handle)
            fields, rows = reader.fieldnames, list(reader)
        h0 = float(rows[0]['heading_deg'])
        for row in rows:
            l, r = commanded.get(row['segment'], (0, 0))
            row['cmd_left'], row['cmd_right'] = f'{l / 100:g}', f'{r / 100:g}'
            row['battery_v'] = f'{battery:g}'
            for side in ('left', 'right'):
                row[f'{side}_encoder_deg'] = f'{float(row[f"{side}_encoder_deg"]) + noise.gauss(0, args.noise_deg):.4f}'
            heading = float(row['heading_deg'])
            row['imu_rotation_deg'] = f'{-(heading - h0) + noise.gauss(0, .05):.4f}'
            row['imu_yaw_rate_deg_s'] = ''
            if args.no_pose:
                row['x_m'] = row['y_m'] = row['heading_deg'] = ''
        trace = out / 'traces' / f'{name}.csv'
        with open(trace, 'w', newline='') as handle:
            handle.write(f'# vexsim-driver-trace/1 source=synthetic truth={Path(args.profile).name} battery_v={battery:g}\n')
            writer = csv.DictWriter(handle, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)
        raw.unlink()
        script.unlink()
        return {'id': name, 'maneuver': plan['maneuver'], 'input_pct': plan['input_pct'], 'lift': plan['lift'],
                'repetition': rep, 'trace': f'traces/{name}.csv', 'conditions': {'battery_v_start': battery}}
    with concurrent.futures.ThreadPoolExecutor(max(1, args.jobs)) as pool:
        runs = list(pool.map(one, jobs))
    for run in runs:
        run['split'] = rule_split(run)
    radius, ratio = profile['wheel_radius_m'], profile['external_ratio']
    xs = [w['x_m'] for w in profile['wheels']]
    manifest = {'format': de.RUNS_FORMAT, 'source': 'synthetic', 'robot': profile.get('name', ''),
                'encoder_m_per_deg': math.pi * 2 * radius / 360 / ratio, 'track_width_m': max(xs) - min(xs),
                'split_rule': HOLDOUT_RULE,
                'conditions': {'note': 'SYNTHETIC: simulator output with known parameters; not a measurement',
                               'noise_deg': args.noise_deg, 'seed': args.seed}, 'runs': runs}
    (out / 'runs.json').write_text(json.dumps(manifest, indent=1) + '\n')
    (out / 'truth.json').write_text(json.dumps({'profile': str(args.profile),
                                                'drive_response': profile.get('drive_response', {})}, indent=1) + '\n')
    print(f'wrote {len(runs)} synthetic runs to {out / "runs.json"} (truth in truth.json, never read by fit)')
    return 0
