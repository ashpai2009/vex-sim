#!/usr/bin/env python3
"""Real-versus-simulated driver evaluation for a tank drivetrain.

    python3 tools/driver-eval.py matrix                      list the standard maneuvers
    python3 tools/driver-eval.py pros-schedule OUT.hpp       the same maneuvers for the PROS logger
    python3 tools/driver-eval.py sim PROFILE OUT_DIR         run every maneuver headlessly
    python3 tools/driver-eval.py extract LOG.txt OUT_DIR     split a PROS terminal log into trace files
    python3 tools/driver-eval.py split RUNS.json             assign held-out runs by the fixed rule
    python3 tools/driver-eval.py report RUNS.json            metrics of one run set (e.g. a sim baseline)
    python3 tools/driver-eval.py compare REAL.json SIM.json [--tolerances FILE] [--json OUT]
    python3 tools/driver-eval.py fit REAL.json PROFILE OUT_DIR [--params a,b] [--jobs N]     Step 3: fit runs only
    python3 tools/driver-eval.py validate REAL.json PROFILE PATCH.json OUT_DIR [--tolerances FILE]  held-out runs only
    python3 tools/driver-eval.py synth TRUTH_PROFILE OUT_DIR [--only KEYS] [--reps N]        known-parameter test data

Traces are `vexsim-driver-trace/1` CSVs and run sets are `vexsim-driver-runs/1`
manifests; both are specified in docs/DRIVER_EVALUATION.md. `compare` judges
only runs marked "holdout": fitting parameters and judging them on the same runs
proves nothing. Every tolerance here is a proposal until the team agrees one.
`fit`, `validate` and `synth` live in tools/driver_eval_fit.py (Step 3).
No third-party dependencies.
"""
import argparse
import bisect
import csv
import json
import math
import os
import statistics
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TRACE_FORMAT = 'vexsim-driver-trace/1'
RUNS_FORMAT = 'vexsim-driver-runs/1'
REQUIRED = ('time_s', 'segment', 'cmd_left', 'cmd_right', 'stop', 'left_voltage_v', 'right_voltage_v',
            'left_current_a', 'right_current_a', 'left_rpm', 'right_rpm', 'left_encoder_deg', 'right_encoder_deg',
            'imu_rotation_deg', 'imu_yaw_rate_deg_s', 'x_m', 'y_m', 'heading_deg', 'lift_m', 'battery_v')

# The standard maneuver set. Each step is (seconds, label, left %, right %, stop).
# Labels matter: metrics are taken over the `drive` step and the stop step that
# follows it. A `lift` step is driven in the simulator by holding the profile's
# lift-up button; on the real robot the operator raises the lift before starting.
# Start poses are simulator field metres, heading as `start_heading_deg`; they keep
# a full-speed run clear of the perimeter on a 12 ft field.
FORWARD_START, REVERSE_START, CENTRE_START = (0, -1.35, 0), (0, 1.35, 0), (0, 0, 0)
ARC_START = (-1.25, -0.9, 0)  # a right-hand arc that slides outward; start near the left wall
PERIMETER_MARGIN_M = 1.45     # robot centre this far from field centre may be touching a wall
LIFT_UP_S = 2.5


def maneuvers():
    runs = []

    def add(name, pct, lift, steps, start, stop_label):
        prefix = [(0.3, 'settle', 0, 0, 'brake')]
        if lift == 'up':
            prefix = [(LIFT_UP_S, 'lift', 0, 0, 'brake'), (0.5, 'settle', 0, 0, 'brake')]
        runs.append({'maneuver': name, 'input_pct': pct, 'lift': lift, 'start': start, 'stop_phase': stop_label,
                     'steps': prefix + steps})

    for pct in (25, 50, 75, 100):
        add('straight', pct, 'down', [(1.6, 'drive', pct, pct, 'brake'), (1.5, 'brake', 0, 0, 'brake')], FORWARD_START, 'brake')
    for pct in (50, 100):
        add('reverse', pct, 'down', [(1.6, 'drive', -pct, -pct, 'brake'), (1.5, 'brake', 0, 0, 'brake')], REVERSE_START, 'brake')
        add('coast', pct, 'down', [(1.0, 'drive', pct, pct, 'coast'), (1.5, 'coast', 0, 0, 'coast')], FORWARD_START, 'coast')
        add('point_turn', pct, 'down', [(2.0, 'drive', pct, -pct, 'brake'), (1.5, 'brake', 0, 0, 'brake')], CENTRE_START, 'brake')
        add('arc', pct, 'down', [(1.2, 'drive', pct, pct / 2, 'brake'), (1.5, 'brake', 0, 0, 'brake')], ARC_START, 'brake')
    for pct in (50, 100):
        add('straight', pct, 'up', [(1.6, 'drive', pct, pct, 'brake'), (1.5, 'brake', 0, 0, 'brake')], FORWARD_START, 'brake')
    add('point_turn', 100, 'up', [(2.0, 'drive', 100, -100, 'brake'), (1.5, 'brake', 0, 0, 'brake')], CENTRE_START, 'brake')
    return runs


def key_of(run):
    return f"{run['maneuver']}_{run['input_pct']:g}_{run['lift']}"


# Proposed tolerances for a held-out run to pass. Relative ones are fractions of
# the real value; each metric passes if inside either bound.
TOLERANCES = {
    'steady_speed_m_s': {'abs': 0.05, 'rel': 0.05},
    't90_s': {'abs': 0.10},
    'accel_10_90_m_s2': {'rel': 0.15},
    'drive_distance_m': {'abs': 0.05, 'rel': 0.05},
    'drive_heading_deg': {'abs': 3.0},
    'steady_yaw_rate_deg_s': {'abs': 10.0, 'rel': 0.08},
    'stop_distance_m': {'abs': 0.05, 'rel': 0.20},
    'stop_displacement_m': {'abs': 0.05, 'rel': 0.20},
    'stop_heading_deg': {'abs': 5.0},
    'position_rms_m': {'abs': 0.05},
    'heading_rms_deg': {'abs': 3.0},
}


# ----------------------------------------------------------------- traces ---

def load_trace(path, pose_path=None, pose_offset_s=0.0, encoder_m_per_deg=None, track_width_m=None):
    path = Path(path)
    with open(path, newline='') as handle:
        first = handle.readline()
        if not first.startswith('# ' + TRACE_FORMAT):
            raise SystemExit(f'{path}: first line must be "# {TRACE_FORMAT} ...", got {first.strip()[:60]!r}')
        reader = csv.DictReader(handle)
        missing = [name for name in REQUIRED if name not in (reader.fieldnames or [])]
        if missing:
            raise SystemExit(f'{path}: missing column(s) {", ".join(missing)}')
        rows = list(reader)
    if len(rows) < 10:
        raise SystemExit(f'{path}: only {len(rows)} samples')
    header = dict(word.split('=', 1) for word in first[2:].split()[1:] if '=' in word)
    trace = {'path': str(path), 'header': header, 'segment': [r['segment'] for r in rows], 'stop': [r['stop'] for r in rows]}
    for name in reader.fieldnames:
        if name in ('segment', 'stop'):
            continue
        trace[name] = [number(r[name]) for r in rows]
    times = trace['time_s']
    if any(not math.isfinite(t) for t in times) or any(b <= a for a, b in zip(times, times[1:])):
        raise SystemExit(f'{path}: time_s must be finite and strictly increasing')
    if pose_path:
        merge_pose(trace, pose_path, pose_offset_s)
    trace['pose_source'] = 'tracked' if all(math.isfinite(v) for v in trace['x_m'] + trace['y_m'] + trace['heading_deg']) else None
    if trace['pose_source'] is None:
        dead_reckon(trace, encoder_m_per_deg, track_width_m, path)
    return trace


def number(text):
    try:
        return float(text)
    except (TypeError, ValueError):
        return math.nan


def interpolate(xs, ys, x):
    i = bisect.bisect_left(xs, x)
    if i <= 0:
        return ys[0]
    if i >= len(xs):
        return ys[-1]
    t = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
    return ys[i - 1] + t * (ys[i] - ys[i - 1])


def merge_pose(trace, pose_path, offset_s):
    """External tracking (video, motion capture) in its own file and clock."""
    with open(pose_path, newline='') as handle:
        rows = [r for r in csv.DictReader(line for line in handle if not line.startswith('#'))]
    times = [number(r['time_s']) + offset_s for r in rows]
    for name in ('x_m', 'y_m', 'heading_deg'):
        values = [number(r[name]) for r in rows]
        trace[name] = [interpolate(times, values, t) if times[0] <= t <= times[-1] else math.nan for t in trace['time_s']]


def dead_reckon(trace, encoder_m_per_deg, track_width_m, path):
    """Pose from encoders and IMU (or, without an IMU, the encoder difference
    over a measured track width) when nothing tracked the robot. It cannot see
    wheel slip, so a comparison built on it says so in every report."""
    if not encoder_m_per_deg:
        raise SystemExit(f'{path}: no tracked pose and no encoder_m_per_deg in the manifest to derive one')
    has_imu = all(math.isfinite(v) for v in trace['imu_rotation_deg'])
    if not has_imu and not track_width_m:
        raise SystemExit(f'{path}: no tracked pose, no IMU readings and no track_width_m to derive heading')
    x = y = 0.0
    xs, ys, hs = [], [], []
    # PROS get_rotation is clockwise-positive; the pose heading is counter-clockwise.
    heading0 = trace['imu_rotation_deg'][0] if has_imu else 0.0
    left0, right0 = trace['left_encoder_deg'][0], trace['right_encoder_deg'][0]
    previous = None
    for left, right, imu in zip(trace['left_encoder_deg'], trace['right_encoder_deg'], trace['imu_rotation_deg']):
        if has_imu:
            heading = 90 - (imu - heading0)
        else:
            turned = ((right - right0) - (left - left0)) * encoder_m_per_deg / track_width_m
            heading = 90 + math.degrees(turned)
        if previous is not None:
            step = ((left - previous[0]) + (right - previous[1])) / 2 * encoder_m_per_deg
            x += step * math.cos(math.radians(heading))
            y += step * math.sin(math.radians(heading))
        previous = (left, right)
        xs.append(x), ys.append(y), hs.append(heading)
    trace['x_m'], trace['y_m'], trace['heading_deg'] = xs, ys, hs
    trace['pose_source'] = ('encoders+imu' if has_imu else 'encoders only') + ' (cannot see slip)'


# ---------------------------------------------------------------- metrics ---

def local_frame(trace):
    """Translate to the drive onset and rotate so the front starts along +x."""
    t = trace['time_s']
    onset = trace['segment'].index('drive')
    x0, y0, h0 = trace['x_m'][onset], trace['y_m'][onset], trace['heading_deg'][onset]
    c, s = math.cos(math.radians(h0)), math.sin(math.radians(h0))
    along = [(x - x0) * c + (y - y0) * s for x, y in zip(trace['x_m'], trace['y_m'])]
    lateral = [-(x - x0) * s + (y - y0) * c for x, y in zip(trace['x_m'], trace['y_m'])]
    heading = [h - h0 for h in trace['heading_deg']]
    return [ti - t[onset] for ti in t], along, lateral, heading, onset


def derivative(times, values, half_window_s=0.03):
    """Centred difference over a short window: smooths 100 Hz tracking noise."""
    out = []
    for i, t in enumerate(times):
        lo = bisect.bisect_left(times, t - half_window_s)
        hi = min(len(times) - 1, bisect.bisect_right(times, t + half_window_s) - 1)
        lo, hi = min(lo, i), max(hi, i)
        out.append((values[hi] - values[lo]) / (times[hi] - times[lo]) if hi > lo else 0.0)
    return out


def phase(trace, label, after=None):
    indices = [i for i, name in enumerate(trace['segment']) if name == label and (after is None or i > after)]
    if not indices:
        return []
    # Only the first contiguous block, so a later step with the same label is separate.
    block = [indices[0]]
    for i in indices[1:]:
        if i != block[-1] + 1:
            break
        block.append(i)
    return block


def crossing(times, values, level):
    for t, v in zip(times, values):
        if v >= level:
            return t
    return None


def metrics(trace, run):
    """Per-run figures a driver would notice, from the drive onset."""
    times, along, lateral, heading, onset = local_frame(trace)
    drive = phase(trace, 'drive')
    stop = phase(trace, run.get('stop_phase', 'brake'), after=drive[-1])
    # Forward speed along the heading the robot has now, so an arc's speed is its
    # path speed rather than its progress along the starting direction.
    vx, vy = derivative(times, trace['x_m']), derivative(times, trace['y_m'])
    speed = [a * math.cos(math.radians(h)) + b * math.sin(math.radians(h))
             for a, b, h in zip(vx, vy, trace['heading_deg'])]
    path = [0.0]
    for i in range(1, len(times)):
        path.append(path[-1] + (speed[i] + speed[i - 1]) / 2 * (times[i] - times[i - 1]))
    path = [p - path[onset] for p in path]
    yaw = derivative(times, heading)
    # Direction from the whole drive step, not its first row: a simulator with a command
    # delay reports zero applied voltage for the first rows of a step.
    sign = 1 if sum(trace['cmd_left'][i] + trace['cmd_right'][i] for i in drive
                    if math.isfinite(trace['cmd_left'][i] + trace['cmd_right'][i])) >= 0 else -1
    turning = run['maneuver'] == 'point_turn'
    out = {'pose_source': trace['pose_source']}
    # Steady values from the last quarter of the drive step.
    steady = drive[int(len(drive) * 0.75):]
    out['steady_speed_m_s'] = statistics.median(speed[i] for i in steady)
    out['steady_yaw_rate_deg_s'] = statistics.median(yaw[i] for i in steady)
    out['steady_left_rpm'] = statistics.median(trace['left_rpm'][i] for i in steady)
    out['steady_right_rpm'] = statistics.median(trace['right_rpm'][i] for i in steady)
    out['steady_left_current_a'] = statistics.median(trace['left_current_a'][i] for i in steady)
    out['steady_right_current_a'] = statistics.median(trace['right_current_a'][i] for i in steady)
    # Start response: on the speed that matters for this maneuver.
    response = [abs(yaw[i]) for i in drive] if turning else [sign * speed[i] for i in drive]
    final = abs(out['steady_yaw_rate_deg_s']) if turning else sign * out['steady_speed_m_s']
    drive_times = [times[i] for i in drive]
    t10, t50, t90 = (crossing(drive_times, response, f * final) for f in (0.1, 0.5, 0.9))
    out['t50_s'], out['t90_s'] = t50, t90
    if not turning and t10 is not None and t90 is not None and t90 > t10:
        out['accel_10_90_m_s2'] = 0.8 * final / (t90 - t10)
    out['peak_accel_m_s2'] = max(abs(a) for a in derivative(drive_times, [speed[i] for i in drive], 0.05))
    end = drive[-1]
    out['drive_distance_m'] = path[end]      # signed path length
    out['drive_along_m'], out['drive_lateral_m'] = along[end], lateral[end]
    out['drive_heading_deg'] = heading[end]
    if stop:
        out['stop_initial_speed_m_s'] = speed[stop[0]]
        out['stop_distance_m'] = path[stop[-1]] - path[end]
        # Planar distance too: an omni chassis can slide sideways while its
        # wheels are braked, which forward path length does not see.
        out['stop_displacement_m'] = math.hypot(along[stop[-1]] - along[end], lateral[stop[-1]] - lateral[end])
        out['stop_heading_deg'] = heading[stop[-1]] - heading[end]
        threshold = max(0.02, 0.05 * abs(speed[stop[0]]))
        stopped = next((times[i] - times[stop[0]] for i in stop if abs(speed[i]) < threshold
                        and (not turning or abs(yaw[i]) < max(5, 0.05 * abs(yaw[stop[0]])))), None)
        out['stop_time_s'] = stopped
    out['final_along_m'], out['final_lateral_m'], out['final_heading_deg'] = along[-1], lateral[-1], heading[-1]
    out['battery_v'] = statistics.median(trace['battery_v'])
    out['_series'] = (times, along, lateral, heading, speed)
    return out


def error_over_time(real, sim, step_s=0.01):
    """Pose, heading and speed error on a common clock from the drive onset."""
    rt, ra, rl, rh, rs = real['_series']
    st, sa, sl, sh, ss = sim['_series']
    end = min(rt[-1], st[-1])
    samples, t = [], 0.0
    while t <= end + 1e-9:
        dx = interpolate(rt, ra, t) - interpolate(st, sa, t)
        dy = interpolate(rt, rl, t) - interpolate(st, sl, t)
        samples.append((t, math.hypot(dx, dy), interpolate(rt, rh, t) - interpolate(st, sh, t),
                        interpolate(rt, rs, t) - interpolate(st, ss, t)))
        t += step_s
    rms = lambda column: math.sqrt(statistics.fmean(s[column] ** 2 for s in samples))
    checkpoints = {}
    for at in (0.25, 0.5, 1.0, 2.0):
        if at <= end:
            row = min(samples, key=lambda s: abs(s[0] - at))
            checkpoints[f'{at:g}s'] = {'position_m': row[1], 'heading_deg': row[2], 'speed_m_s': row[3]}
    return {'position_rms_m': rms(1), 'position_max_m': max(s[1] for s in samples),
            'heading_rms_deg': rms(2), 'heading_max_deg': max(abs(s[2]) for s in samples),
            'speed_rms_m_s': rms(3), 'final_position_m': samples[-1][1], 'final_heading_deg': samples[-1][2],
            'checkpoints': checkpoints, 'window_s': end}


def within(metric, real, sim, tolerances):
    rule = tolerances.get(metric)
    if rule is None or real is None or sim is None:
        return None
    difference = abs(sim - real)
    return difference <= rule.get('abs', 0) or difference <= rule.get('rel', 0) * abs(real)


# --------------------------------------------------------------- manifests ---

def load_runs(path):
    path = Path(path)
    data = json.loads(path.read_text())
    if data.get('format') != RUNS_FORMAT:
        raise SystemExit(f'{path}: format must be {RUNS_FORMAT}')
    ids = [r['id'] for r in data['runs']]
    if len(ids) != len(set(ids)):
        raise SystemExit(f'{path}: run ids must be unique')
    plan = {key_of(m): m for m in maneuvers()}
    for run in data['runs']:
        for name in ('id', 'maneuver', 'input_pct', 'lift', 'trace'):
            if name not in run:
                raise SystemExit(f'{path}: run {run.get("id", "?")} has no {name}')
        run.setdefault('stop_phase', plan.get(key_of(run), {}).get('stop_phase', 'brake'))
        if data.get('source') == 'real' and run.get('split') not in ('fit', 'holdout', None):
            raise SystemExit(f'{path}: run {run["id"]} split must be fit or holdout')
    data['_dir'] = path.parent
    return data


def run_trace(data, run):
    pose = run.get('pose_trace')
    return load_trace(data['_dir'] / run['trace'], data['_dir'] / pose if pose else None,
                      run.get('pose_time_offset_s', 0.0), data.get('encoder_m_per_deg'), data.get('track_width_m'))


# --------------------------------------------------------------- commands ---

def script_for(run, lift_button):
    x, y, heading = run['start']
    lines = [f'# {key_of(run)}: generated by tools/driver-eval.py; simulator input, not a measurement.',
             f'start {x:g} {y:g} {heading:g}']
    t = 0.0
    for seconds, label, left, right, stop in run['steps']:
        t += seconds
        if label == 'lift':
            lines.append(f'{t:.3f} buttons={lift_button} label=lift')
        else:
            lines.append(f'{t:.3f} left={left:g} right={right:g} stop={stop} label={label}')
    return '\n'.join(lines) + '\n'


def lift_button_of(profile):
    actions = json.loads(Path(profile).read_text()).get('controls', {}).get('actions', [])
    for action in actions:
        if action.get('action') == 'lift' and action.get('value', 0) > 0 and action.get('buttons'):
            return action['buttons'][0]
    return None


def command_matrix(args):
    for run in maneuvers():
        steps = ', '.join(f'{label} {seconds:g}s ({left:g}/{right:g}% {stop})' for seconds, label, left, right, stop in run['steps'])
        print(f'{key_of(run):<22} {steps}')
    return 0


def command_pros_schedule(args):
    """The same maneuvers as a C++ table for tools/driver-eval/drive_logger.cpp."""
    lines = ['// Generated by tools/driver-eval.py pros-schedule; do not edit by hand.',
             '#pragma once', 'struct DriveStep { double seconds; const char* label; double left_pct, right_pct; bool brake; };',
             'struct DriveManeuver { const char* key; bool lift_up; int steps; DriveStep step[6]; };',
             'static const DriveManeuver drive_maneuvers[] = {']
    for run in maneuvers():
        steps = [s for s in run['steps'] if s[1] != 'lift']
        body = ', '.join(f'{{{s:g}, "{label}", {l:g}, {r:g}, {"true" if stop == "brake" else "false"}}}'
                         for s, label, l, r, stop in steps)
        lines.append(f'  {{"{key_of(run)}", {"true" if run["lift"] == "up" else "false"}, {len(steps)}, {{{body}}}}},')
    lines += ['};', 'static const int drive_maneuver_count = sizeof drive_maneuvers / sizeof drive_maneuvers[0];', '']
    Path(args.output).write_text('\n'.join(lines))
    print(f'wrote {len(maneuvers())} maneuvers to {args.output}')
    return 0


def command_sim(args):
    out = Path(args.output)
    (out / 'scripts').mkdir(parents=True, exist_ok=True)
    (out / 'traces').mkdir(exist_ok=True)
    headless = Path(args.headless or ROOT / 'build/vex-sim-headless')
    button = lift_button_of(args.profile)
    profile = json.loads(Path(args.profile).read_text())
    runs = []
    for run in maneuvers():
        if args.only and not any(word in key_of(run) for word in args.only.split(',')):
            continue
        if run['lift'] == 'up' and not button:
            print(f'skip {key_of(run)}: the profile binds no lift-up button')
            continue
        key = key_of(run)
        script = out / 'scripts' / f'{key}.script'
        script.write_text(script_for(run, button))
        trace = out / 'traces' / f'{key}.csv'
        result = subprocess.run([str(headless), str(args.profile), 'drive-trace', str(script), str(trace)],
                                capture_output=True, text=True)
        if result.returncode:
            raise SystemExit(f'{key}: drive-trace failed\n{result.stderr}')
        with open(trace) as handle:
            rows = list(csv.DictReader(line for line in handle if not line.startswith('#')))
        reach = max(max(abs(float(r['x_m'])), abs(float(r['y_m']))) for r in rows)
        if reach > PERIMETER_MARGIN_M + 1e-6:
            print(f'warning {key}: robot centre reached {reach:.2f} m from field centre; it may have hit the perimeter')
        runs.append({'id': key, 'near_perimeter': reach > PERIMETER_MARGIN_M + 1e-6, 'maneuver': run['maneuver'], 'input_pct': run['input_pct'], 'lift': run['lift'],
                     'repetition': 1, 'stop_phase': run['stop_phase'],
                     'trace': f'traces/{key}.csv', 'script': f'scripts/{key}.script'})
    git = subprocess.run(['git', '-C', str(ROOT), 'rev-parse', '--short', 'HEAD'], capture_output=True, text=True).stdout.strip()
    manifest = {'format': RUNS_FORMAT, 'source': 'sim', 'robot': profile.get('name', ''),
                'profile': str(args.profile), 'simulator_commit': git, 'physics': profile.get('physics', 'detailed'),
                'mass_kg': profile.get('mass_kg'), 'provisional': profile.get('provisional', []), 'runs': runs}
    (out / 'runs.json').write_text(json.dumps(manifest, indent=1) + '\n')
    print(f'wrote {len(runs)} simulated runs to {out / "runs.json"}')
    return 0


def command_split(args):
    """Held-out runs are chosen by a rule fixed before any data is seen:
    repetition 3 (and every third after it) of each condition, and every arc run,
    since no fit should ever see a path shape it is judged on. Existing
    assignments are kept unless --force."""
    path = Path(args.runs)
    data = json.loads(path.read_text())
    changed = 0
    for run in data['runs']:
        rule = 'holdout' if run['maneuver'] == 'arc' or int(run.get('repetition', 1)) % 3 == 0 else 'fit'
        if run.get('split') and run['split'] != rule and not args.force:
            print(f'keep {run["id"]}: already {run["split"]} (rule says {rule}; --force to change)')
            continue
        if run.get('split') != rule:
            run['split'] = rule
            changed += 1
    data['split_rule'] = 'holdout = repetition % 3 == 0, plus every arc run'
    path.write_text(json.dumps(data, indent=1) + '\n')
    print(f'{changed} run(s) assigned; {sum(r["split"] == "holdout" for r in data["runs"])} held out of {len(data["runs"])}')
    return 0


def command_extract(args):
    """Split a PROS terminal log into one trace file per #TRACE-BEGIN block."""
    out = Path(args.output)
    out.mkdir(parents=True, exist_ok=True)
    written, current, lines = [], None, []
    for line in Path(args.log).read_text(errors='replace').splitlines():
        if line.startswith('#TRACE-BEGIN'):
            words = line.split()
            current, lines = f'dt_{words[1]}_r{words[2] if len(words) > 2 else 1}', []
        elif line.startswith('#TRACE-END') and current:
            if 'aborted' in line:
                print(f'skip {current}: aborted on the robot')
            else:
                (out / f'{current}.csv').write_text('\n'.join(lines) + '\n')
                written.append(current)
            current = None
        elif current:
            lines.append(line)
    print(f'extracted {len(written)} trace(s) to {out}' + (f': {", ".join(written)}' if written else ''))
    return 0 if written else 1


def fmt(value, digits=3):
    return '—' if value is None else f'{value:.{digits}f}'


SUMMARY = ('steady_speed_m_s', 'steady_yaw_rate_deg_s', 't90_s', 'accel_10_90_m_s2', 'drive_distance_m',
           'drive_heading_deg', 'stop_distance_m', 'stop_displacement_m', 'stop_time_s', 'stop_heading_deg', 'steady_left_current_a')


def command_report(args):
    data = load_runs(args.runs)
    print(f'{data.get("source", "?")} runs: {data.get("robot", "")}  ({len(data["runs"])} runs)')
    print('  ' + 'run'.ljust(24) + ''.join(name.replace('_m_s', '').replace('steady_', '')[:12].rjust(13) for name in SUMMARY))
    result = {}
    for run in data['runs']:
        m = metrics(run_trace(data, run), run)
        result[run['id']] = {k: v for k, v in m.items() if not k.startswith('_')}
        print('  ' + run['id'].ljust(24) + ''.join(fmt(m.get(name)).rjust(13) for name in SUMMARY))
    if args.json:
        Path(args.json).write_text(json.dumps(result, indent=1) + '\n')
    return 0


def command_compare(args):
    real, sim = load_runs(args.real), load_runs(args.sim)
    tolerances = dict(TOLERANCES)
    if args.tolerances:
        tolerances.update(json.loads(Path(args.tolerances).read_text()))
    sim_by_key = {key_of(r): r for r in sim['runs']}
    sim_metrics = {}
    report = {'real': args.real, 'sim': args.sim, 'tolerances': tolerances, 'runs': [], 'unmatched': []}
    real_metrics = {}
    for run in real['runs']:
        key = key_of(run)
        if key not in sim_by_key:
            report['unmatched'].append(run['id'])
            continue
        if key not in sim_metrics:
            sim_metrics[key] = metrics(run_trace(sim, sim_by_key[key]), sim_by_key[key])
        real_metrics[run['id']] = metrics(run_trace(real, run), run)
    # Real run-to-run scatter per condition: an error smaller than this is noise.
    scatter = {}
    for key in {key_of(r) for r in real['runs']}:
        reps = [real_metrics[r['id']] for r in real['runs'] if key_of(r) == key and r['id'] in real_metrics]
        if len(reps) >= 2:
            scatter[key] = {name: statistics.stdev(m[name] for m in reps) for name in SUMMARY
                            if all(m.get(name) is not None for m in reps)}
    for run in real['runs']:
        if run['id'] not in real_metrics:
            continue
        key = key_of(run)
        r, s = real_metrics[run['id']], sim_metrics[key]
        entry = {'id': run['id'], 'key': key, 'split': run.get('split'), 'pose_source': r['pose_source'],
                 'metrics': {}, 'error_over_time': error_over_time(r, s)}
        for name in SUMMARY:
            entry['metrics'][name] = {'real': r.get(name), 'sim': s.get(name),
                                      'error': None if r.get(name) is None or s.get(name) is None else s[name] - r[name],
                                      'real_scatter': scatter.get(key, {}).get(name),
                                      'pass': within(name, r.get(name), s.get(name), tolerances)}
        for name in ('position_rms_m', 'heading_rms_deg'):
            entry['metrics'][name] = {'error': entry['error_over_time'][name],
                                      'pass': entry['error_over_time'][name] <= tolerances[name]['abs']}
        entry['pass'] = all(m['pass'] is not False for m in entry['metrics'].values())
        report['runs'].append(entry)
    report['verdict'] = verdict_of([e for e in report['runs'] if e['split'] == 'holdout'])
    print_comparison(report)
    if args.json:
        Path(args.json).write_text(json.dumps(report, indent=1) + '\n')
    return 0


def verdict_of(held):
    """One verdict for a set of judged held-out entries. Only tracked pose can PASS."""
    if not held:
        return 'NOT VALIDATED: no held-out real runs'
    if any(e['pose_source'] != 'tracked' for e in held):
        return ('NOT VALIDATED: held-out runs lack tracked pose' if not all(e['pass'] for e in held)
                else 'INDICATIVE ONLY: held-out runs pass on encoder pose, which cannot see slip')
    return (f'PASS: {len(held)} held-out run(s) within the stated tolerances' if all(e['pass'] for e in held)
            else f'FAIL: {sum(not e["pass"] for e in held)} of {len(held)} held-out run(s) outside tolerance')


def fitting():
    """tools/driver_eval_fit.py, given this module so both share one set of metrics."""
    import importlib.util
    spec = importlib.util.spec_from_file_location('driver_eval_fit', Path(__file__).with_name('driver_eval_fit.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def this_module():
    import types
    return types.SimpleNamespace(**globals())


def command_fit(args):
    return fitting().fit(this_module(), args)


def command_validate(args):
    return fitting().validate(this_module(), args)


def command_synth(args):
    return fitting().synth(this_module(), args)


def print_comparison(report):
    for split, title in (('holdout', 'HELD-OUT RUNS (judged)'), ('fit', 'FIT RUNS (not evidence of accuracy)'),
                         (None, 'UNASSIGNED RUNS (run `split` before judging)')):
        group = [e for e in report['runs'] if e['split'] == split]
        if not group:
            continue
        print(f'\n{title}')
        for entry in group:
            e = entry['error_over_time']
            print(f'  {entry["id"]:<26} {"pass" if entry["pass"] else "FAIL"}  pose {entry["pose_source"]}; '
                  f'position rms {e["position_rms_m"]:.3f} m (max {e["position_max_m"]:.3f}), '
                  f'heading rms {e["heading_rms_deg"]:.1f} deg over {e["window_s"]:.2f} s')
            for name, m in entry['metrics'].items():
                if 'real' not in m or m['real'] is None:
                    continue
                flag = '' if m['pass'] is None else ('ok' if m['pass'] else 'OUT')
                spread = '' if m['real_scatter'] is None else f'  (real spread {m["real_scatter"]:.3f})'
                print(f'      {name:<24} real {fmt(m["real"]):>9}  sim {fmt(m["sim"]):>9}  '
                      f'error {fmt(m["error"]):>9} {flag}{spread}')
    if report['unmatched']:
        print(f'\nno simulated run for: {", ".join(report["unmatched"])}')
    print(f'\n{report["verdict"]}')


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='command', required=True)
    sub.add_parser('matrix')
    p = sub.add_parser('pros-schedule')
    p.add_argument('output')
    p = sub.add_parser('sim')
    p.add_argument('profile')
    p.add_argument('output')
    p.add_argument('--headless')
    p.add_argument('--only', help='comma-separated substrings of run keys')
    p = sub.add_parser('extract')
    p.add_argument('log')
    p.add_argument('output')
    p = sub.add_parser('split')
    p.add_argument('runs')
    p.add_argument('--force', action='store_true')
    p = sub.add_parser('report')
    p.add_argument('runs')
    p.add_argument('--json')
    p = sub.add_parser('compare')
    p.add_argument('real')
    p.add_argument('sim')
    p.add_argument('--tolerances')
    p.add_argument('--json')
    jobs = max(1, min(8, os.cpu_count() or 1))
    p = sub.add_parser('fit', help='Step 3: fit drive_response to fit runs (writes a patch, never the profile)')
    p.add_argument('runs')
    p.add_argument('profile')
    p.add_argument('output')
    p.add_argument('--params', help='comma-separated subset of drive_response parameters (default: all)')
    p.add_argument('--iterations', type=int, default=15)
    p.add_argument('--jobs', type=int, default=jobs)
    p.add_argument('--headless')
    p = sub.add_parser('validate', help='judge a drive_response patch on held-out runs only')
    p.add_argument('runs')
    p.add_argument('profile')
    p.add_argument('patch')
    p.add_argument('output')
    p.add_argument('--tolerances')
    p.add_argument('--allow-profile-change', action='store_true')
    p.add_argument('--jobs', type=int, default=jobs)
    p.add_argument('--headless')
    p = sub.add_parser('synth', help='synthetic run set from a profile with known drive_response')
    p.add_argument('profile')
    p.add_argument('output')
    p.add_argument('--only', help='comma-separated substrings of run keys')
    p.add_argument('--reps', type=int, default=3)
    p.add_argument('--battery', default='12.6,11.7,12.2', help='battery volts per repetition, cycled')
    p.add_argument('--noise-deg', type=float, default=0.2, help='encoder noise, degrees (1 sigma)')
    p.add_argument('--no-pose', action='store_true', help='leave pose blank, as an untracked real run')
    p.add_argument('--seed', type=int, default=1)
    p.add_argument('--jobs', type=int, default=jobs)
    p.add_argument('--headless')
    args = parser.parse_args(argv)
    return {'matrix': command_matrix, 'pros-schedule': command_pros_schedule, 'sim': command_sim,
            'split': command_split, 'extract': command_extract, 'report': command_report, 'compare': command_compare,
            'fit': command_fit, 'validate': command_validate, 'synth': command_synth}[args.command](args)


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
