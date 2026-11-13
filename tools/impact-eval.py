#!/usr/bin/env python3
"""Step 5 impact evaluation: simulator scenario matrix and comparison with real footage.

    impact-eval.py matrix PROFILE OUT.json            run the standard impact matrix (simulator only)
    impact-eval.py metrics TRACE.csv [--contact-time S] metrics from one time series (sim or video)
    impact-eval.py compare TRIALS.json PROFILE OUT_DIR  real trials against the simulator, same metrics
    impact-eval.py template OUT_DIR                     an example trials manifest and tracking CSV
    impact-eval.py synth PROFILE OUT_DIR [--scale K]    simulator-made "real" trials, to test compare

A real trial is replayed in the simulator at its *measured* approach speed, heading,
lift height and payload, and both time series go through the same metric code:
approach speed, rebound speed, peak chassis rise, peak pitch and roll, wheel lift.
Exit status: 0 all judged trials pass or are indicative, 1 a FAIL, 2 a refusal.
Only a trial filmed at >= 120 fps, with a stated scale and a tracking CSV, can PASS;
anything else is INDICATIVE. No impact parameter is fitted here: these runs judge the
model, they never tune it. Tolerances are proposals until the team agrees them
before looking at results (docs/IMPACT_VALIDATION.md).
"""
import argparse
import csv
import hashlib
import json
import math
import os
import random
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
HEADLESS = Path(os.environ.get('VEXSIM_HEADLESS', ROOT / 'build/vex-sim-headless'))

class Refusal(SystemExit):
    """A manifest, option or setup the tool will not judge: exit status 2, unlike a FAIL (1)."""

    def __init__(self, message):
        print(message, file=sys.stderr)
        self.message = message
        super().__init__(2)


# The standard matrix: every scenario Step 5 asks for, gentle and hard.
MATRIX = [
    ('wall_front_gentle', 'wall', 'speed=0.3'),
    ('wall_front_medium', 'wall', 'speed=0.8'),
    ('wall_front_hard', 'wall', 'speed=1.4'),
    ('wall_front_driven', 'wall', 'speed=0.8,power=hold'),
    ('wall_rear', 'wall', 'speed=0.8,approach_deg=180'),
    ('wall_side', 'wall', 'speed=0.8,approach_deg=90,after=4'),
    ('wall_oblique_30', 'wall', 'speed=0.8,angle_deg=30,after=4'),
    ('wall_front_lift_full', 'wall', 'speed=0.8,lift=1'),
    ('wall_front_lift_full_payload', 'wall', 'speed=0.8,lift=1,payload_kg=0.105'),
    ('goal_low_front', 'goal', 'goal=low,speed=0.8'),
    ('goal_high_front', 'goal', 'goal=high,speed=0.8'),
    ('goal_centre_front', 'goal', 'goal=centre,speed=0.8'),
    ('goal_low_glancing', 'goal', 'goal=low,speed=0.8,offset=0.12'),
    ('goal_centre_lift_full', 'goal', 'goal=centre,speed=0.8,lift=1'),
    ('toggle_rear_gentle', 'toggle', 'speed=0.3,approach_deg=180'),
    ('toggle_rear_repeated', 'toggle', 'speed=0.3,approach_deg=180,presses=5,press_effort=1'),
    ('pieces_pins_lying', 'pieces', 'piece=pin,speed=0.8'),
    ('pieces_cups_lying', 'pieces', 'piece=cup,speed=0.8'),
    ('pieces_pins_standing', 'pieces', 'piece=pin,speed=0.8,standing=1'),
]

# Proposed tolerances: absolute or relative, whichever is larger.
TOLERANCES = {
    'pre_impact_speed_m_s': (.03, .05),
    'rebound_speed_m_s': (.05, .30),
    'peak_rise_m': (.003, .30),
    'peak_pitch_deg': (1.5, .30),
    'peak_roll_deg': (1.5, .30),
    'peak_wheel_lift_m': (.005, .30),
}
SCENARIOS = {'wall', 'goal', 'toggle', 'pieces'}
OPTION_KEYS = {'approach_deg', 'angle_deg', 'offset', 'lift', 'payload_kg', 'payload_body', 'power', 'after', 'presses',
               'press_s', 'press_effort', 'spin', 'goal', 'piece', 'count', 'lying_deg', 'standing', 'spacing'}


def run_impact(profile, scenario, options, trace=None):
    if trace:
        options = f'{options},trace_file={trace}' if options else f'trace_file={trace}'
    result = subprocess.run([str(HEADLESS), str(profile), 'impact', scenario, options], capture_output=True, text=True, timeout=600)
    if result.returncode:
        raise Refusal(f'impact {scenario} {options}: {(result.stderr or result.stdout).strip()}')
    return json.loads(result.stdout)


# ---- One metric definition for both simulator traces and tracked video ---------------
def read_series(path, contact_time=None):
    with open(path, newline='') as handle:
        rows = list(csv.DictReader(handle))
    if not rows or 'time_s' not in rows[0] or 'along_m' not in rows[0]:
        raise Refusal(f'{path}: needs at least time_s and along_m columns')
    series = {key: [] for key in rows[0]}
    for row in rows:
        for key, value in row.items():
            try:
                series[key].append(float(value) if value not in ('', None) else math.nan)
            except ValueError:
                series[key].append(math.nan)
    if contact_time is None:
        if 'since_contact_s' in series:
            touching = [t for t, s in zip(series['time_s'], series['since_contact_s']) if s >= 0]
            if not touching:
                raise Refusal(f'{path}: since_contact_s never reaches 0')
            contact_time = touching[0]
        else:
            raise Refusal(f'{path}: give --contact-time (the first frame of visible contact) or a since_contact_s column')
    series['t'] = [t - contact_time for t in series['time_s']]
    return series


def fit_slope(ts, xs):
    pairs = [(t, x) for t, x in zip(ts, xs) if not math.isnan(x)]
    if len(pairs) < 3:
        return math.nan
    mt = sum(t for t, _ in pairs) / len(pairs)
    mx = sum(x for _, x in pairs) / len(pairs)
    den = sum((t - mt) ** 2 for t, _ in pairs)
    return sum((t - mt) * (x - mx) for t, x in pairs) / den if den > 0 else math.nan


def window(series, key, lo, hi):
    return [(t, x) for t, x in zip(series['t'], series.get(key, [])) if lo <= t <= hi and not math.isnan(x)]


def median(values):
    values = sorted(values)
    if not values:
        return math.nan
    mid = len(values) // 2
    return values[mid] if len(values) % 2 else (values[mid - 1] + values[mid]) / 2


def metrics(series):
    """Approach and rebound speed along the approach line, and peaks after contact.

    Approach: slope of along_m over the 0.15 s before contact (ending 20 ms before).
    Rebound: the fastest retreat, as the steepest negative 50 ms slope within 0.5 s.
    Rise, pitch, roll: largest departure within 1 s of contact from their median over
    the 0.3 s before it (ending 50 ms before). Wheel lift: the largest value within 1 s.
    """
    out = {}
    before = window(series, 'along_m', -.15, -.02)
    out['pre_impact_speed_m_s'] = fit_slope([t for t, _ in before], [x for _, x in before])
    after = window(series, 'along_m', 0, .5)
    rebound = 0.0
    for i, (t0, _) in enumerate(after):
        chunk = [(t, x) for t, x in after[i:] if t <= t0 + .05]
        if len(chunk) >= 3 and chunk[-1][0] - t0 >= .04 and t0 >= .0:
            slope = fit_slope([t for t, _ in chunk], [x for _, x in chunk])
            if not math.isnan(slope):
                rebound = max(rebound, -slope)
    out['rebound_speed_m_s'] = rebound if after else math.nan
    for key, name, absolute in (('rise_m', 'peak_rise_m', False), ('pitch_deg', 'peak_pitch_deg', True), ('roll_deg', 'peak_roll_deg', True)):
        if key not in series:
            out[name] = math.nan
            continue
        base = median([x for _, x in window(series, key, -.3, -.05)])
        late = [x - base for _, x in window(series, key, 0, 1)]
        out[name] = max((abs(v) if absolute else v for v in late), default=math.nan) if not math.isnan(base) else math.nan
    lift = [x for _, x in window(series, 'max_wheel_lift_m', 0, 1)]
    out['peak_wheel_lift_m'] = max(lift) if lift else math.nan
    if out['pre_impact_speed_m_s'] and not math.isnan(out['pre_impact_speed_m_s']) and out['pre_impact_speed_m_s'] > 0:
        out['restitution'] = out['rebound_speed_m_s'] / out['pre_impact_speed_m_s']
    return out


def within(metric, real, sim, tolerances):
    absolute, relative = tolerances[metric]
    if math.isnan(real) or math.isnan(sim):
        return None
    return abs(sim - real) <= max(absolute, relative * abs(real))


# ---- Commands ------------------------------------------------------------------------
def command_matrix(args):
    rows = []
    for name, scenario, options in MATRIX:
        try:
            result = run_impact(args.profile, scenario, options)
        except Refusal as error:
            rows.append({'name': name, 'scenario': scenario, 'options': options, 'error': error.message})
            print(f'{name:30} skipped: {error.message}')
            continue
        rows.append({'name': name, 'scenario': scenario, 'options': options, 'result': result})
        e = result['energy']
        print(f'{name:30} v={result["pre_impact_speed_m_s"]:.2f} rebound={result["rebound_speed_m_s"]:.3f} '
              f'rise={result["peak_rise_m"] * 1000:5.1f} mm tilt={result["peak_tilt_deg"]:4.1f} deg '
              f'wheel lift={result["peak_wheel_lift_m"] * 1000:5.1f} mm impulse={result["contact_impulse_n_s"]:6.2f} N s '
              f'pre-contact={result["pre_contact_impulse_n_s"]:.3f} unexplained={e["unexplained_peak_j"]:.3f} J')
    Path(args.output).write_text(json.dumps({'format': 'vexsim-impact-matrix/1', 'profile': str(args.profile),
                                             'source': 'simulator', 'runs': rows}, indent=1) + '\n')
    print(f'wrote {args.output} ({sum("result" in r for r in rows)} of {len(rows)} scenarios ran)')


def command_metrics(args):
    print(json.dumps(metrics(read_series(args.trace, args.contact_time)), indent=1))


def load_trials(path):
    data = json.loads(Path(path).read_text())
    if data.get('format') != 'vexsim-impact-trials/1':
        raise Refusal(f'{path}: format must be vexsim-impact-trials/1')
    if not data.get('trials'):
        raise Refusal(f'{path}: no trials')
    ids = set()
    for trial in data['trials']:
        if trial.get('id') in ids or not trial.get('id'):
            raise Refusal(f'{path}: every trial needs a unique id')
        ids.add(trial['id'])
        if trial.get('scenario') not in SCENARIOS:
            raise Refusal(f'{trial["id"]}: scenario must be one of {sorted(SCENARIOS)}')
        unknown = set(trial.get('options', {})) - OPTION_KEYS
        if unknown:
            raise Refusal(f'{trial["id"]}: unknown options {sorted(unknown)} (speed comes from approach_speed_m_s)')
        speed = trial.get('approach_speed_m_s')
        if not isinstance(speed, (int, float)) or not 0 < speed <= 3:
            raise Refusal(f'{trial["id"]}: approach_speed_m_s (measured from the footage) must be in (0, 3]')
    return data


def command_compare(args):
    data = load_trials(args.trials)
    out = Path(args.output)
    out.mkdir(parents=True, exist_ok=True)
    tolerances = dict(TOLERANCES)
    if args.tolerances:
        for key, value in json.loads(Path(args.tolerances).read_text()).items():
            if key not in TOLERANCES or len(value) != 2:
                raise Refusal(f'tolerance {key} must be one of {sorted(TOLERANCES)} as [absolute, relative]')
            tolerances[key] = tuple(value)
    video = data.get('video', {})
    fps = video.get('fps')
    scaled = bool(video.get('scale'))
    report, lines = [], [f'# Impact comparison: {data.get("robot", "robot")}', '',
                         f'Trials `{args.trials}` against `{args.profile}`. Source: {data.get("source", "?")}. '
                         f'Video {fps or "?"} fps, scale {"stated" if scaled else "not stated"}.', '',
                         'Tolerances are proposals unless the team agreed them before seeing these results.', '']
    mass_checked = False
    for trial in data['trials']:
        options = dict(trial.get('options', {}))
        option_text = ','.join(f'{k}={v}' for k, v in options.items())
        option_text = f'speed={trial["approach_speed_m_s"]}' + (',' + option_text if option_text else '')
        trace = out / f'{trial["id"]}.sim.csv'
        sim = run_impact(args.profile, trial['scenario'], option_text, trace)
        if not mass_checked and data.get('mass_kg'):
            used = sim['robot_mass_kg'] - sim['payload_kg']
            if abs(used - data['mass_kg']) > .02 * data['mass_kg'] and not args.allow_mass_mismatch:
                raise Refusal(f'profile mass {used:.3f} kg is more than 2% from the measured {data["mass_kg"]} kg; '
                                 'impact response scales with mass, so fix the profile first (or --allow-mass-mismatch)')
            mass_checked = True
        sim_metrics = metrics(read_series(trace))
        if trial.get('tracked'):
            tracked = Path(trial['tracked'])
            if not tracked.is_absolute():
                tracked = Path(args.trials).parent / tracked
            real = metrics(read_series(tracked, trial.get('contact_time_s')))
            real_source = 'tracked'
        else:
            real = {k: float(trial.get('measured', {}).get(k, math.nan)) for k in TOLERANCES}
            real['pre_impact_speed_m_s'] = trial['approach_speed_m_s']
            real_source = 'stated'
        verdicts = {k: within(k, real.get(k, math.nan), sim_metrics.get(k, math.nan), tolerances) for k in TOLERANCES}
        judged = [v for v in verdicts.values() if v is not None]
        eligible = trial.get('tracked') and fps and fps >= 120 and scaled
        if not judged:
            verdict = 'NO DATA'
        elif not all(judged):
            verdict = 'FAIL' if eligible else 'INDICATIVE FAIL'
        else:
            verdict = 'PASS' if eligible else 'INDICATIVE'
        why = [] if eligible else ['needs tracked CSV, >= 120 fps and a stated scale to PASS']
        if sim['pre_contact_impulse_n_s'] > 0:
            why.append(f'simulator felt {sim["pre_contact_impulse_n_s"]:.3f} N s before its proxies touched')
        report.append({'id': trial['id'], 'scenario': trial['scenario'], 'options': option_text, 'real_source': real_source,
                       'real': real, 'sim': sim_metrics, 'sim_result': sim, 'verdicts': verdicts, 'verdict': verdict, 'notes': why})
        lines.append(f'## {trial["id"]} — {verdict}')
        lines.append('')
        lines.append(f'`{trial["scenario"]} {option_text}`; real values {real_source}. ' + ' '.join(why))
        lines.append('')
        lines.append('| Metric | Real | Simulator | Within tolerance |')
        lines.append('| --- | --- | --- | --- |')
        for key in TOLERANCES:
            r, s = real.get(key, math.nan), sim_metrics.get(key, math.nan)
            mark = {True: 'yes', False: '**no**', None: '—'}[verdicts[key]]
            lines.append(f'| {key} | {"—" if math.isnan(r) else f"{r:.4g}"} | {"—" if math.isnan(s) else f"{s:.4g}"} | {mark} |')
        lines.append('')
    counts = {}
    for row in report:
        counts[row['verdict']] = counts.get(row['verdict'], 0) + 1
    lines.insert(6, 'Summary: ' + ', '.join(f'{v} {k}' for k, v in sorted(counts.items())) + '.')
    lines.insert(7, '')
    (out / 'impact-report.md').write_text('\n'.join(lines) + '\n')
    digest = hashlib.sha256(Path(args.trials).read_bytes()).hexdigest()
    (out / 'impact-report.json').write_text(json.dumps({'format': 'vexsim-impact-report/1', 'trials_sha256': digest,
                                                        'profile': str(args.profile), 'tolerances': tolerances,
                                                        'trials': report}, indent=1, default=lambda v: None) + '\n')
    print('\n'.join(lines[:8]))
    print(f'wrote {out / "impact-report.md"}')
    return 0 if all(r['verdict'] in ('PASS', 'INDICATIVE', 'NO DATA') for r in report) else 1


def command_template(args):
    out = Path(args.output)
    out.mkdir(parents=True, exist_ok=True)
    manifest = {
        'format': 'vexsim-impact-trials/1', 'source': 'real', 'robot': '1516X six-wheel tank', 'mass_kg': 6.12,
        'video': {'fps': 240, 'scale': 'tape marks every 0.10 m in the plane of travel, side camera 1.5 m away',
                  'camera': 'side view, level with the chassis, perpendicular to travel'},
        'conditions': {'date': 'YYYY-MM-DD', 'tiles': 'competition foam, cleaned', 'battery_v': 12.8, 'operator': '...'},
        'trials': [
            {'id': 'wall_front_r1', 'scenario': 'wall', 'repetition': 1, 'approach_speed_m_s': 0.81,
             'options': {'power': 'coast'}, 'tracked': 'tracks/wall_front_r1.csv', 'contact_time_s': 1.234,
             'notes': 'motors released 0.3 m before the wall'},
            {'id': 'goal_low_r1', 'scenario': 'goal', 'repetition': 1, 'approach_speed_m_s': 0.62,
             'options': {'goal': 'low'}, 'measured': {'rebound_speed_m_s': 0.07, 'peak_rise_m': 0.004, 'peak_pitch_deg': 1.8},
             'notes': 'no tracking yet: only an indicative comparison'},
        ]}
    (out / 'impact-trials.json').write_text(json.dumps(manifest, indent=1) + '\n')
    (out / 'tracked-template.csv').write_text(
        'time_s,along_m,rise_m,pitch_deg,roll_deg,max_wheel_lift_m\n'
        '# time_s: video time. along_m: chassis-centre marker along the approach line (towards the target positive).\n'
        '# rise_m: the same marker\'s height change; pitch/roll: chassis attitude from two markers; max_wheel_lift_m: largest\n'
        '# gap under any wheel. Delete these comment lines; leave unknown columns empty.\n')
    print(f'wrote {out / "impact-trials.json"} and {out / "tracked-template.csv"}')


def command_synth(args):
    """Simulator-made trials with 240 fps tracking noise, so compare can be tested end to end.
    --scale multiplies the 'real' retreat after contact, rise, pitch and wheel lift: a
    scale far from 1 makes trials that must fail."""
    out = Path(args.output)
    (out / 'tracks').mkdir(parents=True, exist_ok=True)
    rng = random.Random(args.seed)
    every = round(1 / (240 * .002))   # 240 fps sampling of the 500 Hz trace
    trials = []
    for name, scenario, options in [('wall_front', 'wall', 'speed=0.8'), ('wall_front_lift', 'wall', 'speed=0.8,lift=1'),
                                    ('goal_low', 'goal', 'goal=low,speed=0.8')]:
        source = out / 'tracks' / f'{name}.source.csv'
        run_impact(args.profile, scenario, options, source)
        series = read_series(source)
        contact = series['time_s'][next(i for i, t in enumerate(series['t']) if t >= 0)]
        at_contact = series['along_m'][next(i for i, t in enumerate(series['t']) if t >= 0)]
        rows = []
        for i in range(0, len(series['t']), every):
            t, along = series['t'][i], series['along_m'][i]
            if t > 0:
                along = at_contact + args.scale * (along - at_contact)
            rows.append({'time_s': series['time_s'][i], 'along_m': along + rng.gauss(0, .0007),
                         'rise_m': args.scale * series['rise_m'][i] + rng.gauss(0, .0003),
                         'pitch_deg': args.scale * series['pitch_deg'][i] + rng.gauss(0, .1),
                         'roll_deg': series['roll_deg'][i] + rng.gauss(0, .1),
                         'max_wheel_lift_m': args.scale * series['max_wheel_lift_m'][i]})
        path = out / 'tracks' / f'{name}.csv'
        with open(path, 'w', newline='') as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        speed = metrics(read_series(path, contact))['pre_impact_speed_m_s']
        opts = dict(kv.split('=') for kv in options.split(',') if not kv.startswith('speed='))
        trials.append({'id': name, 'scenario': scenario, 'repetition': 1, 'approach_speed_m_s': round(speed, 4),
                       'options': opts, 'tracked': f'tracks/{name}.csv', 'contact_time_s': contact})
    manifest = {'format': 'vexsim-impact-trials/1', 'source': 'synthetic', 'robot': 'simulator',
                'video': {'fps': 240, 'scale': 'synthetic, exact'}, 'trials': trials}
    (out / 'impact-trials.json').write_text(json.dumps(manifest, indent=1) + '\n')
    print(f'wrote {out / "impact-trials.json"} ({len(trials)} synthetic trials, scale {args.scale})')


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest='command', required=True)
    p = sub.add_parser('matrix'); p.add_argument('profile'); p.add_argument('output'); p.set_defaults(run=command_matrix)
    p = sub.add_parser('metrics'); p.add_argument('trace'); p.add_argument('--contact-time', type=float); p.set_defaults(run=command_metrics)
    p = sub.add_parser('compare'); p.add_argument('trials'); p.add_argument('profile'); p.add_argument('output')
    p.add_argument('--tolerances'); p.add_argument('--allow-mass-mismatch', action='store_true'); p.set_defaults(run=command_compare)
    p = sub.add_parser('template'); p.add_argument('output'); p.set_defaults(run=command_template)
    p = sub.add_parser('synth'); p.add_argument('profile'); p.add_argument('output'); p.add_argument('--scale', type=float, default=1.0)
    p.add_argument('--seed', type=int, default=5); p.set_defaults(run=command_synth)
    args = parser.parse_args()
    return args.run(args) or 0


if __name__ == '__main__':
    sys.exit(main())
