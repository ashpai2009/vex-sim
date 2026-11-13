#!/usr/bin/env python3
"""Step 8 Pin and Cup parameter fitting and validation (docs/PIECE_TRIALS.md).

Measurements are rows of a CSV sheet. Each row names a `piece-trial` (test and
options), the output it is compared with (a key of the trial's JSON, a dotted
path such as `members.-1.seat_above_lower_m`, or `knock_threshold_m_s`), the
measured value and its 1-sigma uncertainty, a split (train or holdout) and a
source (real or synthetic).

    python3 tools/piece-eval.py template OUT.csv
    python3 tools/piece-eval.py synth PROFILE --set cup.com_fraction=0.47 [--set ...] --rows SHEET.csv --out OUT.csv [--noise 0.5]
    python3 tools/piece-eval.py identify PROFILE SHEET.csv [--params ...]
    python3 tools/piece-eval.py fit PROFILE SHEET.csv --params cup.com_fraction,cup.rolling_friction --out DIR
    python3 tools/piece-eval.py validate PROFILE SHEET.csv [--patch DIR/patch.json]

`fit` uses only train rows and refuses a holdout row that repeats a train row's
trial; it writes patch.json (new piece-type values, never applied to the
profile), report.md and fit.json with 1-sigma uncertainties from the residual
Jacobian, the parameters the rows cannot identify, and any estimate at a bound.
`validate` uses only holdout rows. Sheets that mix real and synthetic rows are
refused; synthetic results are labelled SYNTHETIC throughout.
"""
import argparse
import concurrent.futures
import copy
import csv
import json
import math
import random
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
COLUMNS = ['id', 'split', 'source', 'test', 'options', 'quantity', 'value', 'sigma', 'notes']
# Fit bounds. Rolling friction where a standing piece pivots is capped at the
# simulator's validated 0.005 m; masses span plausible molded parts.
BOUNDS = {
    'pin.mass_kg': (.03, .12), 'cup.mass_kg': (.02, .10),
    'pin.com_fraction': (.40, .60), 'cup.com_fraction': (.40, .60),
    'pin.friction': (.2, 1.5), 'cup.friction': (.2, 1.5),
    'pin.rolling_friction': (0, .05), 'pin.tip_rolling_friction': (0, .005), 'cup.rolling_friction': (0, .005),
    'pin.torsional_friction': (0, .02), 'cup.torsional_friction': (0, .02),
    'contact_time_s': (.004, .03),
}
# What each parameter needs: the reason it cannot come from motion data alone.
NEEDS = {
    'pin.mass_kg': 'a scale: every trial here is gravity-driven or given as a speed, so mass cancels',
    'cup.mass_kg': 'a scale (as for the Pin); only Pin-against-Cup collisions weigh one against the other',
    'pin.com_fraction': 'tilt/release balance angles on both ends (a symmetric Pin should agree end to end)',
    'cup.com_fraction': 'tilt/release balance angles on both ends',
    'pin.friction': 'a spring-scale pull; the tilt board slides only once creep is resolved',
    'cup.friction': 'a spring-scale pull',
    'pin.rolling_friction': 'roll decay of a lying Pin, confounded with its twelve-sided flange hull',
    'pin.tip_rolling_friction': 'tip balance and slow rocking near the balance angle',
    'cup.rolling_friction': 'lean hold near the balance angle and roll decay, confounded with the eight-sided rim',
    'pin.torsional_friction': 'spin decay of a standing Pin',
    'cup.torsional_friction': 'spin decay of a standing Cup',
    'contact_time_s': 'drop rebound and penetration (global: it also changes every robot contact)',
}


def read_sheet(path):
    with open(path, newline='') as f:
        rows = [dict(r) for r in csv.DictReader(f)]
    for r in rows:
        missing = [c for c in COLUMNS if c not in r]
        if missing:
            raise SystemExit(f'{path}: row {r.get("id")} lacks columns {missing}')
        if r['split'] not in ('train', 'holdout'):
            raise SystemExit(f'{path}: row {r["id"]} split must be train or holdout')
        if r['source'] not in ('real', 'synthetic'):
            raise SystemExit(f'{path}: row {r["id"]} source must be real or synthetic')
        r['value'] = float(r['value'])
        r['sigma'] = float(r['sigma'])
        if not r['sigma'] > 0:
            raise SystemExit(f'{path}: row {r["id"]} needs a positive sigma')
    sources = {r['source'] for r in rows}
    if len(sources) > 1:
        raise SystemExit(f'{path} mixes real and synthetic rows; keep them in separate sheets')
    return rows


def write_sheet(path, rows):
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, COLUMNS)
        w.writeheader()
        for r in rows:
            w.writerow({c: r.get(c, '') for c in COLUMNS})


def key(r):
    return (r['test'], ';'.join(sorted(r['options'].split(';'))), r['quantity'])


class Model:
    """The simulator as a forward model: piece-type and contact parameters in, trial outputs out."""

    def __init__(self, profile, headless, field=None):
        self.profile = Path(profile).resolve()
        self.headless = Path(headless)
        cfg = json.loads(self.profile.read_text())
        field_path = Path(field) if field else (self.profile.parent / cfg['field_file'] if 'field_file' in cfg else None)
        if not field_path:
            raise SystemExit('the profile has no field_file; pass --field')
        self.field = json.loads(field_path.read_text())
        self.contact_time = cfg.get('contact_time_s')
        self.tmp = tempfile.TemporaryDirectory(prefix='vexsim-piece-eval-')
        self.count = 0
        self.cache = {}

    def base(self, name):
        if name == 'contact_time_s':
            return self.contact_time if self.contact_time is not None else .01
        piece, field = name.split('.')
        t = self.field['piece_types'][piece]
        defaults = {'friction': .7, 'torsional_friction': .01, 'rolling_friction': .002, 'tip_rolling_friction': .001, 'com_fraction': .5}
        return t.get(field, defaults.get(field))

    def field_file(self, params):
        f = copy.deepcopy(self.field)
        for name, value in params.items():
            if name == 'contact_time_s':
                continue
            piece, field = name.split('.')
            f['piece_types'][piece][field] = value
        self.count += 1
        path = Path(self.tmp.name) / f'field{self.count}.json'
        path.write_text(json.dumps(f))
        return path

    def run(self, test, options):
        text = ','.join(options)
        done = subprocess.run([str(self.headless), str(self.profile), 'piece-trial', test, text], capture_output=True, text=True, timeout=600)
        if done.returncode != 0:
            raise SystemExit(f'piece-trial {test} {text} failed: {done.stderr.strip()}')
        return json.loads(done.stdout.strip().splitlines()[-1])

    def predict(self, row, params):
        cache_key = (key(row), tuple(sorted(params.items())))
        if cache_key in self.cache:
            return self.cache[cache_key]
        opts = [o for o in row['options'].split(';') if o]
        extra = [f'field={self.field_file(params)}']
        if 'contact_time_s' in params:
            extra.append(f'contact_time_s={params["contact_time_s"]}')
        if row['quantity'] == 'knock_threshold_m_s':
            value = self.threshold(row['test'], opts + extra)
        else:
            value = pick(self.run(row['test'], opts + extra), row['quantity'])
        self.cache[cache_key] = value
        return value

    def threshold(self, test, opts):
        def down(v):
            return self.run(test, opts + [f'speed={v}'])['toppled']
        lo, hi = 0.0, None
        for k in range(1, 31):
            v = round(.1 * k, 2)
            if down(v):
                hi = v
                break
            lo = v
        if hi is None:
            return math.nan
        while hi - lo > .005:
            mid = (lo + hi) / 2
            lo, hi = (lo, mid) if down(mid) else (mid, hi)
        return hi


def pick(result, quantity):
    value = result
    for part in quantity.split('.'):
        value = value[int(part)] if isinstance(value, list) else value[part]
    if isinstance(value, bool):
        return 1.0 if value else 0.0
    return math.nan if value is None else float(value)


def residuals(model, rows, params, pool):
    preds = list(pool.map(lambda r: model.predict(r, params), rows))
    return [(p - r['value']) / r['sigma'] if math.isfinite(p) else 1e3 for p, r in zip(preds, rows)], preds


def normalise(name, value):
    lo, hi = BOUNDS[name]
    return (value - lo) / (hi - lo)


def denormalise(name, u):
    lo, hi = BOUNDS[name]
    return lo + min(1, max(0, u)) * (hi - lo)


def jacobian(model, rows, params, names, pool, step=.02):
    """d(residual)/d(parameter) by central differences, parameters in their own units."""
    J = []
    for n in names:
        lo, hi = BOUNDS[n]
        h = step * (hi - lo)
        up = dict(params, **{n: min(hi, params[n] + h)})
        dn = dict(params, **{n: max(lo, params[n] - h)})
        ru, _ = residuals(model, rows, up, pool)
        rd, _ = residuals(model, rows, dn, pool)
        J.append([(a - b) / (up[n] - dn[n]) for a, b in zip(ru, rd)])
    return [list(col) for col in zip(*J)]  # rows x params


def invert(A):
    n = len(A)
    M = [row[:] + [1.0 if i == j else 0.0 for j in range(n)] for i, row in enumerate(A)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(M[r][c]))
        if abs(M[p][c]) < 1e-12:
            return None
        M[c], M[p] = M[p], M[c]
        piv = M[c][c]
        M[c] = [v / piv for v in M[c]]
        for r in range(n):
            if r != c:
                f = M[r][c]
                M[r] = [a - f * b for a, b in zip(M[r], M[c])]
    return [row[n:] for row in M]


def identifiability(J, names):
    """Per parameter: how many sigma of prediction change a full-range move makes,
    and the 1-sigma uncertainty from (J^T J)^-1 when that is invertible."""
    reach = {}
    for k, n in enumerate(names):
        lo, hi = BOUNDS[n]
        reach[n] = math.sqrt(sum((row[k] * (hi - lo)) ** 2 for row in J))
    usable = [n for n in names if reach[n] >= 1.0]
    sigma, corr = {}, {}
    if usable:
        idx = [names.index(n) for n in usable]
        JtJ = [[sum(row[a] * row[b] for row in J) for b in idx] for a in idx]
        inv = invert(JtJ)
        if inv:
            for i, n in enumerate(usable):
                sigma[n] = math.sqrt(max(inv[i][i], 0))
            for i, a in enumerate(usable):
                for j, b in enumerate(usable):
                    if j > i and inv[i][i] > 0 and inv[j][j] > 0:
                        corr[f'{a}~{b}'] = inv[i][j] / math.sqrt(inv[i][i] * inv[j][j])
    return reach, sigma, corr


def cmd_template(args):
    rows = [
        {'id': 'cup-tip-1', 'split': 'train', 'source': 'real', 'test': 'tilt', 'options': 'piece=cup;pose=stand', 'quantity': 'tip_deg', 'value': 26.0, 'sigma': 1.0,
         'notes': 'tilt board angle at which a standing Cup tips; raise slowly, film, repeat 10x'},
        {'id': 'pin-tip-1', 'split': 'train', 'source': 'real', 'test': 'tilt', 'options': 'piece=pin;pose=stand', 'quantity': 'tip_deg', 'value': 12.0, 'sigma': 1.0, 'notes': 'tip angle, yellow end down'},
        {'id': 'pin-tip-2', 'split': 'holdout', 'source': 'real', 'test': 'tilt', 'options': 'piece=pin;pose=flip', 'quantity': 'tip_deg', 'value': 12.0, 'sigma': 1.0, 'notes': 'tip angle, other end down'},
        {'id': 'cup-release-24', 'split': 'holdout', 'source': 'real', 'test': 'stand', 'options': 'piece=cup;tilt_deg=24', 'quantity': 'final_tilt_deg', 'value': 0, 'sigma': 2, 'notes': 'released at 24 deg: stands back up (0) or falls (90)'},
        {'id': 'pin-knock-top', 'split': 'train', 'source': 'real', 'test': 'knock', 'options': 'piece=pin;height_m=0.165', 'quantity': 'knock_threshold_m_s', 'value': .2, 'sigma': .03,
         'notes': 'smallest pendulum-striker speed at the tip that topples it, converted to the speed given to the Pin'},
        {'id': 'cup-roll-1', 'split': 'train', 'source': 'real', 'test': 'roll', 'options': 'piece=cup;pose=side;speed=1;duration=8', 'quantity': 'travel_m', 'value': .3, 'sigma': .05, 'notes': 'lying Cup launched rolling at 1 m/s; distance to rest'},
        {'id': 'cup-spin-1', 'split': 'train', 'source': 'real', 'test': 'spin', 'options': 'piece=cup;pose=stand;spin=6;duration=8', 'quantity': 'stop_s', 'value': .5, 'sigma': .1, 'notes': 'standing Cup spun at 6 rad/s; time to stop'},
        {'id': 'pin-drop-25', 'split': 'train', 'source': 'real', 'test': 'drop', 'options': 'piece=pin;pose=stand;height_m=0.25', 'quantity': 'rebound_rise_m', 'value': .005, 'sigma': .002, 'notes': 'first rebound of the centre of mass, high-speed video'},
        {'id': 'pair-seat', 'split': 'holdout', 'source': 'real', 'test': 'nest', 'options': 'combo=pin_in_cup', 'quantity': 'members.-1.seat_above_lower_m', 'value': .0833, 'sigma': .001, 'notes': 'Pin centre above Cup centre, calipers'},
    ]
    write_sheet(args.out, rows)
    print(f'wrote {args.out} (example values; replace them with measurements and keep sigma honest)')


def cmd_synth(args):
    model = Model(args.profile, args.headless, args.field)
    truth = {}
    for item in args.set:
        name, _, value = item.partition('=')
        if name not in BOUNDS:
            raise SystemExit(f'unknown parameter {name}; choose from {sorted(BOUNDS)}')
        truth[name] = float(value)
    rows = read_sheet(args.rows)
    rng = random.Random(args.seed)
    out = []
    with concurrent.futures.ThreadPoolExecutor(args.jobs) as pool:
        preds = list(pool.map(lambda r: model.predict(r, truth), rows))
    for r, p in zip(rows, preds):
        s = dict(r, source='synthetic', value=p + rng.gauss(0, args.noise * r['sigma']),
                 notes=f'SYNTHETIC from {json.dumps(truth)} noise {args.noise} sigma; not a measurement')
        out.append(s)
    write_sheet(args.out, out)
    print(f'wrote {len(out)} SYNTHETIC rows to {args.out} from {truth}')


def parse_params(text):
    names = [n for n in text.split(',') if n]
    for n in names:
        if n not in BOUNDS:
            raise SystemExit(f'unknown parameter {n}; choose from {sorted(BOUNDS)}')
    return names


def cmd_identify(args):
    model = Model(args.profile, args.headless, args.field)
    rows = read_sheet(args.sheet)
    names = parse_params(args.params) if args.params else list(BOUNDS)
    params = {n: model.base(n) for n in names}
    with concurrent.futures.ThreadPoolExecutor(args.jobs) as pool:
        J = jacobian(model, rows, params, names, pool)
    reach, sigma, _ = identifiability(J, names)
    print('| parameter | full-range effect, sigma | identifiable here | otherwise needs |')
    print('| --- | --- | --- | --- |')
    for n in names:
        print(f'| {n} | {reach[n]:.2f} | {"yes" if reach[n] >= 1 else "no"} | {NEEDS[n]} |')


def cmd_fit(args):
    model = Model(args.profile, args.headless, args.field)
    rows = read_sheet(args.sheet)
    train = [r for r in rows if r['split'] == 'train']
    holdout = {key(r) for r in rows if r['split'] == 'holdout'}
    leaks = [r['id'] for r in train if key(r) in holdout]
    if leaks:
        raise SystemExit(f'holdout leakage: train rows {leaks} repeat a holdout trial; move or drop them')
    if not train:
        raise SystemExit('no train rows')
    names = parse_params(args.params)
    synthetic = rows[0]['source'] == 'synthetic'
    start = {n: model.base(n) for n in names}
    u = {n: normalise(n, start[n]) for n in names}
    cost = lambda p: sum(x * x for x in residuals(model, train, p, pool)[0])
    with concurrent.futures.ThreadPoolExecutor(args.jobs) as pool:
        params = {n: denormalise(n, u[n]) for n in names}
        best = cost(params)
        step = .25
        evaluations = 1
        while step > 1 / 512:
            improved = False
            for n in names:
                for sgn in (1, -1):
                    trial_u = dict(u, **{n: min(1, max(0, u[n] + sgn * step))})
                    if trial_u[n] == u[n]:
                        continue
                    p = {k: denormalise(k, v) for k, v in trial_u.items()}
                    c = cost(p)
                    evaluations += 1
                    if c < best - 1e-12:
                        best, u, params, improved = c, trial_u, p, True
                        break
            if not improved:
                step /= 2
        r, preds = residuals(model, train, params, pool)
        J = jacobian(model, train, params, names, pool)
    reach, sigma, corr = identifiability(J, names)
    at_bound = [n for n in names if min(abs(params[n] - BOUNDS[n][0]), abs(params[n] - BOUNDS[n][1])) < 1e-3 * (BOUNDS[n][1] - BOUNDS[n][0])]
    patch = {}
    for n in names:
        if n == 'contact_time_s':
            patch.setdefault('profile', {})['contact_time_s'] = params[n]
        else:
            piece, field = n.split('.')
            patch.setdefault('piece_types', {}).setdefault(piece, {})[field] = params[n]
    args.out.mkdir(parents=True, exist_ok=True)
    label = 'SYNTHETIC ' if synthetic else ''
    patch['_note'] = (f'{label}fit from {args.sheet} train rows; review before copying into the field file. '
                      'Not applied to any profile.')
    (args.out / 'patch.json').write_text(json.dumps(patch, indent=1) + '\n')
    result = {'synthetic': synthetic, 'parameters': params, 'start': start, 'sigma': sigma, 'correlation': corr, 'reach_sigma': reach,
              'at_bound': at_bound, 'cost': best, 'train_rows': len(train), 'evaluations': evaluations,
              'residuals': {t['id']: {'measured': t['value'], 'predicted': p, 'sigma': t['sigma'], 'z': z} for t, p, z in zip(train, preds, r)}}
    (args.out / 'fit.json').write_text(json.dumps(result, indent=1) + '\n')
    L = [f'# {label}Pin and Cup fit', '', f'Sheet `{args.sheet}`, {len(train)} train rows, profile `{args.profile}`. '
         + ('**SYNTHETIC data: this checks the workflow, not the pieces.**' if synthetic else 'Real measurements.'), '',
         '| parameter | start | fitted | 1 sigma | full-range effect, sigma | note |', '| --- | --- | --- | --- | --- | --- |']
    for n in names:
        note = 'not identifiable from these rows: ' + NEEDS[n] if reach[n] < 1 else ('at a bound' if n in at_bound else '')
        L.append(f'| {n} | {start[n]:.5g} | {params[n]:.5g} | {sigma[n]:.2g} | {reach[n]:.2f} | {note} |' if n in sigma else
                 f'| {n} | {start[n]:.5g} | {params[n]:.5g} | — | {reach[n]:.2f} | {note} |')
    if corr:
        L += ['', 'Correlations: ' + ', '.join(f'{k} {v:+.2f}' for k, v in corr.items())]
    L += ['', '| row | measured | predicted | sigma | z |', '| --- | --- | --- | --- | --- |']
    for t, p, z in zip(train, preds, r):
        L.append(f'| {t["id"]} | {t["value"]:.5g} | {p:.5g} | {t["sigma"]:.3g} | {z:+.2f} |')
    (args.out / 'report.md').write_text('\n'.join(L) + '\n')
    print('\n'.join(L))


def cmd_validate(args):
    model = Model(args.profile, args.headless, args.field)
    rows = [r for r in read_sheet(args.sheet) if r['split'] == 'holdout']
    if not rows:
        raise SystemExit('no holdout rows')
    params = {}
    if args.patch:
        patch = json.loads(Path(args.patch).read_text())
        for piece, fields in patch.get('piece_types', {}).items():
            for field, value in fields.items():
                params[f'{piece}.{field}'] = value
        if 'profile' in patch:
            params['contact_time_s'] = patch['profile']['contact_time_s']
    synthetic = rows[0]['source'] == 'synthetic'
    with concurrent.futures.ThreadPoolExecutor(args.jobs) as pool:
        preds = list(pool.map(lambda r: model.predict(r, params), rows))
    failures = 0
    print(f'# {"SYNTHETIC " if synthetic else ""}holdout validation ({len(rows)} rows, pass within {args.k:g} sigma)')
    print('| row | measured | predicted | sigma | z | verdict |')
    print('| --- | --- | --- | --- | --- | --- |')
    for r, p in zip(rows, preds):
        z = (p - r['value']) / r['sigma'] if math.isfinite(p) else math.inf
        ok = abs(z) <= args.k
        failures += not ok
        print(f'| {r["id"]} | {r["value"]:.5g} | {p:.5g} | {r["sigma"]:.3g} | {z:+.2f} | {"PASS" if ok else "FAIL"} |')
    print(f'{len(rows) - failures}/{len(rows)} holdout rows within {args.k:g} sigma')
    return 1 if failures else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='command', required=True)

    def common(p, sheet=True):
        p.add_argument('profile')
        if sheet:
            p.add_argument('sheet')
        p.add_argument('--headless', default=str(ROOT / 'build' / 'vex-sim-headless'))
        p.add_argument('--field', help='field file to start from instead of the profile\'s field_file')
        p.add_argument('--jobs', type=int, default=4)
    t = sub.add_parser('template'); t.add_argument('out')
    s = sub.add_parser('synth'); common(s, sheet=False)
    s.add_argument('--set', action='append', default=[], required=True)
    s.add_argument('--rows', required=True, help='sheet whose rows (test, options, quantity, sigma, split) to synthesise')
    s.add_argument('--out', required=True)
    s.add_argument('--noise', type=float, default=0.0, help='Gaussian noise in units of each row\'s sigma')
    s.add_argument('--seed', type=int, default=8)
    i = sub.add_parser('identify'); common(i); i.add_argument('--params', default='')
    f = sub.add_parser('fit'); common(f); f.add_argument('--params', required=True); f.add_argument('--out', type=Path, required=True)
    v = sub.add_parser('validate'); common(v); v.add_argument('--patch'); v.add_argument('--k', type=float, default=2.0)
    args = parser.parse_args()
    return {'template': cmd_template, 'synth': cmd_synth, 'identify': cmd_identify, 'fit': cmd_fit, 'validate': cmd_validate}[args.command](args) or 0


if __name__ == '__main__':
    sys.exit(main())
