#!/usr/bin/env python3
"""Step 6 claw trial matrix: run `vex-sim-headless PROFILE claw-trial` over a grid
of approaches and tasks and write success rates for the simulator.

    python3 tools/claw-trials.py PROFILE --out DIR [--field FIELD] [--headless BIN]
                                 [--jobs N] [--quick]

Two stages, both recorded:

1. Operating-point search. For each piece (Pin, Cup, nested pair), carry trials
   (pick up, drive, turn, stop hard, release on the floor) over claw pivot end x
   grip height x whether the close button stays pressed x approach depth and
   lateral offset. The best (pivot, grip height, squeeze) by carry success becomes
   that piece's operating point. It is chosen from the
   simulator and says nothing about how the team drives.
2. Variations at each operating point: carry (drive, turn, hard stops, release on
   the floor), scoring on each Goal height, retrieving a piece seated on a low
   Goal, plus offset, speed, curved approach, jaws already closed, lying pieces and
   two-piece capacity trials.

Writes DIR/results.jsonl (one trial per line) and DIR/report.md. Success rates are
simulator outcomes only, never real-robot accuracy (docs/CLAW_TRIALS.md).
"""
import argparse
import collections
import concurrent.futures
import itertools
import json
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PIECES = ('pin', 'cup', 'pair')


def run_one(binary, profile, piece, options):
    text = ','.join(f'{k}={v}' for k, v in options.items())
    done = subprocess.run([str(binary), str(profile), 'claw-trial', piece, text], capture_output=True, text=True, timeout=300)
    line = (done.stdout.strip().splitlines() or [''])[-1]
    if done.returncode != 0 or not line.startswith('{'):
        message = (done.stderr.strip() or done.stdout.strip()).replace('ERROR: ', '')
        skipped = 'outside what the lift can reach' in message
        return {'piece': piece, 'options': text, 'success': False, 'skipped': skipped,
                'reason': ('unreachable: ' if skipped else 'error: ') + message[:200]}
    result = json.loads(line)
    result['skipped'] = False
    return result


def batch(binary, profile, jobs, trials):
    with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as pool:
        futures = [pool.submit(run_one, binary, profile, piece, options) for piece, options, _ in trials]
        out = []
        for (piece, options, tags), future in zip(trials, futures):
            result = future.result()
            result['tags'] = tags
            out.append(result)
        return out


def rate(results):
    counted = [r for r in results if not r.get('skipped')]
    ok = sum(1 for r in counted if r['success'])
    return ok, len(counted)


def fmt(ok, n):
    return f'{ok}/{n} ({100 * ok / n:.0f}%)' if n else '—'


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('profile', type=Path)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--field', type=Path, help='piece types and Goals for a profile without a field_file')
    parser.add_argument('--headless', type=Path, default=ROOT / 'build' / 'vex-sim-headless')
    parser.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) - 1))
    parser.add_argument('--quick', action='store_true', help='a small grid for regression tests')
    parser.add_argument('--grip', default='', help='comma-separated grip heights (m) to search')
    args = parser.parse_args()
    base = {'field': str(args.field.resolve())} if args.field else {}
    grips = [float(v) for v in args.grip.split(',')] if args.grip else (
        [.065, .10] if args.quick else [.065, .09, .12, .15, .18, .21])
    pivots = ['min'] if args.quick else ['min', 'max']
    squeezes = ['release'] if args.quick else ['release', 'hold']
    depths = [0] if args.quick else [-.03, 0]
    offsets = [0] if args.quick else [-.02, 0, .02]

    # Stage 1: operating-point search.
    search = []
    for piece, pivot, grip, squeeze, depth, offset in itertools.product(PIECES, pivots, grips, squeezes, depths, offsets):
        search.append((piece, dict(base, task='carry', pivot=pivot, grip_z=grip, squeeze=squeeze, depth=depth, offset=offset),
                       {'stage': 'search', 'pivot': pivot, 'grip_z': grip, 'squeeze': squeeze}))
    results = batch(args.headless, args.profile, args.jobs, search)
    operating = {}
    for piece in PIECES:
        groups = collections.defaultdict(list)
        for r in results:
            if r['piece'] == piece:
                t = r['tags']; groups[(t['pivot'], t['grip_z'], t['squeeze'])].append(r)
        best = max(groups.items(), key=lambda kv: (rate(kv[1])[0] / max(rate(kv[1])[1], 1), kv[0][2] == 'release', -kv[0][1]))
        operating[piece] = {'pivot': best[0][0], 'grip_z': best[0][1], 'squeeze': best[0][2], 'carry': rate(best[1])}

    # Stage 2: variations at each operating point.
    variations = []
    for piece in PIECES:
        point = operating[piece]
        nominal = dict(base, pivot=point['pivot'], grip_z=point['grip_z'], squeeze=point['squeeze'])
        tasks = [('carry', {}), ('score', {'goal': 'low'}), ('score', {'goal': 'high'})]
        if not args.quick:
            tasks += [('score', {'goal': 'centre'}), ('retrieve', {'goal': 'low'})]
        offs = [0, .02] if args.quick else [-.04, -.02, 0, .02, .04]
        speeds = [.35] if args.quick else [.25, .5]
        for (task, extra), offset, speed in itertools.product(tasks, offs, speeds):
            name = task + ('_' + extra['goal'] if 'goal' in extra else '')
            variations.append((piece, dict(nominal, task=task, offset=offset, speed=speed, **extra),
                               {'stage': 'variation', 'task': name, 'offset': offset, 'speed': speed}))
        extras = [('curved approach', dict(task='carry', turn=.12)), ('jaws closed', dict(task='pickup', jaws='closed')),
                  ('far offset', dict(task='pickup', offset=.07))]
        if piece != 'pair':
            extras.append(('lying', dict(task='pickup', standing=0)))
        if not args.quick:
            extras += [('heading 45', dict(task='carry', heading=45)), ('short close', dict(task='carry', close_s=.3)),
                       ('the other squeeze', dict(task='carry', squeeze='hold' if point['squeeze'] == 'release' else 'release'))]
        for label, change in extras:
            variations.append((piece, dict(nominal, **change), {'stage': 'variation', 'task': label}))
    for first, second in (('pin', 'pin'), ('pin', 'cup'), ('cup', 'cup')):
        point = operating[first]
        variations.append((first, dict(base, task='capacity', second=second, pivot=point['pivot'], grip_z=point['grip_z'],
                                       squeeze=point['squeeze']), {'stage': 'variation', 'task': f'capacity {first}+{second}'}))
    results += batch(args.headless, args.profile, args.jobs, variations)

    args.out.mkdir(parents=True, exist_ok=True)
    with (args.out / 'results.jsonl').open('w') as f:
        for r in results:
            f.write(json.dumps(r) + '\n')
    report = report_text(args, results, operating)
    (args.out / 'report.md').write_text(report)
    print(report)
    errors = [r for r in results if str(r.get('reason', '')).startswith('error')]
    phantom = [r for r in results if r.get('reason') in ('phantom_contact', 'launched')]
    return 1 if errors or phantom else 0


def report_text(args, results, operating):
    lines = [f'# Claw trials: {args.profile}', '',
             'Simulator outcomes only. These are not real-robot success rates (docs/CLAW_TRIALS.md).', '']
    profile_name = next((r.get('profile') for r in results if r.get('profile')), str(args.profile))
    lines += [f'Profile: {profile_name}', '', '## Operating points (chosen from the carry search)', '',
              '| piece | pivot | grip height m | close button | carry success in search |', '| --- | --- | --- | --- | --- |']
    for piece, p in operating.items():
        lines.append(f"| {piece} | {p['pivot']} | {p['grip_z']} | {'kept pressed' if p['squeeze'] == 'hold' else 'released'} | {fmt(*p['carry'])} |")
    lines += ['', '## Carry search by pivot, grip height and close button', '',
              '| piece | pivot | grip m | released | kept pressed |', '| --- | --- | --- | --- | --- |']
    cells = collections.defaultdict(list)
    for r in results:
        t = r.get('tags', {})
        if t.get('stage') == 'search':
            cells[(r['piece'], t['pivot'], t['grip_z'], t['squeeze'])].append(r)
    for piece, pivot, grip in sorted({k[:3] for k in cells}):
        lines.append(f'| {piece} | {pivot} | {grip} | {fmt(*rate(cells[(piece, pivot, grip, "release")]))} | '
                     f'{fmt(*rate(cells[(piece, pivot, grip, "hold")]))} |')
    lines += ['', '## Tasks at the operating point', '', '| piece | task | success | failure reasons |', '| --- | --- | --- | --- |']
    tasks = collections.defaultdict(list)
    for r in results:
        t = r.get('tags', {})
        if t.get('stage') == 'variation':
            tasks[(r['piece'], t['task'])].append(r)
    for (piece, task), rs in sorted(tasks.items()):
        reasons = collections.Counter(r['reason'].split(' (')[0] for r in rs if not r['success'] and not r.get('skipped'))
        lines.append(f'| {piece} | {task} | {fmt(*rate(rs))} | ' + ', '.join(f'{k} ×{v}' for k, v in reasons.most_common()) + ' |')
    lines += ['', '## Carry, score and retrieve by lateral offset from the mouth centre', '',
              '| piece | -4 cm | -2 cm | 0 | +2 cm | +4 cm |', '| --- | --- | --- | --- | --- | --- |']
    by_offset = collections.defaultdict(list)
    for r in results:
        t = r.get('tags', {})
        if t.get('stage') == 'variation' and 'offset' in t:
            by_offset[(r['piece'], round(t['offset'], 3))].append(r)
    for piece in PIECES:
        lines.append(f'| {piece} | ' + ' | '.join(fmt(*rate(by_offset[(piece, o)])) for o in (-.04, -.02, 0, .02, .04)) + ' |')
    counted = [r for r in results if not r.get('skipped')]
    phantom = sum(1 for r in counted if r.get('reason') == 'phantom_contact')
    launched = sum(1 for r in counted if r.get('reason') == 'launched')
    worst_gap = max((r.get('moved_before_contact_m') or 0 for r in counted), default=0)
    capacity = [r for r in counted if r.get('task') == 'capacity']
    lines += ['', '## Physical checks', '',
              f'- Trials run: {len(counted)} ({sum(1 for r in results if r.get("skipped"))} skipped as out of lift reach).',
              f'- Phantom contact (a piece moved > 5 mm before anything touched it): {phantom}; largest such motion {worst_gap * 1000:.1f} mm.',
              f'- Artificial launch (piece faster than robot + flex surface + 0.3 m/s): {launched}.',
              f'- Capacity: {sum(1 for r in capacity if r.get("capacity_violation"))} of {len(capacity)} two-piece trials held more than one Pin or one Cup.',
              f'- Errors: {sum(1 for r in results if str(r.get("reason", "")).startswith("error"))}.', '']
    return '\n'.join(lines) + '\n'


if __name__ == '__main__':
    sys.exit(main())
