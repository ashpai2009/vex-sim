#!/usr/bin/env python3
"""Step 7 lift and pivot report: run `vex-sim-headless PROFILE lift-trial` empty and
carrying a Pin, a Cup and a nested pair, plus optional what-if travels, and write a
table of stage displacements, claw-point heights, motor turns, timing, hold sag,
clearance and piston behaviour.

    python3 tools/lift-trials.py PROFILE --out DIR [--headless BIN] [--visual]
        [--turns 1:2:3] [--rod-tip x:y:z] [--extend BODY:MAX ...] [--target-in 42]

Writes DIR/results.json and DIR/report.md. Payloads are point masses on the claw
body (Pin 60 g, Cup 45 g, pair 105 g), not gripped pieces; `claw-trial` covers real
gripped pieces. Everything is a simulator output, not a measurement
(docs/LIFT_TRIALS.md).
"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
INCH = .0254


def trial(binary, profile, options):
    text = ','.join(f'{k}={v}' for k, v in options.items())
    done = subprocess.run([str(binary), str(profile), 'lift-trial', text], capture_output=True, text=True, timeout=900)
    if done.returncode != 0:
        raise SystemExit(f'lift-trial {text} failed: {done.stderr.strip()}')
    return json.loads(done.stdout.strip().splitlines()[-1])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('profile', type=Path)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--headless', type=Path, default=ROOT / 'build' / 'vex-sim-headless')
    parser.add_argument('--visual', action='store_true', help='also measure CAD attachment gaps (loads render meshes; slow)')
    parser.add_argument('--turns', default='', help='extra poses at these motor turns, colon separated')
    parser.add_argument('--rod-tip', default='', help="the rod-body point that should stay pinned to the claw, x:y:z")
    parser.add_argument('--extend', action='append', default=[], help='what-if BODY:MAX travel for a linked stage')
    parser.add_argument('--target-in', type=float, default=0, help='a reported height to compare against, inches')
    args = parser.parse_args()
    base = {}
    if args.turns:
        base['turns'] = args.turns
    if args.rod_tip:
        base['rod_tip'] = args.rod_tip
    runs = {}
    for label, extra in (('empty', {}), ('Pin', {'piece': 'pin'}), ('Cup', {'piece': 'cup'}), ('nested pair', {'piece': 'pair'})):
        options = dict(base, **extra)
        if args.visual and label == 'empty':
            options['visual'] = 1
        runs[label] = trial(args.headless, args.profile, options)
    what_ifs = {spec: trial(args.headless, args.profile, dict(base, extend=spec, fractions=1, timing=0)) for spec in args.extend}
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / 'results.json').write_text(json.dumps({'runs': runs, 'what_ifs': what_ifs}, indent=1) + '\n')
    report = render(args, runs, what_ifs)
    (args.out / 'report.md').write_text(report)
    print(report)
    return 0


def render(args, runs, what_ifs):
    empty = runs['empty']
    lines = [f'# Lift and pivot trials: {empty["profile"]}', '',
             'Simulator outputs only, not measurements (docs/LIFT_TRIALS.md). Heights are above the tile.', '']
    drive = empty.get('spool') or {'output_per_motor_rev_m': empty.get('output_per_motor_rev_m')}
    lines += [f'Driver: `{empty["driver"]}`; string drive: `{json.dumps(drive)}`.', '', '## Poses (empty)', '']
    stages = list(empty['poses'][0]['stages'])
    points = list(empty['poses'][0]['heights_m'])
    lines.append('| pose | motor turns | ' + ' | '.join(f'{s} m (overlap m)' for s in stages) + ' | ' +
                 ' | '.join(f'{p} in' for p in points) + ' | claw–frame gap m |')
    lines.append('| --- ' * (3 + len(stages) + len(points)) + '|')
    for pose in empty['poses']:
        cells = [pose['pose'], f'{pose["motor_turns"]:.2f}']
        for s in stages:
            st = pose['stages'][s]
            ov = st['retained_overlap_m']
            cells.append(f'{st["displacement_m"]:.4f} ({ov:.3f})' if ov is not None else f'{st["displacement_m"]:.4f}')
        cells += [f'{pose["heights_m"][p] / INCH:.1f}' for p in points]
        cells.append(f'{pose["claw_clearance_to_chassis_m"]:.3f}')
        lines.append('| ' + ' | '.join(cells) + ' |')
    if any('cad_gap_to_parent_m' in st for pose in empty['poses'] for st in pose['stages'].values()):
        worst = max(st.get('cad_gap_to_parent_m', -1) for pose in empty['poses'] for st in pose['stages'].values())
        lines += ['', f'Largest gap between a stage\'s CAD and its parent\'s at any pose: {worst * 1000:.1f} mm '
                      '(negative is overlap; a positive gap would be a detached, floating part).']
    if args.target_in:
        full = next(p for p in empty['poses'] if p['pose'] == 'fraction 1')['heights_m']
        lines += ['', f'## Against the reported {args.target_in:g} in', '', '| point | at full travel, in | short by, in |', '| --- | --- | --- |']
        for p, h in full.items():
            lines.append(f'| {p} | {h / INCH:.1f} | {args.target_in - h / INCH:.1f} |')
    lines += ['', '## Timing and hold, by payload', '',
              '| payload | rise 50 % s | rise 95 % s | lower to 5 % s | overrun after release m | tap overrun m | tap settle m | hold error half / full m | 2 s drift full m |',
              '| --- | --- | --- | --- | --- | --- | --- | --- | --- |']
    for label, r in runs.items():
        t, h = r['timing'], r['hold']
        lines.append(f'| {label} | {t["rise_to_50pct_s"]:.3f} | {t["rise_to_95pct_s"]:.3f} | {t["lower_to_5pct_s"]:.3f} | '
                     f'{t["overrun_after_release_at_top_m"]:.4f} | {t["tap_overrun_after_release_m"]:.4f} | {t["tap_drift_2s_m"]:.4f} | '
                     f'{h[1]["error_m"]:.4f} / {h[2]["error_m"]:.4f} | {h[2]["drift_2s_m"]:.2e} |')
    pis = empty.get('piston')
    if pis:
        lines += ['', '## Piston', '',
                  f'- Extend selects the `{pis["extend_selects"]}` end; stops {pis["retracted_deg"]:.1f}° and {pis["extended_deg"]:.1f}°.',
                  f'- 90 % of the swing: extend {pis["extend_90pct_s"]:.3f} s, retract {pis["retract_90pct_s"]:.3f} s (force {pis["force"]} provisional).',
                  '- Heights retracted → extended (in): ' + ', '.join(
                      f'{k} {pis["heights_retracted_m"][k] / INCH:.1f} → {pis["heights_extended_m"][k] / INCH:.1f}' for k in pis['heights_retracted_m']) + '.',
                  f'- Claw–frame clearance extended: {pis["claw_clearance_to_chassis_extended_m"]:.3f} m; lift to floor {pis["lift_clearance_to_floor_extended_m"]:.3f} m.']
        if pis.get('rod_tip_to_claw_pin_max_m') is not None:
            lines.append(f'- Rod `{pis["rod"]}`: tip to its claw pin at rest {pis["rod_tip_to_claw_pin_at_rest_retracted_m"] * 1000:.1f} / '
                         f'{pis["rod_tip_to_claw_pin_at_rest_extended_m"] * 1000:.1f} mm, worst during the swing {pis["rod_tip_to_claw_pin_max_m"] * 1000:.1f} mm.')
    if what_ifs:
        lines += ['', '## What-if travels (not hardware)', '', '| what-if | ' + ' | '.join(f'{p} in' for p in points) + ' |',
                  '| --- ' * (1 + len(points)) + '|']
        for spec, r in what_ifs.items():
            lines.append(f'| {spec} | ' + ' | '.join(f'{r["poses"][0]["heights_m"][p] / INCH:.1f}' for p in points) + ' |')
    return '\n'.join(lines) + '\n'


if __name__ == '__main__':
    sys.exit(main())
