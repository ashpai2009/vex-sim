#!/usr/bin/env python3
"""Step 9 collision-shape audit report (docs/COLLISION_AUDIT.md).

Runs `vex-sim-headless PROFILE collision-audit` (or reads its JSON) and writes a
per-body, per-pose report of where the visible robot and field differ from what
actually collides:

  gap         the visible surface comes first; the proxy is behind it by more than
              the margin, so a piece or wall visibly sinks in before contact
  missing     a visible surface with no proxy behind it within 25 mm (or at all)
  protrusion  the proxy is reached first: invisible reach or invisible bumper

Only "significant" regions count toward the verdict: an error region at least
three grid cells across (3 cm at the default grid), wide enough for a Pin tip.
Smaller ones are hole patterns, bolt heads and open channel sides that no game
piece can enter, and are listed but not judged.

  tools/collision-audit.py run PROFILE [--out DIR] [--options k=v,...]
  tools/collision-audit.py report AUDIT.json [--out DIR]

The margin (5 mm) and area limit (10 cm^2 per body and category) are proposals
until the team agrees them; nothing here is a physical measurement.
"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CATEGORIES = ('gap', 'missing', 'protrusion')
# Bodies whose surfaces Steps 5-8 actually exercise, by role. Others are reported
# but a robot can carry a large proxy error on, say, a cable guard that never
# meets a wall, Goal or piece.
CONTACT_ROLES = {
    'chassis': 'impacts with walls, Goals and pieces (Step 5)',
    'toggle': 'Toggle bar contact (Step 5)',
    'claw': 'claw frame around the mouth (Steps 6-7)',
    'jaw_left': 'jaw grip surfaces (Step 6)', 'jaw_right': 'jaw grip surfaces (Step 6)',
    'flex_left': 'flex wheel grip (Step 6)', 'flex_right': 'flex wheel grip (Step 6)',
    'claw_carriage': 'carriage clearance (Step 7)',
    'lift_stage1': 'lift stage clearance (Step 7)', 'lift_stage2': 'lift stage clearance (Step 7)',
}


def run(profile, options, headless=None):
    headless = headless or ROOT / 'build/vex-sim-headless'
    args = [str(headless), str(profile), 'collision-audit'] + ([options] if options else [])
    result = subprocess.run(args, capture_output=True, text=True)
    if result.returncode:
        sys.exit(result.stderr.strip() or 'collision-audit failed')
    if result.stderr.strip():
        print(result.stderr.strip(), file=sys.stderr)
    try:
        return json.loads(result.stdout)
    except json.JSONDecodeError as error:
        sys.exit(f'collision-audit printed something other than one JSON document on stdout ({error}): '
                 f'{result.stdout[:200]!r}')


def cm2(m2):
    return f'{m2 * 1e4:.1f}' if m2 else '0'


def mm(m):
    return '—' if m is None else f'{m * 1e3:.1f}'


def verdict(body, area_limit_m2):
    sig = body['significant']
    over = [c for c in CATEGORIES if sig[c]['area_m2'] > area_limit_m2]
    return 'review' if over else 'within', over


def summarise(audit, area_limit_m2=10e-4):
    """Rows of (scope, pose, body, verdict, significant areas and sizes)."""
    rows = []
    if 'robot' in audit:
        for pose in audit['robot']['poses']:
            for name, body in pose['bodies'].items():
                status, over = verdict(body, area_limit_m2)
                rows.append(dict(scope='robot', pose=pose['pose'], body=name, status=status, over=over,
                                 role=CONTACT_ROLES.get(name, ''), body_data=body))
    for obj in audit.get('field', []):
        for name, body in obj['bodies'].items():
            status, over = verdict(body, area_limit_m2)
            rows.append(dict(scope=f"field {obj['kind']}", pose=obj['object'], body=name, status=status, over=over,
                             role='', body_data=body))
    return rows


def report(audit, out_dir, area_limit_m2=10e-4):
    rows = summarise(audit, area_limit_m2)
    lines = [f"# Collision-shape audit: {audit['profile']}", '',
             'Simulator geometry only: render meshes against collision proxies. Not a physical measurement.',
             '', f"Grid {audit['grid_m'] * 1000:.0f} mm, margin {audit['margin_m'] * 1000:.0f} mm, missing beyond "
             f"{audit['missing_m'] * 1000:.0f} mm; render meshes in profile: {audit['render_meshes']}. "
             f"A body is flagged for review when a significant region (≥3 grid cells across) of one category "
             f"exceeds {area_limit_m2 * 1e4:.0f} cm².", '']
    if 'robot' in audit:
        r = audit['robot']
        cost = r['cost']
        lines += ['## Robot proxy cost', '',
                  f"{cost['proxies']} proxies ({', '.join(f'{v} {k}' for k, v in cost['types'].items())}), "
                  f"{cost['render_geoms']} render geoms, convex-hull vertices {cost['mesh_hull_vertices']}; "
                  f"physics step alone at rest {r['step_ms_alone']:.3f} ms with {r['contacts_at_rest']} contacts.", '',
                  '| body | proxies | types |', '| --- | --- | --- |']
        for name, c in r['bodies'].items():
            lines.append(f"| {name} | {c['proxies']} | {', '.join(f'{v} {k}' for k, v in c['types'].items())} |")
        lines.append('')
    if 'step_ms_with_field' in audit:
        lines += [f"Whole scene with the field: {audit['step_ms_with_field']:.3f} ms per physics step, "
                  f"{audit['contacts_with_field']} contacts at rest.", '']
    lines += ['## Significant regions by pose and body', '',
              '| scope | pose / object | body | role | gap cm² (max mm) | missing cm² | protrusion cm² (median, max mm) | unseen | verdict |',
              '| --- | --- | --- | --- | --- | --- | --- | --- | --- |']
    for row in rows:
        s = row['body_data']['significant']
        lines.append(
            f"| {row['scope']} | {row['pose']} | {row['body']} | {row['role']} | "
            f"{cm2(s['gap']['area_m2'])} ({mm(s['gap']['max_m'])}) | {cm2(s['missing']['area_m2'])} | "
            f"{cm2(s['protrusion']['area_m2'])} ({mm(s['protrusion']['median_m'])}, {mm(s['protrusion']['max_m'])}) | "
            f"{s['protrusion']['unbounded_rays']} | {row['status']}{(' (' + ', '.join(row['over']) + ')') if row['over'] else ''} |")
    lines += ['', '## Worst significant points', '',
              'Body-local coordinates (m) of the largest significant differences, per body at rest and per field object.', '']
    seen = set()
    for row in rows:
        key = (row['scope'], row['body'])
        if row['scope'] == 'robot' and row['pose'] != 'rest':
            continue
        if key in seen:
            continue
        seen.add(key)
        for w in row['body_data']['worst']:
            size = 'no counterpart on the ray' if w['size_m'] is None else f"{w['size_m'] * 1000:.1f} mm"
            lines.append(f"- {row['pose']} / {row['body']}: {w['category']} {size}, {w['view']}, at {w['body_local_m']}")
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / 'report.md').write_text('\n'.join(lines) + '\n')
    (out_dir / 'audit.json').write_text(json.dumps(audit, indent=1) + '\n')
    flagged = [r for r in rows if r['status'] == 'review']
    return rows, flagged


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='command', required=True)
    p = sub.add_parser('run')
    p.add_argument('profile', type=Path)
    p.add_argument('--options', default='')
    p.add_argument('--headless', type=Path, help='vex-sim-headless binary (default build/vex-sim-headless)')
    p.add_argument('--out', type=Path, default=Path('build/collision-audit'))
    p.add_argument('--area-limit-cm2', type=float, default=10)
    p = sub.add_parser('report')
    p.add_argument('audit', type=Path)
    p.add_argument('--out', type=Path, default=Path('build/collision-audit'))
    p.add_argument('--area-limit-cm2', type=float, default=10)
    args = parser.parse_args()
    audit = run(args.profile, args.options, args.headless) if args.command == 'run' else json.loads(args.audit.read_text())
    rows, flagged = report(audit, args.out, args.area_limit_cm2 * 1e-4)
    print(f"{len(rows)} body/pose rows, {len(flagged)} flagged for review; report: {args.out / 'report.md'}")


if __name__ == '__main__':
    main()
