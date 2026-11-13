#!/usr/bin/env python3
"""Slide CAD bodies along an axis and list what they run into, in order.

    .deps/cad-venv/bin/python tools/cad-sweep.py PACKAGE --move BODY [--move ...]
        --against BODY [--against ...] [--axis 0,0,1] [--max 0.4] [--with-children]

PACKAGE is an imported robot folder holding bodies.json (body -> CAD components,
from tools/map-bodies.py) and cad/optimized/ (the decimated STL per material with
the per-component triangle counts that tools/optimize writes). Both moving and
fixed surfaces are sampled every 2 mm. A pair of parts already within the contact
tolerance at the start (a carriage's bearing flat on its rail) slides, not
obstructs, and is ignored; every other part pair is reported at the first sweep
distance where it comes within the tolerance. The sweep is in the CAD frame and in
metres. It checks geometry only: it knows nothing of what the robot can drive.
Used for Step 7 (docs/LIFT_TRIALS.md) to measure how far the 1516X claw carriage
can rise on its outer stage before CAD parts collide.
"""
import argparse
import collections
import json
import struct
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree


def triangles(package):
    opt = json.loads((package / 'cad' / 'optimized' / 'assembly.json').read_text())
    tris = collections.defaultdict(list)
    for index, mesh in enumerate(opt['visual_meshes']):
        raw = (package / 'cad' / 'optimized' / mesh['file']).read_bytes()
        n = struct.unpack('<I', raw[80:84])[0]
        rec = np.frombuffer(raw[84:84 + 50 * n], dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
        offset = 0
        for group in [g for g in opt['optimization']['components'] if g['material'] == index]:
            k = group['output_triangles']
            tris[group['component']].append(rec['v'][offset:offset + k].astype(float))
            offset += k
    return {i: np.concatenate(v) for i, v in tris.items()}


def samples(tri, spacing=.002):
    longest = np.max(np.linalg.norm(tri - np.roll(tri, 1, axis=1), axis=2), axis=1)
    steps = np.maximum(1, np.ceil(longest / spacing)).astype(int)
    out = []
    for n in np.unique(steps):
        group = tri[steps == n]
        i, j = np.meshgrid(np.arange(n + 1), np.arange(n + 1), indexing='ij')
        keep = i + j <= n
        w = np.stack([1 - i[keep] / n - j[keep] / n, i[keep] / n, j[keep] / n], axis=1)
        out.append(np.einsum('kv,tvc->tkc', w, group).reshape(-1, 3))
    return np.concatenate(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('package', type=Path)
    parser.add_argument('--move', action='append', required=True)
    parser.add_argument('--against', action='append', required=True)
    parser.add_argument('--with-children', action='store_true', help='move each moving body with its child bodies')
    parser.add_argument('--axis', default='0,0,1')
    parser.add_argument('--max', type=float, default=.4)
    parser.add_argument('--step', type=float, default=.0005)
    parser.add_argument('--tolerance', type=float, default=.0015)
    parser.add_argument('--ignore', type=int, action='append', default=[],
                        help='CAD component id to leave out (a what-if: that part removed or moved)')
    args = parser.parse_args()
    manifest = json.loads((args.package / 'bodies.json').read_text())
    bodies = {b['name']: b for b in manifest['bodies']}
    names = {c['id']: c.get('name', str(c['id'])) for c in
             json.loads((args.package / 'cad' / 'converted' / 'assembly.json').read_text())['components']}
    moving = set(args.move)
    if args.with_children:
        grew = True
        while grew:
            grew = False
            for b in manifest['bodies']:
                if b.get('parent') in moving and b['name'] not in moving and b['name'] != b.get('parent'):
                    moving.add(b['name']); grew = True
    for name in moving | set(args.against):
        if name not in bodies:
            raise SystemExit(f'no body named {name} in bodies.json')
    tris = triangles(args.package)
    axis = np.array([float(v) for v in args.axis.split(',')]); axis /= np.linalg.norm(axis)

    def cloud(names_):
        points, owner = [], []
        for name in names_:
            for c in bodies[name]['components']:
                if c in tris:
                    s = samples(tris[c]); points.append(s); owner.append(np.full(len(s), c))
        return np.concatenate(points), np.concatenate(owner)

    mp, mo = cloud(sorted(moving))
    fp, fo = cloud(sorted(args.against))
    # Fixed parts already within the tolerance of a moving part at the start are
    # what it slides on (a rail under a bearing flat); they cannot obstruct it.
    near = cKDTree(fp).query_ball_point(mp, args.tolerance)
    sliding = {int(fo[k]) for ks in near for k in ks}
    # Part pair by part pair: only pairs whose footprints across the axis overlap
    # (within the tolerance) can meet. For those, the exact lateral neighbours of
    # each moving point within the tolerance, and the first one ahead of it.
    basis = np.linalg.svd(axis.reshape(1, 3))[2][1:]
    def parts(points, owner):
        out = {}
        for c in np.unique(owner):
            pts = points[owner == c]
            flat = pts @ basis.T
            out[int(c)] = (flat, pts @ axis, flat.min(axis=0) - args.tolerance, flat.max(axis=0) + args.tolerance)
        return out
    moving_parts, fixed_parts = parts(mp, mo), parts(fp, fo)
    found = {}
    for f_id, (f_flat, f_along, f_lo, f_hi) in fixed_parts.items():
        if f_id in sliding or f_id in args.ignore:
            continue
        tree = None
        for m_id, (m_flat, m_along, m_lo, m_hi) in moving_parts.items():
            if np.any(m_hi < f_lo) or np.any(f_hi < m_lo) or f_along.max() < m_along.min() or f_along.min() > m_along.max() + args.max:
                continue
            tree = tree or cKDTree(f_flat)
            best = np.inf
            for k, near in enumerate(tree.query_ball_point(m_flat, args.tolerance)):
                if not near:
                    continue
                ahead = f_along[near] - m_along[k]
                ahead = ahead[ahead >= 0]
                if len(ahead):
                    best = min(best, float(ahead.min()))
            if best <= args.max:
                # How deeply the two footprints overlap across the axis: a positive
                # depth is a solid hit, a negative or tiny one a graze past each other.
                depth = float(np.min(np.minimum(m_flat.max(axis=0), f_flat.max(axis=0)) - np.maximum(m_flat.min(axis=0), f_flat.min(axis=0))))
                found[(m_id, f_id)] = (best, depth)
    order = sorted(found.items(), key=lambda kv: kv[1][0])
    report = {'format': 'vexsim-cad-sweep/1', 'moving': sorted(moving), 'against': args.against, 'axis': list(axis),
              'max_m': args.max, 'tolerance_m': args.tolerance, 'ignored_parts': args.ignore,
              'sliding_parts_ignored': sorted(f'{c} {names.get(c, "")}'.strip() for c in sliding),
              'obstructions': [{'at_m': round(d, 4), 'footprint_overlap_m': round(depth, 4),
                                'kind': 'hit' if depth > .001 else 'graze',
                                'moving_part': f'{m} {names.get(m, "")}'.strip(),
                                'fixed_part': f'{f} {names.get(f, "")}'.strip()} for (m, f), (d, depth) in order]}
    hits = [d for _, (d, depth) in order if depth > .001]
    report['first_obstruction_m'] = order[0][1][0] if order else None
    report['first_hit_m'] = hits[0] if hits else None
    print(json.dumps(report, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())
