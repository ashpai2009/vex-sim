#!/usr/bin/env python3
"""Match a local STEP conversion to an Onshape mate snapshot without API calls.

The STEP export provides render geometry while Onshape provides mate identities.
Only pairs with the same cleaned part name (or catalogue number) and a close
placed origin are accepted. Ambiguous or missing pairs stay unassigned for review.
Run with the CAD virtual environment, which already contains SciPy.
"""
import argparse
import copy
from collections import Counter
import hashlib
import itertools
import json
import math
import re
from pathlib import Path

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.distance import cdist

INVISIBLE = re.compile(r'[\u200b-\u200f\u202a-\u202e\u2066-\u2069]')
COPY = re.compile(r'\s*<\d+>$')
CATALOGUE = re.compile(r'\b(?:2(?:17|75|76)-\d{4}(?:-\d{3})?)\b')


def name_of(part):
    text = INVISIBLE.sub('', part['name'])
    return ' '.join(COPY.sub('', text).lower().split())


def point(part):
    return np.array([part['transform_mm'][i][3] / 1000 for i in range(3)])


def frames():
    """Right-handed axis permutations; never mirror a robot to make names match."""
    for perm in itertools.permutations(range(3)):
        for signs in itertools.product((-1, 1), repeat=3):
            matrix = np.zeros((3, 3))
            for row, col in enumerate(perm):
                matrix[row, col] = signs[row]
            if round(np.linalg.det(matrix)) == 1:
                yield matrix


def align(onshape, step):
    wheel = lambda c: 'omni-directional wheel' in name_of(c)
    a = np.array([point(c) for c in onshape if wheel(c)])
    b = np.array([point(c) for c in step if wheel(c)])
    if len(a) != 6 or len(b) != 6:
        raise ValueError(f'expected six matching drive-wheel anchors, found {len(a)} Onshape and {len(b)} STEP')
    a_counts = Counter(name_of(c) for c in onshape)
    b_counts = Counter(name_of(c) for c in step)
    b_unique = {name_of(c): point(c) for c in step if b_counts[name_of(c)] == 1}
    extra = [(point(c), b_unique[name_of(c)]) for c in onshape
             if a_counts[name_of(c)] == 1 and name_of(c) in b_unique]
    best = None
    for rotation in frames():
        transformed = a @ rotation.T
        offset = b.mean(axis=0) - transformed.mean(axis=0)
        cost = cdist(transformed + offset, b)
        rows, cols = linear_sum_assignment(cost)
        error = float(np.sqrt(np.mean(cost[rows, cols] ** 2)))
        extra_error = float(np.mean([np.linalg.norm(pa @ rotation.T + offset - pb)
                                     for pa, pb in extra])) if extra else 0.
        score = error + extra_error
        if best is None or score < best[0]:
            best = score, error, rotation, offset
    if best[1] > .003:
        raise ValueError(f'wheel anchors disagree by {best[1] * 1000:.1f} mm RMS; refusing to map mates')
    return best[1:]


def pair(onshape, step, rotation, offset, max_distance=.003):
    mapping, used, methods = {}, set(), {}
    for method in ('name', 'catalogue'):
        left, right = {}, {}
        for part in onshape:
            if part['id'] in mapping:
                continue
            key = name_of(part) if method == 'name' else tuple(CATALOGUE.findall(name_of(part)))
            if key:
                left.setdefault(key, []).append(part)
        for part in step:
            if part['id'] in used:
                continue
            key = name_of(part) if method == 'name' else tuple(CATALOGUE.findall(name_of(part)))
            if key:
                right.setdefault(key, []).append(part)
        for key, aa in left.items():
            bb = right.get(key, [])
            if not bb:
                continue
            origins = np.array([point(p) @ rotation.T + offset for p in aa])
            targets = np.array([point(p) for p in bb])
            costs = cdist(origins, targets)
            rows, cols = linear_sum_assignment(costs)
            for i, j in zip(rows, cols):
                if costs[i, j] <= max_distance:
                    oid, sid = aa[i]['id'], bb[j]['id']
                    mapping[oid] = sid
                    used.add(sid)
                    methods[oid] = {'method': method, 'distance_mm': round(float(costs[i, j]) * 1000, 3)}
    return mapping, methods


def remap_mates(source, mapping, rotation, offset):
    """Use STEP component IDs and transform mate axes into the STEP frame."""
    data = copy.deepcopy(source)
    retained, omitted = [], []
    for mate in data['mates']:
        if not all(i in mapping for side in mate['sides'] for i in side['components']):
            if mate['type'] in ('REVOLUTE', 'SLIDER', 'CYLINDRICAL'):
                raise ValueError(f'moving mate {mate["id"]} has a part missing from STEP')
            omitted.append(mate['id'])
            continue
        for side in mate['sides']:
            side['components'] = [mapping[i] for i in side['components']]
        mate['origin_m'] = (np.array(mate['origin_m']) @ rotation.T + offset).tolist()
        mate['axis'] = (np.array(mate['axis']) @ rotation.T).tolist()
        for frame in mate.get('frames', []):
            frame['origin_m'] = (np.array(frame['origin_m']) @ rotation.T + offset).tolist()
            for key in ('x', 'z'):
                if key in frame:
                    frame[key] = (np.array(frame[key]) @ rotation.T).tolist()
        retained.append(mate)
    data['mates'] = retained
    for relation in data.get('relations', []):
        if any(i in omitted for i in relation.get('mates', [])):
            raise ValueError(f'relation {relation["id"]} refers to a mate absent from STEP')
    data['mate_groups'] = [dict(group, components=[mapping[i] for i in group['components'] if i in mapping])
                           for group in data.get('mate_groups', [])]
    data['mate_groups'] = [group for group in data['mate_groups'] if group['components']]
    data['fixed_components'] = [mapping[i] for i in data.get('fixed_components', []) if i in mapping]
    data['mass_properties'] = {str(mapping[int(i)]): value
                               for i, value in data.get('mass_properties', {}).items() if int(i) in mapping}
    data['problems'] = [problem for problem in data.get('problems', []) if 'has no geometry file' not in problem]
    if omitted:
        data['problems'].append(f'{len(omitted)} non-moving mates omitted because their parts are absent '
                                'from the STEP export; moving mates are complete')
    return data, omitted


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('onshape_assembly', type=Path)
    parser.add_argument('step_assembly', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('--mates', type=Path, help='Onshape mates.json to transfer to STEP component IDs')
    parser.add_argument('--out-mates', type=Path, help='destination for the remapped mates.json')
    args = parser.parse_args()
    if bool(args.mates) != bool(args.out_mates):
        parser.error('--mates and --out-mates must be given together')
    a = json.loads(args.onshape_assembly.read_text())['components']
    b = json.loads(args.step_assembly.read_text())['components']
    error, rotation, offset = align(a, b)
    mapping, methods = pair(a, b, rotation, offset)
    report = {
        'source_step_sha256': hashlib.sha256(args.step_assembly.read_bytes()).hexdigest(),
        'onshape_parts': len(a), 'step_parts': len(b), 'matched': len(mapping),
        'wheel_alignment_rms_mm': round(error * 1000, 3),
        'onshape_to_step_rotation': rotation.astype(int).tolist(),
        'onshape_to_step_offset_m': offset.tolist(),
        'mapping': {str(k): {'step_id': v, **methods[k]} for k, v in sorted(mapping.items())},
        'unmatched_onshape': [c['id'] for c in a if c['id'] not in mapping],
        'unmatched_step': [c['id'] for c in b if c['id'] not in set(mapping.values())],
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2) + '\n')
    print(f'{len(mapping)}/{len(b)} STEP parts matched; wheel alignment {error * 1000:.2f} mm RMS')
    if len(mapping) < .9 * len(b):
        raise SystemExit('under 90% of STEP parts matched; review the coordinate frame and names')
    if args.mates:
        remapped, omitted = remap_mates(json.loads(args.mates.read_text()), mapping, rotation, offset)
        args.out_mates.parent.mkdir(parents=True, exist_ok=True)
        args.out_mates.write_text(json.dumps(remapped, indent=2) + '\n')
        print(f'{len(remapped["mates"])} mates transferred; {len(omitted)} non-moving mates omitted')


if __name__ == '__main__':
    main()
