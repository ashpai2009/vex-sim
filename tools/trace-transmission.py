#!/usr/bin/env python3
"""Trace rotation from each motor through the gear train to whatever it turns.

Builds a rotation graph out of a converted VEX assembly and walks it from every motor,
so a motor's direction and speed arrive at each shaft, gear, sprocket and wheel it
actually drives. Three kinds of connection, each with its own evidence:

  same shaft   two parts on one axis line turn together, 1:1, same direction
  meshing      two gears whose centre distance matches (T1+T2)/2 * module turn
               opposite ways with ratio T1/T2
  chained      two sprockets on parallel axes, coplanar, too far apart to mesh; they
               turn the same way with ratio T1/T2 -- but a chain is usually not
               modelled in CAD, so these are reported as candidates needing confirmation

VEX gears are 24 diametral pitch: pitch diameter is T/24 inch, so the module is
1.0583 mm. That matters more than it sounds. VEX structure is on a 0.5 inch hole grid,
so a great many part pairs sit exactly 12.70 mm apart for structural reasons and look
like meshes if you solve for the module instead of knowing it. Using the real pitch and
requiring the centre distance to match within a millimetre separates the two.

What this does NOT do is simulate gear teeth as contacts. Tooth-level contact for a
dozen gears at 500 Hz would be slower and less accurate than enforcing the ratio as a
constraint, which is how the simulator already couples its roller chains and lift
stages. The output here is the ratio and direction for each element; the physics stays
a constraint.
"""
import argparse
import json
import math
import re
from collections import deque
from pathlib import Path

VERSION = 'vexsim trace-transmission.py v1'
INCH = .0254
# VEX gears and sprockets: 24 diametral pitch, so pitch diameter = T/24 inch.
MODULE = INCH/24
MESH_TOLERANCE_M = .001
# Two parts are on one shaft if their axis lines coincide this closely.
COAXIAL_M = .002
# How far a motor housing's origin may sit off the axis it drives.
MOTOR_OFFSET_M = .015
INVISIBLE = re.compile(r'[​-‏‪-‮⁦-⁩]')
TOOTH = re.compile(r'(\d+)\s*T\b')
CARTRIDGES = {'36:1': 100, '18:1': 200, '6:1': 600}


def clean(name):
    return INVISIBLE.sub('', name).strip()


def unit(v):
    length = math.sqrt(sum(c*c for c in v))
    if not length:
        raise ValueError('degenerate axis')
    return [c/length for c in v]


def canonical(n):
    for c in n:
        if abs(c) > 1e-9:
            return [-v for v in n] if c < 0 else list(n)
    raise ValueError('degenerate axis')


def axes_of(component):
    t = component['transform_mm']
    return [unit([t[r][c] for r in range(3)]) for c in range(3)]


def origin_of(component):
    return [component['transform_mm'][r][3]/1000 for r in range(3)]


def perpendicular(a, b, n):
    d = [a[i]-b[i] for i in range(3)]
    along = sum(d[i]*n[i] for i in range(3))
    return math.sqrt(max(0., sum(v*v for v in d)-along*along)), abs(along)


def collect(components):
    """Everything that can turn, with its teeth where it has them."""
    nodes = []
    for component in components:
        name = clean(component['name'])
        teeth = TOOTH.search(name)
        kind = None
        if 'Sprocket' in name and teeth:
            kind = 'sprocket'
        elif re.search(r'\bGear\b', name) and 'Insert' not in name and teeth:
            kind = 'gear'
        elif 'Smart Motor' in name:
            kind = 'motor'
        elif 'Omni-Directional Wheel' in name or ('Wheel' in name and 'Flex' not in name):
            kind = 'wheel'
        elif 'Flex Wheel' in name:
            kind = 'flex_wheel'
        elif re.search(r'Shaft \(', name):
            kind = 'shaft'
        if not kind:
            continue
        node = {'id': component['id'], 'name': name, 'kind': kind,
                'bounds_m': component.get('bounds_m'), 'bore_candidates': None,
                'bore_done': False,
                'teeth': int(teeth.group(1)) if teeth and kind in ('gear', 'sprocket') else None,
                'origin_m': origin_of(component), 'axes': axes_of(component)}
        if kind == 'motor':
            ratio = next((r for r in CARTRIDGES if r in name), None)
            node['cartridge'] = ratio
            node['free_rpm'] = CARTRIDGES.get(ratio)
        size = re.search(r'([\d.]+)"', name)
        if kind in ('wheel', 'flex_wheel') and size:
            node['radius_m'] = float(size.group(1))*INCH/2
        nodes.append(node)
    return nodes


def disc_fit(size, axis):
    """Diameter and width of a disc with this axle, from its world bounding box.

    Each world extent satisfies size_i = D*sqrt(1-n_i^2) + W*|n_i|, so two unknowns come
    out of three equations by least squares. Same relation tools/map-assembly.py uses to
    recover wheel dimensions.
    """
    a = [math.sqrt(max(0., 1-v*v)) for v in axis]
    b = [abs(v) for v in axis]
    saa = sum(v*v for v in a)
    sab = sum(a[i]*b[i] for i in range(3))
    sbb = sum(v*v for v in b)
    sas = sum(a[i]*size[i] for i in range(3))
    sbs = sum(b[i]*size[i] for i in range(3))
    determinant = saa*sbb - sab*sab
    if abs(determinant) < 1e-12:
        return None
    diameter = (sas*sbb - sbs*sab)/determinant
    width = (sbs*saa - sas*sab)/determinant
    if diameter <= 0 or width <= 0:
        return None
    residual = math.sqrt(sum((diameter*a[i]+width*b[i]-size[i])**2 for i in range(3)))
    return diameter, width, residual


def bore_candidates(node):
    """The local axes a part could plausibly turn about.

    Trying all three axes is wrong and quietly invents connections: a gear mounted square
    to the frame has all three world axes as local axes, so it appears to share an axis
    with everything, including parts at right angles to it. But committing to a single
    axis is also wrong, because the bounding box of a gear on a 45 degree axle has two
    equal extents and then several axes explain it *exactly* -- the fit is degenerate and
    the residual cannot choose between them. Picking one anyway put a drive gear 11
    degrees out of its true plane and lost its mesh.

    So: keep every axis whose disc fit is plausible (wider than it is thick, and fitting
    the bounding box), and discard the rest. That removes the right-angle false matches
    while keeping the real axle whenever the geometry is ambiguous. A shaft is a rod
    rather than a disc, so its axis is the one along its longest extent.
    """
    if node.get('bore_done'):
        return node['bore_candidates']
    node['bore_done'] = True
    node['bore_candidates'] = []
    bounds = node.get('bounds_m')
    if not bounds:
        node['bore_candidates'] = list(node['axes'])
        return node['bore_candidates']
    size = [bounds[1][i]-bounds[0][i] for i in range(3)]
    if node['kind'] == 'shaft':
        longest = max(range(3), key=lambda i: size[i])
        node['bore_candidates'] = [canonical(max(node['axes'],
                                                 key=lambda axis: abs(axis[longest])))]
        return node['bore_candidates']
    if node['kind'] == 'motor':
        # A motor housing is a block; its output axis cannot be read from its bounds.
        node['bore_candidates'] = list(node['axes'])
        return node['bore_candidates']
    plausible = []
    for axis in node['axes']:
        fit = disc_fit(size, axis)
        if fit is None:
            continue
        diameter, width, residual = fit
        if diameter/width < 1.15 or residual > .002 + .05*max(size):
            continue
        plausible.append((residual, canonical(axis), diameter, width))
    plausible.sort()
    node['bore_candidates'] = [entry[1] for entry in plausible] or list(node['axes'])
    if plausible:
        node['fitted_diameter_m'] = plausible[0][2]
        node['fitted_width_m'] = plausible[0][3]
    return node['bore_candidates']


def shared_axis(a, b):
    """The axis line direction both parts turn about, or None.

    A motor's housing is boxy, so its bore cannot be read from its bounds; for a motor
    every local axis stays a candidate, matched against the other part's known bore.
    """
    a_axes = bore_candidates(a)
    b_axes = bore_candidates(b)
    # 3 degrees of slack. A bore recovered from a tessellated bounding box carries a
    # degree or two of error, and for a mesh the centre distance matching within a
    # millimetre is the strong test; requiring near-exact parallelism on top of it lost
    # one of the four drive meshes to fitting noise.
    for av in a_axes:
        for bv in b_axes:
            if abs(sum(av[k]*bv[k] for k in range(3))) > .9986:
                return canonical(av)
    return None


def build_edges(nodes, report):
    edges = []
    for i, a in enumerate(nodes):
        for b in nodes[i+1:]:
            axis = shared_axis(a, b)
            if axis is None:
                continue
            gap, axial = perpendicular(a['origin_m'], b['origin_m'], axis)
            # A motor's origin is its housing centroid, which sits off its own output
            # axis: measured about 9 mm on the V5 parts in this assembly. So a motor is
            # linked to the shaft line it is nearest to along a parallel axis, with a
            # looser perpendicular tolerance and no limit on the axial offset, since a
            # motor bolts on beside or behind the gear it turns. This is the one edge
            # kind that is a proposal rather than a measurement.
            if 'motor' in (a['kind'], b['kind']) and a['kind'] != b['kind']:
                driven = b if a['kind'] == 'motor' else a
                if driven['kind'] in ('gear', 'sprocket', 'shaft', 'wheel', 'flex_wheel') \
                        and gap < MOTOR_OFFSET_M:
                    edges.append({'a': a['id'], 'b': b['id'], 'type': 'motor_candidate',
                                  'ratio': 1.0, 'sign': 1, 'axis': axis,
                                  'evidence': f'motor axis {gap*1000:.1f} mm off this shaft '
                                              f'line, {axial*1000:.0f} mm along it'})
                continue
            if gap < COAXIAL_M:
                edges.append({'a': a['id'], 'b': b['id'], 'type': 'same_shaft',
                              'ratio': 1.0, 'sign': 1, 'axis': axis,
                              'evidence': f'one axis line, {axial*1000:.1f} mm apart along it'})
                continue
            if a['teeth'] and b['teeth'] and a['kind'] == b['kind'] and axial < .030:
                expected = (a['teeth']+b['teeth'])/2*MODULE
                if abs(gap-expected) < MESH_TOLERANCE_M:
                    if a['kind'] == 'gear':
                        edges.append({'a': a['id'], 'b': b['id'], 'type': 'mesh',
                                      'ratio': a['teeth']/b['teeth'], 'sign': -1, 'axis': axis,
                                      'evidence': f'centres {gap*1000:.2f} mm, a mesh wants '
                                                  f'{expected*1000:.2f} mm'})
                    else:
                        edges.append({'a': a['id'], 'b': b['id'], 'type': 'sprocket_mesh',
                                      'ratio': a['teeth']/b['teeth'], 'sign': -1, 'axis': axis,
                                      'evidence': f'centres {gap*1000:.2f} mm'})
                    continue
            if (a['kind'] == b['kind'] == 'sprocket' and axial < .012 and
                    gap > (a['teeth']+b['teeth'])/2*MODULE + .005):
                edges.append({'a': a['id'], 'b': b['id'], 'type': 'chain_candidate',
                              'ratio': a['teeth']/b['teeth'], 'sign': 1, 'axis': axis,
                              'evidence': f'coplanar sprockets {gap*1000:.0f} mm apart; a chain '
                                          f'is not usually modelled, so confirm this one'})
    return edges


def prune_motor_links(nodes, edges):
    """One link per motor: the nearest shaft line, not every part within tolerance."""
    by_id = {node['id']: node for node in nodes}
    best = {}
    keep = []
    for edge in edges:
        if edge['type'] != 'motor_candidate':
            keep.append(edge)
            continue
        motor = edge['a'] if by_id[edge['a']]['kind'] == 'motor' else edge['b']
        offset = float(re.search(r'([\d.]+) mm off', edge['evidence']).group(1))
        # Prefer a toothed part over a bare shaft at the same distance: the gear is what
        # carries the rotation onward.
        other = by_id[edge['b'] if motor == edge['a'] else edge['a']]
        score = (offset, 0 if other['teeth'] else 1)
        if motor not in best or score < best[motor][0]:
            best[motor] = (score, edge)
    return keep + [entry[1] for entry in best.values()]


def walk(nodes, edges, report):
    by_id = {node['id']: node for node in nodes}
    neighbours = {}
    for edge in edges:
        neighbours.setdefault(edge['a'], []).append((edge['b'], edge))
        neighbours.setdefault(edge['b'], []).append((edge['a'], edge))
    trains = []
    for motor in [n for n in nodes if n['kind'] == 'motor']:
        reached = {motor['id']: (1.0, 1, [])}
        queue = deque([motor['id']])
        while queue:
            current = queue.popleft()
            ratio, sign, path = reached[current]
            for other, edge in neighbours.get(current, []):
                if other in reached:
                    continue
                # ratio is stored a->b, so invert when traversing the other way.
                step = edge['ratio'] if edge['a'] == current else 1/edge['ratio']
                reached[other] = (ratio*step, sign*edge['sign'],
                                  path + [{'to': other, 'type': edge['type'],
                                           'evidence': edge['evidence']}])
                queue.append(other)
        driven = []
        for identifier, (ratio, sign, path) in reached.items():
            if identifier == motor['id']:
                continue
            node = by_id[identifier]
            if node['kind'] in ('wheel', 'flex_wheel') or node['teeth']:
                driven.append({'id': identifier, 'kind': node['kind'], 'name': node['name'],
                               'teeth': node['teeth'],
                               'output_per_motor_turn': ratio, 'direction': sign,
                               'reduction': (1/ratio if ratio else None),
                               'hops': len(path),
                               'via': [step['type'] for step in path]})
        driven.sort(key=lambda d: (d['hops'], -abs(d['output_per_motor_turn'])))
        trains.append({'motor': motor['id'], 'cartridge': motor.get('cartridge'),
                       'free_rpm': motor.get('free_rpm'),
                       'origin_m': motor['origin_m'], 'driven': driven})
    return trains


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('assembly', type=Path)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    data = json.loads(args.assembly.read_text())
    components = data.get('components') or []
    if not components:
        raise SystemExit(f'{args.assembly}: no components; run convert-step.py first')

    class R:
        problems = []
    report = R()
    nodes = collect(components)
    edges = build_edges(nodes, report)
    edges = prune_motor_links(nodes, edges)
    trains = walk(nodes, edges, report)

    print(VERSION)
    print(f'module {MODULE*1000:.4f} mm (24 diametral pitch), mesh tolerance '
          f'{MESH_TOLERANCE_M*1000:.1f} mm')
    counts = {}
    for edge in edges:
        counts[edge['type']] = counts.get(edge['type'], 0)+1
    print(f'{len(nodes)} turning parts, connections: '
          + ', '.join(f'{k} {v}' for k, v in sorted(counts.items())) + '\n')

    print('Meshes found:')
    by_id = {n['id']: n for n in nodes}
    for edge in edges:
        if edge['type'] not in ('mesh', 'sprocket_mesh'):
            continue
        a, b = by_id[edge['a']], by_id[edge['b']]
        print(f"  {a['teeth']:2d}T id{a['id']:<4d} -> {b['teeth']:2d}T id{b['id']:<4d} "
              f"reduction {max(a['teeth'], b['teeth'])/min(a['teeth'], b['teeth']):.4g}:1   "
              f"{edge['evidence']}")

    chains = [e for e in edges if e['type'] == 'chain_candidate']
    if chains:
        print('\nChain candidates (confirm these; a chain is rarely in the CAD):')
        for edge in chains:
            a, b = by_id[edge['a']], by_id[edge['b']]
            print(f"  {a['teeth']:2d}T id{a['id']:<4d} ~ {b['teeth']:2d}T id{b['id']:<4d} "
                  f"would be {max(a['teeth'], b['teeth'])/min(a['teeth'], b['teeth']):.4g}:1 "
                  f"same direction   {edge['evidence']}")

    print('\nWhat each motor turns:')
    for train in trains:
        speed = f"{train['free_rpm']} rpm" if train['free_rpm'] else 'unstated cartridge'
        o = train['origin_m']
        print(f"  motor id{train['motor']} ({speed}) at "
              f"({o[0]:+.3f} {o[1]:+.3f} {o[2]:+.3f}) m")
        if not train['driven']:
            print('    nothing: no gear or wheel shares a shaft or mesh with it')
            continue
        for item in train['driven'][:6]:
            way = 'same way' if item['direction'] > 0 else 'reversed'
            label = (f"{item['teeth']}T {item['kind']}" if item['teeth']
                     else item['kind'].replace('_', ' '))
            rpm = (train['free_rpm']*item['output_per_motor_turn']
                   if train['free_rpm'] else None)
            speed_text = f", {rpm:.0f} rpm free" if rpm else ''
            print(f"    -> id{item['id']:<4d} {label:<16} "
                  f"{item['reduction']:.4g}:1 reduction, {way}{speed_text}"
                  f"   via {'+'.join(item['via'][-2:])}")
    print('\nNot established here: which physical body each driven shaft belongs to, and')
    print('whether a chain candidate is really chained. Both are one line each in the form.')

    if args.out:
        args.out.write_text(json.dumps(
            {'schema_version': 1, 'tool': VERSION, 'reviewed': False,
             'module_m': MODULE, 'source_file': data.get('source_file'),
             'nodes': nodes, 'edges': edges, 'trains': trains}, indent=2)+'\n')
        print(f'\ntransmission written to {args.out} (reviewed: false)')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
