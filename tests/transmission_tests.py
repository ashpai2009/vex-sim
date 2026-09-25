"""Transmission-tracing regression: the VEX pitch, mesh vs hole grid, and propagation.

Synthetic placements only; no private CAD required. The important case is negative: VEX
structure is on a 0.5 inch hole grid, so many part pairs sit exactly 12.70 mm apart for
structural reasons and must not be read as meshing.
"""
import importlib.util
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('trans', ROOT/'tools/trace-transmission.py')
T = importlib.util.module_from_spec(spec)
spec.loader.exec_module(T)

failures = []


def check(condition, why):
    if not condition:
        failures.append(why)
        print(f'FAIL {why}')
    return condition


def part(identifier, name, position, axis=(1., 0., 0.), width=.008):
    """A component whose local X is `axis`, with the bounding box a real disc has.

    The bore is recovered from the bounding box against the diameter the tooth count
    implies, so a fixture that gives every part the same cube would defeat it. A disc of
    diameter D and width W spanning axis n has world extent
    D*sqrt(1-n_i^2) + W*|n_i| on each axis.
    """
    up = (0., 0., 1.) if abs(axis[2]) < .9 else (1., 0., 0.)
    y = [up[1]*axis[2]-up[2]*axis[1], up[2]*axis[0]-up[0]*axis[2], up[0]*axis[1]-up[1]*axis[0]]
    length = math.sqrt(sum(v*v for v in y)) or 1
    y = [v/length for v in y]
    z = [axis[1]*y[2]-axis[2]*y[1], axis[2]*y[0]-axis[0]*y[2], axis[0]*y[1]-axis[1]*y[0]]
    columns = [axis, y, z]
    transform = [[columns[c][r] for c in range(3)] + [position[r]*1000] for r in range(3)]
    transform.append([0., 0., 0., 1.])
    teeth = T.TOOTH.search(name)
    inches = math.nan
    size_match = __import__('re').search(r'([\d.]+)"', name)
    if teeth:
        diameter = int(teeth.group(1))*T.MODULE
    elif size_match:
        diameter = float(size_match.group(1))*.0254
    else:
        diameter = None
    if diameter is None:
        half = [.03, .03, .03]          # a motor housing, not a disc
    else:
        half = [(diameter*math.sqrt(max(0., 1-axis[i]**2)) + width*abs(axis[i]))/2
                for i in range(3)]
    return {'id': identifier, 'name': name, 'transform_mm': transform,
            'bounds_m': [[position[i]-half[i] for i in range(3)],
                         [position[i]+half[i] for i in range(3)]]}


G = lambda t: f'{t}T High Strength Gear V2 (276-7748)'
S = lambda t: f'{t}T High Strength Sprocket (276-3877)'
MOTOR = 'V5 Smart Motor (6:1) (276-4840)'


def trace(components):
    nodes = T.collect(components)
    edges = T.prune_motor_links(nodes, T.build_edges(nodes, type('R', (), {'problems': []})()))
    return nodes, edges, T.walk(nodes, edges, type('R', (), {'problems': []})())


def kinds(edges):
    return {(e['a'], e['b']): e['type'] for e in edges}


# --- the pitch: 12T + 60T meshes at 38.10 mm ---------------------------------
expected = (12+60)/2*T.MODULE
check(abs(expected-.0381) < 1e-5, f'a 12T/60T mesh sits at 38.10 mm, computed {expected*1000:.2f}')
_, edges, _ = trace([part(1, G(12), (0., 0., 0.)), part(2, G(60), (0., 0., .0381))])
check(list(kinds(edges).values()) == ['mesh'], f'a 12T/60T pair at 38.10 mm is a mesh, got {edges}')
check(abs(edges[0]['ratio']-12/60) < 1e-9, 'the mesh ratio is the tooth ratio')
check(edges[0]['sign'] == -1, 'meshing gears turn opposite ways')

# --- the negative case: the 0.5 inch hole grid is not a mesh ------------------
_, edges, _ = trace([part(1, G(12), (0., 0., 0.)), part(2, G(60), (0., 0., .0127))])
check(not [e for e in edges if e['type'] == 'mesh'],
      'two gears one hole (12.70 mm) apart are NOT a mesh, whatever their teeth')

# --- 36T + 72T at 57.15 mm is the drivetrain reduction -----------------------
_, edges, _ = trace([part(1, G(36), (0., 0., 0.)), part(2, G(72), (0., 0., (36+72)/2*T.MODULE))])
check([e['type'] for e in edges] == ['mesh'] and abs(edges[0]['ratio']-.5) < 1e-9,
      'a 36T driving a 72T is a 2:1 reduction')

# --- same shaft: 1:1, same direction, any axial offset -----------------------
_, edges, _ = trace([part(1, G(12), (0., 0., 0.)), part(2, G(60), (.200, 0., 0.))])
check([e['type'] for e in edges] == ['same_shaft'],
      'two gears on one axis line share a shaft however far apart along it')
check(edges[0]['ratio'] == 1.0 and edges[0]['sign'] == 1,
      'parts on one shaft turn together at 1:1')

# --- chain candidates are proposed, never asserted ---------------------------
_, edges, _ = trace([part(1, S(24), (0., 0., 0.)), part(2, S(8), (0., 0., .200))])
check([e['type'] for e in edges] == ['chain_candidate'],
      'coplanar sprockets too far apart to mesh are chain candidates')
check(edges[0]['sign'] == 1, 'a chain drives the same direction, unlike a mesh')
check('confirm' in edges[0]['evidence'], 'a chain candidate says it needs confirming')

# --- non-parallel axes are never connected ----------------------------------
_, edges, _ = trace([part(1, G(12), (0., 0., 0.)), part(2, G(60), (0., 0., .0381), (0., 1., 0.))])
check(not edges, 'gears on perpendicular axes are not connected')

# --- a motor links to the nearest parallel shaft line, and only that one -----
nodes, edges, trains = trace([
    part(1, MOTOR, (-.060, .009, 0.)),       # 9 mm off the shaft line, 60 mm behind
    part(2, G(36), (0., 0., 0.)),
    part(3, G(72), (0., 0., (36+72)/2*T.MODULE)),
])
links = [e for e in edges if e['type'] == 'motor_candidate']
check(len(links) == 1, f'one motor link is kept, got {len(links)}')
check(3 not in (links[0]['a'], links[0]['b']) if links else False,
      'the motor links to the 36T it sits on, not the 72T further away')
if check(trains and trains[0]['driven'], 'the motor drives something'):
    driven = {d['id']: d for d in trains[0]['driven']}
    check(abs(driven[2]['output_per_motor_turn']-1.0) < 1e-9 and driven[2]['direction'] == 1,
          'the gear on the motor shaft turns with it at 1:1')
    check(abs(driven[3]['output_per_motor_turn']-.5) < 1e-9 and driven[3]['direction'] == -1,
          'the meshed 72T turns at half speed, reversed')
    check(abs(driven[3]['reduction']-2.0) < 1e-9, 'that is reported as a 2:1 reduction')
    check(trains[0]['free_rpm'] == 600, 'the cartridge free speed comes from the part name')

# --- a motor too far from any shaft drives nothing ---------------------------
_, _, trains = trace([part(1, MOTOR, (-.060, .080, 0.)), part(2, G(36), (0., 0., 0.))])
check(trains and not trains[0]['driven'],
      'a motor 80 mm off every shaft line is not linked to one')

# --- ratios multiply along a three-stage train ------------------------------
_, _, trains = trace([
    part(1, MOTOR, (-.060, .009, 0.)),
    part(2, G(12), (0., 0., 0.)),
    part(3, G(60), (0., 0., (12+60)/2*T.MODULE)),
    part(4, G(12), (.050, 0., (12+60)/2*T.MODULE)),          # same shaft as the 60T
    part(5, G(60), (.050, 0., (12+60)/2*T.MODULE*2)),        # meshes with that 12T
])
driven = {d['id']: d for d in trains[0]['driven']}
check(abs(driven[5]['reduction']-25.0) < 1e-6,
      f'two 5:1 stages compound to 25:1, got {driven[5]["reduction"]}')
check(driven[5]['direction'] == 1, 'two meshes restore the original direction')

# --- against the real robot, when its converted assembly is present ---------
real = sorted(ROOT.glob('robots/*/local-assets/*/assembly.json'))
if real:
    data = json.loads(real[-1].read_text())
    nodes, edges, trains = trace(data['components'])
    meshes = [e for e in edges if e['type'] == 'mesh']
    print(f'\nreal assembly: {real[-1].relative_to(ROOT)}')
    print(f'  {len(nodes)} turning parts, {len(meshes)} meshes')
    by_id = {n['id']: n for n in nodes}
    ratios = sorted({round(max(by_id[e['a']]['teeth'], by_id[e['b']]['teeth']) /
                           min(by_id[e['a']]['teeth'], by_id[e['b']]['teeth']), 4)
                     for e in meshes})
    print(f'  mesh reductions present: {ratios}')
    check(2.0 in ratios, 'the real assembly contains the 2:1 drivetrain mesh')
    check(5.0 in ratios, 'the real assembly contains the 5:1 claw mesh')
    # Four motors should each reach a 72T wheel gear at 2:1, reversed.
    to_wheel_gear = [t for t in trains
                     if any(d['teeth'] == 72 and abs(d['reduction']-2.0) < 1e-6
                            and d['direction'] == -1 for d in t['driven'])]
    print(f'  motors tracing to a 72T wheel gear at 2:1: {len(to_wheel_gear)}')
    check(len(to_wheel_gear) == 4, 'all four drive motors trace to their wheel gear at 2:1')
    for train in to_wheel_gear:
        check(train['free_rpm'] == 600, 'the drive motors are blue 600 rpm')
else:
    print('\nno converted local assembly present; synthetic checks only')

if failures:
    print(f'\n{len(failures)} transmission test(s) failed')
    raise SystemExit(1)
print('\nPASS: VEX pitch, mesh vs hole grid, shafts, chains, motor links and propagation')
