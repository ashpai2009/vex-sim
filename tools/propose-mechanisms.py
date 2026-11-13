#!/usr/bin/env python3
"""Propose a reviewable mechanism manifest from a converted VEX assembly.

Reads an assembly.json produced by tools/convert-step.py and proposes drivetrain
geometry, motor/cartridge inventory, gear trains and pivot axes by recognising VEX
part numbers in component names and then measuring the placements they came with.

Nothing here is authoritative. It is a proposal for human review, in the same spirit
as tools/map-assembly.py: every derivation is checked and reported, and a failed
check is reported as unknown rather than guessed at. It does not establish mass,
inertia, centre of mass, motor ports, button bindings, joint travel limits or
collision geometry; those are measured or stated by the builder.

Why part numbers: a VEX assembly is built from a closed catalogue, so a name like
"60T High Strength Gear V2 (276-7748)" states a tooth count that no amount of mesh
inspection would recover reliably. Two identical gears sharing one axis is a pivot;
a gear's tooth count is a ratio term. That is far more than a generic CAD importer
can know.
"""
import argparse
import json
import math
import re
import struct
from collections import Counter
from pathlib import Path

VERSION = 'vexsim propose-mechanisms.py v1'

# V5 Smart Motor cartridges. The assembly names the cartridge ratio, and the ratio
# fixes the free speed: the motor's bare output is 3600 rpm before the cartridge.
CARTRIDGES = {'36:1': (100, 'red'), '18:1': (200, 'green'), '6:1': (600, 'blue')}
TOOTH = re.compile(r'(\d+)\s*T\b')
# Zero-width and bidirectional marks litter Onshape's exported names.
INVISIBLE = re.compile(r'[​-‏‪-‮⁦-⁩]')
INCH = .0254


def clean(name):
    return INVISIBLE.sub('', name).strip()


def unit(v):
    length = math.sqrt(sum(c*c for c in v))
    if not length or not all(math.isfinite(c) for c in v):
        raise ValueError('component placement is not a valid rotation')
    return [c/length for c in v]


def canonical(n):
    """One representative per axis line direction, so +X and -X group together."""
    for c in n:
        if abs(c) > 1e-9:
            return [-v for v in n] if c < 0 else list(n)
    raise ValueError('degenerate axis')


def origin_m(component):
    return [component['transform_mm'][r][3]/1000 for r in range(3)]


def axes(component):
    t = component['transform_mm']
    return [unit([t[r][c] for r in range(3)]) for c in range(3)]


def perpendicular_gap(a, b, n):
    d = [a[i]-b[i] for i in range(3)]
    along = sum(d[i]*n[i] for i in range(3))
    return math.sqrt(max(0., sum(v*v for v in d) - along*along))


class Report:
    def __init__(self):
        self.lines = []
        self.problems = []

    def say(self, text):
        self.lines.append(text)

    def problem(self, text):
        self.problems.append(text)


def catalogue(components, report):
    """Everything the part catalogue states outright, with no geometry involved."""
    found = {'wheels': [], 'motors': [], 'gears': [], 'sprockets': [], 'flex_wheels': [],
             'bearings': 0, 'shafts': []}
    for c in components:
        name = clean(c['name'])
        if 'Omni-Directional Wheel' in name or re.search(r'\bWheel\b', name) and 'Flex' not in name:
            size = re.search(r'([\d.]+)"', name)
            if size:
                found['wheels'].append({'id': c['id'], 'name': name,
                                        'diameter_m': float(size.group(1))*INCH,
                                        'origin_m': origin_m(c), 'axes': axes(c),
                                        'bounds_m': c.get('bounds_m')})
        if 'Flex Wheel' in name:
            size = re.search(r'([\d.]+)"', name)
            duro = re.search(r'(\d+)A\b', name)
            if size:
                found['flex_wheels'].append({'id': c['id'], 'name': name,
                                            'diameter_m': float(size.group(1))*INCH,
                                            'durometer_a': int(duro.group(1)) if duro else None,
                                            'origin_m': origin_m(c), 'axes': axes(c)})
        if 'Smart Motor' in name:
            ratio = next((r for r in CARTRIDGES if r in name), None)
            watts = re.search(r'([\d.]+)W', name)
            found['motors'].append({'id': c['id'], 'name': name, 'cartridge': ratio,
                                    'free_rpm': CARTRIDGES[ratio][0] if ratio else None,
                                    'colour': CARTRIDGES[ratio][1] if ratio else None,
                                    'watts': float(watts.group(1)) if watts else 11.0,
                                    'origin_m': origin_m(c)})
        if re.search(r'\bGear\b', name) and 'Insert' not in name and 'Shaft' not in name:
            teeth = TOOTH.search(name)
            if teeth:
                found['gears'].append({'id': c['id'], 'name': name, 'teeth': int(teeth.group(1)),
                                       'high_strength': 'High Strength' in name,
                                       'origin_m': origin_m(c), 'axes': axes(c)})
        if 'Sprocket' in name:
            teeth = TOOTH.search(name)
            if teeth:
                found['sprockets'].append({'id': c['id'], 'name': name, 'teeth': int(teeth.group(1)),
                                           'origin_m': origin_m(c), 'axes': axes(c)})
        if 'Bearing' in name:
            found['bearings'] += 1
        if re.search(r'Shaft \(', name):
            size = re.search(r'([\d.]+)"', name)
            if size:
                found['shafts'].append(float(size.group(1))*INCH)

    report.say('From the part catalogue alone:')
    if found['wheels']:
        sizes = Counter(round(w['diameter_m'], 5) for w in found['wheels'])
        for diameter, count in sizes.items():
            report.say(f'  {count} drive wheels of {diameter*1000:.2f} mm diameter '
                       f'-> wheel_radius_m {diameter/2:.5f}')
        if len(sizes) > 1:
            report.problem('drive wheels are not all the same diameter; say which set drives')
    else:
        report.problem('no drive wheels recognised by name; the profile cannot be proposed')
    for ratio, group in sorted(Counter((m['cartridge'], m['watts']) for m in found['motors']).items(),
                               key=lambda item: (item[0][0] or '', item[0][1])):
        cartridge, watts = ratio
        speed = CARTRIDGES.get(cartridge)
        report.say(f'  {group} x V5 Smart Motor {watts:g}W'
                   + (f' with a {cartridge} cartridge -> {speed[0]} rpm ({speed[1]})' if speed
                      else ' with an unstated cartridge'))
    # The 5.5W motor is not a cartridge motor, so only an 11W without one is a gap.
    if any(m['cartridge'] is None and m['watts'] > 6 for m in found['motors']):
        report.problem('some 11W motors do not state a cartridge ratio in their name; '
                       'give the cartridge colour for those')
    sizes = Counter((round(f['diameter_m'], 5), f['durometer_a']) for f in found['flex_wheels'])
    for (diameter, duro), count in sizes.items():
        report.say(f'  {count} flex wheels of {diameter*1000:.1f} mm diameter, {duro}A durometer')
    report.say(f'  {found["bearings"]} bearings, {len(found["gears"])} gears, '
               f'{len(found["sprockets"])} sprockets')
    return found


def axis_lines(items, tolerance_m):
    """Group items onto shared axis lines, trying each item's three local axes."""
    lines = []
    for item in items:
        for axis in item['axes']:
            n = canonical(axis)
            o = item['origin_m']
            for line in lines:
                if sum(n[i]*line['axis'][i] for i in range(3)) > .9995 and \
                        perpendicular_gap(o, line['origin_m'], line['axis']) < tolerance_m:
                    line['members'].append(item)
                    break
            else:
                lines.append({'axis': n, 'origin_m': o, 'members': [item]})
    return lines


def propose_pivots(gears, report, tolerance_m):
    """Two identical gears on one axis line is a pivot, and the strongest signal here.

    A single gear only says a shaft passes through it. A coaxial pair of the same
    tooth count straddling the assembly is how a wrist or an arm is driven from both
    sides, and its axis line is the joint.
    """
    pivots = []
    for line in axis_lines(gears, tolerance_m):
        by_teeth = {}
        for gear in line['members']:
            by_teeth.setdefault(gear['teeth'], []).append(gear)
        for teeth, group in by_teeth.items():
            if len(group) < 2:
                continue
            spread = max(sum((a['origin_m'][i]-b['origin_m'][i])*line['axis'][i] for i in range(3))
                         for a in group for b in group)
            centre = [sum(g['origin_m'][i] for g in group)/len(group) for i in range(3)]
            pivots.append({'teeth': teeth, 'count': len(group), 'axis': line['axis'],
                           'origin_m': centre, 'span_m': abs(spread),
                           'component_ids': [g['id'] for g in group]})
    pivots.sort(key=lambda p: (-p['span_m'], -p['count']))
    if not pivots:
        report.problem('no coaxial identical-gear pair found; pivot axes need the two-pose '
                       'export route or a hand-built manifest')
    else:
        report.say('')
        report.say('Pivot candidates, widest-straddling first '
                   '(a coaxial pair of identical gears is a driven joint):')
        for p in pivots:
            report.say(f'  {p["count"]} x {p["teeth"]}T spanning {p["span_m"]*1000:6.1f} mm  '
                       f'axis=({p["axis"][0]:+.3f} {p["axis"][1]:+.3f} {p["axis"][2]:+.3f})  '
                       f'through=({p["origin_m"][0]:+.4f} {p["origin_m"][1]:+.4f} '
                       f'{p["origin_m"][2]:+.4f}) m  ids={p["component_ids"]}')
    return pivots


def solve_module(gears, report, tolerance):
    """Recover the gear module from the assembly instead of assuming VEX's pitch.

    Two meshing gears sit (T1+T2)/2 * module apart, measured in the plane normal to
    their shared axis direction. Every parallel pair therefore votes for a module;
    real meshes agree on one value and everything else scatters, so the dominant
    cluster is the module and membership of that cluster is what makes a pair a mesh
    rather than two unrelated gears that happen to be near each other.
    """
    votes = []
    for i, a in enumerate(gears):
        for b in gears[i+1:]:
            if a['high_strength'] != b['high_strength']:
                continue
            for axis_a in a['axes']:
                n = canonical(axis_a)
                if not any(abs(sum(n[k]*canonical(axis_b)[k] for k in range(3))) > .9995
                           for axis_b in b['axes']):
                    continue
                gap = perpendicular_gap(a['origin_m'], b['origin_m'], n)
                # Gears that mesh are touching. A pair 285 mm apart is two gears on
                # the same shaft line at opposite ends of the robot, not a mesh, and
                # letting those vote is what produced a nonsense module.
                if gap < 1e-4 or gap > .10:
                    continue
                # And they have to be in the same plane: a mesh has no axial offset
                # beyond gear thickness.
                axial = abs(sum((a['origin_m'][k]-b['origin_m'][k])*n[k] for k in range(3)))
                if axial > .020:
                    continue
                votes.append((gap/((a['teeth']+b['teeth'])/2), a, b, n, gap))
                break
    if not votes:
        report.say('')
        report.say('No gear pair is close enough to be meshing, so no ratio was derived.')
        report.problem('gear ratios not derived; give external_ratio and each mechanism gear_ratio')
        return None, []
    best, members = None, []
    for candidate, *_ in votes:
        near = [v for v in votes if abs(v[0]-candidate) <= tolerance*candidate]
        if best is None or len(near) > len(members):
            best, members = candidate, near
    module = sum(v[0] for v in members)/len(members)
    report.say('')
    # A real mesh cluster needs several agreeing pairs and a module in the range VEX
    # actually uses; anything else is coincidence and is reported as such.
    if len(members) < 3 or not .0005 <= module <= .003:
        report.say(f'Gear module could not be established ({len(members)} of {len(votes)} '
                   f'candidate pairs agreed, best {module*1000:.3f} mm). State the gear '
                   f'ratios yourself; tooth counts above are still read from the catalogue.')
        report.problem('gear ratios not derived; give external_ratio and each mechanism gear_ratio')
        return None, []
    report.say(f'Gear module solved from the assembly: {module*1000:.4f} mm '
               f'({len(members)} of {len(votes)} candidate pairs agree within '
               f'{tolerance*100:.0f}%)')
    meshes = []
    for _, a, b, n, gap in members:
        low, high = sorted((a['teeth'], b['teeth']))
        meshes.append({'teeth': [a['teeth'], b['teeth']], 'reduction': high/low,
                       'centre_distance_m': gap, 'component_ids': [a['id'], b['id']]})
    seen, unique = set(), []
    for mesh in meshes:
        key = (tuple(sorted(mesh['teeth'])), round(mesh['centre_distance_m'], 4))
        if key in seen:
            continue
        seen.add(key)
        unique.append(mesh)
    report.say('Meshing pairs, and the reduction each contributes:')
    for mesh in sorted(unique, key=lambda m: -m['reduction']):
        report.say(f'  {mesh["teeth"][0]}T on {mesh["teeth"][1]}T  '
                   f'-> {mesh["reduction"]:.4g}:1  at {mesh["centre_distance_m"]*1000:.2f} mm centres')
    return module, unique


def _stl_triangles(raw, offset, count):
    for _ in range(count):
        if offset + 50 > len(raw):
            return
        values = struct.unpack_from('<12f', raw, offset)
        offset += 50
        yield [list(values[3:6]), list(values[6:9]), list(values[9:12])]


BOUNDS_TOLERANCE_M = .001


def _inside(points, bounds):
    low, high = bounds
    return all(low[i] - BOUNDS_TOLERANCE_M <= p[i] <= high[i] + BOUNDS_TOLERANCE_M
               for p in points for i in range(3))


def component_vertices(assembly_path, data, wanted=None):
    """Mesh vertices (assembly metres) of the `wanted` components (all when None).

    Three layouts are read:
      * the converter's OBJ files, one `g component_<id>` group per component;
      * optimized STL batches, one per material, holding each component's triangles
        in `optimization.components` order;
      * STLs packed per body (`packing`, `{body}-{material}-{chunk}.stl`): each
        body's stream keeps that order but holds only its own components, and which
        body owns which component is in a body manifest that may not be beside it.
        Each stream is aligned against the material's component order, a span being
        accepted only when its triangles lie inside that component's bounds.
    Every component's vertices are finally checked against its own bounds; one that
    does not fit is dropped, so the caller falls back to the box (and says so)
    rather than measuring somebody else's triangles.
    """
    folder = Path(assembly_path).parent
    bounds = {c['id']: c.get('bounds_m') for c in data.get('components') or []}
    spans = ((data.get('optimization') or {}).get('components')) or []
    for group in spans:
        if group.get('render_bounds_m'):
            bounds.setdefault(('render', group['component']), group['render_bounds_m'])
    keep = (lambda c: True) if wanted is None else (lambda c: c in wanted)
    vertices = {}
    meshes = data.get('visual_meshes') or []
    packed = 'packing' in data
    streams = {}
    for index, mesh in enumerate(meshes):
        path = folder / mesh.get('file', '')
        if not path.is_file():
            continue
        if path.suffix.lower() == '.stl':
            raw = path.read_bytes()
            if packed:
                tag = re.match(r'^(.*)-(\d{2})-(\d{2})\.stl$', path.name)
                if not tag:
                    continue
                streams.setdefault((tag[1], int(tag[2])), []).append((int(tag[3]), raw))
                continue
            offset = 84
            for group in (g for g in spans if g.get('material') == index):
                count = int(group.get('output_triangles') or 0)
                if keep(group['component']):
                    for triangle in _stl_triangles(raw, offset, count):
                        vertices.setdefault(group['component'], []).extend(triangle)
                offset += 50 * count
            continue
        current = None
        with path.open() as handle:
            for line in handle:
                if line.startswith('g '):
                    tag = line[2:].strip()
                    current = int(tag[10:]) if tag.startswith('component_') and tag[10:].isdigit() else None
                    if current is not None and not keep(current):
                        current = None
                elif line.startswith('v ') and current is not None:
                    vertices.setdefault(current, []).append([float(v) for v in line.split()[1:4]])
    for (_, material), chunks in streams.items():
        raw = b''.join(chunk[84:] for _, chunk in sorted(chunks))
        total = len(raw) // 50
        offset, position = 0, 0
        groups = [g for g in spans if g.get('material') == material]
        for group in groups:
            count = int(group.get('output_triangles') or 0)
            if position + count > total or count == 0:
                continue
            box = bounds.get(('render', group['component'])) or bounds.get(group['component'])
            if not box:
                continue
            probe = [position, position + count // 2, position + count - 1]
            if not all(_inside(next(_stl_triangles(raw, 50 * i, 1)), box) for i in probe):
                continue
            if keep(group['component']):
                triangles = list(_stl_triangles(raw, 50 * position, count))
                if all(_inside(t, box) for t in triangles):
                    for triangle in triangles:
                        vertices.setdefault(group['component'], []).extend(triangle)
                else:
                    continue
            position += count
    for component in list(vertices):
        box = bounds.get(('render', component)) or bounds.get(component)
        if not box or not _inside(vertices[component], box):
            del vertices[component]
    return vertices


# A wheel is a disc: its axle is the local axis along which it is thinnest. A VEX
# omni or traction wheel is at most ~0.45 as wide as it is across (3.25" omni:
# 28 mm by 82.5 mm), so a thin dimension under 0.75 of the next is unambiguous.
THIN_RATIO = .75


def wheel_axle(wheel, points):
    """The local axis the wheel is thinnest along, or None with the reason."""
    if points:
        spans = []
        for axis in wheel['axes']:
            along = [sum(p[i] * axis[i] for i in range(3)) for p in points]
            spans.append(max(along) - min(along))
        source = 'mesh'
    else:
        # Only a box: its extent along a local axis is exact only when that axis is
        # one of the assembly's own; a wheel turned 45 degrees in plan has a square
        # box whatever its width, and that case is refused below rather than guessed.
        low, high = wheel['bounds_m']
        extent = [high[i] - low[i] for i in range(3)]
        spans = [sum(abs(axis[i]) * extent[i] for i in range(3)) for axis in wheel['axes']]
        source = 'bounding box'
        if not all(max(abs(c) for c in axis) > .999 for axis in wheel['axes']):
            return None, ('its local axes are not aligned with the assembly and no mesh was found '
                          'to measure it, so its thin dimension cannot be told from its box')
    order = sorted(range(3), key=lambda i: spans[i])
    thin, nxt = order[0], order[1]
    if spans[nxt] <= 0 or spans[thin] / spans[nxt] > THIN_RATIO:
        return None, (f'its {source} is {spans[thin]*1000:.1f} by {spans[nxt]*1000:.1f} mm across its two '
                      'thinnest local axes, too close to say which one is the axle')
    axle = wheel['axes'][thin]
    if abs(axle[2]) > .5:
        return None, (f'its thinnest local axis ({spans[thin]*1000:.1f} mm, from its {source}) points up, '
                      'so it is lying flat rather than standing on the floor')
    wheel['width_m'] = spans[thin]
    wheel['axle_source'] = f'thinnest local axis of its {source} ({spans[thin]*1000:.1f} mm of {spans[nxt]*1000:.1f} mm)'
    return canonical(axle), None


def propose_drivetrain(wheels, report, vertices=None):
    if not wheels:
        return None
    ambiguous = []
    for wheel in wheels:
        axle, why = wheel_axle(wheel, (vertices or {}).get(wheel['id']))
        if axle is None:
            ambiguous.append(wheel['id'])
            report.problem(f'wheel id={wheel["id"]}: axle not established: {why}. Established: its '
                           'position and diameter. Next: re-export it as one part with its own geometry '
                           '(the axle is its thinnest dimension), or check it in the CAD and state the axle '
                           'in proposal.json drivetrain.axles (a unit vector in CAD axes); the proposer '
                           'does not guess it')
            wheel['axle'] = None
        else:
            wheel['axle'] = axle
    if ambiguous:
        return {'count': len(wheels), 'layout': None,
                'wheel_radius_m': wheels[0]['diameter_m']/2,
                'centres_m': [w['origin_m'] for w in wheels],
                'axles': [w['axle'] for w in wheels],
                'axles_unresolved': ambiguous}
    report.say('')
    report.say('Drivetrain, from the wheel placements:')
    for wheel in wheels:
        o = wheel['origin_m']
        report.say(f'  id={wheel["id"]:3d} centre=({o[0]:+.4f} {o[1]:+.4f} {o[2]:+.4f}) m  '
                   f'axle=({wheel["axle"][0]:+.3f} {wheel["axle"][1]:+.3f} {wheel["axle"][2]:+.3f})  '
                   f'from the {wheel["axle_source"]}')
    layout = None
    if len(wheels) == 4:
        angles = sorted(round(math.degrees(math.atan2(w['axle'][1], w['axle'][0])) % 180, 1)
                        for w in wheels)
        report.say(f'  axle bearings in plan: {angles} degrees')
        # Distinct axle directions, merging any within 5 degrees of each other.
        distinct = []
        for angle in angles:
            if not any(min(abs(angle-d), 180-abs(angle-d)) < 5 for d in distinct):
                distinct.append(angle)
        if len(distinct) == 2 and 80 < abs(distinct[1]-distinct[0]) < 100:
            report.say('  -> X-drive: two axle directions 90 degrees apart, one per diagonal, '
                       f'each at 45 degrees to the frame ({distinct[0]:.0f} and {distinct[1]:.0f})')
            layout = 'x_drive'
        elif len(distinct) == 1:
            report.say('  -> parallel (tank) drive: every axle aligns')
            layout = 'parallel'
        else:
            layout = None
            report.problem(f'wheel axles fall on {len(distinct)} directions {distinct}, which '
                           'matches neither an X-drive (two, 90 apart) nor a parallel drive '
                           '(one); say which it is')
    else:
        report.problem(f'{len(wheels)} drive wheels recognised, expected 4')
    ride = [w['origin_m'][2] for w in wheels]
    if max(ride)-min(ride) > .003:
        report.problem(f'wheel centres differ in height by {(max(ride)-min(ride))*1000:.1f} mm; '
                       'the assembly may not be sitting level')
    return {'count': len(wheels),
            'layout': layout if len(wheels) == 4 else None,
            'wheel_radius_m': wheels[0]['diameter_m']/2,
            'centres_m': [w['origin_m'] for w in wheels],
            'axles': [w['axle'] for w in wheels]}


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('assembly', type=Path, help='assembly.json from convert-step.py')
    parser.add_argument('--out', type=Path, help='write the proposal as JSON')
    parser.add_argument('--coaxial-mm', type=float, default=2.0,
                        help='how far off a shared axis line two parts may sit (default 2 mm)')
    parser.add_argument('--module-tolerance', type=float, default=.03,
                        help='fractional agreement required to call a gear pair a mesh')
    args = parser.parse_args()

    data = json.loads(args.assembly.read_text())
    components = data.get('components') or []
    if not components:
        raise SystemExit(f'{args.assembly}: no components; run convert-step.py first')

    report = Report()
    report.say(f'{VERSION}')
    report.say(f'source: {data.get("source_file")}  sha256: {str(data.get("source_sha256"))[:16]}')
    report.say(f'{len(components)} components, bounds {data.get("bounds_m")}')
    report.say('')

    found = catalogue(components, report)
    drivetrain = propose_drivetrain(found['wheels'], report,
                                    component_vertices(args.assembly, data, {w['id'] for w in found['wheels']}))
    module, meshes = solve_module(found['gears'], report, args.module_tolerance)
    pivots = propose_pivots(found['gears'], report, args.coaxial_mm/1000)

    bounds = data.get('bounds_m')
    envelope = None
    if bounds:
        envelope = [bounds[1][i]-bounds[0][i] for i in range(3)]
        report.say('')
        report.say(f'Envelope from bounds: {envelope[0]*1000:.1f} x {envelope[1]*1000:.1f} x '
                   f'{envelope[2]*1000:.1f} mm  (includes every part, not a sizing box)')

    report.say('')
    report.say('Not derivable from CAD, and still needed from you:')
    report.say('  - total robot mass, and which motor port drives which mechanism')
    report.say('  - which of the pivot candidates above is the wrist, the arm, a roller')
    report.say('  - joint travel limits: a pivot axis does not state how far it turns')
    report.say('  - button bindings (paste opcontrol) and any inverted directions')

    print('\n'.join(report.lines))
    if report.problems:
        print('\nchecks that did not pass:')
        for problem in report.problems:
            print(f'  - {problem}')

    if args.out:
        proposal = {'schema_version': 1, 'tool': VERSION,
                    'source_file': data.get('source_file'),
                    'source_sha256': data.get('source_sha256'),
                    'reviewed': False,
                    'drivetrain': drivetrain,
                    'motors': found['motors'],
                    'flex_wheels': found['flex_wheels'],
                    'gear_module_m': module,
                    'meshes': meshes,
                    'pivot_candidates': pivots,
                    'envelope_m': envelope,
                    'problems': report.problems}
        args.out.write_text(json.dumps(proposal, indent=2) + '\n')
        print(f'\nproposal written to {args.out} (reviewed: false)')
    return 1 if report.problems else 0


if __name__ == '__main__':
    raise SystemExit(main())
