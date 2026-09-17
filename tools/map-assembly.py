#!/usr/bin/env python3
"""Propose a reviewable chassis/wheel body manifest from a converted assembly.

Reads a native-loadable assembly.json, identifies the drive wheels by an
explicit part-name substring, and derives each wheel's centre, axle axis and
drive direction from the stored component placements. Every derivation is
checked and reported; failed checks refuse to write a manifest.

The result is a proposal for human review. It does not establish mass, inertia,
centre of mass, mechanism joints, collision geometry or motor configuration, and
part names alone never confirm cartridges, gearing or measured dimensions.
"""
import argparse
import json
import math
from pathlib import Path
import re

VERSION = 'vexsim map-assembly.py v1'
AXES = {'+X': (1, 0, 0), '-X': (-1, 0, 0), '+Y': (0, 1, 0), '-Y': (0, -1, 0)}
# Bodies a component may be assigned to beyond the chassis and the four wheels.
MECHANISM_BODIES = ('lift', 'claw', 'lift_stage1', 'lift_stage2', 'lift_stage3', 'lift_stage4', 'lift_stage5', 'floor_left', 'floor_right', 'gripper_left', 'gripper_right', 'toggle_left', 'toggle_right')
# Wheel index convention shared with the native model and docs/CAD_IMPORT.md.
ROLES = ('front_left', 'front_right', 'rear_left', 'rear_right')


def centre(bounds):
    return [(bounds[0][i]+bounds[1][i])/2 for i in range(3)]


def extent(bounds):
    return [bounds[1][i]-bounds[0][i] for i in range(3)]


def columns(transform):
    """Unit world directions of the component's three local axes."""
    result = []
    for axis in range(3):
        vector = [transform[row][axis] for row in range(3)]
        length = math.sqrt(sum(v*v for v in vector))
        if not length or not all(math.isfinite(v) for v in vector):
            raise ValueError('component placement is not a valid rotation')
        result.append([v/length for v in vector])
    return result


def disc_fit(size, axis):
    """Diameter/width of a disc whose axle is `axis`, from its world AABB.

    Each world extent satisfies s = D*sqrt(1-n^2) + W*|n| for the axle component
    n, so two unknowns are recovered by least squares over the three axes. An
    oblique 45 degree mounting has no axis-aligned extent to read directly.
    """
    a = [math.sqrt(max(0., 1-v*v)) for v in axis]
    b = [abs(v) for v in axis]
    saa = sum(v*v for v in a)
    sab = sum(a[i]*b[i] for i in range(3))
    sbb = sum(v*v for v in b)
    sas = sum(a[i]*size[i] for i in range(3))
    sbs = sum(b[i]*size[i] for i in range(3))
    determinant = saa*sbb-sab*sab
    if abs(determinant) < 1e-12:
        raise ValueError('component extents cannot separate wheel diameter from width')
    return (sbb*sas-sab*sbs)/determinant, (saa*sbs-sab*sas)/determinant


def yaw_matrix(degrees):
    angle = math.radians(degrees)
    cos, sin = math.cos(angle), math.sin(angle)
    return ((cos, -sin, 0.), (sin, cos, 0.), (0., 0., 1.))


def apply(matrix, point):
    return [sum(matrix[i][j]*point[j] for j in range(3)) for i in range(3)]


def body_bounds(components, rotation, translation):
    """Union of component boxes expressed in a body frame.

    The forward-axis yaw is always a multiple of 90 degrees, so rotating the
    corners of each axis-aligned box stays exact rather than conservative.
    """
    low = [math.inf]*3
    high = [-math.inf]*3
    for part in components:
        box = part['bounds_m']
        for mask in range(8):
            corner = [box[(mask >> i) & 1][i] for i in range(3)]
            moved = apply(rotation, corner)
            for i in range(3):
                low[i] = min(low[i], moved[i]+translation[i])
                high[i] = max(high[i], moved[i]+translation[i])
    return [[round(v, 6) for v in low], [round(v, 6) for v in high]]


def gram_determinant(rows):
    """Conditioning of the 3xN drive mixing matrix; zero means a lost degree of freedom.

    Rows are compared at their own scale on purpose: a layout whose yaw row is
    small relative to its translation rows really has weak yaw authority, and
    rescaling each row would hide exactly the degeneracy this has to catch.
    """
    g = [[sum(a[k]*b[k] for k in range(len(a))) for b in rows] for a in rows]
    return (g[0][0]*(g[1][1]*g[2][2]-g[1][2]*g[2][1])
            - g[0][1]*(g[1][0]*g[2][2]-g[1][2]*g[2][0])
            + g[0][2]*(g[1][0]*g[2][1]-g[1][1]*g[2][0]))


def choose_axle_axis(wheels):
    """Pick the shared local axis that yields a drivable layout, with its margin.

    An omni wheel's axle cannot be told from an axis-aligned bounding box alone:
    two in-plane candidates fit the same box. The physically decisive test is
    whether the resulting drive directions retain yaw authority, so the axis is
    chosen by the conditioning of the mixing matrix it implies, not by naming.
    Horizontality is checked separately on the winner, so a cambered axle is
    reported as such instead of silently swapped for another local axis.
    """
    scores = {}
    for axis in range(3):
        axles = [columns(w['transform_mm'])[axis] for w in wheels]
        rows = [[], [], []]
        positions = [centre(w['bounds_m']) for w in wheels]
        scale = sum(math.hypot(p[0], p[1]) for p in positions)/len(positions) or 1.
        for position, axle in zip(positions, axles):
            drive = [-axle[1], axle[0], 0.]
            rows[0].append(drive[0])
            rows[1].append(drive[1])
            rows[2].append((position[0]*drive[1]-position[1]*drive[0])/scale)
        scores[axis] = abs(gram_determinant(rows))
    ranked = sorted(scores, key=lambda a: scores[a], reverse=True)
    best, runner_up = ranked[0], ranked[1]
    return best, scores[best], scores[runner_up]


def parse_teeth(name):
    match = re.match(r'\s*(\d+)T\b', name)
    return int(match.group(1)) if match else None


def axle_neighbours(components, wheel, axle, wheel_centre, radial_tolerance, span):
    """Parts whose centre lies on the wheel's axle line: review candidates only."""
    found = []
    for part in components:
        if part['id'] == wheel['id']:
            continue
        offset = [centre(part['bounds_m'])[i]-wheel_centre[i] for i in range(3)]
        along = sum(offset[i]*axle[i] for i in range(3))
        radial = math.sqrt(max(0., sum(v*v for v in offset)-along*along))
        if radial <= radial_tolerance and abs(along) <= span:
            found.append({'component': part['id'], 'name': part['name'],
                          'along_axle_m': round(along, 6), 'radial_m': round(radial, 6),
                          'teeth': parse_teeth(part['name'])})
    return sorted(found, key=lambda p: abs(p['along_axle_m']))


def gear_evidence(components, wheel_centre, axle, neighbours, pitch_dp):
    """Report a candidate external reduction from a meshing gear pair.

    VEX spur gears of the same pitch mesh when their centre distance equals the
    sum of pitch radii. This is geometric evidence for review; it does not
    confirm the built ratio, the motor cartridge or the drive path.
    """
    driven = [p for p in neighbours if p['teeth']]
    if not driven:
        return None
    wheel_gear = max(driven, key=lambda p: p['teeth'])
    best = None
    inch = 0.0254
    for part in components:
        teeth = parse_teeth(part['name'])
        if not teeth or part['id'] == wheel_gear['component']:
            continue
        gear_centre = centre(next(c for c in components if c['id'] == wheel_gear['component'])['bounds_m'])
        distance = math.dist(centre(part['bounds_m']), gear_centre)
        nominal = (teeth+wheel_gear['teeth'])/(2*pitch_dp)*inch
        error = abs(distance-nominal)
        if error < 1.5e-3 and (best is None or error < best['centre_error_m']):
            best = {'wheel_gear_teeth': wheel_gear['teeth'], 'wheel_gear_component': wheel_gear['component'],
                    'driving_gear_teeth': teeth, 'driving_gear_component': part['id'],
                    'driving_gear_name': part['name'], 'centre_distance_m': round(distance, 6),
                    'meshing_distance_m': round(nominal, 6), 'centre_error_m': round(error, 6),
                    'candidate_external_ratio': round(wheel_gear['teeth']/teeth, 6)}
    return best


def parse_assignments(entries):
    """`--body NAME:1,2,3` into {body: {ids}}, rejecting unknown bodies and overlaps."""
    assignments, claimed = {}, {}
    for entry in entries or ():
        name, _, ids = entry.partition(':')
        if name not in MECHANISM_BODIES:
            raise ValueError('assignable bodies are ' + ', '.join(MECHANISM_BODIES) + f'; got {name!r}')
        members = set()
        for token in ids.split(','):
            token = token.strip()
            if not token:
                continue
            if not token.lstrip('-').isdigit():
                raise ValueError(f'component ids must be integers; got {token!r}')
            identifier = int(token)
            if identifier in claimed:
                raise ValueError(f'component {identifier} is claimed by both {claimed[identifier]} and {name}')
            claimed[identifier] = name
            members.add(identifier)
        if not members:
            raise ValueError(f'body {name} was given no components')
        assignments.setdefault(name, set()).update(members)
    return assignments


def map_assembly(assembly, output, wheel_part, forward, travel_mm=None,
                 pitch_dp=24, axle_radial_tolerance_m=0.004, axle_span_m=0.05, mechanism_bodies=None):
    assembly = Path(assembly).resolve(strict=True)
    output = Path(output).absolute()
    if output.exists():
        raise ValueError('output exists; select a new manifest filename')
    if forward not in AXES:
        raise ValueError('forward axis must be one of ' + ', '.join(AXES))
    manifest = json.loads(assembly.read_text())
    if manifest.get('inventory_only'):
        raise ValueError('inventory-only manifests carry no geometry to map')
    components = manifest['components']
    if not components:
        raise ValueError('manifest has no components')
    wheels = [c for c in components if wheel_part in c['name']]
    checks, fatal = [], []

    def check(name, passed, value, tolerance=None, note=''):
        checks.append({'name': name, 'passed': bool(passed), 'value': value,
                       'tolerance': tolerance, 'note': note})
        if not passed:
            fatal.append(name)

    check('wheel_count', len(wheels) == 4, len(wheels), 4,
          'exactly four drive wheels are required by the X-drive model')
    if len(wheels) != 4:
        raise ValueError(f'wheel part matched {len(wheels)} components; refine --wheel-part')

    up = 2
    axis_index, best_score, runner_up = choose_axle_axis(wheels)
    check('axle_axis_margin', best_score > 1e-3 and best_score > 5*runner_up,
          round(best_score, 9), round(runner_up, 9),
          'chosen axle axis must keep translation and yaw independent by a clear margin')

    axles = [columns(w['transform_mm'])[axis_index] for w in wheels]
    centres = [centre(w['bounds_m']) for w in wheels]
    heights = [c[2] for c in centres]
    mean_height = sum(heights)/4
    check('axles_horizontal', max(abs(a[up]) for a in axles) <= 1e-3,
          round(max(abs(a[up]) for a in axles), 9), 1e-3, 'axle axes must lie in the floor plane')
    check('axles_coplanar', max(abs(h-mean_height) for h in heights) <= 1e-3,
          round(max(abs(h-mean_height) for h in heights), 6), 1e-3,
          'wheel centres must share one height for a flat four-wheel contact patch')

    fits = [disc_fit(extent(w['bounds_m']), a) for w, a in zip(wheels, axles)]
    diameters = [f[0] for f in fits]
    widths = [f[1] for f in fits]
    check('wheel_diameters_agree', max(diameters)-min(diameters) <= 1e-3,
          round(max(diameters)-min(diameters), 6), 1e-3, 'all four wheels must be the same size')
    check('disc_aspect', all(0 < w < d for w, d in zip(widths, diameters)),
          [round(w, 6) for w in widths], [round(d, 6) for d in diameters],
          'wheel width must be smaller than wheel diameter for the chosen axle')

    origin = [sum(c[i] for c in centres)/4 for i in range(3)]
    origin[2] = mean_height
    yaw_deg = {'+Y': 0., '-Y': 180., '+X': 90., '-X': -90.}[forward]
    rotation = yaw_matrix(yaw_deg)
    local = [apply(rotation, [c[i]-origin[i] for i in range(3)]) for c in centres]
    local_axles = [apply(rotation, a) for a in axles]

    order = []
    for role in ROLES:
        want_right = 'right' in role
        want_front = 'front' in role
        matches = [i for i, p in enumerate(local)
                   if (p[0] > 0) == want_right and (p[1] > 0) == want_front]
        order.append(matches[0] if len(matches) == 1 else None)
    check('wheel_quadrants', all(i is not None for i in order), order, None,
          'one wheel must occupy each quadrant of the chassis frame')
    if any(i is None for i in order):
        raise ValueError('wheels do not form one per quadrant; check --forward and the source assembly')

    track = abs(local[order[1]][0]-local[order[0]][0])
    wheelbase = abs(local[order[0]][1]-local[order[2]][1])
    diagonals = [math.dist(local[order[0]][:2], local[order[3]][:2]),
                 math.dist(local[order[1]][:2], local[order[2]][:2])]
    check('layout_diagonals_match', abs(diagonals[0]-diagonals[1]) <= 2e-3,
          round(abs(diagonals[0]-diagonals[1]), 6), 2e-3,
          'a square-mixing X-drive needs equal wheel diagonals')

    radius_bbox = sum(diameters)/8
    if travel_mm:
        radius = travel_mm/1000/(2*math.pi)
        radius_source = f'manufacturer travel {travel_mm} mm per revolution'
        check('rolling_radius_vs_geometry', abs(radius-radius_bbox) <= 1.5e-3,
              round(radius-radius_bbox, 6), 1.5e-3,
              'stated travel must agree with the modelled outer diameter')
    else:
        radius = radius_bbox
        radius_source = 'outer diameter of the CAD mesh bounds (not a measured rolling radius)'

    chassis_translation = [-v for v in apply(rotation, origin)]
    bodies_extra = []
    bodies = [{'name': 'chassis', 'role': 'frame', 'components': [], 'component_count': 0,
               'cad_to_body': {'rotation_deg': [0., 0., yaw_deg],
                               'translation_m': [round(v, 9) for v in chassis_translation]}}]
    drive = []
    for index, role in enumerate(ROLES):
        wheel_index = order[index]
        wheel, axle, position = wheels[wheel_index], local_axles[wheel_index], local[wheel_index]
        angle = math.degrees(math.atan2(axle[0], -axle[1])) % 180.
        neighbours = axle_neighbours(components, wheel, axles[wheel_index], centres[wheel_index],
                                     axle_radial_tolerance_m, axle_span_m)
        drive.append({
            'name': f'wheel{index}', 'role': role, 'components': [wheel['id']],
            'component_count': 1, 'source_name': wheel['name'],
            'position_m': [round(position[0], 6), round(position[1], 6), round(position[2], 6)],
            'axle_axis': [round(v, 6) for v in axle],
            'drive_angle_deg': round(angle, 6),
            'outer_diameter_m': round(diameters[wheel_index], 6),
            'width_m': round(widths[wheel_index], 6),
            'cad_to_body': {'rotation_deg': [0., 0., yaw_deg],
                            'translation_m': [round(-v, 9) for v in apply(rotation, centres[wheel_index])]},
            'bounds_m': body_bounds([wheel], rotation, [-v for v in apply(rotation, centres[wheel_index])]),
            'coaxial_review_candidates': neighbours,
            'external_ratio_evidence': gear_evidence(components, centres[wheel_index],
                                                     axles[wheel_index], neighbours, pitch_dp)})
    check('drive_angles_perpendicular',
          all(abs(math.cos(math.radians(w['drive_angle_deg']))*w['axle_axis'][0]
                  + math.sin(math.radians(w['drive_angle_deg']))*w['axle_axis'][1]) < 1e-6 for w in drive),
          [w['drive_angle_deg'] for w in drive], 1e-6,
          'each drive direction must be perpendicular to its own axle')

    # Mechanism bodies are explicit: CAD cannot say which channel is the moving
    # stage, so the reviewer names the components and the checks confirm the rest.
    assignments = parse_assignments(mechanism_bodies)
    known = {c['id'] for c in components}
    for name, members in assignments.items():
        missing = sorted(members-known)
        if missing:
            raise ValueError(f'body {name} names components absent from the manifest: {missing}')
    assigned = {i for w in drive for i in w['components']}
    overlap = sorted(assigned & {i for members in assignments.values() for i in members})
    if overlap:
        raise ValueError(f'components {overlap} are drive wheels and cannot also be mechanism parts')
    mechanism_ids = {i for members in assignments.values() for i in members}
    for name in sorted(assignments):
        members = sorted(assignments[name])
        parts = [c for c in components if c['id'] in assignments[name]]
        translation = chassis_translation if name != 'claw' else chassis_translation
        bodies_extra.append({
            'name': name, 'role': 'mechanism', 'components': members, 'component_count': len(members),
            'source_names': sorted({c['name'] for c in parts}),
            'cad_to_body': {'rotation_deg': [0., 0., yaw_deg],
                            'translation_m': [round(v, 9) for v in translation]},
            'bounds_m': body_bounds(parts, rotation, translation),
            'note': 'explicitly assigned for review; the mesh keeps chassis-frame coordinates, so the '
                    'profile must place this body where the CAD geometry already sits'})
    chassis = [c['id'] for c in components if c['id'] not in assigned and c['id'] not in mechanism_ids]
    bodies.extend(bodies_extra)
    bodies[0]['components'] = chassis
    bodies[0]['component_count'] = len(chassis)
    bodies[0]['bounds_m'] = body_bounds([c for c in components if c['id'] in set(chassis)],
                                        rotation, chassis_translation)
    bodies.extend(drive)

    floor = mean_height-radius
    lowest = min(c['bounds_m'][0][2] for c in components)
    # How much chassis hardware sits just above the contact plane. A single
    # envelope box would ride on the lowest part of it, so the proxy floor is a
    # reviewed choice and this is the evidence for making it.
    underside = []
    chassis_parts = [c for c in components if c['id'] not in {i for w in drive for i in w['components']}]
    for edge in range(0, 40, 2):
        count = sum(1 for c in chassis_parts
                    if edge/1000 <= c['bounds_m'][0][2]-floor < (edge+2)/1000)
        if count:
            underside.append({'height_above_contact_mm': edge, 'components': count})
    deepest = sorted(chassis_parts, key=lambda c: c['bounds_m'][0][2])[:10]
    below = sorted(({'component': c['id'], 'name': c['name'],
                     'depth_below_wheels_m': round(floor-c['bounds_m'][0][2], 6)}
                    for c in components if c['bounds_m'][0][2] < floor-1e-6),
                   key=lambda p: -p['depth_below_wheels_m'])

    if fatal:
        raise ValueError('mapping checks failed: ' + ', '.join(fatal))

    result = {
        'schema_version': 1,
        'mapper': VERSION,
        'source_assembly': assembly.name,
        'source_file': manifest.get('source_file'),
        'source_sha256': manifest.get('source_sha256'),
        'components_total': len(components),
        'frame': {'forward_axis_in_cad': forward, 'up_axis_in_cad': '+Z',
                  'yaw_deg': yaw_deg, 'origin_in_cad_m': [round(v, 9) for v in origin],
                  'note': 'origin is the mean drive-wheel centre at axle height; forward is an '
                          'explicit reviewed choice, not derived from geometry'},
        'drivetrain': {'type': 'x_drive', 'wheel_count': 4,
                       'rolling_radius_m': round(radius, 6), 'rolling_radius_source': radius_source,
                       'track_m': round(track, 6), 'wheelbase_m': round(wheelbase, 6),
                       'wheel_centre_height_m': round(radius, 6),
                       'note': 'drive angles fix the mixing convention; a 180 degree flip of any '
                               'wheel is a motor reversal setting and cannot be read from CAD'},
        'bodies': bodies,
        'ground_contact': {'wheel_bottom_in_cad_m': round(floor, 6),
                           'chassis_underside_histogram': underside,
                           'lowest_chassis_components': [
                               {'component': c['id'], 'name': c['name'],
                                'height_above_contact_m': round(c['bounds_m'][0][2]-floor, 6)}
                               for c in deepest],
                           'assembly_lowest_in_cad_m': round(lowest, 6),
                           'hardware_below_wheels_m': round(max(0., floor-lowest), 6),
                           'components_below_wheels': below,
                           'note': 'floor height follows the wheels, not the bounding box; parts '
                                   'listed here would intersect the floor at rest'},
        'checks': checks,
        'unmapped': {'mechanism_components': len(chassis),
                     'note': 'every non-wheel component is held rigid on the chassis until its '
                             'mechanism joints are mapped individually'},
        'limitations': [
            'visual body membership only; no mass, centre of mass or inertia is established',
            'coaxial candidates are listed for review and are not assigned to rotating bodies',
            'gear evidence is geometric; cartridge, gearing and motor count need team confirmation',
            'collision geometry is not implied by these bodies',
        ],
    }
    output.write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    print(f'Body manifest: {output}')
    print(f'Mapped 4 drive wheels, {len(chassis)} chassis components, '
          f'rolling radius {radius*1000:.2f} mm, track {track*1000:.1f} mm, wheelbase {wheelbase*1000:.1f} mm')
    print('Drive angles (deg):', ', '.join(f'{b["name"]}={b["drive_angle_deg"]:.1f}' for b in drive))
    if below:
        print(f'WARNING: {len(below)} component(s) reach {max(p["depth_below_wheels_m"] for p in below)*1000:.2f} mm '
              'below the wheel contact plane; review before enabling ground contact')
    return result


def inventory(assembly, text=None, taller_than_mm=None):
    """Browse components so mechanism parts can be identified before assignment."""
    manifest = json.loads(Path(assembly).read_text())
    rows = []
    for part in manifest['components']:
        box = part['bounds_m']
        size = [(box[1][i]-box[0][i])*1000 for i in range(3)]
        name = part['name'].encode('ascii', 'replace').decode().replace('?', '')
        if text is not None and text.lower() not in name.lower():
            continue
        if taller_than_mm is not None and size[2] <= taller_than_mm:
            continue
        rows.append((size[2], part['id'], name.strip(), size, [centre(box)[i]*1000 for i in range(3)]))
    rows.sort(reverse=True)
    print(f'{len(rows)} component(s)')
    for height, identifier, name, size, middle in rows[:80]:
        print(f'  id {identifier:4d}  {name[:44]:46s} size {[round(v) for v in size]} mm  centre {[round(v) for v in middle]} mm')
    if len(rows) > 80:
        print(f'  ... {len(rows)-80} more')
    return rows


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('assembly', type=Path)
    parser.add_argument('output_manifest', type=Path)
    parser.add_argument('--wheel-part', required=True, help='substring identifying the drive wheel part')
    parser.add_argument('--forward', required=True, choices=sorted(AXES), help='robot forward axis in CAD coordinates')
    parser.add_argument('--wheel-travel-mm', type=float, default=None, help='manufacturer travel per wheel revolution')
    parser.add_argument('--gear-pitch-dp', type=float, default=24, help='diametral pitch used for gear mesh evidence')
    parser.add_argument('--body', action='append', default=[], metavar='NAME:IDS',
                        help='assign components to a mechanism body, e.g. --body lift:438,160; may repeat')
    parser.add_argument('--list', metavar='TEXT', default=None,
                        help='list components whose name contains TEXT, with sizes and positions, then exit')
    parser.add_argument('--list-taller-than-mm', type=float, default=None,
                        help='list components spanning more than this height, then exit')
    args = parser.parse_args()
    if args.list is not None or args.list_taller_than_mm is not None:
        inventory(args.assembly, args.list, args.list_taller_than_mm)
    else:
        map_assembly(args.assembly, args.output_manifest, args.wheel_part, args.forward,
                     args.wheel_travel_mm, args.gear_pitch_dp, mechanism_bodies=args.body)
