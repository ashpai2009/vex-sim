#!/usr/bin/env python3
"""Derive a robot's drive gear train from converted CAD and check a profile against it.

    python3 tools/audit-drive-train.py CAD/converted/assembly.json [--profile robot.json]
        [--code-ports LEFT=1,-2,-3 --code-ports RIGHT=8,9,-10] [--json OUT] [--strict]
        [--code-ports LEFT=-3:600,-4:600,-5:200 ...] [--code-wheel-rpm 450]

Reads only the converted assembly (part names, bounds and transforms); no mates and
no Onshape call, so an unmated side is traced the same way as a mated one. VEX parts
are recognised by catalogue name: `NT ... Gear`, `D" ... Wheel`, `V5 Smart Motor`.
Gears are taken to mesh when their axes are parallel, their faces share a plane and
their centre distance is (Na + Nb) / 48 in, the VEX gear pitch, within tolerance.
Parts on one axis line within `--shaft-gap-mm` of each other turn together.

For each drive motor it reports the wheels it reaches, the signed wheel turns per
motor turn, and the software sign that motor needs so a positive command drives
the robot forward, relative to the other motors on its train. That sign assumes
every V5 motor model in the CAD shares one shaft-axis convention, which the
report states. CAD shows how a robot was designed, not how it was built: a match
is evidence about the CAD only, and a mismatch is a question for the team.

A team program's ports can carry the cartridge speed it declares for each motor
(`PORT:RPM`). Those speeds are compared with the CAD motors on each train, and the
wheel speed each would give through the CAD gearing is reported; `--code-wheel-rpm`
checks a drivetrain speed the program states (LemLib's `rpm`). A declared 200 rpm
cannot tell an 11 W motor with a green cartridge from a 5.5 W motor (fixed 200 rpm):
both turn the wheels at the same speed. Code is the team's configuration, not a
measurement of the built robot.
No third-party dependencies.
"""
import argparse
import collections
import json
import math
import re
import sys
from pathlib import Path

PITCH_IN_PER_TOOTH = 1 / 48          # centre distance = (Na + Nb) / 48 in for VEX gears
INCH_MM = 25.4
GEAR = re.compile(r'(\d+)T\b[^"]*Gear', re.I)
WHEEL = re.compile(r'(\d+(?:\.\d+)?)"[^"]*Wheel', re.I)
MOTOR = re.compile(r'V5 Smart Motor', re.I)
CARTRIDGE = {'36:1': 100, '18:1': 200, '6:1': 600}


def clean(name):
    return re.sub(r'[^ -~]', '', name)


def box(part):
    lo, hi = part['bounds_m']
    return [v * 1000 for v in lo], [v * 1000 for v in hi]


def classify(components):
    gears, wheels, motors = [], [], []
    for part in components:
        name = clean(part['name'])
        lo, hi = box(part)
        size = [hi[k] - lo[k] for k in range(3)]
        centre = [(hi[k] + lo[k]) / 2 for k in range(3)]
        entry = {'id': part['id'], 'name': name, 'centre': centre, 'lo': lo, 'hi': hi, 'size': size}
        if MOTOR.search(name):
            power = 5.5 if '5.5W' in name.replace(' ', '') else 11.0
            cartridge = 200 if power == 5.5 else next((rpm for key, rpm in CARTRIDGE.items() if key in name), None)
            motors.append(dict(entry, power_w=power, cartridge_rpm=cartridge, transform=part.get('transform_mm')))
            continue
        # A rotating part's axis is its thin bounding-box direction; tilted parts
        # (no clearly thin direction) are skipped and reported.
        order = sorted(range(3), key=lambda k: size[k])
        axial = size[order[0]] < 0.8 * size[order[1]] and abs(size[order[1]] - size[order[2]]) < 0.1 * size[order[2]]
        match = GEAR.search(name)
        if match and 'Sprocket' not in name:
            gears.append(dict(entry, teeth=int(match[1]), axis=order[0] if axial else None))
        elif WHEEL.search(name) and 'Flex' not in name:
            wheels.append(dict(entry, diameter_in=float(WHEEL.search(name)[1]), axis=order[0] if axial else None))
    return gears, wheels, motors


def perpendicular(part, axis):
    return [part['centre'][k] for k in range(3) if k != axis]


def interval(part, axis):
    return part['lo'][axis], part['hi'][axis]


def shafts(rotating, motors, line_mm, gap_mm):
    """Group coaxial parts into shafts, then attach each motor to the shaft its
    box surrounds and sits beside along the axis."""
    groups = []
    for part in sorted((p for p in rotating if p['axis'] is not None), key=lambda p: interval(p, p['axis'])[0]):
        axis = part['axis']
        for group in groups:
            if group['axis'] != axis:
                continue
            if math.dist(perpendicular(part, axis), group['line']) > line_mm:
                continue
            lo, hi = interval(part, axis)
            if lo - group['hi'] <= gap_mm and group['lo'] - hi <= gap_mm:
                group['members'].append(part)
                group['lo'], group['hi'] = min(group['lo'], lo), max(group['hi'], hi)
                break
        else:
            lo, hi = interval(part, axis)
            groups.append({'axis': axis, 'line': perpendicular(part, axis), 'lo': lo, 'hi': hi,
                           'members': [part], 'motors': []})
    for motor in motors:
        best = None
        for group in groups:
            a = group['axis']
            others = [k for k in range(3) if k != a]
            inside = all(motor['lo'][k] - 0.5 <= group['line'][i] <= motor['hi'][k] + 0.5 for i, k in enumerate(others))
            gap = max(motor['lo'][a] - group['hi'], group['lo'] - motor['hi'][a], 0)
            if inside and gap <= gap_mm and (best is None or gap < best[0]):
                best = (gap, group)
        motor['shaft'] = best[1] if best else None
        if best:
            best[1]['motors'].append(motor)
    return groups


def meshes(gears, groups, tolerance_mm):
    owner = {id(m): g for g in groups for m in g['members']}
    pairs = []
    placed = [g for g in gears if g['axis'] is not None and id(g) in owner]
    for i, a in enumerate(placed):
        for b in placed[i + 1:]:
            if a['axis'] != b['axis'] or owner[id(a)] is owner[id(b)]:
                continue
            axis = a['axis']
            (alo, ahi), (blo, bhi) = interval(a, axis), interval(b, axis)
            if min(ahi, bhi) - max(alo, blo) < -1.0:      # faces must share a plane
                continue
            want = (a['teeth'] + b['teeth']) * PITCH_IN_PER_TOOTH * INCH_MM
            have = math.dist(perpendicular(a, axis), perpendicular(b, axis))
            if abs(have - want) <= tolerance_mm:
                pairs.append((owner[id(a)], a['teeth'], owner[id(b)], b['teeth'], have - want))
    return pairs


def propagate(start, pairs):
    """Signed speed of every reachable shaft per unit speed of `start`, about +axis."""
    speed = {id(start): 1.0}
    links = collections.defaultdict(list)
    for ga, ta, gb, tb, _ in pairs:
        links[id(ga)].append((gb, ta, tb))
        links[id(gb)].append((ga, tb, ta))
    queue = [start]
    while queue:
        group = queue.pop()
        for other, mine, theirs in links[id(group)]:
            value = -speed[id(group)] * mine / theirs
            if id(other) not in speed:
                speed[id(other)] = value
                queue.append(other)
            elif abs(speed[id(other)] - value) > 1e-9:
                speed[id(other)] = math.nan          # a locked loop: two paths disagree
    return speed


def facing(motor, axis):
    """+1 or -1: which way along the global axis the motor model's own shaft axis
    points. Assumes every V5 motor model uses the same local shaft convention."""
    rows = motor.get('transform')
    if not rows:
        return None
    column = max(range(3), key=lambda k: abs(rows[axis][k]))
    return 1 if rows[axis][column] > 0 else -1


def audit(components, profile=None, code_ports=None, line_mm=1.0, gap_mm=30.0, tolerance_mm=1.2,
          code_rpm=None, code_wheel_rpm=None):
    gears, wheels, motors = classify(components)
    groups = shafts(gears + wheels, motors, line_mm, gap_mm)
    pairs = meshes(gears, groups, tolerance_mm)
    owner = {id(m): g for g in groups for m in g['members']}
    floor = min((w['lo'][2] for w in wheels), default=None)
    drive_wheels = [w for w in wheels if floor is not None and w['lo'][2] - floor < 3.0 and id(w) in owner]
    # Trains: wheels connected through meshes, each a set of drive wheels.
    trains = []
    for wheel in drive_wheels:
        if any(wheel in t['wheels'] for t in trains):
            continue
        reach = propagate(owner[id(wheel)], pairs)
        members = [w for w in drive_wheels if id(owner[id(w)]) in reach]
        trains.append({'wheels': members, 'reach': reach, 'motors': []})
    for motor in motors:
        group = motor.get('shaft')
        if group is None:
            continue
        speed = propagate(group, pairs)
        for train in trains:
            ratios = [speed.get(id(owner[id(w)])) for w in train['wheels']]
            if any(r is not None for r in ratios):
                face = facing(motor, group['axis'])
                ratio = next(r for r in ratios if r is not None)
                coupled = all(r is not None and abs(r - ratio) < 1e-9 for r in ratios)
                train['motors'].append({
                    'id': motor['id'], 'name': motor['name'], 'power_w': motor['power_w'],
                    'cartridge_rpm': motor['cartridge_rpm'], 'centre_mm': [round(v, 1) for v in motor['centre']],
                    'wheel_turns_per_motor_turn': ratio, 'all_wheels_coupled': coupled, 'facing': face,
                    'path': gear_path(group, owner[id(train['wheels'][0])], pairs),
                    # Rotation of the motor about its own axis that drives the wheels forward,
                    # relative to the train's first motor (sign of the wheel ratio times facing).
                    'relative_sign': None if face is None or not math.isfinite(ratio) else (1 if ratio * face > 0 else -1)})
    for train in trains:
        if train['motors']:
            first = train['motors'][0]['relative_sign']
            for m in train['motors']:
                if m['relative_sign'] is not None and first is not None:
                    m['relative_sign'] *= first
    report = {'drive_wheels': len(drive_wheels), 'meshes': len(pairs),
              'mesh_errors_mm': [round(p[4], 2) for p in pairs],
              'skipped_tilted_parts': sum(p['axis'] is None for p in gears + wheels),
              'trains': [], 'findings': []}
    for index, train in enumerate(trains):
        axis = train['wheels'][0]['axis']
        side = sum(w['centre'][axis] for w in train['wheels']) / len(train['wheels'])
        diameters = sorted({round(max(w['size']), 1) for w in train['wheels']})
        report['trains'].append({
            'index': index, 'axis': 'xyz'[axis], 'side_mm': round(side, 1),
            'wheels': [{'id': w['id'], 'name': w['name'], 'centre_mm': [round(v, 1) for v in w['centre']]}
                       for w in train['wheels']],
            'wheel_envelope_diameter_mm': diameters, 'motors': train['motors']})
    if len(report['trains']) == 2:
        a, b = report['trains']
        report['track_width_mm'] = round(abs(a['side_mm'] - b['side_mm']), 1)
    check(report, profile, code_ports)
    check_code_speeds(report, code_rpm or {}, code_wheel_rpm)
    return report


def gear_path(start, goal, pairs):
    """The tooth counts from a motor's shaft to one wheel shaft, e.g. 36>48."""
    links = collections.defaultdict(list)
    for ga, ta, gb, tb, _ in pairs:
        links[id(ga)].append((gb, f'{ta}T>{tb}T'))
        links[id(gb)].append((ga, f'{tb}T>{ta}T'))
    seen, queue = {id(start)}, [(start, [])]
    while queue:
        group, path = queue.pop(0)
        if group is goal:
            return ' '.join(path) or 'direct'
        for other, step in links[id(group)]:
            if id(other) not in seen:
                seen.add(id(other))
                queue.append((other, path + [step]))
    return None


def check(report, profile, code_ports):
    find = report['findings']
    for train in report['trains']:
        signs = [m['relative_sign'] for m in train['motors']]
        if signs and None not in signs:
            if len(set(signs)) == 1:
                find.append(f'train {train["index"]}: every motor needs the same software sign (one per side)')
            else:
                find.append(f'train {train["index"]}: motors need mixed software signs {signs}')
        for m in train['motors']:
            if not m['all_wheels_coupled']:
                find.append(f'train {train["index"]}: motor {m["id"]} does not turn every wheel at the same ratio')
    for label, ports in (code_ports or {}).items():
        code = [1 if p > 0 else -1 for p in ports]
        for train in report['trains']:
            need = [m['relative_sign'] for m in train['motors']]
            if len(need) != len(code) or None in need:
                continue
            # Port order is unknown, so compare the counts of each sign up to a global flip.
            counts = sorted([need.count(1), need.count(-1)])
            if counts != sorted([code.count(1), code.count(-1)]):
                find.append(f'code {label} signs {ports} cannot match train {train["index"]} under any port order '
                            f'(CAD needs {need.count(1)}/{need.count(-1)} of each sign)')
            else:
                find.append(f'code {label} signs {ports} are consistent with train {train["index"]} for some port order')
    if not profile:
        return
    by_wheel = collections.defaultdict(list)
    for motor in profile.get('motors', []):
        if motor.get('assignment', '').startswith('wheel'):
            by_wheel[motor['assignment']].append(motor)
    profile_sides = [sorted((m.get('power_w', 11), m.get('cartridge_rpm')) for m in ms) for ms in by_wheel.values()]
    ratio = profile.get('external_ratio')
    for train in report['trains']:
        cad = sorted((m['power_w'], m['cartridge_rpm']) for m in train['motors'])
        if cad not in profile_sides:
            find.append(f'CONTRADICTION train {train["index"]}: CAD drive motors {cad} (W, rpm) but the profile '
                        f'assigns {profile_sides}')
        for m in train['motors']:
            if m['cartridge_rpm'] and math.isfinite(m['wheel_turns_per_motor_turn']):
                wheel_rpm = m['cartridge_rpm'] * abs(m['wheel_turns_per_motor_turn'])
                profile_rpm = profile.get('free_speed_rpm') or max((x.get('cartridge_rpm', 0) for x in profile.get('motors', [])
                                                                    if x.get('assignment', '').startswith('wheel')), default=0)
                if ratio and abs(wheel_rpm - profile_rpm / ratio) > 1:
                    find.append(f'CONTRADICTION motor {m["id"]}: CAD gives {wheel_rpm:.0f} wheel rpm, profile '
                                f'{profile_rpm / ratio:.0f} ({profile_rpm} / external_ratio {ratio})')
    radius = profile.get('wheel_radius_m')
    for train in report['trains']:
        for d in train['wheel_envelope_diameter_mm']:
            if radius and abs(d / 2 - radius * 1000) > 0.5:
                find.append(f'wheel envelope radius {d / 2:.2f} mm differs from profile wheel_radius_m {radius * 1000:.2f} mm')
    if 'track_width_mm' in report and profile.get('wheels'):
        xs = [w['x_m'] for w in profile['wheels']]
        track = (max(xs) - min(xs)) * 1000
        if abs(track - report['track_width_mm']) > 1:
            find.append(f'CONTRADICTION track width: CAD {report["track_width_mm"]} mm, profile {track:.1f} mm')
        else:
            find.append(f'track width {report["track_width_mm"]} mm matches the profile (CAD wheel centres, not measured)')


def check_code_speeds(report, code_rpm, code_wheel_rpm):
    """Compare a program's declared cartridge speeds with each CAD train's motors."""
    find = report['findings']
    for label, rpms in code_rpm.items():
        if None in rpms:
            continue
        for train in report['trains']:
            cad = sorted(m['cartridge_rpm'] for m in train['motors'])
            if None in cad or len(cad) != len(rpms):
                continue
            if sorted(rpms) != cad:
                find.append(f'code {label} cartridge speeds {sorted(rpms)} rpm cannot match train {train["index"]} '
                            f'(CAD motors {cad} rpm)')
                continue
            # Pair each declared speed with the CAD motor of that speed; equal speeds share a ratio.
            wheel = sorted({round(m['cartridge_rpm'] * abs(m['wheel_turns_per_motor_turn']), 3) for m in train['motors']
                            if math.isfinite(m['wheel_turns_per_motor_turn'])})
            kinds = ', '.join(f'{m["power_w"]:g} W {m["cartridge_rpm"]}' for m in sorted(train['motors'],
                              key=lambda m: -m['cartridge_rpm']))
            line = (f'code {label} cartridge speeds {sorted(rpms)} rpm match train {train["index"]} (CAD {kinds} rpm), '
                    f'giving {" / ".join(f"{w:g}" for w in wheel)} wheel rpm through the CAD gearing')
            if any(r == 200 for r in rpms):
                line += '; a declared 200 rpm fits an 11 W green or a 5.5 W motor alike'
            find.append(line)
    if code_wheel_rpm is not None:
        for train in report['trains']:
            speeds = {round(m['cartridge_rpm'] * abs(m['wheel_turns_per_motor_turn']), 3) for m in train['motors']
                      if m['cartridge_rpm'] and math.isfinite(m['wheel_turns_per_motor_turn'])}
            if speeds and all(abs(w - code_wheel_rpm) <= 1 for w in speeds):
                find.append(f'code wheel rpm {code_wheel_rpm:g} matches train {train["index"]} through the CAD gearing')
            elif speeds:
                find.append(f'code wheel rpm {code_wheel_rpm:g} differs from train {train["index"]}: CAD gives '
                            f'{sorted(speeds)} wheel rpm')


def parse_code_ports(items):
    """LABEL=P,P,P or LABEL=P:RPM,P:RPM -> ({label: ports}, {label: rpms or Nones})."""
    ports, rpms = {}, {}
    for item in items:
        label, _, text = item.partition('=')
        ports[label], rpms[label] = [], []
        for field in text.split(','):
            port, _, rpm = field.partition(':')
            ports[label].append(int(port))
            rpms[label].append(int(rpm) if rpm else None)
    return ports, {k: v for k, v in rpms.items() if None not in v}


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('assembly')
    parser.add_argument('--profile')
    parser.add_argument('--code-ports', action='append', default=[], metavar='LABEL=P,P,P',
                        help="a team program's signed drive ports for one side, optionally PORT:RPM")
    parser.add_argument('--code-wheel-rpm', type=float, help="the drivetrain wheel rpm a team program states")
    parser.add_argument('--json')
    parser.add_argument('--strict', action='store_true', help='exit 1 on any CONTRADICTION finding')
    parser.add_argument('--shaft-gap-mm', type=float, default=30.0)
    parser.add_argument('--mesh-tolerance-mm', type=float, default=1.2)
    args = parser.parse_args(argv)
    components = json.loads(Path(args.assembly).read_text())['components']
    profile = json.loads(Path(args.profile).read_text()) if args.profile else None
    code, rpm = parse_code_ports(args.code_ports)
    report = audit(components, profile, code, gap_mm=args.shaft_gap_mm, tolerance_mm=args.mesh_tolerance_mm,
                   code_rpm=rpm, code_wheel_rpm=args.code_wheel_rpm)
    print(f'{report["drive_wheels"]} drive wheels, {report["meshes"]} gear meshes '
          f'(centre-distance error {min(report["mesh_errors_mm"], default=0):+.2f}..{max(report["mesh_errors_mm"], default=0):+.2f} mm), '
          f'{report["skipped_tilted_parts"]} tilted gear/wheel parts not traced')
    for train in report['trains']:
        print(f'\ntrain {train["index"]}: {len(train["wheels"])} wheels at {train["axis"]} = {train["side_mm"]} mm, '
              f'envelope diameter {train["wheel_envelope_diameter_mm"]} mm')
        for m in train['motors']:
            print(f'  motor {m["id"]:>4} {m["power_w"]:>4} W {m["cartridge_rpm"] or "?":>4} rpm at {m["centre_mm"]}: '
                  f'{m["wheel_turns_per_motor_turn"]:+.4f} wheel turns/motor turn via {m["path"]}, '
                  f'facing {m["facing"]:+d}, relative sign {m["relative_sign"]:+d}')
    if 'track_width_mm' in report:
        print(f'\ntrack width (CAD wheel centres) {report["track_width_mm"]} mm')
    print('\nfindings:')
    for line in report['findings']:
        print('  ' + line)
    print('\nAssumes one shaft-axis convention for every V5 motor model in the CAD; CAD is not the built robot.')
    if args.json:
        Path(args.json).write_text(json.dumps(report, indent=1) + '\n')
    return 1 if args.strict and any(f.startswith('CONTRADICTION') for f in report['findings']) else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
