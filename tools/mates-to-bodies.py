#!/usr/bin/env python3
"""Work out what moves, what drives it, and what it is for -- from a mated assembly.

    mates-to-bodies.py PACKAGE [--controls controls.json]

Reads PACKAGE/cad/assembly.json and PACKAGE/cad/mates.json (tools/onshape-assembly.py)
and, if given, the program facts from tools/parse-opcontrol.py. Writes into PACKAGE:

  assignments.json   the body split tools/map-bodies.py reads -- the file a person had
                     to write by hand for a STEP import, here derived from the mates
  proposal.json      drivetrain geometry in the robot's own frame, and the motors found
  setup.json         the setup form, filled in from the CAD, the part masses and the
                     program, with every value's source recorded
  mechanisms.json    the reasoning: each rigid body, each joint, each motor's path to
                     what it drives, the role each mechanism was given and why
  IMPORT_REPORT.md   the same, for a person to read

How it decides, in order, and where each answer comes from:

  rigid bodies   fastened mates, mate groups and fixed parts join parts into one body.
                 A part with no mate at all rides the body it sits inside. Mate types
                 the engine cannot simulate (planar, ball, pin-slot...) are held rigid.
  joints         revolute, slider and cylindrical mates between two different bodies.
                 The tree is grown from the fixed frame. A closed loop that is a
                 parallelogram four-bar keeps its motion by coupling; any other closed
                 loop is reported and cut.
  drivetrain     joints whose moving side carries a wheel part near the floor. All axles
                 parallel is a tank; four at 90 degrees to each other is an X-drive.
                 Wheels tied by gear relations turn together.
  motors         each motor part drives the joint whose axis passes through it; gear,
                 chain and rack relations and meshing VEX gears carry that to what it
                 finally moves, and multiply the ratio on the way.
  roles          a vertical slide is a lift; an unlimited spinner is an intake or roller;
                 a limited hinge is an arm, or a claw when it rides another mechanism.
                 Mate and part names override the shape when they say what a thing is.
  program        drive motors are the ones the program drives from the sticks; each
                 mechanism takes the program motor whose name and buttons fit its role.

Everything decided on weak evidence is listed in the report under "check these".
Nothing is silently defaulted: the setup form marks each such value provisional.
"""
import argparse
import json
import math
import re
from pathlib import Path

VERSION = 'vexsim mates-to-bodies.py v1'

WHEEL = re.compile(r'omni|traction|wheel|mecanum|276-8026|276-3526|276-1497', re.I)
NOT_WHEEL = re.compile(r'flex\s*wheel|flexwheel|217-6451|spacer|insert|hub|pulley|sprocket', re.I)
MOTOR = re.compile(r'smart\s*motor|276-4840|276-4841|v5\s*motor|exp\s*motor|\bmotor\b(?!\s*(mount|plate|cap|screw|guard))', re.I)
CARTRIDGE = [(re.compile(r'(?<!\d)6\s*:\s*1|\b600\s*rpm|blue', re.I), 600),
             (re.compile(r'(?<!\d)18\s*:\s*1|\b200\s*rpm|green', re.I), 200),
             (re.compile(r'(?<!\d)36\s*:\s*1|\b100\s*rpm|red', re.I), 100)]
TEETH = re.compile(r'(\d{1,3})\s*T\b|(\d{1,3})\s*tooth', re.I)
ROLLER_HINT = re.compile(r'flex|roller|intake|conveyor|sprocket|chain|hood|belt', re.I)
ROLE_WORDS = {
    'lift': re.compile(r'lift|elevat|cascade|dr4b|4\s*bar|tower', re.I),
    'claw': re.compile(r'claw|grip|pinch|clamp|grab', re.I),
    'wrist': re.compile(r'wrist|tilt', re.I),
    'arm': re.compile(r'\barm\b|lever|boom', re.I),
    'intake': re.compile(r'intake|roller|conveyor|flex', re.I),
    'wing': re.compile(r'wing|flap', re.I),
    'hood': re.compile(r'hood|flap', re.I),
}
AXES = {'+X': (1, 0, 0), '-X': (-1, 0, 0), '+Y': (0, 1, 0), '-Y': (0, -1, 0), '+Z': (0, 0, 1), '-Z': (0, 0, -1)}


# --------------------------------------------------------------------------- #
# small vector helpers
# --------------------------------------------------------------------------- #
def sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def dot(a, b):
    return sum(a[i] * b[i] for i in range(3))


def cross(a, b):
    return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]


def norm(a):
    return math.sqrt(dot(a, a))


def unit(a):
    n = norm(a)
    return [v / n for v in a] if n > 1e-12 else [0., 0., 0.]


def centre(bounds):
    return [(bounds[0][i] + bounds[1][i]) / 2 for i in range(3)]


def line_distance(point, origin, axis):
    d = sub(point, origin)
    return norm(sub(d, [dot(d, axis) * a for a in axis]))


def box_hits_line(bounds, origin, axis, margin):
    """Does the line through `origin` along `axis` pass through the (grown) box?"""
    low = [bounds[0][i] - margin for i in range(3)]
    high = [bounds[1][i] + margin for i in range(3)]
    t0, t1 = -1e9, 1e9
    for i in range(3):
        if abs(axis[i]) < 1e-12:
            if origin[i] < low[i] or origin[i] > high[i]:
                return False
            continue
        a, b = (low[i] - origin[i]) / axis[i], (high[i] - origin[i]) / axis[i]
        t0, t1 = max(t0, min(a, b)), min(t1, max(a, b))
    return t0 <= t1


def overlap_volume(a, b):
    v = 1.
    for i in range(3):
        v *= max(0., min(a[1][i], b[1][i]) - max(a[0][i], b[0][i]))
    return v


def merge_bounds(boxes):
    return [[min(b[0][i] for b in boxes) for i in range(3)], [max(b[1][i] for b in boxes) for i in range(3)]]


def slug(text):
    words = re.sub(r'[^a-z0-9]+', '_', str(text).lower()).strip('_')
    return words[:32] or 'part'


class Union:
    def __init__(self, items):
        self.parent = {i: i for i in items}

    def find(self, i):
        while self.parent[i] != i:
            self.parent[i] = self.parent[self.parent[i]]
            i = self.parent[i]
        return i

    def join(self, a, b):
        a, b = self.find(a), self.find(b)
        if a != b:
            self.parent[max(a, b)] = min(a, b)


class Report:
    def __init__(self):
        self.lines, self.checks, self.problems = [], [], []
        self.provisional = []   # profile parameters taken from CAD or code, not measured

    def unsure(self, name):
        if name not in self.provisional:
            self.provisional.append(name)

    def say(self, text):
        self.lines.append(text)

    def check(self, text):
        self.checks.append(text)

    def problem(self, text):
        self.problems.append(text)


# --------------------------------------------------------------------------- #
# 1. rigid bodies
# --------------------------------------------------------------------------- #
SIMULATED = ('REVOLUTE', 'SLIDER', 'CYLINDRICAL')


def rigid_groups(components, mates, report):
    ids = [c['id'] for c in components]
    by_id = {c['id']: c for c in components}
    union = Union(ids)
    for mate in mates['mates']:
        for side in mate['sides']:          # a mate naming a whole sub-assembly holds it rigid
            for other in side['components'][1:]:
                union.join(side['components'][0], other)
        if mate['type'] not in SIMULATED:
            if mate['type'] != 'FASTENED':
                report.check(f'mate "{mate["name"]}" is {mate["type"].lower()}, which the simulator cannot '
                             'move; its parts are held rigid together')
            union.join(mate['sides'][0]['components'][0], mate['sides'][1]['components'][0])
    for group in mates.get('mate_groups', []):
        for other in group['components'][1:]:
            union.join(group['components'][0], other)
    fixed = mates.get('fixed_components') or []
    for other in fixed[1:]:
        union.join(fixed[0], other)

    # Anything no joint reaches floats. It rides whichever body it sits inside --
    # a screw in a channel, a spacer on a shaft -- by the most shared volume.
    def groups_now():
        found = {}
        for i in ids:
            found.setdefault(union.find(i), []).append(i)
        return found

    joined = set()
    for mate in mates['mates']:
        if mate['type'] in SIMULATED:
            joined.add(union.find(mate['sides'][0]['components'][0]))
            joined.add(union.find(mate['sides'][1]['components'][0]))
    anchored = set(joined) | ({union.find(fixed[0])} if fixed else set())
    floating = 0
    for _ in range(3):
        groups = groups_now()
        # Only groups joined to something else by a moving mate, or the fixed frame,
        # are real bodies; a group that is only fastened to itself floats.
        mated = {union.find(c) for m in mates['mates'] for s in m['sides'] for c in s['components']}
        loose = [g for g in groups if union.find(g) not in anchored and g not in mated]
        if not loose:
            break
        solid = [g for g in groups if g not in loose]
        if not solid:
            solid = [max(groups, key=lambda g: len(groups[g]))]
            loose = [g for g in loose if g not in solid]
            anchored.add(solid[0])
        solid_bounds = {g: [by_id[c]['bounds_m'] for c in groups[g]] for g in solid}
        for g in loose:
            box = merge_bounds([by_id[c]['bounds_m'] for c in groups[g]])
            best, best_overlap = None, 0.
            for s, boxes in solid_bounds.items():
                shared = sum(overlap_volume(box, b) for b in boxes)
                if shared > best_overlap:
                    best, best_overlap = s, shared
            if best is None:   # touching nothing: nearest body
                here = centre(box)
                best = min(solid, key=lambda s: min(norm(sub(here, centre(b))) for b in solid_bounds[s]))
            union.join(best, g)
            floating += len(groups[g])
    if floating:
        report.say(f'{floating} part(s) had no mate and now ride the body they sit inside')
        if floating > len(ids) * .25:
            report.check(f'{floating} of {len(ids)} parts have no mates at all; the import placed each on '
                         'the body it overlaps most, which is right for screws and spacers and wrong for '
                         'anything meant to move. Mate the moving parts and re-import')
    return groups_now()


# --------------------------------------------------------------------------- #
# 2. joints and the tree
# --------------------------------------------------------------------------- #
PISTON = re.compile(r'pneumatic|cylinder|piston|276-878[0-9]|276-8883', re.I)


def cycle_of(closing, parent, via):
    """The bodies and joints of the loop a leftover joint closes."""
    a, b = closing['groups']
    path_a, g = [], a
    while g is not None:
        path_a.append(g)
        g = parent[g]
    path_b, g = [], b
    while g is not None:
        path_b.append(g)
        g = parent[g]
    common = next(g for g in path_a if g in path_b)
    side_a, side_b = path_a[:path_a.index(common)], path_b[:path_b.index(common)]
    bodies = side_a + side_b + [common]
    joints = [via[g] for g in side_a + side_b if via[g] is not None] + [closing]
    return bodies, joints, side_a, side_b, common


def fold_pistons(groups, joints, mates, root, by_id, report):
    """A piston pinned into what it pushes closes a loop the engine cannot build.

    Keep the motion that matters -- the hinge the piston swings -- and let the barrel
    and rod ride the bodies they are pinned to. Returns the merged groups and the
    joint ids that a piston drives."""
    piston_groups = {g for g, members in groups.items() if any(PISTON.search(by_id[c]['name']) for c in members)}
    if not piston_groups:
        return groups, set(), set()
    parent, via, _, loops = grow_tree(groups, joints, root, Report())
    merge, driven, quiet = {}, set(), set()
    for closing in loops:
        bodies, cycle, _, _, _ = cycle_of(closing, parent, via)
        pistons = [g for g in bodies if g in piston_groups]
        if not pistons:
            continue
        plain = [g for g in bodies if g not in piston_groups]
        swung = [j for j in cycle if j['kind'] == 'hinge' and all(g in plain for g in j['groups'])]
        if len(swung) != 1:
            report.check(f'a piston closes a loop through "{closing["name"]}" but which hinge it swings is not '
                         'clear; the loop was cut and the piston does nothing')
            continue
        pending_merge = {}
        for g in pistons:
            # Ride the non-piston body it is pinned to; failing that, the frame side.
            neighbours = [j['groups'][1] if j['groups'][0] == g else j['groups'][0]
                          for j in cycle if g in j['groups']]
            host = next((n for n in neighbours if n in plain), None)
            if host is None:
                host = next((n for n in neighbours if n != g), None)
            if host is None:
                report.check(f'a piston group in the loop through "{closing["name"]}" has no other '
                             'body to ride; its CAD loop needs review')
                pending_merge = None
                break
            pending_merge[g] = host
        if pending_merge is None:
            continue
        merge.update(pending_merge)
        driven.add(swung[0]['id'])
        quiet.update(j['id'] for j in cycle if j['id'] != swung[0]['id'])
        report.say(f'a piston swings "{swung[0]["name"]}"; its barrel and rod ride the parts they are pinned to')
    # Pistons outside any loop push their own rod: the slide itself is the mechanism.
    for joint in joints:
        if joint['kind'] == 'slide' and joint['id'] not in quiet and any(g in piston_groups for g in joint['groups']):
            driven.add(joint['id'])
            report.say(f'piston slide "{joint["name"]}" drives what is fastened to its rod')
    def final(g):
        while g in merge:
            g = merge[g]
        return g
    merged = {}
    for g, members in groups.items():
        merged.setdefault(final(g), []).extend(members)
    return merged, driven, quiet


def build_joints(groups, mates, report, quiet=()):
    owner = {c: g for g, members in groups.items() for c in members}
    joints = []
    for mate in mates['mates']:
        if mate['type'] not in SIMULATED:
            continue
        a, b = owner[mate['sides'][0]['components'][0]], owner[mate['sides'][1]['components'][0]]
        if a == b:
            if mate['id'] not in quiet:
                report.check(f'mate "{mate["name"]}" joins two parts that other mates already hold rigid '
                             'together, so it cannot move; ignored')
            continue
        if mate['type'] == 'CYLINDRICAL':
            report.check(f'mate "{mate["name"]}" is cylindrical; it is simulated as a hinge and its '
                         'sliding freedom is dropped')
        joints.append({'mate': mate, 'id': mate['id'], 'name': mate['name'],
                       'kind': 'slide' if mate['type'] == 'SLIDER' else 'hinge',
                       'groups': (a, b), 'origin': mate['origin_m'], 'axis': unit(mate['axis']),
                       'limits': mate.get('limits'), 'offset': mate.get('offset')})
    return joints


def grow_tree(groups, joints, root, report):
    """BFS from the root body. Returns parent-of, the joint that attaches each body, and
    the joints left over, which close loops."""
    parent, via, order = {root: None}, {root: None}, [root]
    adjacency = {}
    for joint in joints:
        a, b = joint['groups']
        adjacency.setdefault(a, []).append((b, joint))
        adjacency.setdefault(b, []).append((a, joint))
    queue, used = [root], set()
    while queue:
        g = queue.pop(0)
        for other, joint in sorted(adjacency.get(g, []), key=lambda item: item[1]['id']):
            if other in parent:
                continue
            parent[other], via[other] = g, joint
            used.add(joint['id'])
            order.append(other)
            queue.append(other)
    loops = [j for j in joints if j['id'] not in used]
    unreached = [g for g in groups if g not in parent]
    for g in unreached:
        report.problem(f'a body of {len(groups[g])} part(s) is joined to the robot by no chain of mates; '
                       'it was held to the frame')
        parent[g], via[g] = root, None
        order.append(g)
    return parent, via, order, loops


# --------------------------------------------------------------------------- #
# 3. transmission
# --------------------------------------------------------------------------- #
def teeth_of(name):
    match = TEETH.search(name or '')
    if not match:
        return None
    value = int(match.group(1) or match.group(2))
    return value if 6 <= value <= 120 else None


def radial_size(bounds, axis):
    """Half the part's extent across the axis: a gear's or wheel's outer radius."""
    extents = [bounds[1][i] - bounds[0][i] for i in range(3)]
    across = [e for i, e in enumerate(extents) if abs(axis[i]) < .7]
    return max(across) / 2 if across else max(extents) / 2


def transmission_edges(joints, groups, components, mates, report):
    """(joint a, joint b, ratio b/a in native units, evidence) for every coupling found."""
    by_id = {c['id']: c for c in components}
    by_mate = {j['id']: j for j in joints}
    edges = []
    for relation in mates.get('relations', []):
        if len(relation['mates']) != 2:
            continue
        first, second = by_mate.get(relation['mates'][0]), by_mate.get(relation['mates'][1])
        if first is None or second is None:
            report.check(f'relation "{relation["name"]}" ties a mate that is not a simulated joint; ignored')
            continue
        # As onshape-to-robot reads them: the second mate follows the first, turning the
        # other way unless the relation is reversed.
        sign = 1. if relation.get('reverse') else -1.
        if relation['type'] in ('GEAR', 'LINEAR'):
            ratio = relation.get('ratio')
            if ratio is None:
                report.check(f'relation "{relation["name"]}" states no ratio; taken as 1')
                ratio = 1.
            edges.append((first['id'], second['id'], sign * ratio, f'{relation["type"].lower()} relation "{relation["name"]}"'))
        elif relation['type'] in ('RACK_AND_PINION', 'SCREW'):
            hinge, slide = (first, second) if first['kind'] == 'hinge' else (second, first)
            value = relation.get('length_m') or relation.get('ratio')
            if value is None or hinge['kind'] != 'hinge' or slide['kind'] != 'slide':
                report.check(f'relation "{relation["name"]}" could not be read as a rack or screw; ignored')
                continue
            if relation['type'] == 'SCREW':
                per_radian = value / (2 * math.pi)
                how = 'screw pitch'
            else:
                # Onshape does not say in its API whether this length is the pinion's
                # radius, its diameter or its travel per turn. The pinion is in the CAD,
                # so pick the reading that matches its size, and say which was used.
                pinion = max((radial_size(by_id[c]['bounds_m'], hinge['axis']) for c in groups[hinge['groups'][1]]),
                             default=None)
                readings = {'pitch radius': value, 'pitch diameter': value / 2, 'travel per turn': value / (2 * math.pi)}
                how = min(readings, key=lambda k: abs(readings[k] - pinion)) if pinion else 'pitch radius'
                per_radian = readings[how]
                report.check(f'rack relation "{relation["name"]}": its {value*1000:.1f} mm was read as the '
                             f'{how}, which matches the {pinion*1000 if pinion else 0:.1f} mm pinion; confirm the lift '
                             'travel per motor turn on the robot')
            edges.append((hinge['id'], slide['id'], sign * per_radian, f'{relation["type"].lower()} relation "{relation["name"]}"'))

    # Meshing VEX gears on parallel axles (24 diametral pitch: pitch radius T/48 in).
    geared = []
    for joint in joints:
        for g in joint['groups']:
            for c in groups[g]:
                teeth = teeth_of(by_id[c]['name'])
                if teeth and 'sprocket' not in by_id[c]['name'].lower():
                    geared.append((joint, g, c, teeth))
    related = {(a, b) for a, b, _, _ in edges} | {(b, a) for a, b, _, _ in edges}
    for i in range(len(geared)):
        for k in range(i + 1, len(geared)):
            (ja, ga, ca, ta), (jb, gb, cb, tb) = geared[i], geared[k]
            if ja['id'] == jb['id'] or ga == gb or (ja['id'], jb['id']) in related:
                continue
            if ja['kind'] != 'hinge' or jb['kind'] != 'hinge' or abs(abs(dot(ja['axis'], jb['axis'])) - 1) > .01:
                continue
            # Each gear must actually turn with its own joint's moving side.
            if ga != ja['groups'][1] or gb != jb['groups'][1]:
                continue
            pa, pb = centre(by_id[ca]['bounds_m']), centre(by_id[cb]['bounds_m'])
            gap = norm(sub(sub(pa, pb), [dot(sub(pa, pb), ja['axis']) * v for v in ja['axis']]))
            pitch = (ta + tb) / 48 * .0254
            if abs(gap - pitch) < .03 * pitch and abs(dot(sub(pa, pb), ja['axis'])) < .01:
                direction = 1. if dot(ja['axis'], jb['axis']) > 0 else -1.
                edges.append((ja['id'], jb['id'], -direction * ta / tb, f'{ta}T meshes {tb}T'))
                related |= {(ja['id'], jb['id']), (jb['id'], ja['id'])}
    return edges


def find_motors(components, groups, joints, report):
    owner = {c: g for g, members in groups.items() for c in members}
    motors = []
    for c in components:
        if not MOTOR.search(c['name']) or WHEEL.search(c['name']):
            continue
        extents = [c['bounds_m'][1][i] - c['bounds_m'][0][i] for i in range(3)]
        if max(extents) > .12 or max(extents) < .02:   # not a V5 motor's size: a plate or a sticker
            continue
        cartridge = next((rpm for pattern, rpm in CARTRIDGE if pattern.search(c['name'])), None)
        here = centre(c['bounds_m'])
        # The joint whose axle passes through the motor, on a body the motor is not part of.
        candidates = []
        for joint in joints:
            if joint['kind'] != 'hinge' or owner[c['id']] not in joint['groups']:
                continue
            if box_hits_line(c['bounds_m'], joint['origin'], joint['axis'], .004):
                candidates.append((line_distance(here, joint['origin'], joint['axis']), joint))
        driven = min(candidates, key=lambda item: item[0])[1] if candidates else None
        motors.append({'component': c['id'], 'name': c['name'], 'cartridge_rpm': cartridge,
                       'centre_m': here, 'joint': driven['id'] if driven else None})
        if driven is None:
            report.check(f'motor part {c["id"]} ("{c["name"]}") has no mated axle passing through it, so what '
                         'it drives is unknown; mate its output shaft with a revolute')
    return motors


def propagate(start, edges):
    """Every joint reachable from `start`, with its ratio to it (native units)."""
    reach, queue = {start: 1.}, [start]
    while queue:
        at = queue.pop(0)
        for a, b, ratio, _ in edges:
            if a == at and b not in reach:
                reach[b] = reach[at] * ratio
                queue.append(b)
            elif b == at and a not in reach and ratio:
                reach[a] = reach[at] / ratio
                queue.append(a)
    return reach


# --------------------------------------------------------------------------- #
# 4. the robot frame
# --------------------------------------------------------------------------- #
def axis_name(vector):
    for name, v in AXES.items():
        if dot(v, vector) > .99:
            return name
    return None


def choose_frame(wheels, bounds, cues, report):
    """Up and forward, as signed CAD axes. Up is where the wheels are not; forward is
    toward the mechanisms that reach out, failing which Onshape's front view."""
    axles = [w['axis'] for w in wheels]
    ups = []
    for name, v in AXES.items():
        if all(abs(dot(v, a)) < .1 for a in axles):
            # How far above the wheel centres the robot reaches along this direction.
            wheel_level = sum(dot(v, w['origin']) for w in wheels) / len(wheels)
            extent = max(dot(v, bounds[0]), dot(v, bounds[1])) - wheel_level
            ups.append((extent, name))
    if not ups:
        report.problem('the wheel axles are not all horizontal in any one CAD axis; square the robot '
                       'to the assembly axes and re-import')
        return '+Y', '+Z'
    up = max(ups)[1]
    if up != '+Z':
        report.check(f'the robot stands along {up} in its CAD, taken from where the wheels sit')
    up_v = AXES[up]
    options = [n for n, v in AXES.items() if abs(dot(v, up_v)) < .1]
    tank = all(abs(abs(dot(axles[0], a)) - 1) < .02 for a in axles)
    if tank:
        options = [n for n in options if abs(dot(AXES[n], axles[0])) < .1]
    else:
        # An X-drive faces along a frame axis, between its two axle directions.
        options = [n for n in options if all(abs(abs(dot(AXES[n], a)) - math.sqrt(.5)) < .05 for a in axles)] or options
    middle = centre(bounds)
    scored = []
    for name in options:
        v = AXES[name]
        score = sum(weight * dot(sub(point, middle), v) for point, weight in cues)
        scored.append((score, name))
    scored.sort(reverse=True)
    if cues and len(scored) > 1 and scored[0][0] > scored[1][0] + 1e-3:
        forward = scored[0][1]
        report.say(f'forward is {forward} in the CAD: the mechanisms that reach out (intake, claw) sit that way')
    else:
        forward = '-Y' if '-Y' in options else options[0]
        report.check(f'which way the robot faces could not be read from its mechanisms; taken as {forward}, '
                     'Onshape\'s front view. If it drives backwards, set frame.forward_axis_in_cad in setup.json')
    report.check(f'the robot faces {forward} and stands along {up} in the CAD; if forward is wrong the robot '
                 'drives backwards and its left and right swap')
    return forward, up


def to_robot(forward, up, vector):
    f, u = AXES[forward], AXES[up]
    right = cross(f, u)
    return [dot(right, vector), dot(f, vector), dot(u, vector)]


# --------------------------------------------------------------------------- #
# 5. program matching
# --------------------------------------------------------------------------- #
DRIVE_NAME = re.compile(r'left|right|drive|dt\b|chassis|base|\bl[fmb]\b|\br[fmb]\b|front|back|rear', re.I)
LEFT_NAME = re.compile(r'left|^l[_a-z]?|_l\b|\bl[fmb0-9]', re.I)
RIGHT_NAME = re.compile(r'right|^r[_a-z]?|_r\b|\br[fmb0-9]', re.I)


def drive_side(motor):
    name = motor['name']
    if motor.get('drive_side') in ('left', 'right'):
        return motor['drive_side']
    if re.search(r'left', name, re.I):
        return 'left'
    if re.search(r'right', name, re.I):
        return 'right'
    if LEFT_NAME.search(name) and not RIGHT_NAME.search(name):
        return 'left'
    if RIGHT_NAME.search(name) and not LEFT_NAME.search(name):
        return 'right'
    return None


def split_program(controls, report):
    """Program motors into drive (by side) and mechanism motors."""
    motors = (controls or {}).get('motors', [])
    bound = {b['motor'] for b in (controls or {}).get('bindings', [])}
    drive, mechanism = {'left': [], 'right': [], None: []}, []
    for motor in motors:
        is_drive = motor.get('drive_side') or (motor['name'] not in bound and DRIVE_NAME.search(motor['name']))
        if motor['name'] in bound and not motor.get('drive_side'):
            is_drive = False
        if is_drive:
            drive[drive_side(motor)].append(motor)
        else:
            mechanism.append(motor)
    if drive[None]:
        report.check('drive motors whose side could not be read from the program: '
                     + ', '.join(m['name'] for m in drive[None]))
    return drive, mechanism


def match_mechanisms(mechanisms, program_motors, report):
    """Pair each driven mechanism with the program motor(s) that fit it best."""
    pairs, taken = {}, set()
    scored = []
    for mech in mechanisms:
        for motor in program_motors:
            name = motor['name'].lower()
            score = 0.
            for word in [mech['role'], mech['body']] + mech['hints']:
                if word and (word.lower() in name or name in word.lower()):
                    score += 3
                pattern = ROLE_WORDS.get(word)
                if pattern and pattern.search(name):
                    score += 2
            if mech.get('cartridge_rpm') and motor.get('free_rpm') == mech['cartridge_rpm']:
                score += 1
            if len(motor.get('ports', [])) == mech['motor_count']:
                score += .5
            scored.append((score, mech['body'], motor['name']))
    score_of = {(body, name): score for score, body, name in scored}
    for score, body, name in sorted(scored, reverse=True):
        if body in pairs or name in taken or score <= 0:
            continue
        # A pairing is only as good as what separated it from the next one. Equal
        # scores mean the sort order decided, which is not evidence; a pairing with
        # no name match rests on a cartridge or a motor count alone.
        rival_motors = sorted(other for (b, other), s in score_of.items()
                              if b == body and other != name and other not in taken and s == score)
        rival_bodies = sorted(other for (other, n), s in score_of.items()
                              if n == name and other != body and other not in pairs and s == score)
        pairs[body] = name
        taken.add(name)
        if rival_motors or rival_bodies:
            alternatives = [f'motor "{m}"' for m in rival_motors] + [f'mechanism {b}' for b in rival_bodies]
            report.check(f'{body} was paired with program motor "{name}" by a tie-break: '
                         f'{" and ".join(alternatives)} fit equally well, and nothing in the names or cartridges '
                         'tells them apart. Press its button in the simulator and watch which body moves; set '
                         f'mechanisms.{body}.motor in setup.json if it is wrong')
            report.unsure(f'bodies.{body}.motor')
        elif score < 2:
            report.check(f'{body} was paired with program motor "{name}" on its cartridge or motor count '
                         'only, not its name; confirm which motor drives it')
            report.unsure(f'bodies.{body}.motor')
    left = [m for m in mechanisms if m['body'] not in pairs]
    spare = [m for m in program_motors if m['name'] not in taken]
    # One left of each: that is the only pairing possible.
    if len(left) == 1 and len(spare) == 1:
        pairs[left[0]['body']] = spare[0]['name']
        report.check(f'{left[0]["body"]} was paired with program motor "{spare[0]["name"]}" because it was the '
                     'only one left, not because anything named it')
        report.unsure(f'bodies.{left[0]["body"]}.motor')
    else:
        for mech in left:
            report.problem(f'{mech["body"]} ({mech["role"]}) could not be matched to a motor in your program; '
                           f'set mechanisms.{mech["body"]}.motor in setup.json to its variable name')
    # The CAD's motor part and the program can name different cartridges. The profile
    # takes the program's, because that is what the code was tuned against, but which
    # one is installed is a fact about the robot that neither file settles.
    mech_by = {m['body']: m for m in mechanisms}
    motor_by = {m['name']: m for m in program_motors}
    colour = {100: 'red', 200: 'green', 600: 'blue'}
    for body, name in pairs.items():
        cad, program = mech_by[body].get('cartridge_rpm'), motor_by[name].get('free_rpm')
        if cad and program and cad != program:
            report.check(f'{body}: the CAD motor part is a {cad} rpm ({colour.get(cad, "?")}) cartridge but the '
                         f'program declares "{name}" as {program} rpm ({colour.get(program, "?")}); the profile '
                         'uses the program\'s cartridge. Check the cartridge actually installed')
            report.unsure(f'bodies.{body}.cartridge_rpm')
    return pairs


# --------------------------------------------------------------------------- #
# the whole pass
# --------------------------------------------------------------------------- #
def analyse(package, controls=None):
    package = Path(package)
    assembly = json.loads((package / 'cad' / 'assembly.json').read_text())
    mates = json.loads((package / 'cad' / 'mates.json').read_text())
    components = assembly['components']
    by_id = {c['id']: c for c in components}
    report = Report()
    report.say(f'{len(components)} parts, {len(mates["mates"])} mates, {len(mates.get("relations", []))} relations')
    for problem in mates.get('problems', []):
        report.check(problem)

    if mates.get('mass_source') and 'shared by part volume' in mates['mass_source']:
        report.check(f'part masses are {mates["mass_source"]}, so each mechanism\'s mass is an estimate. '
                     'Weigh any mechanism whose mass matters and put it in setup.json')
    groups = rigid_groups(components, mates, report)
    joints = build_joints(groups, mates, report)
    masses = {int(k): v for k, v in (mates.get('mass_properties') or {}).items()}

    def group_mass(g):
        return sum(masses[c]['mass_kg'] for c in groups[g] if c in masses)

    # --- drive wheels -----------------------------------------------------------
    wheels = []
    for joint in joints:
        if joint['kind'] != 'hinge':
            continue
        for index, g in enumerate(joint['groups']):
            parts = [by_id[c] for c in groups[g]]
            named = [p for p in parts if WHEEL.search(p['name']) and not NOT_WHEEL.search(p['name'])]
            if named:
                radius = max(radial_size(p['bounds_m'], joint['axis']) for p in named)
                wheels.append({'joint': joint, 'group': g, 'frame_group': joint['groups'][1 - index],
                               'radius': radius, 'origin': joint['origin'], 'axis': joint['axis'],
                               'name': named[0]['name']})
                break
    frame_votes = {}
    for w in wheels:
        frame_votes[w['frame_group']] = frame_votes.get(w['frame_group'], 0) + 1
    fixed = mates.get('fixed_components') or []
    owner = {c: g for g, members in groups.items() for c in members}
    if fixed:
        root = owner[fixed[0]]
    elif frame_votes:
        root = max(frame_votes, key=frame_votes.get)
        report.check('no part is fixed in the assembly, so the frame is the body the wheels hang from')
    else:
        root = max(groups, key=lambda g: len(groups[g]))
        report.check('no fixed part and no wheels found: the largest body was taken as the frame')

    root_member = groups[root][0]
    for w in wheels:
        w['member'], w['frame_member'] = groups[w['group']][0], groups[w['frame_group']][0]
    groups, piston_joints, quiet = fold_pistons(groups, joints, mates, root, by_id, report)
    if piston_joints:
        # Rebuild on the merged bodies. Mate ids are stable, so everything found so far
        # is re-pointed by id and by member part rather than by object.
        joints = build_joints(groups, mates, Report(), quiet)
        owner = {c: g for g, members in groups.items() for c in members}
        root = owner[root_member]
        by_jid = {j['id']: j for j in joints}
        for w in wheels:
            w['joint'] = by_jid[w['joint']['id']]
            w['group'], w['frame_group'] = owner[w['member']], owner[w['frame_member']]
    parent, via, order, loops = grow_tree(groups, joints, root, report)
    edges = transmission_edges(joints, groups, components, mates, report)

    # Closed loops: a parallelogram four-bar keeps its motion as couplings.
    couplings = []   # (child group, joint the child's joint follows, ratio)
    for closing in loops:
        if closing['id'] in quiet:
            continue
        a, b = closing['groups']
        path_a, g = [], a
        while g is not None:
            path_a.append(g)
            g = parent[g]
        path_b, g = [], b
        while g is not None:
            path_b.append(g)
            g = parent[g]
        common = next(g for g in path_a if g in path_b)
        cycle_joints = [via[g] for g in path_a[:path_a.index(common)]] + [via[g] for g in path_b[:path_b.index(common)]]
        cycle_joints = [j for j in cycle_joints if j is not None] + [closing]
        pivots = [j['origin'] for j in cycle_joints]
        hinges = len(cycle_joints) == 4 and all(j['kind'] == 'hinge' for j in cycle_joints) and \
            all(abs(abs(dot(cycle_joints[0]['axis'], j['axis'])) - 1) < .02 for j in cycle_joints)
        if hinges and len(path_a[:path_a.index(common)]) + len(path_b[:path_b.index(common)]) == 3:
            # ground=common. The branch of length 1 is bar B; the branch of length 2 is
            # bar A then the coupler. Opposite sides of a parallelogram are equal.
            long_branch = path_a if len(path_a[:path_a.index(common)]) == 2 else path_b
            short_branch = path_b if long_branch is path_a else path_a
            coupler, bar_a, bar_b = long_branch[0], long_branch[1], short_branch[0]
            ja, jc, jb = via[bar_a], via[coupler], via[bar_b]
            sides = [norm(sub(ja['origin'], jb['origin'])), norm(sub(jc['origin'], closing['origin'])),
                     norm(sub(ja['origin'], jc['origin'])), norm(sub(jb['origin'], closing['origin']))]
            if abs(sides[0] - sides[1]) < .005 and abs(sides[2] - sides[3]) < .005:
                s_ab = 1. if dot(ja['axis'], jb['axis']) > 0 else -1.
                s_ac = 1. if dot(ja['axis'], jc['axis']) > 0 else -1.
                couplings.append((bar_b, ja['id'], s_ab))
                couplings.append((coupler, ja['id'], -s_ac))
                report.say(f'four-bar closed by "{closing["name"]}" is a parallelogram: its second bar follows '
                           f'"{ja["name"]}" and its coupler stays level')
                continue
        report.check(f'mate "{closing["name"]}" closes a loop that is not a parallelogram four-bar; the simulator '
                     'cannot close it, so it was cut and the mechanism may move more freely than the real one')

    # --- motors and what they drive ---------------------------------------------
    motors = find_motors(components, groups, joints, report)
    wheel_ids = {w['joint']['id'] for w in wheels}
    body_of_joint = {via[g]['id']: g for g in order if via[g] is not None}
    driven = {}   # primary joint id -> {'motors': [...], 'ratio_per_motor_rad': ..}
    for motor in motors:
        if motor['joint'] is None:
            continue
        reach = propagate(motor['joint'], edges)
        targets = [j for j in reach if j in wheel_ids]
        if targets:
            motor['drives'] = 'drivetrain'
            motor['wheel_ratio'] = reach[targets[0]]
            continue
        # The mechanism a motor serves is the heaviest thing its drive train reaches;
        # sprockets and gear shafts on the way are followers of it.
        target = max(reach, key=lambda j: group_mass(body_of_joint[j]) if j in body_of_joint else 0)
        motor['drives'] = target
        motor['ratio'] = reach[target]      # target units per motor radian
        driven.setdefault(target, []).append(motor)

    for jid in piston_joints:
        driven.setdefault(jid, [])
    # --- the frame, then each moving body ---------------------------------------
    bounds = assembly['bounds_m']
    cues = []
    for target, motor_list in driven.items():
        g = body_of_joint.get(target)
        if g is None:
            continue
        joint = via[g]
        spins = joint['kind'] == 'hinge' and not joint['limits']
        cues.append((centre(merge_bounds([by_id[c]['bounds_m'] for c in groups[g]])), 2. if spins else 1.))
    forward, up = choose_frame(wheels, bounds, cues, report) if wheels else ('+Y', '+Z')
    if not wheels:
        report.problem('no drive wheels found: a wheel is a part named like "Omni-Directional Wheel" on a '
                       'revolute mate to the frame')

    # Drivetrain layout, in the robot frame.
    drivetrain = None
    if wheels:
        axles = [w['axis'] for w in wheels]
        tank = all(abs(abs(dot(axles[0], a)) - 1) < .02 for a in axles)
        placed = []
        middle = [sum(w['origin'][i] for w in wheels) / len(wheels) for i in range(3)]
        for w in wheels:
            p = to_robot(forward, up, sub(w['origin'], middle))
            axle = to_robot(forward, up, w['axis'])
            drive = math.degrees(math.atan2(axle[1], axle[0])) + 90
            drive = ((drive + 180) % 360) - 180
            if tank:
                drive = 90. if abs(drive - 90) < 45 or abs(drive + 270) < 45 else -90.
                drive = 90.   # every tank wheel rolls fore-aft; which way a motor turns it is wiring
            placed.append({'w': w, 'x': p[0], 'y': p[1], 'z': p[2], 'drive': round(drive % 180 if not tank else drive, 3)})
        if tank:
            placed.sort(key=lambda q: (0 if q['x'] < 0 else 1, -q['y']))
            layout = 'tank'
        elif len(placed) == 4:
            placed.sort(key=lambda q: (0 if q['y'] > 0 else 1, 0 if q['x'] < 0 else 1))
            layout = 'x_drive'
        else:
            layout = None
            report.problem(f'{len(placed)} wheels on {len({round(math.degrees(math.atan2(a[1], a[0])) % 180) for a in axles})} '
                           'axle directions: neither a tank (all parallel) nor a four-wheel X-drive')
        index_of = {id(q['w']): i for i, q in enumerate(placed)}
        # Wheels tied by relations turn together; failing that, a tank side with fewer
        # motors than wheels must be chained, because a wheel with no motor and no chain
        # is dead weight nobody builds.
        wheel_edges = {}
        for a, b, ratio, why in edges:
            if a in wheel_ids and b in wheel_ids and abs(abs(ratio) - 1) < .02:
                wheel_edges.setdefault(a, []).append(b)
                wheel_edges.setdefault(b, []).append(a)
        joint_to_index = {q['w']['joint']['id']: i for i, q in enumerate(placed)}
        coupled = [-1] * len(placed)
        seen = set()
        for i, q in enumerate(placed):
            if i in seen:
                continue
            chain, queue = [i], [q['w']['joint']['id']]
            seen.add(i)
            while queue:
                at = queue.pop()
                for other in wheel_edges.get(at, []):
                    k = joint_to_index[other]
                    if k not in seen:
                        seen.add(k)
                        chain.append(k)
                        queue.append(other)
            for k in chain[1:]:
                coupled[k] = chain[0]
        drive_motor_parts = [m for m in motors if m.get('drives') == 'drivetrain']
        if layout == 'tank' and all(c < 0 for c in coupled):
            for side in (0, 1):
                members = [i for i, q in enumerate(placed) if (q['x'] < 0) == (side == 0)]
                side_motors = [m for m in drive_motor_parts
                               if (to_robot(forward, up, sub(m['centre_m'], middle))[0] < 0) == (side == 0)]
                if len(side_motors) < len(members) and len(members) > 1:
                    for k in members[1:]:
                        coupled[k] = members[0]
                    report.check(f'the {"left" if side == 0 else "right"} side has {len(members)} wheels and '
                                 f'{len(side_motors)} motor(s) in the CAD and no relation says how they connect; '
                                 'they were chained together. Add gear relations between wheel mates to state it')
        ratios = [abs(m['wheel_ratio']) for m in drive_motor_parts if m.get('wheel_ratio')]
        external = round(1 / (sum(ratios) / len(ratios)), 4) if ratios else None
        cartridges = {m['cartridge_rpm'] for m in drive_motor_parts if m['cartridge_rpm']}
        drivetrain = {
            'count': len(placed), 'layout': layout,
            'wheel_radius_m': round(sum(w['radius'] for w in wheels) / len(wheels), 5),
            'centres_m': [q['w']['origin'] for q in placed], 'axles': [q['w']['axis'] for q in placed],
            'wheels_robot': [{'x_m': round(q['x'], 5), 'y_m': round(q['y'], 5), 'drive_angle_deg': q['drive'],
                              **({'coupled_to': coupled[i]} if coupled[i] >= 0 else {})}
                             for i, q in enumerate(placed)],
            'wheel_height_m': round(sum(q['z'] for q in placed) / len(placed), 5),
            'motors_in_cad': len(drive_motor_parts),
            'external_ratio': external, 'cartridge_rpm': cartridges.pop() if len(cartridges) == 1 else None,
            'ordered': True}
        report.say(f'drivetrain: {layout or "unrecognised"}, {len(placed)} wheels of radius '
                   f'{drivetrain["wheel_radius_m"]*1000:.1f} mm, {len(drive_motor_parts)} drive motor(s) in the CAD'
                   + (f', {external:g}:1 external reduction' if external else ''))

    # --- roles and names ----------------------------------------------------------
    names_taken = {'chassis', 'field'} | {f'wheel{i}' for i in range(8)}
    body_name = {root: 'chassis'}
    for i, q in enumerate(placed if wheels else []):
        body_name[q['w']['group']] = f'wheel{i}'
    roles, hints_of = {}, {}
    follows = {}   # group -> (joint id followed, ratio)
    for child, joint_id, ratio in couplings:
        follows[child] = (joint_id, ratio)
    targets = set(driven)
    for a, b, ratio, why in edges:      # followers of a driven joint ride its motors
        for driven_id in list(targets):
            reach = propagate(driven_id, edges)
            for j in (a, b):
                if j in reach and j != driven_id and j in body_of_joint and body_of_joint[j] not in follows:
                    follows[body_of_joint[j]] = (driven_id, reach[j])   # follower per leader, native units

    # A follower tied to a joint of the other kind (a sprocket to a lift slide), or at a
    # ratio outside what a joint coupling holds stiffly, is fused to the body it is
    # mounted on. It stops turning on screen; the mechanism it serves moves correctly.
    # A constraint at 50 rad per metre is soft enough that the lift it feeds sags.
    kind_of = {j['id']: j['kind'] for j in joints}
    for g, (leader, ratio) in list(follows.items()):
        if via.get(g) is None:
            continue
        if kind_of.get(leader) != via[g]['kind'] or not (.05 <= abs(ratio) <= 20):
            host = parent[g]
            groups[host] = groups[host] + groups.pop(g)
            order.remove(g)
            for other in list(parent):
                if parent[other] == g:
                    parent[other] = host
            del follows[g]
            report.say(f'"{via[g]["name"]}" only passes motion on (x{ratio:.3g} of what it drives); it rides '
                       f'its mount rather than turning on screen')

    def role_for(g):
        joint = via[g]
        text = ' '.join([joint['name']] + [by_id[c]['name'] for c in groups[g]])
        hints = [w for w, pattern in ROLE_WORDS.items() if pattern.search(joint['name'])]
        up_v = AXES[up]
        if hints:
            return hints[0], hints
        if joint['kind'] == 'slide':
            return ('lift' if abs(dot(joint['axis'], up_v)) > .7 else 'extender'), hints
        spins = not joint['limits'] or (joint['limits']['max'] - joint['limits']['min']) > 2 * math.pi - .01
        if spins:
            return ('intake' if ROLLER_HINT.search(text) else 'roller'), hints
        rides = parent.get(g) not in (root, None)
        mass = group_mass(g)
        return ('claw' if rides and mass < .6 else 'arm'), hints

    for g in order:
        if g in body_name or via[g] is None:
            continue
        role, hints = role_for(g)
        if g in follows:
            # A follower is part of the mechanism it follows, not a mechanism of its own.
            leader = body_of_joint.get(follows[g][0])
            role = f'{roles.get(leader, "mechanism")} linkage' if leader in roles else 'linkage'
            hints = []
        roles[g], hints_of[g] = role, hints
        base = slug(via[g]['name']) if not re.match(r'^(revolute|slider|cylindrical|fastened)\s*\d*$', via[g]['name'], re.I) \
            else (f'{body_name[body_of_joint[follows[g][0]]]}_link' if g in follows and body_of_joint.get(follows[g][0]) in body_name
                  else role)
        if base in ('part',) or re.match(r'^[a-z]?\d+$', base):
            base = role
        name, n = base, 2
        while name in names_taken:
            name, n = f'{base}{n}', n + 1
        names_taken.add(name)
        body_name[g] = name

    # --- program ------------------------------------------------------------------
    drive_program, mech_program = split_program(controls, report) if controls else ({'left': [], 'right': [], None: []}, [])
    mechanism_list = []
    for target, motor_parts in driven.items():
        g = body_of_joint.get(target)
        if g is None:
            continue
        cartridges = {m['cartridge_rpm'] for m in motor_parts if m['cartridge_rpm']}
        mechanism_list.append({'body': body_name[g], 'role': roles.get(g, 'mechanism'), 'hints': hints_of.get(g, []),
                               'motor_count': len(motor_parts), 'pneumatic': target in piston_joints,
                               'cartridge_rpm': cartridges.pop() if len(cartridges) == 1 else None})
    pairs = match_mechanisms([m for m in mechanism_list if not m['pneumatic']], mech_program, report) if controls else {}
    piston_pairs = match_mechanisms([m for m in mechanism_list if m['pneumatic']],
                                    [dict(p, ports=[]) for p in (controls or {}).get('pistons', [])], report) \
        if controls else {}

    # --- write the assignment file ----------------------------------------------
    bodies_out = []
    travel_from_mates = []   # bodies whose min/max are the CAD's mate limits
    for g in order:
        name = body_name.get(g)
        if name is None:
            continue
        entry = {'name': name, 'components': sorted(groups[g])}
        if name == 'chassis':
            entry['joint'] = 'fixed'
        elif name.startswith('wheel') and name[5:].isdigit() and g in [q['w']['group'] for q in placed]:
            entry['joint'] = 'builtin'
        else:
            joint = via[g]
            parent_group = parent[g]
            # Wheels are engine bodies with no manifest tree under them; anything that
            # hangs off a wheel rides the frame instead.
            parent_name = body_name.get(parent_group, 'chassis')
            if parent_name.startswith('wheel'):
                parent_name = 'chassis'
            axis = joint['axis'] if joint['groups'][1] == g else [-v for v in joint['axis']]
            limits = joint['limits']
            offset = joint['offset'] or 0.
            if joint['groups'][1] != g and limits:
                limits = {'min': -limits['max'], 'max': -limits['min'], 'unit': limits['unit']}
                offset = -offset
            entry.update({'parent': parent_name, 'joint': joint['kind'], 'axis': [round(v, 6) for v in axis],
                          'pivot_m': [round(v, 6) for v in joint['origin']], '_mate': joint['name'],
                          '_role': roles.get(g)})
            if limits:
                scale = 180 / math.pi if joint['kind'] == 'hinge' else 1.
                lo, hi = (limits['min'] - offset) * scale, (limits['max'] - offset) * scale
                if joint['offset'] is None and not (lo <= 0 <= hi):
                    report.check(f'{name}: its limits {lo:.3g}..{hi:.3g} do not include the pose the CAD is in, '
                                 'and Onshape did not say where the mate currently sits; check its travel')
                lo, hi = min(lo, 0.), max(hi, 0.)
                entry.update({'min': round(lo, 4), 'max': round(hi, 4), 'start': 0})
                travel_from_mates.append(name)
            elif joint['kind'] == 'hinge':
                entry.update({'min': -360, 'max': 360, 'start': 0, 'hold': False})
            else:
                report.problem(f'{name}: slider mate "{joint["name"]}" has no limits, and a slide with no stop '
                               'runs off its rails; turn on the mate\'s limits in Onshape')
                entry.update({'min': 0, 'max': .1, 'start': 0})
            if g in follows:
                followed_id, ratio = follows[g]
                followed = body_name.get(body_of_joint.get(followed_id))
                if followed and followed != name:
                    entry['linked_to'] = followed
                    entry['link_ratio'] = round(ratio, 6)
            target = next((t for t in driven if body_of_joint.get(t) == g), None)
            if target is not None and target in piston_joints:
                entry.update({'command': name, 'actuator': 'pneumatic'})
                entry.pop('hold', None)
                if 'min' not in entry or entry['max'] - entry['min'] < 1e-6:
                    report.problem(f'{name}: the piston swings it, but its mate has no limits; turn on the limits '
                                   'of the mate a piston pushes so the stroke has two ends')
            elif target is not None:
                motor_parts = driven[target]
                ratio = abs(motor_parts[0]['ratio'])
                per_rev = ratio * (1 if joint['kind'] == 'hinge' else 2 * math.pi)
                entry.update({'command': name, 'output_per_motor_rev': round(per_rev, 6),
                              'motors': len(motor_parts)})
                if all(m['joint'] == target for m in motor_parts):
                    # No relation and no meshing gear between motor and joint: the motor
                    # sits on the joint's own axle, which says nothing about a reduction
                    # the CAD does not model (a gear pair left unmated, a sprocket set).
                    report.check(f'{name}: its motor sits on the joint\'s own axis, so it was taken as 1:1 '
                                 f'(output_per_motor_rev {per_rev:g}); count the teeth on the way, or turn the '
                                 'motor one revolution and measure the output')
                    report.unsure(f'bodies.{name}.output_per_motor_rev')
                rpm = motor_parts[0]['cartridge_rpm']
                if rpm:
                    entry['cartridge_rpm'] = rpm
        bodies_out.append(entry)
    # A driven body must not also follow another joint.
    for entry in bodies_out:
        if entry.get('command') and entry.get('linked_to'):
            del entry['linked_to'], entry['link_ratio']
    # A follower's travel is its leader's, scaled: a four-bar's second bar sweeps what
    # the driven bar sweeps. Its own mate usually has no limits at all.
    by_name = {entry['name']: entry for entry in bodies_out}
    for entry in bodies_out:
        leader = by_name.get(entry.get('linked_to'))
        if leader and leader.get('hold', True) and 'min' in leader:
            ends = sorted([leader['min'] * entry['link_ratio'], leader['max'] * entry['link_ratio']])
            if entry['joint'] == 'hinge' and leader['joint'] == 'slide':
                ends = [math.degrees(v) for v in ends]
            elif entry['joint'] == 'slide' and leader['joint'] == 'hinge':
                ends = [math.radians(v) for v in ends]
            entry.update({'min': round(ends[0], 4), 'max': round(ends[1], 4), 'start': 0})
            entry.pop('hold', None)
            if leader['name'] in travel_from_mates and entry['name'] not in travel_from_mates:
                travel_from_mates.append(entry['name'])
    # Mate limits are where the CAD designer put the stops, which is not where the
    # built robot's hard stops, zip ties and cable slack actually stop it.
    if travel_from_mates:
        report.check(f'joint travel of {", ".join(travel_from_mates)} is copied from the Onshape mate limits, '
                     'the CAD designer\'s stops rather than measured ones; measure each joint\'s real stops and '
                     'edit min/max in assignments.json, then re-import with --rebuild')
        for name in travel_from_mates:
            report.unsure(f'bodies.{name}.travel')

    assignments = {'_tool': VERSION, '_note': 'derived from Onshape mates; edit and re-run map-bodies.py to change',
                   'bodies': bodies_out}

    # --- setup form ---------------------------------------------------------------
    total_mass = sum(v['mass_kg'] for v in masses.values())
    massless = [c for c in components if c['id'] not in masses]
    mechanisms_form = {}
    for entry in bodies_out:
        if entry.get('joint') in ('hinge', 'slide'):
            form = {}
            if entry['name'] in pairs:
                form['motor'] = pairs[entry['name']]
            if entry['name'] in piston_pairs:
                form['piston'] = piston_pairs[entry['name']]
            group = next(g for g, n in body_name.items() if n == entry['name'])
            mass = group_mass(group)
            if mass > 0 and len(massless) < len(components) * .2:
                form['mass_kg'] = round(mass, 4)
                if 'shared by part volume' in (mates.get('mass_source') or ''):
                    report.unsure(f'bodies.{entry["name"]}.mass_kg')
            mechanisms_form[entry['name']] = form
    setup = {
        '_tool': VERSION,
        'name': 'Imported from Onshape (not calibrated)',
        'mass_kg': round(total_mass, 3) if masses and len(massless) < len(components) * .2 else None,
        'frame': {'forward_axis_in_cad': forward, 'up_axis_in_cad': up},
        'drivetrain': {'type': drivetrain['layout'] if drivetrain else None,
                       'cartridge': {600: 'blue', 200: 'green', 100: 'red'}.get((drivetrain or {}).get('cartridge_rpm')),
                       'external_ratio': (drivetrain or {}).get('external_ratio')},
        'mechanisms': mechanisms_form,
    }
    if setup['mass_kg'] is not None:
        # Onshape's sum is only as right as the CAD: a part needs a material to weigh
        # anything, and the battery, wires, screws and zip ties are usually not modelled.
        report.check(f'the robot\'s mass {setup["mass_kg"]:g} kg is Onshape\'s sum of part masses, not a weighing; '
                     'parts without a material and unmodelled battery, wires and screws are missing from it. '
                     'Weigh the robot with its battery and re-import with --mass-kg')
        report.unsure('mass_kg')
    if massless:
        report.check(f'{len(massless)} part(s) have no material in Onshape, so no mass'
                     + ('; the total mass and each mechanism\'s mass are provisional' if len(massless) >= len(components) * .2 else
                        '; they are left out of the masses'))
    if drivetrain:
        drive_side_names = {side: [m['name'] for m in drive_program[side]] for side in ('left', 'right')}
        if controls:
            setup['drivetrain']['left_motors'] = drive_side_names['left']
            setup['drivetrain']['right_motors'] = drive_side_names['right']
        if drivetrain['layout'] == 'tank' and controls and not (drive_side_names['left'] and drive_side_names['right']):
            report.problem('the program\'s drive motors could not be split into left and right; set '
                           'drivetrain.left_motors and right_motors in setup.json')

    handlers = sorted(body_name[g] for g, role in roles.items()
                      if g in body_name and role.split()[0] in ('intake', 'roller', 'claw'))
    if handlers:
        # A role is a name read from mates and part names. It moves the body; it does
        # not give it game-piece behaviour, which no mate states.
        report.check(f'{", ".join(handlers)}: the role names only say what the body is likely for. Game-piece '
                     'handling (gripping, feeding, the 1516X Pin/Cup behaviour) is not inferred from mates; '
                     'an imported roller or claw moves pieces by contact alone, so compare it with the real robot')
    setup['provisional'] = list(report.provisional)
    setup['_provisional_note'] = ('values taken from the CAD or the program without a measurement; the simulator '
                                  'prints them as NOT MEASURED. Remove a name once you have checked it on the robot, '
                                  'then re-import with --rebuild')

    proposal = {'schema_version': 1, 'tool': VERSION, 'source_file': assembly.get('source_file'),
                'reviewed': False, 'drivetrain': drivetrain,
                'motors': motors, 'pivot_candidates': [],
                'envelope_m': [abs(v) for v in to_robot(forward, up, [bounds[1][i] - bounds[0][i] for i in range(3)])]}
    reasoning = {'tool': VERSION, 'frame': {'forward': forward, 'up': up},
                 'bodies': [{'name': body_name.get(g), 'parts': len(groups[g]), 'mass_kg': round(group_mass(g), 4),
                             'parent': body_name.get(parent.get(g)), 'mate': via[g]['name'] if via[g] else None,
                             'role': roles.get(g)} for g in order if g in body_name],
                 'motors': motors, 'transmission': [{'from': a, 'to': b, 'ratio': r, 'evidence': why} for a, b, r, why in edges],
                 'program_pairs': dict(pairs, **piston_pairs), 'checks': report.checks, 'problems': report.problems}
    return {'assignments': assignments, 'proposal': proposal, 'setup': setup, 'reasoning': reasoning,
            'report': report, 'body_name': body_name}


def write_report(path, result, controls):
    report = result['report']
    lines = ['# Import report', '', f'Generated by `{VERSION}` from Onshape mates.', '']
    lines += ['## What was found', ''] + [f'- {line}' for line in report.lines] + ['']
    lines += ['## Bodies', '', '| body | role | joint | parts | mass | driven by |', '|---|---|---|---|---|---|']
    pairs = result['reasoning']['program_pairs']
    for entry in result['assignments']['bodies']:
        mass = next((b['mass_kg'] for b in result['reasoning']['bodies'] if b['name'] == entry['name']), 0)
        travel = ''
        if entry.get('joint') in ('hinge', 'slide'):
            unit_text = '°' if entry['joint'] == 'hinge' else ' m'
            travel = f' {entry["min"]:g}..{entry["max"]:g}{unit_text}' if entry.get('hold', True) else ' free spin'
        driver = pairs.get(entry['name'], '')
        if driver and f'bodies.{entry["name"]}.motor' in report.provisional:
            driver += ' (unconfirmed)'
        if entry.get('command') and not driver:
            driver = f'{entry.get("motors", "?")} motor(s), program name unknown'
        if entry.get('linked_to'):
            driver = f'follows {entry["linked_to"]} × {entry["link_ratio"]:g}'
        lines.append(f'| {entry["name"]} | {entry.get("_role") or ""} | {entry.get("joint")}{travel} | '
                     f'{len(entry["components"])} | {mass:.2f} kg | {driver} |')
    lines += ['']
    if report.problems:
        lines += ['## Must fix before it can run', ''] + [f'- {p}' for p in report.problems] + ['']
    if report.checks:
        lines += ['## Check these', '', 'Decided on the evidence available; worth a look.', ''] + \
                 [f'- {c}' for c in report.checks] + ['']
    Path(path).write_text('\n'.join(lines) + '\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('package', type=Path)
    parser.add_argument('--controls', type=Path, help='controls.json from parse-opcontrol.py')
    args = parser.parse_args()
    controls = json.loads(args.controls.read_text()) if args.controls else None
    result = analyse(args.package, controls)
    for name in ('assignments', 'proposal', 'setup'):
        (args.package / f'{name}.json').write_text(json.dumps(result[name], indent=1) + '\n')
    (args.package / 'mechanisms.json').write_text(json.dumps(result['reasoning'], indent=1) + '\n')
    write_report(args.package / 'IMPORT_REPORT.md', result, controls)
    report = result['report']
    print('\n'.join(report.lines))
    for entry in result['assignments']['bodies']:
        if entry.get('joint') in ('hinge', 'slide'):
            print(f'  {entry["name"]:<14} {entry.get("_role") or "":<9} {entry["joint"]:<6} '
                  f'parent {entry["parent"]}' + (', piston' if entry.get('actuator') == 'pneumatic' else
                                              f', driven x{entry["motors"]}' if entry.get('command') else '')
                  + (f', follows {entry["linked_to"]}' if entry.get('linked_to') else ''))
    if report.checks:
        print(f'\n{len(report.checks)} thing(s) to check are listed in IMPORT_REPORT.md')
    for problem in report.problems:
        print(f'  must fix: {problem}')
    return 1 if report.problems else 0


if __name__ == '__main__':
    raise SystemExit(main())
