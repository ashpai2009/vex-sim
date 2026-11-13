#!/usr/bin/env python3
"""Assign every CAD component to exactly one body, and record how each body moves.

tools/map-assembly.py already splits a converted assembly into a chassis and four
wheels and proves that split covers every component once. That is as far as a
drivetrain needs to go. A robot with mechanisms needs more: which components rise
with the lift, which turn with the wrist, which spin on a roller shaft, and for
each of those a joint -- parent, axis, pivot, travel, gear ratio, rest pose.

This tool does that assignment and writes the manifest the rest of the import
pipeline reads. It does not invent the assignment. The decisions come from an
assignment file you fill in and review; what this tool contributes is:

  - exhaustiveness: every component lands in exactly one body, and the counts are
    proved rather than asserted
  - evidence: each assignment says which rule placed it and how confident that is
  - doubt: a component that straddles a region boundary, or sits far from the body
    it was assigned to, is reported for review instead of being quietly kept
  - motion: the manifest is replayed through several poses of every joint, and a
    component that disappears, duplicates, floats free or jumps is a failure

Run --template to write an assignment file, fill it in, then run again to build
the manifest. --verify re-runs the proofs against an existing manifest.
"""
import argparse
import json
import math
import re
from pathlib import Path

VERSION = 'vexsim map-bodies.py v1'
INVISIBLE = re.compile(r'[​-‏‪-‮⁦-⁩]')
# A component centre this far outside a body's stated region still counts as
# inside it, and one this far inside still counts as doubtful. Both are half a
# VEX hole pitch: closer than that and the CAD itself cannot tell you which
# structural member a spacer belongs to.
BOUNDARY_M = .00635


def clean(name):
    return INVISIBLE.sub('', name).strip()


def centre(component):
    low, high = component['bounds_m']
    return [(low[i] + high[i]) / 2 for i in range(3)]


def extent(component):
    low, high = component['bounds_m']
    return [high[i] - low[i] for i in range(3)]


def box_volume(component):
    return max(1e-12, math.prod(max(e, 1e-4) for e in extent(component)))


def load_assembly(path):
    if not Path(path).exists():
        raise SystemExit(f'{path} does not exist. Point this at the assembly.json that '
                         'tools/convert-step.py wrote, inside the package.')
    try:
        data = json.loads(Path(path).read_text())
    except json.JSONDecodeError as error:
        raise SystemExit(f'{path} is not valid JSON ({error}); reconvert it rather than editing it')
    components = data.get('components')
    if not components:
        raise SystemExit(f'{path}: no components; is this a converted assembly.json?')
    seen = set()
    for c in components:
        if 'id' not in c or 'bounds_m' not in c:
            raise SystemExit(f'{path}: a component has no id or bounds_m; reconvert with tools/convert-step.py')
        # Ids are how every later file refers back to a part. Two components sharing
        # one would silently collapse into a single entry here and the manifest would
        # be short by exactly the parts nobody would think to look for.
        if c['id'] in seen:
            raise SystemExit(f'{path}: component id {c["id"]} appears more than once. Ids are how '
                             'the body manifest, the packed meshes and the profile all refer to '
                             'the same part, so they have to be unique; reconvert the assembly.')
        seen.add(c['id'])
        low, high = c['bounds_m']
        if any(h < l for l, h in zip(low, high)):
            raise SystemExit(f'{path}: component {c["id"]} has inverted bounds; reconvert the assembly')
        span = max(h - l for l, h in zip(low, high))
        # A converted assembly is in metres. A robot part a hundred metres across is
        # millimetres that were never converted, and every downstream measurement
        # would be wrong by a thousand while still looking self-consistent.
        if span > 100:
            raise SystemExit(f'{path}: component {c["id"]} is {span:.0f} across. This file is '
                             'supposed to be in metres; that looks like millimetres, so the '
                             'conversion set the wrong units.')
    return data, components


# --------------------------------------------------------------------------- #
# assignment
# --------------------------------------------------------------------------- #
def inside(point, region, slack=0.):
    low, high = region['min_m'], region['max_m']
    return all(low[i] - slack <= point[i] <= high[i] + slack for i in range(3))


def straddles(component, region):
    """True when the component's own box crosses the region boundary.

    This is the honest uncertainty signal. A bolt whose centre is 1 mm inside the
    lift's region but whose head reaches 10 mm into the chassis is a decision a
    person has to make, and a mapper that silently rounds it either way is the
    reason imported robots come apart the first time a mechanism moves.
    """
    low, high = component['bounds_m']
    return inside(centre(component), region, BOUNDARY_M) and not (
        inside(low, region) and inside(high, region))


BODY_KEYS = {'name', 'parent', 'joint', 'axis', 'pivot_m', 'rest_rotation_deg', 'min', 'max',
             'start', 'command', 'motors', 'cartridge_rpm', 'output_per_motor_rev', 'efficiency',
             'actuator', 'pneumatic_force',
             'damping', 'hold', 'linked_to', 'link_ratio', 'pivot_from_proposal', 'region',
             'components', 'name_patterns', 'continuous'}


def validate_spec(spec, components, report):
    """Everything the assignment file can get wrong before any geometry is read.

    Checked here rather than deeper in, because a typo in a body name or a
    component id that does not exist produces a manifest that is internally
    consistent and describes a different robot than the one in the CAD.
    """
    if not isinstance(spec, dict) or not isinstance(spec.get('bodies'), list):
        raise SystemExit('the assignment file needs a "bodies" array')
    bodies = spec['bodies']
    ids = {c['id'] for c in components}
    names = set()
    for body in bodies:
        name = body.get('name')
        if not name or not isinstance(name, str):
            report.problem('every body needs a name')
            continue
        if name in names:
            report.problem(f'two bodies are both called "{name}"; names are how everything '
                           'downstream refers to them, so they have to be unique')
        names.add(name)
        for key in body:
            if not key.startswith('_') and key not in BODY_KEYS:
                report.problem(f'{name}: unknown key "{key}". Prefix a note with _ or correct '
                               'the spelling; a key nothing reads is a setting that silently '
                               'does nothing')
        missing = [i for i in body.get('components', []) if i not in ids]
        if missing:
            report.problem(f'{name} lists component(s) {missing[:8]} that this assembly does not '
                           'contain; the assignment file and the CAD have drifted apart')
    if 'chassis' not in names:
        report.problem('the assignment file needs a chassis body; every robot has a frame, and '
                       'it is where anything no other body claims ends up')
    for body in bodies:
        parent = body.get('parent', 'chassis')
        if parent != 'chassis' and parent not in names:
            report.problem(f'{body.get("name")} is parented to "{parent}", which is not a body in '
                           'this file')
    # A loop is caught here rather than where the tree is walked, so it reads as a
    # refusal about the assignment file and not as a crash inside a motion proof.
    for body in bodies:
        seen, cursor = set(), body.get('name')
        while cursor and cursor != 'chassis':
            if cursor in seen:
                report.problem(f'the parent chain through "{cursor}" loops back on itself; '
                               'a body cannot be carried by something it carries')
                break
            seen.add(cursor)
            nxt = next((b for b in bodies if b.get('name') == cursor), None)
            if nxt is None:
                break
            cursor = nxt.get('parent', 'chassis')
    for entry in spec.get('exclude', []) or []:
        reason = (entry.get('reason') or '').strip()
        if len(reason) < 10:
            report.problem('every exclusion needs a reason of its own, in words: an excluded '
                           'component is one a person decided is not part of the robot, and a '
                           'year from now the reason is the only thing that explains the gap')
        missing = [i for i in entry.get('components', []) if i not in ids]
        if missing:
            report.problem(f'exclusion lists component(s) {missing[:8]} that this assembly does '
                           'not contain')


def resolve(components, spec, report):
    """One body per component, with the rule that chose it recorded beside it."""
    assignment = {}
    excluded = {}
    bodies = spec['bodies']

    # 0. Exclusions come first and are absolute. A component excluded here is not
    #    part of the robot at all -- a shipping brace, a piece of field that came
    #    along in the export, a duplicate body. It is recorded with its reason
    #    rather than dropped, so the count still adds up to the whole assembly.
    for entry in spec.get('exclude', []) or []:
        reason = (entry.get('reason') or '').strip()
        for identifier in entry.get('components', []):
            excluded[identifier] = reason
        for pattern in entry.get('name_patterns', []) or []:
            matcher = re.compile(pattern)
            matched = 0
            for c in components:
                if matcher.search(clean(c['name'])):
                    excluded[c['id']] = reason
                    matched += 1
            if not matched:
                report.problem(f'exclusion pattern /{pattern}/ matched nothing')

    # 1. Explicit ids win over everything else. They are the reviewer's own decisions.
    for body in bodies:
        for identifier in body.get('components', []):
            if identifier in excluded:
                report.problem(f'component {identifier} is both excluded and assigned to '
                               f'{body["name"]}; decide which')
                continue
            if identifier in assignment:
                report.problem(f'component {identifier} is listed explicitly under both '
                               f'{assignment[identifier][0]} and {body["name"]}')
                continue
            assignment[identifier] = (body['name'], 'explicit', 'certain',
                                      'listed by id in the assignment file')

    # 2. Names. A pattern is a decision too, but a broader one, so a pattern that
    #    matches nothing is reported: it is almost always a typo, and a silent
    #    no-op pattern leaves parts on the chassis that were meant to move.
    for body in bodies:
        for pattern in body.get('name_patterns', []):
            matcher = re.compile(pattern)
            matched = 0
            for c in components:
                if c['id'] in assignment or c['id'] in excluded:
                    continue
                if not matcher.search(clean(c['name'])):
                    continue
                assignment[c['id']] = (body['name'], 'name_pattern', 'certain',
                                       f'name matches /{pattern}/')
                matched += 1
            if not matched:
                report.problem(f'name pattern /{pattern}/ on body {body["name"]} matched nothing')

    # 3. Regions. Geometry, so this is where doubt lives.
    for body in bodies:
        region = body.get('region')
        if not region:
            continue
        for c in components:
            if c['id'] in assignment or c['id'] in excluded:
                continue
            if straddles(c, region):
                assignment[c['id']] = (body['name'], 'region', 'review',
                                       'the part crosses this body\'s region boundary')
            elif inside(centre(c), region):
                assignment[c['id']] = (body['name'], 'region', 'certain',
                                       'wholly inside this body\'s region')

    # 4. Whatever is left is frame. A leftover that sits close to a moving body is
    #    doubtful in the same way and for the same reason.
    for c in components:
        if c['id'] in assignment or c['id'] in excluded:
            continue
        near = [body['name'] for body in bodies
                if body.get('region') and inside(centre(c), body['region'], 4 * BOUNDARY_M)]
        if near:
            assignment[c['id']] = ('chassis', 'leftover', 'review',
                                   'left on the frame but sits within 25 mm of ' + ', '.join(near))
        else:
            assignment[c['id']] = ('chassis', 'leftover', 'certain',
                                   'no moving body claims it')
    return assignment, excluded


# --------------------------------------------------------------------------- #
# joints
# --------------------------------------------------------------------------- #
def pivot_from_proposal(proposal, ids):
    for candidate in (proposal or {}).get('pivot_candidates') or []:
        if sorted(candidate['component_ids']) == sorted(ids):
            return candidate
    return None


# The chassis and up to eight drive wheels (a tank base has six or eight).
BUILTIN_BODIES = ('chassis',) + tuple(f'wheel{i}' for i in range(8))


def build_joint(body, proposal, report):
    """The joint record, with every value's source named."""
    name = body['name']
    joint = {'joint': body.get('joint', 'fixed'), 'parent': body.get('parent', 'chassis')}
    sources = {}
    # `builtin` says: the engine already has this body and already moves it. A drive
    # wheel is the case that matters -- it spins because the drivetrain spins it, and
    # what the manifest is for is saying which CAD components ride on it so the mesh
    # packer can put its geometry on the body that turns. Calling that "fixed" would
    # be a lie in the one file whose job is to be exact.
    if joint['joint'] == 'builtin':
        if name not in BUILTIN_BODIES:
            report.problem(f'{name}: only {", ".join(BUILTIN_BODIES)} are built-in bodies; a '
                           'mechanism of your own is a hinge or a slide')
        joint.update({'axis': [0, 0, 1], 'pivot_m': body.get('pivot_m') or [0, 0, 0],
                      'rest_rotation_deg': [0, 0, 0]})
        sources['body'] = 'built into the engine; the manifest only says what rides on it'
        return joint, sources
    if joint['joint'] == 'fixed':
        joint.update({'axis': [0, 0, 1], 'pivot_m': body.get('pivot_m') or [0, 0, 0],
                      'rest_rotation_deg': body.get('rest_rotation_deg') or [0, 0, 0]})
        return joint, sources

    wanted = body.get('pivot_from_proposal')
    candidate = pivot_from_proposal(proposal, wanted) if wanted else None
    if wanted and not candidate:
        report.problem(f'{name}: pivot_from_proposal {wanted} is not one of the CAD proposal\'s '
                       'pivot candidates; run tools/propose-mechanisms.py and pick from its list')
    if candidate:
        joint['axis'] = candidate['axis']
        joint['pivot_m'] = candidate['origin_m']
        sources['axis'] = sources['pivot_m'] = (
            f'CAD: the common axis of the {candidate["teeth"]}T coaxial pair '
            f'{candidate["component_ids"]}')
    else:
        if body.get('axis') is None or body.get('pivot_m') is None:
            report.problem(f'{name}: no axis or pivot. Either name a pivot_from_proposal or '
                           'state axis and pivot_m outright; a joint without an axis is not a joint')
        joint['axis'] = body.get('axis') or [0, 0, 1]
        joint['pivot_m'] = body.get('pivot_m') or [0, 0, 0]
        sources['axis'] = sources['pivot_m'] = 'stated in the assignment file'
    joint['rest_rotation_deg'] = body.get('rest_rotation_deg') or [0, 0, 0]

    # Travel. This is the one thing CAD never states: a pivot axis says where the
    # joint turns, never how far. Missing travel is a refusal, not a default.
    for key in ('min', 'max'):
        if body.get(key) is None:
            report.problem(f'{name}: {key} travel is not measured. Established: where the joint is '
                           '(its axis and pivot). Not established: how far it goes; a CAD pivot axis '
                           'never states that. Next: measure the stops on the robot (degrees for a '
                           f'hinge, metres for a slide) and give min/max/start in assignments.json, or '
                           f'answer {name}.travel in import-review.py')
        joint[key] = body.get(key)
    if (isinstance(joint['min'], (int, float)) and isinstance(joint['max'], (int, float))
            and joint['min'] >= joint['max']):
        report.problem(f'{name}: travel {joint["min"]} .. {joint["max"]} does not increase, so the '
                       'joint has nowhere to go. A mechanism that cannot move is a fixed body')
    joint['start'] = body.get('start', joint['min'])
    sources['travel'] = 'measured on the robot'
    for key in ('command', 'motors', 'cartridge_rpm', 'output_per_motor_rev', 'efficiency',
                'damping', 'hold', 'linked_to', 'link_ratio', 'actuator', 'pneumatic_force',
                'continuous'):
        if body.get(key) is not None:
            joint[key] = body[key]
    # A spinning shaft (roller, flex wheel) has no end stop. The simulator models it
    # as a hinge that may wrap, so it is only meaningful on a hinge.
    if body.get('continuous') is not None:
        if not isinstance(body['continuous'], bool):
            report.problem(f'{name}: continuous must be true or false')
        elif body['continuous'] and joint['joint'] != 'hinge':
            report.problem(f'{name}: continuous is for a spinning hinge (a roller or flex wheel); '
                           f'a {joint["joint"]} has end stops')
        elif body['continuous'] and body.get('hold') is not False:
            report.problem(f'{name}: a continuous hinge has no end stop and no pose to hold; '
                           'add "hold": false')
    if joint.get('command') and body.get('output_per_motor_rev') is None and body.get('actuator') != 'pneumatic':
        report.problem(f'{name}: driven but no output_per_motor_rev. Not established from the CAD: '
                       'the gearing between motor and joint (propose-mechanisms.py says whether it '
                       'could solve a gear module). Next: count the teeth (a 12T driving a 60T is '
                       '0.2), or turn the motor one revolution and measure what the joint did; give '
                       f'it in assignments.json or answer {name}.output_per_motor_rev in import-review.py')
    return joint, sources


# --------------------------------------------------------------------------- #
# motion proofs
# --------------------------------------------------------------------------- #
def rotation(axis, angle_rad):
    x, y, z = axis
    length = math.sqrt(x*x + y*y + z*z) or 1
    x, y, z = x/length, y/length, z/length
    c, s, t = math.cos(angle_rad), math.sin(angle_rad), 1 - math.cos(angle_rad)
    return [[t*x*x + c,   t*x*y - s*z, t*x*z + s*y],
            [t*x*y + s*z, t*y*y + c,   t*y*z - s*x],
            [t*x*z - s*y, t*y*z + s*x, t*z*z + c]]


def apply(matrix, point, origin, offset=(0, 0, 0)):
    d = [point[i] - origin[i] for i in range(3)]
    return [origin[i] + sum(matrix[i][k] * d[k] for k in range(3)) + offset[i] for i in range(3)]


def chain(bodies, name):
    """A body and every joint above it, root last."""
    order, seen = [], set()
    while name != 'chassis':
        if name in seen:
            raise SystemExit(f'body parent chain loops at {name}')
        seen.add(name)
        body = next((b for b in bodies if b['name'] == name), None)
        if body is None:
            raise SystemExit(f'body {name} has a parent that does not exist')
        order.append(body)
        name = body.get('parent', 'chassis')
    return order


def pose_positions(manifest, fractions):
    """Every component's centre, with each joint set to its own fraction of travel."""
    bodies = manifest['bodies']
    by_name = {b['name']: b for b in bodies}
    placed = {}
    for body in bodies:
        for identifier, position in body['_centres'].items():
            point = list(position)
            for link in chain(bodies, body['name']):
                # A built-in body is moved by the engine, not by this manifest: a drive
                # wheel spins where it stands, so replaying it here would be inventing
                # motion the manifest never described.
                if link['joint'] in ('fixed', 'builtin'):
                    continue
                low, high = link['min'], link['max']
                # An unmeasured travel is refused by name elsewhere; replaying it would
                # need the very number that is missing (it crashed here before).
                if not isinstance(low, (int, float)) or not isinstance(high, (int, float)):
                    continue
                value = low + fractions.get(link['name'], 0.) * (high - low)
                if link['joint'] == 'slide':
                    axis = link['axis']
                    scale = math.sqrt(sum(a*a for a in axis)) or 1
                    point = [point[i] + axis[i] / scale * value for i in range(3)]
                else:
                    point = apply(rotation(link['axis'], math.radians(value)), point, link['pivot_m'])
            placed[identifier] = point
    return placed


def verify(manifest, report, total, floor_z):
    """Exhaustiveness first, then motion. Both are proofs, not spot checks."""
    seen = {}
    for body in manifest['bodies']:
        for identifier in body['components']:
            seen.setdefault(identifier, []).append(body['name'])
    duplicated = {k: v for k, v in seen.items() if len(v) > 1}
    if duplicated:
        report.problem(f'{len(duplicated)} component(s) are claimed by more than one body: '
                       + ', '.join(f'{k} by {"/".join(v)}' for k, v in list(duplicated.items())[:5]))
    if len(seen) != total:
        report.problem(f'{total - len(seen)} component(s) are in the assembly and neither assigned '
                       'to a body nor excluded with a reason; every part has to be accounted for, '
                       'even if the account is "this is not part of the robot"')
    for body in manifest['bodies']:
        if not body['components']:
            report.problem(f'body {body["name"]} has no components: it would render and collide '
                           'as nothing, which is a body that floats')

    # A joint whose travel is not measured has already been refused above. It is
    # skipped here rather than replayed, because "how far does it go" is exactly
    # the number the replay needs and there is nothing honest to substitute.
    moving = [b for b in manifest['bodies'] if b['joint'] not in ('fixed', 'builtin')
              and isinstance(b.get('min'), (int, float)) and isinstance(b.get('max'), (int, float))]
    if not moving:
        report.say('no moving bodies to replay; the assignment is a drivetrain only')
        return
    # Several poses, not one: a wrong pivot can look perfectly fine at rest and
    # fling half the robot across the field at full travel.
    poses = [('rest', {b['name']: 0. for b in moving})]
    for body in moving:
        for label, fraction in (('min', 0.), ('mid', .5), ('max', 1.)):
            pose = {b['name']: 0. for b in moving}
            pose[body['name']] = fraction
            poses.append((f'{body["name"]}@{label}', pose))
    poses.append(('all at full travel', {b['name']: 1. for b in moving}))

    previous = None
    for label, fractions in poses:
        placed = pose_positions(manifest, fractions)
        if len(placed) != len(seen):
            report.problem(f'pose "{label}": {len(seen) - len(placed)} component(s) disappeared')
        for identifier, point in placed.items():
            if not all(math.isfinite(v) for v in point):
                report.problem(f'pose "{label}": component {identifier} has no finite position')
            elif point[2] < floor_z - .02:
                report.problem(f'pose "{label}": component {identifier} is {1000*(floor_z-point[2]):.0f} mm '
                               'below the wheel contact plane; the mechanism sweeps through the tiles')
            elif max(abs(point[0]), abs(point[1])) > 1.:
                report.problem(f'pose "{label}": component {identifier} is {max(abs(point[0]),abs(point[1])):.2f} m '
                               'from the robot origin; the pivot is almost certainly in the wrong place')
        previous = placed

    # Continuity: sweep each joint in twenty steps and require every step to be
    # small. A jump between adjacent poses is a pivot or an axis that is wrong in
    # a way no single pose reveals.
    for body in moving:
        reach = max((max(abs(p[i] - body['pivot_m'][i]) for i in range(3))
                     for p in body['_centres'].values()), default=0.)
        travel = abs(body['max'] - body['min'])
        step_limit = (math.radians(travel / 20) * reach if body['joint'] == 'hinge'
                      else travel / 20) + 1e-6
        last = None
        for step in range(21):
            pose = {b['name']: 0. for b in moving}
            pose[body['name']] = step / 20
            placed = pose_positions(manifest, pose)
            if last is not None:
                for identifier in body['components']:
                    moved = math.dist(placed[identifier], last[identifier])
                    if moved > step_limit * 1.5:
                        report.problem(f'{body["name"]}: component {identifier} jumps '
                                       f'{1000*moved:.0f} mm in one twentieth of its travel, '
                                       f'against {1000*step_limit:.0f} mm of reach; check the pivot and axis')
                        break
            last = placed
        if reach > 0 and travel > 0:
            ends = [pose_positions(manifest, {**{b['name']: 0. for b in moving}, body['name']: f})
                    for f in (0., 1.)]
            still = [i for i in body['components'] if math.dist(ends[0][i], ends[1][i]) < 1e-4]
            if body['joint'] == 'hinge':
                # A gear, bearing or shaft collar centred on the pivot turns with the
                # body and never translates, so standing still proves nothing about
                # it. Only a part out at a radius has to move, and it is the only kind
                # this check can speak about honestly.
                axis, pivot = body['axis'], body['pivot_m']
                scale = math.sqrt(sum(a*a for a in axis)) or 1
                def radius(identifier):
                    point = body['_centres'][identifier]
                    d = [point[i] - pivot[i] for i in range(3)]
                    along = sum(d[i] * axis[i] / scale for i in range(3))
                    return math.sqrt(max(0., sum(v*v for v in d) - along*along))
                on_axis = [i for i in still if radius(i) <= .005]
                still = [i for i in still if radius(i) > .005]
                if on_axis:
                    report.say(f'{body["name"]}: {len(on_axis)} component(s) sit on the joint axis '
                               'and turn without moving, which is what a gear on its own pivot does')
            if still:
                report.problem(f'{body["name"]}: {len(still)} component(s) do not move at all '
                               'across its full travel; they belong to the parent, not to this body')


# --------------------------------------------------------------------------- #
class Report:
    def __init__(self):
        self.lines, self.problems = [], []

    def say(self, text):
        self.lines.append(text)

    def problem(self, text):
        self.problems.append(text)


TEMPLATE = {
    '_README': [
        'One entry per body. Every component the assembly contains ends up in exactly',
        'one of them; anything no body claims stays on the chassis and is reported.',
        'A body is claimed three ways, in this order: components (ids, exact),',
        'name_patterns (regular expressions over the CAD names), and region (an',
        'axis-aligned box in assembly metres). A part that crosses a region boundary is',
        'flagged for review rather than assigned quietly.',
        'Travel (min/max) is measured on the real robot. CAD states where a joint is,',
        'never how far it goes, so leaving it out is refused rather than defaulted.',
    ],
    '_exclude': [
        'Components that are not part of the robot at all: a shipping brace, a piece of',
        'field that came along in the export, a duplicate body. Each entry needs a reason',
        'in words, because a year from now that reason is the only thing explaining the',
        'gap between the assembly and the robot.',
    ],
    'exclude': [],
    'bodies': [
        {'name': 'chassis', 'joint': 'fixed', '_note': 'the frame; everything unclaimed lands here'},
        {
            'name': 'arm', 'parent': 'chassis', 'joint': 'hinge',
            'pivot_from_proposal': None,
            '_pivot_note': 'component ids of a coaxial gear pair from propose-mechanisms.py, '
                           'e.g. [267, 295]. Leave null and state axis/pivot_m instead.',
            'axis': None, 'pivot_m': None, 'rest_rotation_deg': [0, 0, 0],
            'min': None, 'max': None, 'start': None,
            '_travel_note': 'degrees for a hinge, metres for a slide. Measured, not derived.',
            'command': 'arm', 'motors': 1, 'cartridge_rpm': 200,
            'output_per_motor_rev': None,
            '_ratio_note': 'joint revolutions per motor revolution for a hinge; metres of '
                           'travel per motor revolution for a slide.',
            'region': {'min_m': [-.2, -.05, .15], 'max_m': [.2, .35, .55]},
            'components': [], 'name_patterns': [],
        },
    ],
}


def build(assembly_path, spec, proposal, report):
    data, components = load_assembly(assembly_path)
    validate_spec(spec, components, report)
    if report.problems:
        return None
    assignment, excluded = resolve(components, spec, report)
    by_id = {c['id']: c for c in components}

    manifest_bodies = []
    for body in spec['bodies']:
        ids = sorted(i for i, (name, *_) in assignment.items() if name == body['name'])
        joint, sources = build_joint(body, proposal, report)
        volume = sum(box_volume(by_id[i]) for i in ids)
        # The body's own envelope and its volume-weighted centre, both still in
        # assembly coordinates. The profile builder turns these into the extents a
        # mass is spread over and a centre-of-mass offset from the joint; keeping
        # them in CAD axes here means the mapper never has to know which way the
        # robot faces, which is a reviewed choice and not a measurement.
        low = [min(by_id[i]['bounds_m'][0][a] for i in ids) for a in range(3)] if ids else [0, 0, 0]
        high = [max(by_id[i]['bounds_m'][1][a] for i in ids) for a in range(3)] if ids else [0, 0, 0]
        centroid = [sum(box_volume(by_id[i]) * centre(by_id[i])[a] for i in ids) / volume
                    for a in range(3)] if ids and volume else [0, 0, 0]
        entry = {'name': body['name'], **joint, 'components': ids,
                 'component_count': len(ids),
                 'bounds_m': [[round(v, 6) for v in low], [round(v, 6) for v in high]],
                 'extents_m': [round(high[a] - low[a], 6) for a in range(3)],
                 'centroid_m': [round(v, 6) for v in centroid],
                 # Bounding-box volume, which is a share and not a weight. It is the
                 # only mass split a converted assembly supports, so it is offered as
                 # a starting point and recorded as provisional wherever it is used.
                 'box_volume_m3': round(volume, 9),
                 'sources': sources}
        entry['_centres'] = {i: centre(by_id[i]) for i in ids}
        manifest_bodies.append(entry)

    review = [{'id': i, 'name': clean(by_id[i]['name']), 'body': name, 'rule': rule, 'why': why}
              for i, (name, rule, confidence, why) in sorted(assignment.items())
              if confidence == 'review']
    excluded_entries = [{'id': i, 'name': clean(by_id[i]['name']), 'reason': reason}
                        for i, reason in sorted(excluded.items()) if i in by_id]
    total_volume = sum(b['box_volume_m3'] for b in manifest_bodies) or 1
    # Where the robot's own origin sits in the assembly. Taken from the drive-wheel
    # centres when the CAD proposal supplies them, because that is the one point a
    # drivetrain defines without anyone choosing it; otherwise the assembly origin
    # stands, and is recorded as such rather than presented as measured.
    wheel_centres = ((proposal or {}).get('drivetrain') or {}).get('centres_m') or []
    if len(wheel_centres) >= 2:
        origin = [sum(c[a] for c in wheel_centres) / len(wheel_centres) for a in range(3)]
        origin_source = 'mean drive-wheel centre from the CAD proposal'
    else:
        origin = [0., 0., 0.]
        origin_source = 'the assembly origin; no wheel centres were available to use instead'
    manifest = {
        'schema_version': 1,
        'mapper': VERSION,
        'frame': {'origin_m': [round(v, 6) for v in origin], 'origin_source': origin_source,
                  'note': 'assembly coordinates. Which way the robot faces is a reviewed '
                          'choice and is stated in the setup form, not derived here.'},
        'source_assembly': str(assembly_path),
        'source_file': data.get('source_file'),
        'source_sha256': data.get('source_sha256'),
        'components_total': len(components),
        # The contract: assigned + excluded == the whole assembly, always. A part
        # that is neither is a part nobody decided about, and the manifest says so
        # rather than letting it vanish into the frame unnoticed.
        'coverage': {'components': len(components), 'assigned': len(assignment),
                     'excluded': len(excluded_entries), 'needing_review': len(review)},
        'excluded': excluded_entries,
        'bodies': manifest_bodies,
        'mass_share': {b['name']: round(b['box_volume_m3'] / total_volume, 4) for b in manifest_bodies},
        '_mass_share_note': 'share of total bounding-box volume, not measured mass. Use it to '
                            'split a weighed total, and expect it to be wrong for a body that is '
                            'mostly air or mostly motor.',
        'review': review,
        'assignment': [{'id': i, 'body': name, 'rule': rule, 'confidence': confidence}
                       for i, (name, rule, confidence, _) in sorted(assignment.items())],
    }
    floor_z = min(min(c['bounds_m'][0][2] for c in components), 0.)
    verify(manifest, report, len(components) - len(excluded_entries), floor_z)
    for body in manifest['bodies']:
        del body['_centres']
    return manifest


def reverify(manifest_path, assembly_path, report):
    data, components = load_assembly(assembly_path)
    by_id = {c['id']: c for c in components}
    manifest = json.loads(Path(manifest_path).read_text())
    for body in manifest['bodies']:
        missing = [i for i in body['components'] if i not in by_id]
        if missing:
            report.problem(f'{body["name"]} lists {len(missing)} component(s) this assembly does '
                           'not contain; the manifest and the CAD have drifted apart')
        body['_centres'] = {i: centre(by_id[i]) for i in body['components'] if i in by_id}
    floor_z = min(min(c['bounds_m'][0][2] for c in components), 0.)
    verify(manifest, report, len(components) - len(manifest.get('excluded') or []), floor_z)
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('assembly', nargs='?', type=Path, help='converted assembly.json')
    parser.add_argument('--template', type=Path, help='write a blank assignment file and exit')
    parser.add_argument('--assignments', type=Path, help='the filled-in assignment file')
    parser.add_argument('--proposal', type=Path, help='propose-mechanisms.py output, for pivot axes')
    parser.add_argument('--verify', type=Path, help='re-run the proofs against an existing manifest')
    parser.add_argument('--out', type=Path, help='manifest to write')
    args = parser.parse_args()

    if args.template:
        if args.template.exists():
            raise SystemExit(f'{args.template} exists; choose a new filename')
        args.template.write_text(json.dumps(TEMPLATE, indent=2) + '\n')
        print(f'blank assignment file written to {args.template}')
        return 0
    if not args.assembly:
        raise SystemExit('give a converted assembly.json, or --template to write an assignment file')

    report = Report()
    print(VERSION)
    if args.verify:
        manifest = reverify(args.verify, args.assembly, report)
    else:
        if not args.assignments:
            raise SystemExit('give --assignments a filled-in assignment file, or --template to write one')
        if not args.assignments.exists():
            raise SystemExit(f'{args.assignments} does not exist; --template writes a blank one')
        try:
            spec = json.loads(args.assignments.read_text())
        except json.JSONDecodeError as error:
            raise SystemExit(f'{args.assignments} is not valid JSON ({error})')
        proposal = json.loads(args.proposal.read_text()) if args.proposal else None
        manifest = build(args.assembly, spec, proposal, report)

    if manifest is None:
        # The assignment file was refused before any geometry was read: say why,
        # rather than failing on the manifest that was never built.
        print('\nthis assignment does not hold together:')
        for problem in report.problems:
            print(f'  - {problem}')
        return 1
    coverage = manifest.get('coverage') or {}
    counted = sum(b['component_count'] if 'component_count' in b else len(b['components'])
                  for b in manifest['bodies'])
    excluded_count = coverage.get('excluded', len(manifest.get('excluded') or []))
    print(f'  {counted} of {manifest["components_total"]} component(s) assigned across '
          f'{len(manifest["bodies"])} bodies'
          + (f'; {excluded_count} excluded as not part of the robot' if excluded_count else ''))
    for body in manifest['bodies']:
        moving = body['joint'] not in ('fixed', 'builtin')
        print(f'    {body["name"]:<14} {body["joint"]:<6} '
              f'{len(body["components"]):>4} parts'
              + (f'  travel {body["min"]} .. {body["max"]}' if moving else ''))
    for line in report.lines:
        print(f'  note: {line}')
    if manifest.get('review'):
        print(f'\n{len(manifest["review"])} assignment(s) need review before this manifest is trustworthy:')
        for entry in manifest['review'][:20]:
            print(f'  - {entry["id"]:>4} {entry["name"][:48]:<48} -> {entry["body"]}: {entry["why"]}')
        if len(manifest['review']) > 20:
            print(f'  ... and {len(manifest["review"]) - 20} more, all listed in the manifest')
    if report.problems:
        print('\nthis assignment does not hold together:')
        for problem in report.problems:
            print(f'  - {problem}')
        return 1
    if args.out:
        if args.out.exists():
            raise SystemExit(f'{args.out} exists; choose a new filename')
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(manifest, indent=2) + '\n')
        print(f'\nmanifest written to {args.out}')
    elif not args.verify:
        print(json.dumps(manifest, indent=2))
    else:
        print('\nthe manifest still holds: every component placed once, every joint replayed')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
