#!/usr/bin/env python3
"""Walk an import's open questions, one at a time, before anything is saved.

The other tools each report what they cannot know: components they were unsure
where to put, joints with no measured travel, mechanisms with no motor named, and
the handful of numbers only a scale and a tape measure can supply. Read across
four files that is a long list and easy to skim past. This asks them.

Nothing is written until the end, and nothing is guessed at any point. Every
answer is checked as it is given -- a travel that does not increase, a port
outside 1..21, a motor your program does not declare -- and the reason is
specific, because "invalid input" teaches nobody anything. Anything you decline
to measure is recorded as provisional and printed by the simulator at every run,
so an estimate can never quietly become a measurement.

    import-review.py --package robots/myteam
    import-review.py --package robots/myteam --answers-template review.json
    import-review.py --package robots/myteam --answers review.json

Unattended reviews use named questions. --answers-template asks this package's
questions without answering them and writes every one, by name, with its default
(or null where only a measurement or a decision will do). Fill it in and pass it as
--answers. A missing or invalid answer is reported by its name and nothing is
written. Names and value shapes:

    component.ID                body name to put that component on
    BODY.parent                 the body that carries BODY (or "chassis")
    BODY.pivot                  a proposal pivot's component ids, e.g. [15, 20], or
                                {"axis": [1, 0, 0], "pivot_m": [x, y, z]}
    BODY.travel                 {"min": .., "max": .., "start": ..} (degrees or metres)
    BODY.output_per_motor_rev   joint revolutions (or metres) per motor revolution
    BODY.motor                  a motor variable name, or a list of names
    BODY.buttons                "program", or {"up": "r1", "down": "r2"} with an
                                optional "preset": target pose for both held together
    mass_kg, height_m, drivetrain.external_ratio, BODY.mass_kg
                                a number, or "skip" to leave it unmeasured (provisional)

A text file of lines (anything not ending in .json) is still accepted and replayed
as typed answers, one per line, for repeating an interactive session exactly.

It updates assignments.json and setup.json in the package, then re-runs
map-bodies.py and setup-robot.py and reports whatever they still refuse.
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

VERSION = 'vexsim import-review.py v1'
TOOLS = Path(__file__).resolve().parent
CARTRIDGES = {'red': 100, 'green': 200, 'blue': 600}


MISSING = object()
BUTTONS = ['l1', 'l2', 'r1', 'r2', 'a', 'b', 'x', 'y', 'up', 'down', 'left', 'right']


class Session:
    """Questions and answers. Input is a terminal, a piped script of typed lines, or
    a JSON file of named answers.

    Typed input (a terminal or a script) replays a person's keystrokes. Named answers
    are for unattended reviews: every question has a stable name, an answer is the
    final value rather than a keystroke, and a question the file does not answer is
    collected by name instead of being guessed (`missing`), as is an answer that does
    not check out (`invalid`). With `collect`, nothing is answered: the questions this
    package asks are recorded with their defaults, for --answers-template."""

    def __init__(self, stream=None, answers=None, collect=False):
        self.stream = stream or sys.stdin
        self.provisional = []
        self.structured = answers is not None or collect
        self.answers = dict(answers or {})
        self.collect = collect
        self.asked = {}
        self.missing, self.invalid = [], []

    # --- named answers ------------------------------------------------------
    def named(self, key, question, default=MISSING, shape=''):
        """The answer file's value for `key`; MISSING when it has none."""
        self.asked[key] = {'question': question, 'shape': shape,
                           'default': None if default is MISSING else default}
        if self.collect:
            return MISSING
        if key in self.answers:
            return self.answers[key]
        self.missing.append(key)
        return MISSING

    def bad(self, key, why):
        self.invalid.append((key, why))

    def measure(self, key, question, low, high, default=MISSING):
        """A number, or None for "skip" (left unmeasured)."""
        value = self.named(key, question, default, 'a number, or "skip" to leave it unmeasured')
        if value is MISSING or value is None or (isinstance(value, str) and value.lower() == 'skip'):
            return MISSING if value is MISSING else None
        if not isinstance(value, (int, float)) or isinstance(value, bool):
            self.bad(key, f'{value!r} is not a number or "skip"')
            return MISSING
        if not low <= value <= high:
            self.bad(key, f'{value:g} is outside {low:g} .. {high:g}; check the units')
            return MISSING
        return float(value)

    # --- typed answers --------------------------------------------------------
    def ask(self, question, default=None, help_text=None):
        suffix = f' [{default}]' if default is not None else ''
        while True:
            print(f'\n{question}{suffix}')
            if help_text:
                print(f'  {help_text}')
            line = self.stream.readline()
            if not line:
                raise SystemExit('\nreview ended early; nothing was written. For an unattended '
                                 'review write the questions out by name with --answers-template '
                                 'and pass the filled file as --answers')
            answer = line.strip()
            if not answer and default is not None:
                return default
            if answer:
                return answer
            print('  an answer is needed here')

    def number(self, question, low=None, high=None, default=None, allow_skip=False, help_text=None):
        while True:
            answer = self.ask(question + ('  (or "skip" to leave it unmeasured)' if allow_skip else ''),
                              default, help_text)
            if allow_skip and str(answer).lower() in ('skip', 'none', ''):
                return None
            try:
                value = float(answer)
            except ValueError:
                print(f'  "{answer}" is not a number')
                continue
            if low is not None and value < low:
                print(f'  {value:g} is below {low:g}, which is not physically possible here')
                continue
            if high is not None and value > high:
                print(f'  {value:g} is above {high:g}; check the units')
                continue
            return value

    def choose(self, question, options, default=None, help_text=None):
        print(f'\n{question}')
        if help_text:
            print(f'  {help_text}')
        for index, option in enumerate(options, 1):
            print(f'  {index}. {option}')
        while True:
            answer = self.ask('choose a number', default)
            try:
                index = int(answer)
            except ValueError:
                print(f'  "{answer}" is not one of the numbers above')
                continue
            if 1 <= index <= len(options):
                return options[index - 1]
            print(f'  choose between 1 and {len(options)}')

    def yes(self, question, default='n'):
        return self.ask(question + ' (y/n)', default).lower().startswith('y')


def is_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def load(path, default=None):
    return json.loads(path.read_text()) if path.exists() else default


def review_parts(session, manifest, assignments):
    """The components the mapper could not place with confidence."""
    unresolved = manifest.get('review') or []
    if not unresolved:
        print('\nNo component was left in doubt; every part was placed with a rule that '
              'states why.')
        return 0
    bodies = [body['name'] for body in manifest['bodies']]
    print(f'\n{len(unresolved)} component(s) were placed but not with confidence. Each one is a '
          'part that sits across a boundary or right up against a moving body; leaving it where '
          'the mapper put it is a decision too, so it is recorded as one.')
    moved = 0
    if session.structured:
        for entry in unresolved:
            key = f'component.{entry["id"]}'
            target = session.named(key, f'{entry["id"]}: {entry["name"]}, on "{entry["body"]}" because '
                                   f'{entry["why"]}; which body', entry['body'], 'a body name')
            if target is MISSING or target == entry['body']:
                continue
            if target not in bodies:
                session.bad(key, f'"{target}" is not a body; choose one of {", ".join(bodies)}')
                continue
            for body in assignments['bodies']:
                body.setdefault('components', [])
                if entry['id'] in body['components']:
                    body['components'].remove(entry['id'])
                if body['name'] == target:
                    body['components'].append(entry['id'])
            moved += 1
        return moved
    for entry in unresolved:
        choice = session.choose(
            f'{entry["id"]}: {entry["name"]}\n  currently on "{entry["body"]}" because {entry["why"]}',
            [f'leave it on {entry["body"]}'] + [f'move it to {name}' for name in bodies if name != entry['body']],
            default='1')
        if choice.startswith('move it to '):
            target = choice[len('move it to '):]
            for body in assignments['bodies']:
                body.setdefault('components', [])
                if entry['id'] in body['components']:
                    body['components'].remove(entry['id'])
                if body['name'] == target:
                    body['components'].append(entry['id'])
            moved += 1
    print(f'\n  {moved} component(s) reassigned; the rest stay where the mapper placed them.')
    return moved


def review_geometry(session, assignments, proposal, entered):
    """Parent, axis and pivot: where a joint is, as distinct from how far it goes.

    A pivot the CAD proposal found is offered by name rather than asked for as three
    numbers, because picking "the 60T pair at (0.02, 0.06, 0.30)" off a list is a
    judgement a person can actually make, and typing an axis vector is not.
    """
    candidates = (proposal or {}).get('pivot_candidates') or []
    names = [body['name'] for body in assignments['bodies']]
    for body in assignments['bodies']:
        if body.get('joint', 'fixed') in ('fixed', 'builtin'):
            continue
        name = body['name']
        if body.get('parent') is None:
            body['parent'] = 'chassis'
        if body['parent'] not in names and body['parent'] != 'chassis' and session.structured:
            key = f'{name}.parent'
            parent = session.named(key, f'{name}: which body carries it (now "{body["parent"]}", not a body)',
                                   shape='a body name or "chassis"')
            if parent is not MISSING:
                if parent == name or (parent not in names and parent != 'chassis'):
                    session.bad(key, f'"{parent}" is not another body in this file')
                else:
                    body['parent'] = parent
                    entered.append(f'{name}.parent')
        elif body['parent'] not in names and body['parent'] != 'chassis':
            print(f'\n--- {name}: what carries it ---')
            print(f'  Its parent is currently "{body["parent"]}", which is not a body in this file.')
            body['parent'] = session.choose(f'{name}: which body carries it',
                                            ['chassis'] + [n for n in names if n != name])
            entered.append(f'{name}.parent')
        has_pivot = body.get('pivot_from_proposal') or (body.get('axis') and body.get('pivot_m'))
        if has_pivot:
            continue
        if session.structured:
            key = f'{name}.pivot'
            listed = '; '.join(f'{c["teeth"]}T pair {c["component_ids"]}' for c in candidates) or 'none'
            value = session.named(key, f'{name}: where its joint is (CAD pivot candidates: {listed})',
                                  shape='component ids of a proposal pivot, or {"axis": [x, y, z], '
                                        '"pivot_m": [x, y, z]} in assembly metres')
            if value is MISSING:
                continue
            if isinstance(value, list):
                match = [c for c in candidates if sorted(c['component_ids']) == sorted(value)]
                if match:
                    body['pivot_from_proposal'] = match[0]['component_ids']
                    entered.append(f'{name}.pivot (chosen from the CAD proposal)')
                else:
                    session.bad(key, f'{value} is not a pivot candidate in proposal.json ({listed})')
            elif isinstance(value, dict) and all(
                    isinstance(value.get(k), list) and len(value[k]) == 3 and all(is_number(v) for v in value[k])
                    for k in ('axis', 'pivot_m')):
                if not any(value['axis']):
                    session.bad(key, 'an axis of all zeroes is not a direction')
                elif any(abs(v) > 2 for v in value['pivot_m']):
                    session.bad(key, 'a pivot more than 2 m from the assembly origin; check the units')
                else:
                    body['axis'], body['pivot_m'] = list(value['axis']), list(value['pivot_m'])
                    entered.append(f'{name}.axis and pivot (entered by hand)')
            else:
                session.bad(key, 'give a candidate\'s component ids, or {"axis": [..3], "pivot_m": [..3]}')
            continue
        print(f'\n--- {name}: where its joint is ---')
        if candidates:
            print('  Your CAD has these coaxial gear pairs. Two identical gears sharing one axis '
                  'line is a driven joint, which is why they are worth offering.')
            labels = [f'{c["teeth"]}T pair {c["component_ids"]} on '
                      f'({c["axis"][0]:+.3f} {c["axis"][1]:+.3f} {c["axis"][2]:+.3f}) '
                      f'through ({c["origin_m"][0]:+.3f} {c["origin_m"][1]:+.3f} '
                      f'{c["origin_m"][2]:+.3f}) m' for c in candidates]
            pick = session.choose(f'{name}: which pivot', labels + ['none of these; I will state it'])
            if pick != 'none of these; I will state it':
                body['pivot_from_proposal'] = candidates[labels.index(pick)]['component_ids']
                entered.append(f'{name}.pivot (chosen from the CAD proposal)')
                continue
        print('  State the axis the joint turns about and a point on it, in assembly metres.')
        body['axis'] = [session.number(f'{name}: axis {a}', low=-1, high=1, default='0')
                        for a in ('X', 'Y', 'Z')]
        if not any(body['axis']):
            print('  an axis of all zeroes is not a direction; using +X')
            body['axis'] = [1, 0, 0]
        body['pivot_m'] = [session.number(f'{name}: a point on the axis, {a} (m)', low=-2, high=2)
                           for a in ('X', 'Y', 'Z')]
        entered.append(f'{name}.axis and pivot (entered by hand)')

def review_joints(session, assignments, entered=None):
    """Travel and gearing: the numbers CAD states nothing about."""
    for body in assignments['bodies']:
        # `builtin` as well as `fixed`: a drive wheel is turned by the drivetrain and
        # has no travel of its own to measure, so asking for one is asking a question
        # with no answer.
        if body.get('joint', 'fixed') in ('fixed', 'builtin'):
            continue
        units = 'metres' if body['joint'] == 'slide' else 'degrees'
        if session.structured:
            name = body['name']
            if body.get('min') is None or body.get('max') is None:
                key = f'{name}.travel'
                travel = session.named(key, f'{name}: measured travel in {units} (CAD states where a joint '
                                       'is, never how far it goes)', shape='{"min": .., "max": .., "start": ..}')
                if travel is not MISSING:
                    shaped = isinstance(travel, dict)
                    low = travel.get('min') if shaped else None
                    high = travel.get('max') if shaped else None
                    start = travel.get('start', low) if shaped else None
                    if not shaped or not all(is_number(v) for v in (low, high, start)):
                        session.bad(key, 'give {"min": number, "max": number} and optionally "start"')
                    elif not -360 <= low < high <= 360:
                        session.bad(key, f'max {high:g} must be above min {low:g}, both within -360 .. 360')
                    elif not low <= start <= high:
                        session.bad(key, f'start {start:g} is outside {low:g} .. {high:g}')
                    else:
                        body['min'], body['max'], body['start'] = low, high, start
                        if entered is not None:
                            entered.append(f'{name}.travel ({low:g} .. {high:g} {units})')
            if body.get('command') and body.get('actuator') != 'pneumatic' and body.get('output_per_motor_rev') is None:
                key = f'{name}.output_per_motor_rev'
                noun = 'metres of travel' if body['joint'] == 'slide' else 'joint revolutions'
                ratio = session.named(key, f'{name}: {noun} per motor revolution (count the teeth: a 12T '
                                      'driving a 60T is 0.2)', shape='a non-zero number')
                if ratio is not MISSING:
                    if not is_number(ratio) or ratio == 0 or abs(ratio) > 20:
                        session.bad(key, f'{ratio!r} is not a non-zero number within +-20')
                    else:
                        body['output_per_motor_rev'] = ratio
                        if entered is not None:
                            entered.append(f'{name}.output_per_motor_rev')
            continue
        if body.get('min') is None or body.get('max') is None:
            print(f'\n--- {body["name"]}: measured travel ---')
            print(f'  A CAD pivot says where this joint is. It never says how far it goes, so '
                  f'this is measured on the robot, in {units}.')
            low = session.number(f'{body["name"]}: travel minimum ({units})', low=-360, high=360)
            while True:
                high = session.number(f'{body["name"]}: travel maximum ({units})', low=-360, high=360)
                if high > low:
                    break
                print(f'  the maximum has to be above the minimum; {high:g} is not above {low:g}, '
                      'and a joint with no travel is a fixed body')
            body['min'], body['max'] = low, high
            body['start'] = session.number(f'{body["name"]}: resting pose ({units})',
                                           low=low, high=high, default=low)
            if entered is not None:
                entered.append(f'{body["name"]}.travel ({low:g} .. {high:g} {units})')
        if body.get('command') and body.get('actuator') != 'pneumatic' and body.get('output_per_motor_rev') is None:
            noun = ('metres of travel' if body['joint'] == 'slide' else 'joint revolutions')
            body['output_per_motor_rev'] = session.number(
                f'{body["name"]}: {noun} per motor revolution', low=-20, high=20,
                help_text='Count the teeth, or turn the motor one revolution by hand and '
                          'measure what the joint did. A 12T driving a 60T is 0.2.')
            if entered is not None:
                entered.append(f'{body["name"]}.output_per_motor_rev')


def review_motors(session, assignments, controls, form):
    """Which motor is which mechanism. A variable name is a hint, not a mechanism."""
    declared = [motor['name'] for motor in (controls or {}).get('motors', [])]
    review_pistons(session, assignments, controls, form)
    if not declared:
        print('\nNo program was parsed, so there are no motors to assign. Run '
              'tools/parse-opcontrol.py on the file that declares yours.')
        return
    form.setdefault('mechanisms', {})
    taken = set()
    for body in assignments['bodies']:
        if not body.get('command') or body.get('actuator') == 'pneumatic':
            continue
        entry = form['mechanisms'].setdefault(body['name'], {})
        if entry.get('motor'):
            named = entry['motor']
            taken.update([named] if isinstance(named, str) else named)
            continue
        available = [name for name in declared if name not in taken]
        if session.structured:
            key = f'{body["name"]}.motor'
            value = session.named(key, f'{body["name"]}: which motor(s) drive it (your program declares '
                                  f'{", ".join(declared)}; it does not say which is which mechanism)',
                                  shape='a motor variable name, or a list of names')
            if value is MISSING:
                continue
            names = [value] if isinstance(value, str) else value
            if not isinstance(names, list) or not names or not all(isinstance(n, str) for n in names):
                session.bad(key, 'give a variable name or a list of names')
            elif len(set(names)) != len(names):
                session.bad(key, 'lists a motor twice')
            elif [n for n in names if n not in declared]:
                session.bad(key, f'your program declares no motor called '
                            f'{", ".join(n for n in names if n not in declared)}')
            elif [n for n in names if n in taken]:
                session.bad(key, f'{", ".join(n for n in names if n in taken)} already drives another mechanism')
            else:
                taken.update(names)
                entry['motor'] = names[0] if len(names) == 1 else names
            continue
        print(f'\n--- {body["name"]}: which motor drives it ---')
        print('  Your program declares these. It does not say which is which mechanism, and '
              'neither does the CAD; only you know.')
        chosen = []
        while True:
            options = [name for name in available if name not in chosen]
            if not options:
                break
            pick = session.choose(f'{body["name"]}: motor'
                                  + (' (another one, or "done")' if chosen else ''),
                                  options + (['done'] if chosen else []), default='1')
            if pick == 'done':
                break
            chosen.append(pick)
            if not session.yes(f'is another motor geared to {body["name"]} as well?'):
                break
        taken.update(chosen)
        entry['motor'] = chosen[0] if len(chosen) == 1 else chosen


def review_pistons(session, assignments, controls, form):
    """Which solenoid fires each piston body. A piston has no motor to name."""
    declared = [piston['name'] for piston in (controls or {}).get('pistons', [])]
    for body in assignments['bodies']:
        if body.get('actuator') != 'pneumatic':
            continue
        entry = form.setdefault('mechanisms', {}).setdefault(body['name'], {})
        if entry.get('piston') or (entry.get('buttons') or {}).get('toggle'):
            continue
        question = (f'{body["name"]}: which solenoid fires it (your program declares '
                    f'{", ".join(declared) or "no pistons"})')
        if session.structured:
            key = f'{body["name"]}.piston'
            value = session.named(key, question, shape='the piston variable name from your program')
            if value is MISSING:
                continue
            if value not in declared:
                session.bad(key, f'your program declares no piston called {value!r}'
                            + (f'; it declares {", ".join(declared)}' if declared else ''))
            else:
                entry['piston'] = value
            continue
        if not declared:
            print(f'\n{body["name"]} is a piston but your program declares no solenoid; set '
                  f'mechanisms.{body["name"]}.buttons.toggle in setup.json')
            continue
        entry['piston'] = session.choose(question, declared, default='1')


def review_buttons(session, assignments, form):
    buttons = BUTTONS
    for body in assignments['bodies']:
        if not body.get('command') or body.get('actuator') == 'pneumatic':
            continue
        entry = form.setdefault('mechanisms', {}).setdefault(body['name'], {})
        if entry.get('buttons'):
            continue
        if session.structured:
            key = f'{body["name"]}.buttons'
            value = session.named(key, f'{body["name"]}: its buttons ("program" keeps whatever your '
                                  'program binds)', 'program',
                                  '"program", or {"up": button, "down": button, "preset": pose}')
            if value is MISSING or value == 'program':
                continue
            if not isinstance(value, dict) or value.get('up') not in buttons or value.get('down') not in buttons \
                    or value['up'] == value['down']:
                session.bad(key, f'give "program", or two different buttons from {", ".join(buttons)} '
                            'as {"up": .., "down": ..}')
                continue
            entry['buttons'] = {'up': value['up'], 'down': value['down']}
            if value.get('preset') is not None:
                low, high = body.get('min'), body.get('max')
                if not is_number(value['preset']) or (is_number(low) and is_number(high)
                                                       and not low <= value['preset'] <= high):
                    session.bad(key, f'preset {value["preset"]!r} is not a pose within the travel')
                else:
                    entry.setdefault('presets', []).append({'buttons': [value['up'], value['down']],
                                                            'target': value['preset']})
            continue
        if not session.yes(f'\n{body["name"]}: set its buttons now? '
                           '(no keeps whatever your program binds)', default='n'):
            continue
        entry['buttons'] = {
            'up': session.choose(f'{body["name"]}: button that drives it towards its maximum', buttons),
            'down': session.choose(f'{body["name"]}: button that drives it towards its minimum', buttons),
        }
        if session.yes(f'{body["name"]}: add a two-button pose as well? '
                       '(both held together ask for one angle and keep it)'):
            chord = [entry['buttons']['up'], entry['buttons']['down']]
            target = session.number(f'{body["name"]}: the pose those two together should ask for',
                                    low=body['min'], high=body['max'])
            entry.setdefault('presets', []).append({'buttons': chord, 'target': target})


def review_measurements(session, form):
    """The numbers a scale and a tape measure supply, and nothing else can."""
    print('\n--- measured on the real robot ---')
    if session.structured:
        drivetrain = form.setdefault('drivetrain', {})
        for key, question, low, high, holder, field in (
                ('mass_kg', 'whole robot on a scale, battery installed (kg)', .5, 40, form, 'mass_kg'),
                ('height_m', 'height of the DRIVE BASE, not the whole robot (m)', .02, .6, form, 'height_m'),
                ('drivetrain.external_ratio', 'motor revolutions per wheel revolution', .05, 20,
                 drivetrain, 'external_ratio')):
            if holder.get(field) is None:
                value = session.measure(key, question, low, high)
                if value is not MISSING:
                    holder[field] = value
        for body_name, entry in (form.get('mechanisms') or {}).items():
            if entry.get('mass_kg') is None:
                value = session.measure(f'{body_name}.mass_kg', f'{body_name} weighed on its own (kg)', .01, 20,
                                        default='skip')
                if value is not MISSING and value is not None:
                    entry['mass_kg'] = value
        return
    if form.get('mass_kg') is None:
        form['mass_kg'] = session.number('whole robot on a scale, battery installed (kg)',
                                         low=.5, high=40, allow_skip=True)
    if form.get('height_m') is None:
        form['height_m'] = session.number(
            'height of the DRIVE BASE, not the whole robot (m)', low=.02, high=.6, allow_skip=True,
            help_text='The CAD envelope includes the tower and whatever pose the arm was '
                      'exported in. Using that as the collision box makes the robot drag its '
                      'belly on the tiles and move half a millimetre under full power.')
    drivetrain = form.setdefault('drivetrain', {})
    if drivetrain.get('external_ratio') is None:
        drivetrain['external_ratio'] = session.number(
            'motor revolutions per wheel revolution', low=.05, high=20, allow_skip=True,
            help_text='A 36T motor gear driving a 72T wheel gear is 2.0.')
    for body_name, entry in (form.get('mechanisms') or {}).items():
        if entry.get('mass_kg') is None and session.yes(
                f'{body_name}: do you have a weight for it?', default='n'):
            entry['mass_kg'] = session.number(f'{body_name} mass (kg)', low=.01, high=20)


def rerun(package, simulator):
    """Re-run every tool that refuses, and report what they still refuse."""
    meshes = package / 'local-assets' / 'packed'
    source = json.loads((package / 'cad' / 'assembly.json').read_text())
    pack = bool(source.get('visual_meshes'))
    steps = [
        ('map-bodies.py', [sys.executable, str(TOOLS / 'map-bodies.py'),
                           str(package / 'cad' / 'assembly.json'),
                           '--assignments', str(package / 'assignments.json'),
                           '--proposal', str(package / 'proposal.json'),
                           '--out', str(package / 'bodies.json')], package / 'bodies.json'),
    ]
    packed_from = package / 'cad' / 'assembly.json'
    if pack and 'optimization' not in source:
        # A raw convert-step.py export (OBJ material files) has no per-component
        # triangle spans, which packing by body needs. The guide converts straight into
        # cad/, so the optimizer runs here: it keeps every triangle of a small robot
        # and reduces only an export too large for the renderer (about 1.5 M kept).
        optimized = package / 'local-assets' / 'optimized'
        cad_python = TOOLS.parent / '.deps' / 'cad-venv' / 'bin' / 'python'
        keep = min(1., 1.5e6 / max(1, int(source.get('triangles') or 1)))
        steps.append(('optimize-cad.py',
                      [str(cad_python if cad_python.exists() else sys.executable), str(TOOLS / 'optimize-cad.py'),
                       str(package / 'cad'), str(package / 'cad' / 'assembly.json'), str(optimized),
                       '--keep-ratio', f'{keep:.6f}'], optimized))
        packed_from = optimized / 'assembly.json'
    if pack:
        # Meshes are split against the manifest that was just rebuilt, so the picture
        # and the physics always come from the same assignment. Packing after the
        # mapper and before the profile is the only order in which that holds.
        steps.append(('pack-cad-meshes.py',
                      [sys.executable, str(TOOLS / 'pack-cad-meshes.py'),
                       str(packed_from), str(meshes),
                       '--bodies', str(package / 'bodies.json')], meshes))
    profile_command = [sys.executable, str(TOOLS / 'setup-robot.py'),
                       '--answers', str(package / 'setup.json'),
                       '--proposal', str(package / 'proposal.json'),
                       '--controls', str(package / 'controls.json'),
                       '--bodies', str(package / 'bodies.json'),
                       '--out', str(package / 'robot.json')]
    if pack:
        profile_command += ['--meshes', str(meshes)]
    steps.append(('setup-robot.py', profile_command, package / 'robot.json'))

    for name, command, output in steps:
        if output.exists():
            shutil.rmtree(output) if output.is_dir() else output.unlink()
        print(f'\n=== {name} ===')
        # A macOS framework Python sets __PYVENV_LAUNCHER__, and a venv interpreter (the
        # CAD environment) started with it inherited loses its own site-packages.
        env = {k: v for k, v in os.environ.items() if k != '__PYVENV_LAUNCHER__'}
        result = subprocess.run(command, capture_output=True, text=True, env=env)
        print(result.stdout.strip() or result.stderr.strip())
        if result.returncode:
            print(f'\n{name} refused. Fix what it named above and run the review again; '
                  'nothing downstream was written.')
            return 1
    if simulator:
        for mode in ('forward', 'mechanisms'):
            print(f'\n=== {mode} ===')
            result = subprocess.run([str(simulator), str(package / 'robot.json'), mode, '2'],
                                    capture_output=True, text=True)
            print((result.stdout.strip() or result.stderr.strip()).splitlines()[-1])
            if result.returncode:
                return 1
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--package', type=Path, required=True)
    parser.add_argument('--simulator', type=Path, help='vex-sim-headless, to drive the result')
    parser.add_argument('--answers', type=Path,
                        help='named answers for an unattended review: a .json file written by '
                             '--answers-template and filled in. A file of any other kind is replayed '
                             'as typed lines, one answer per line, as a person typed them')
    parser.add_argument('--answers-template', type=Path,
                        help='write the questions this package asks, by name with their defaults, to '
                             'this .json file and stop; nothing in the package is changed')
    parser.add_argument('--overwrite', action='store_true',
                        help='rebuild bodies.json, the packed meshes and robot.json in place, '
                             'replacing what is there now')
    args = parser.parse_args()
    package = args.package
    # A package that already has a profile is somebody's working robot, and rebuilding
    # it is never what you want by accident. The body manifest and the packed meshes
    # are derived intermediates that this review legitimately regenerates every time,
    # so they are not what the guard is about. The source CAD and program are never
    # touched either way.
    if (package / 'robot.json').exists() and not args.overwrite and not args.answers_template:
        raise SystemExit(f'{package} already has a robot.json. Re-running the review rebuilds it, '
                         'and its body manifest and packed meshes, from the answers. Pass '
                         '--overwrite to say that is what you want, or copy the package and '
                         'review the copy.')
    assignments_path, form_path = package / 'assignments.json', package / 'setup.json'
    for path in (assignments_path, form_path, package / 'controls.json'):
        if not path.exists():
            raise SystemExit(f'{path} is missing; this review works on a package that has been '
                             'through propose-mechanisms, parse-opcontrol and map-bodies at least once')
    assignments = load(assignments_path)
    form = load(form_path, {})
    manifest = load(package / 'bodies.json', {'bodies': assignments['bodies'], 'review': []})
    controls = load(package / 'controls.json')

    print(f'{VERSION}\nreviewing {package}')
    if args.answers and not args.answers.is_file():
        raise SystemExit(f'{args.answers} does not exist')
    if args.answers_template:
        if args.answers_template.exists():
            raise SystemExit(f'{args.answers_template} exists; choose a new filename')
        session = Session(collect=True)
    elif args.answers and args.answers.suffix.lower() == '.json':
        try:
            named = json.loads(args.answers.read_text())
        except ValueError as error:
            raise SystemExit(f'{args.answers} is not valid JSON: {error}')
        answers = named.get('answers') if isinstance(named, dict) else None
        if not isinstance(answers, dict):
            raise SystemExit(f'{args.answers} needs an "answers" object of named answers; write one '
                             'with --answers-template')
        session = Session(answers=answers)
    else:
        session = Session(args.answers.open() if args.answers else None)
    entered = []
    moved = review_parts(session, manifest, assignments)
    if moved:
        entered.append(f'{moved} component assignment(s)')
    review_geometry(session, assignments, load(package / 'proposal.json'), entered)
    review_joints(session, assignments, entered)
    review_motors(session, assignments, controls, form)
    review_buttons(session, assignments, form)
    review_measurements(session, form)

    if session.collect:
        questions = {key: f'{q["question"]}. Answer: {q["shape"]}' if q['shape'] else q['question']
                     for key, q in session.asked.items()}
        args.answers_template.write_text(json.dumps({
            '_README': ['Named answers for tools/import-review.py --answers. Each value is the final '
                        'answer, not a keystroke. null means nothing can be defaulted: it is a '
                        'measurement or a decision only you can make. Defaults shown are what an '
                        'interactive review would take on Enter; "skip" leaves a value unmeasured, '
                        'recorded as provisional and named by the simulator at every run.'],
            '_questions': questions,
            'answers': {key: q['default'] for key, q in session.asked.items()},
        }, indent=2) + '\n')
        print(f'\n{len(session.asked)} question(s) written by name to {args.answers_template}; '
              f'{sum(q["default"] is None for q in session.asked.values())} have no default')
        for key, q in session.asked.items():
            default = '' if q['default'] is None else f' [{q["default"]}]'
            print(f'  {key}{default}')
        return 0
    if session.structured:
        unknown = sorted(set(session.answers) - set(session.asked))
        for key in session.missing:
            print(f'  missing: {key}: {session.asked[key]["question"]}')
        for key, why in session.invalid:
            print(f'  invalid: {key}: {why}')
        for key in unknown:
            print(f'  not asked: {key} (this package has no such question; check the name)')
        if session.missing or session.invalid or unknown:
            print(f'\nthe answer file does not settle every question ({len(session.missing)} missing, '
                  f'{len(session.invalid)} invalid, {len(unknown)} not asked); nothing was written. '
                  'Write the full list with --answers-template')
            return 1

    for name, value in (('mass_kg', form.get('mass_kg')), ('height_m', form.get('height_m')),
                        ('drivetrain.external_ratio', (form.get('drivetrain') or {}).get('external_ratio'))):
        if value is None:
            session.provisional.append(name)
    # Where every value came from. Three columns, because "the simulator says 0.45 m"
    # is worth nothing unless you know whether that was measured, read off the CAD, or
    # a default nobody chose.
    print('\n--- where this robot\'s numbers come from ---')
    inferred = []
    if (package / 'proposal.json').exists():
        proposal = load(package / 'proposal.json') or {}
        drivetrain = proposal.get('drivetrain') or {}
        if drivetrain.get('wheel_radius_m'):
            inferred.append(f'wheel radius {drivetrain["wheel_radius_m"]:.5f} m and the '
                            f'{drivetrain.get("layout", "drive")} layout, from the CAD part catalogue')
        if proposal.get('pivot_candidates'):
            inferred.append(f'{len(proposal["pivot_candidates"])} pivot axis/axes, from coaxial '
                            'gear pairs in the CAD')
    if controls:
        inferred.append(f'{len(controls.get("motors", []))} motor port(s) and cartridge(s), and '
                        f'{len(controls.get("bindings", []))} button binding(s), from your program')
    print('  read from your CAD and your program:')
    for line in inferred or ['    (nothing)']:
        print(f'    - {line}' if inferred else line)
    print('  you entered in this review:')
    for line in entered or ['(nothing; everything was already filled in)']:
        print(f'    - {line}' if entered else f'    {line}')
    if session.provisional:
        print('  left unmeasured, recorded as provisional and named by the simulator at every run:')
        for name in session.provisional:
            print(f'    - {name}')

    assignments_path.write_text(json.dumps(assignments, indent=2) + '\n')
    form_path.write_text(json.dumps(form, indent=2) + '\n')
    print(f'\nwritten: {assignments_path}, {form_path}')
    return rerun(package, args.simulator)


if __name__ == '__main__':
    raise SystemExit(main())
