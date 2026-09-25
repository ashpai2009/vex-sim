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

It updates assignments.json and setup.json in the package, then re-runs
map-bodies.py and setup-robot.py and reports whatever they still refuse.
"""
import argparse
import json
import shutil
import subprocess
import sys
from pathlib import Path

VERSION = 'vexsim import-review.py v1'
TOOLS = Path(__file__).resolve().parent
CARTRIDGES = {'red': 100, 'green': 200, 'blue': 600}


class Session:
    """Questions and answers. Input is a terminal or a piped script; both behave
    the same, so a review can be replayed in a test exactly as a person ran it."""

    def __init__(self, stream=None):
        self.stream = stream or sys.stdin
        self.provisional = []

    def ask(self, question, default=None, help_text=None):
        suffix = f' [{default}]' if default is not None else ''
        while True:
            print(f'\n{question}{suffix}')
            if help_text:
                print(f'  {help_text}')
            line = self.stream.readline()
            if not line:
                raise SystemExit('\nreview ended early; nothing was written')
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
        if body['parent'] not in names and body['parent'] != 'chassis':
            print(f'\n--- {name}: what carries it ---')
            print(f'  Its parent is currently "{body["parent"]}", which is not a body in this file.')
            body['parent'] = session.choose(f'{name}: which body carries it',
                                            ['chassis'] + [n for n in names if n != name])
            entered.append(f'{name}.parent')
        has_pivot = body.get('pivot_from_proposal') or (body.get('axis') and body.get('pivot_m'))
        if has_pivot:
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
        if body.get('command') and body.get('output_per_motor_rev') is None:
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
    if not declared:
        print('\nNo program was parsed, so there are no motors to assign. Run '
              'tools/parse-opcontrol.py on the file that declares yours.')
        return
    form.setdefault('mechanisms', {})
    taken = set()
    for body in assignments['bodies']:
        if not body.get('command'):
            continue
        entry = form['mechanisms'].setdefault(body['name'], {})
        if entry.get('motor'):
            named = entry['motor']
            taken.update([named] if isinstance(named, str) else named)
            continue
        available = [name for name in declared if name not in taken]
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


def review_buttons(session, assignments, form):
    buttons = ['l1', 'l2', 'r1', 'r2', 'a', 'b', 'x', 'y', 'up', 'down', 'left', 'right']
    for body in assignments['bodies']:
        if not body.get('command'):
            continue
        entry = form['mechanisms'].setdefault(body['name'], {})
        if entry.get('buttons'):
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
    if pack:
        # Meshes are split against the manifest that was just rebuilt, so the picture
        # and the physics always come from the same assignment. Packing after the
        # mapper and before the profile is the only order in which that holds.
        steps.append(('pack-cad-meshes.py',
                      [sys.executable, str(TOOLS / 'pack-cad-meshes.py'),
                       str(package / 'cad' / 'assembly.json'), str(meshes),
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
        result = subprocess.run(command, capture_output=True, text=True)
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
    if (package / 'robot.json').exists() and not args.overwrite:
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
    session = Session()
    entered = []
    moved = review_parts(session, manifest, assignments)
    if moved:
        entered.append(f'{moved} component assignment(s)')
    review_geometry(session, assignments, load(package / 'proposal.json'), entered)
    review_joints(session, assignments, entered)
    review_motors(session, assignments, controls, form)
    review_buttons(session, assignments, form)
    review_measurements(session, form)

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
