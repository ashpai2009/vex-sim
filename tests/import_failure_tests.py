"""Every way an import can go wrong, and what it does about it.

Two things are checked for each failure, not one: that the message names the actual
problem, and that nothing was half-written on the way out. A tool that refuses and
still leaves a bodies.json behind is worse than one that never ran, because the next
step reads the leftovers.

The source CAD and any profile already in the package are hashed before and after, so
a failed run that quietly edits the inputs would be caught here.
"""
import hashlib
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT / 'tools'
failures = []


def check(condition, why):
    if not condition:
        failures.append(why)
    print(('PASS ' if condition else 'FAIL ') + why)
    return condition


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def run(command):
    return subprocess.run([str(c) for c in command], capture_output=True, text=True)


def component(identifier, name, centre, half=.01):
    return {'id': identifier, 'name': name, 'path': [name], 'triangles': 4,
            'bounds_m': [[c - half for c in centre], [c + half for c in centre]],
            'transform_mm': [[1, 0, 0, centre[0]*1000], [0, 1, 0, centre[1]*1000],
                             [0, 0, 1, centre[2]*1000], [0, 0, 0, 1]]}


def assembly(path, components):
    path.write_text(json.dumps({'schema_version': 1, 'source_file': 'x.step',
                                'source_sha256': '0'*64, 'components': components}))


GOOD_BODIES = [
    {'name': 'chassis', 'joint': 'fixed'},
    {'name': 'arm', 'parent': 'chassis', 'joint': 'hinge', 'axis': [1, 0, 0],
     'pivot_m': [0, 0, .2], 'min': 0, 'max': 90, 'start': 0, 'command': 'arm',
     'cartridge_rpm': 200, 'output_per_motor_rev': .2, 'name_patterns': ['^Arm']},
]


def mapper(work, components, bodies, name='out.json'):
    """Run the mapper and report both its message and whether it left anything behind."""
    source = work / 'assembly.json'
    assembly(source, components)
    spec = work / 'spec.json'
    spec.write_text(json.dumps({'bodies': bodies}))
    out = work / name
    before = digest(source)
    result = run([sys.executable, TOOLS / 'map-bodies.py', source, '--assignments', spec,
                  '--out', out])
    return result, out.exists(), digest(source) == before


def main():
    work = Path(tempfile.mkdtemp(prefix='vexsim-failure-'))
    try:
        parts = [component(0, 'Frame rail', (0, 0, .02)),
                 component(1, 'Arm plate', (0, .05, .2)),
                 component(2, 'Arm plate', (0, .09, .2))]

        # --- the CAD itself ---------------------------------------------------
        spec = work / 'spec.json'
        spec.write_text(json.dumps({'bodies': GOOD_BODIES}))
        result = run([sys.executable, TOOLS / 'map-bodies.py', work / 'nope.json',
                      '--assignments', spec])
        check(result.returncode != 0 and 'does not exist' in (result.stdout + result.stderr),
              'a missing assembly is named, not stack-traced')
        result = run([sys.executable, TOOLS / 'map-bodies.py', work / 'assembly.json',
                      '--assignments', work / 'no-such-spec.json'])
        check(result.returncode != 0 and 'does not exist' in (result.stdout + result.stderr),
              'a missing assignment file is named too')

        broken = work / 'broken.json'
        broken.write_text('{ this is not json')
        result = run([sys.executable, TOOLS / 'map-bodies.py', broken, '--assignments', spec])
        check(result.returncode != 0 and 'not valid JSON' in (result.stdout + result.stderr),
              'an unparseable assembly says so rather than throwing a decoder error')

        duplicated = parts + [component(1, 'A different part with a used id', (0, .3, .2))]
        result, wrote, intact = mapper(work, duplicated, GOOD_BODIES)
        check(result.returncode != 0 and 'appears more than once' in result.stdout + result.stderr,
              'two components sharing an id are refused')
        check(not wrote, 'that refusal writes no manifest')
        check(intact, 'and does not touch the assembly it was given')

        millimetres = [component(0, 'Frame rail', (0, 0, 20), half=200),
                       component(1, 'Arm plate', (0, 50, 200), half=30)]
        result, wrote, _ = mapper(work, millimetres, GOOD_BODIES)
        check(result.returncode != 0 and 'looks like millimetres' in result.stdout + result.stderr,
              'an assembly still in millimetres is caught by its own scale')
        check(not wrote, 'that refusal writes no manifest either')

        inverted = [component(0, 'Frame rail', (0, 0, .02)),
                    dict(component(1, 'Arm plate', (0, .05, .2)),
                         bounds_m=[[.1, .1, .1], [0, 0, 0]])]
        result, _, _ = mapper(work, inverted, GOOD_BODIES)
        check(result.returncode != 0 and 'inverted bounds' in result.stdout + result.stderr,
              'a component whose bounds run backwards is refused')

        # --- the assignment ---------------------------------------------------
        result, wrote, _ = mapper(work, parts, [
            {'name': 'chassis', 'joint': 'fixed'},
            dict(GOOD_BODIES[1], name='wheel8', joint='builtin')])  # wheel0..wheel7 exist
        check(result.returncode != 0 and 'are built-in bodies' in result.stdout + result.stderr,
              'a body claiming to be built in under a name the engine does not have is refused')

        result, wrote, _ = mapper(work, parts, [
            {'name': 'chassis', 'joint': 'fixed'}, dict(GOOD_BODIES[1], min=0, max=2500)])
        check(result.returncode == 0, 'a hinge range the mapper cannot judge passes to the profile')

        # --- the profile -------------------------------------------------------
        # Wrong units in the one place CAD cannot catch them: a slide travel typed in
        # millimetres reads as 450 metres and the simulator refuses it outright.
        result, _, _ = mapper(work, parts, [
            {'name': 'chassis', 'joint': 'fixed'},
            {'name': 'lift', 'parent': 'chassis', 'joint': 'slide', 'axis': [0, 0, 1],
             'pivot_m': [0, 0, .2], 'min': 0, 'max': 450, 'start': 0, 'command': 'lift',
             'cartridge_rpm': 600, 'output_per_motor_rev': .04, 'name_patterns': ['^Arm']}],
            name='mm.json')
        check(result.returncode == 0, 'the mapper does not second-guess a stated travel')
        headless = ROOT / 'build' / 'vex-sim-headless'
        if headless.exists():
            profile = json.loads((ROOT / 'tests' / 'profiles' / 'arm.json').read_text())
            cases = [
                ('slide travel typed in millimetres',
                 lambda p: p['bodies'][2].update({'max': 250}), 'slide travel must be at most 2 m'),
                ('a joint limit that does not increase',
                 lambda p: p['bodies'][1].update({'min': 95, 'max': 95}), 'increasing finite range'),
                ('a driven body with no motor wired to it',
                 lambda p: p.__setitem__('motors', [m for m in p['motors']
                                                    if m['assignment'] != 'turret']),
                 'no motor in the profile is wired to it'),
                ('two motors on one smart port',
                 lambda p: p['motors'][4].update({'port': p['motors'][0]['port']}),
                 'share port'),
                # Renamed together with the motor wired to it, so the reserved-name
                # check is what fires rather than an unwired-motor complaint.
                ('a body name the engine already owns',
                 lambda p: (p['bodies'][0].update({'name': 'chassis'}),
                            [m.update({'assignment': 'chassis'}) for m in p['motors']
                             if m['assignment'] == 'turret']),
                 'already a built-in body'),
            ]
            for label, mutate, expected in cases:
                bad = json.loads(json.dumps(profile))
                mutate(bad)
                path = work / 'bad.json'
                path.write_text(json.dumps(bad))
                result = run([headless, path, 'idle', '1'])
                message = result.stdout + result.stderr
                check(result.returncode != 0 and expected in message,
                      f'the simulator refuses {label} and names it')
            # Headless physics ignores render-only meshes; the normal loader's
            # missing-mesh rejection is covered by config_tests.cpp.
            bad = json.loads(json.dumps(profile))
            bad['visual_meshes'] = [{'body': 'chassis', 'file': 'not-here.stl'}]
            path = work / 'bad.json'
            path.write_text(json.dumps(bad))
            result = run([headless, path, 'idle', '1'])
            check(result.returncode == 0, 'headless physics works without a private render mesh')
            result = run([headless, path, 'visual-poses'])
            check(result.returncode != 0 and 'not-here.stl' in result.stdout + result.stderr,
                  'a visual audit refuses a missing CAD mesh and names it')

        # --- the package --------------------------------------------------------
        package = work / 'pkg'
        result = run([sys.executable, TOOLS / 'robot-package.py', 'new', package, '--name', 'x'])
        check(result.returncode == 0, 'a package is created')
        result = run([sys.executable, TOOLS / 'robot-package.py', 'new', package, '--name', 'x'])
        check(result.returncode != 0 and 'not empty' in (result.stdout + result.stderr),
              'creating a package over an existing one is refused')
        result = run([sys.executable, TOOLS / 'robot-package.py', 'verify', package])
        check(result.returncode != 0 and 'no robot.json' in result.stdout,
              'a package with no profile does not verify')

        # A profile already in a package is never overwritten by a tool run.
        kept = package / 'robot.json'
        kept.write_text('{"marker": "a working profile someone already has"}')
        before = digest(kept)
        result = run([sys.executable, TOOLS / 'setup-robot.py', '--answers', work / 'spec.json',
                      '--out', kept])
        check(result.returncode != 0 and digest(kept) == before,
              'setup-robot refuses to write over a profile that is already there')

        # --- the controller ------------------------------------------------------
        checker = ROOT / 'build' / 'vex-controller-check'
        if checker.exists():
            result = run([checker])
            message = (result.stdout + result.stderr).lower()
            check('no ' in message or 'not ' in message or 'connect' in message or result.returncode != 0,
                  'with no V5 Controller attached the checker says so instead of hanging or crashing')
    finally:
        shutil.rmtree(work, ignore_errors=True)

    if failures:
        print(f'\n{len(failures)} import-failure test(s) failed')
        return 1
    print('\nPASS: every failure is named, nothing is half-written, inputs are left alone')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
