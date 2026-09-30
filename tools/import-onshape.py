#!/usr/bin/env python3
"""Onshape assembly + robot program -> a robot you can drive. One command.

    import-onshape.py robots/myteam --url https://cad.onshape.com/documents/... \\
        --program ~/pros/src/main.cpp [--program ~/pros/include/robot.hpp] \\
        [--field robots/1516X/field.json]

Or, with a folder fetch-onshape.py already wrote (no API calls at all):

    import-onshape.py robots/myteam --fetched robots/myteam/onshape --program main.cpp

Runs, in order, and stops at the first step that refuses:

  fetch-onshape.py     the document, as raw API responses        -> onshape/
  onshape-assembly.py  parts, meshes, mates in assembly metres   -> cad/
  parse-opcontrol.py   motors, ports, buttons, drive sides        -> controls.json
  mates-to-bodies.py   what moves, what drives it, what it is for -> assignments, setup
  map-bodies.py        the checked body manifest                  -> bodies.json
  pack-cad-meshes.py   meshes split by body                       -> local-assets/packed
  setup-robot.py       the profile                                -> robot.json
  vex-sim-headless     drive forward, work every mechanism        (proof it moves)

Every decision made on thin evidence is in IMPORT_REPORT.md. To correct one, edit
setup.json or assignments.json and run with --rebuild, which re-runs the steps
after mates-to-bodies and keeps your edits.
"""
import argparse
import json
import shutil
import subprocess
import sys
from pathlib import Path

TOOLS = Path(__file__).resolve().parent
ROOT = TOOLS.parent


def run(label, command, quiet=False):
    print(f'\n=== {label} ===', flush=True)
    result = subprocess.run([str(c) for c in command], capture_output=True, text=True)
    text = (result.stdout or '') + (result.stderr or '')
    if quiet and not result.returncode:
        text = '\n'.join(text.strip().splitlines()[-3:])
    print(text.rstrip())
    return result.returncode


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('package', type=Path, help='robot folder to create or update, e.g. robots/myteam')
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--url', help='the Onshape assembly tab link')
    source.add_argument('--fetched', type=Path, help='a folder fetch-onshape.py already wrote')
    parser.add_argument('--program', type=Path, action='append', default=[],
                        help='a source file declaring motors and opcontrol; repeat for several')
    parser.add_argument('--field', type=Path, help='a field.json to drive on (copied into the package)')
    parser.add_argument('--simulator', type=Path, default=ROOT / 'build' / 'vex-sim-headless')
    parser.add_argument('--max-calls', type=int, default=40,
                        help='most Onshape API calls this import may spend (default 40; a robot is usually 8-15)')
    parser.add_argument('--per-part', action='store_true',
                        help='fetch one mesh per distinct part instead of one glTF export (hundreds of calls)')
    parser.add_argument('--rebuild', action='store_true',
                        help='keep assignments.json and setup.json as edited; redo only what follows them')
    args = parser.parse_args()
    package = args.package
    package.mkdir(parents=True, exist_ok=True)
    python = sys.executable

    if not args.rebuild:
        fetched = args.fetched or package / 'onshape'
        if args.url:
            if run('fetch-onshape', [python, TOOLS / 'fetch-onshape.py', args.url, fetched,
                                     '--max-calls', args.max_calls] + (['--per-part'] if args.per_part else [])):
                return 1
        elif not (fetched / 'assembly.json').exists():
            raise SystemExit('give --url, or --fetched with a folder fetch-onshape.py wrote')
        if (package / 'cad').exists():
            shutil.rmtree(package / 'cad')
        if run('onshape-assembly', [python, TOOLS / 'onshape-assembly.py', fetched, package / 'cad']):
            return 1
        controls = None
        if args.program:
            (package / 'program').mkdir(exist_ok=True)
            copies = []
            for path in args.program:
                copy = package / 'program' / path.name
                if path.resolve() != copy.resolve():
                    shutil.copyfile(path, copy)
                copies.append(copy)
            if run('parse-opcontrol', [python, TOOLS / 'parse-opcontrol.py', *copies,
                                       '--out', package / 'controls.json'], quiet=True):
                return 1
            controls = package / 'controls.json'
        else:
            print('\nno --program given: mechanisms will have no buttons until setup.json names their motors')
        command = [python, TOOLS / 'mates-to-bodies.py', package]
        if controls:
            command += ['--controls', controls]
        code = run('mates-to-bodies', command)
        if code:
            print(f'\nmates-to-bodies found things it cannot decide; see {package / "IMPORT_REPORT.md"}. '
                  'Fix the CAD and re-import, or edit setup.json / assignments.json and run with --rebuild.')
            return 1
    if args.field:
        shutil.copyfile(args.field, package / 'field.json')

    for stale in (package / 'bodies.json', package / 'robot.json'):
        if stale.exists():
            stale.unlink()
    if (package / 'local-assets' / 'packed').exists():
        shutil.rmtree(package / 'local-assets' / 'packed')
    if run('map-bodies', [python, TOOLS / 'map-bodies.py', package / 'cad' / 'assembly.json',
                          '--assignments', package / 'assignments.json', '--proposal', package / 'proposal.json',
                          '--out', package / 'bodies.json'], quiet=True):
        return 1
    if run('pack-cad-meshes', [python, TOOLS / 'pack-cad-meshes.py', package / 'cad' / 'assembly.json',
                               package / 'local-assets' / 'packed', '--bodies', package / 'bodies.json'], quiet=True):
        return 1
    command = [python, TOOLS / 'setup-robot.py', '--answers', package / 'setup.json',
               '--proposal', package / 'proposal.json', '--bodies', package / 'bodies.json',
               '--meshes', package / 'local-assets' / 'packed', '--out', package / 'robot.json',
               '--assembly', package / 'cad' / 'assembly.json']
    if (package / 'controls.json').exists():
        command += ['--controls', package / 'controls.json']
    if run('setup-robot', command):
        return 1
    if (package / 'field.json').exists():
        profile = json.loads((package / 'robot.json').read_text())
        profile['field_file'] = 'field.json'
        field = json.loads((package / 'field.json').read_text())
        if field.get('field_side_m'):
            profile['field_side_m'] = field['field_side_m']
        # The field's centre is usually a scoring structure; start where a driver
        # would, at the alliance wall facing in, as the 1516X profile does.
        profile['start_x_m'], profile['start_y_m'], profile['start_heading_deg'] = 0.0, -1.2, 0.0
        (package / 'robot.json').write_text(json.dumps(profile, indent=2) + '\n')

    if args.simulator.exists():
        for mode in ('forward', 'mechanisms'):
            if run(f'prove it: {mode}', [args.simulator, package / 'robot.json', mode, '2'], quiet=True):
                print(f'\nthe profile was written but the robot failed "{mode}"; see above')
                return 1
    else:
        print(f'\n{args.simulator} not built; skipping the physics proof')
    print(f'\nimported. Drive it:  ./build/vex-sim {package / "robot.json"}')
    print(f'Decisions to look over: {package / "IMPORT_REPORT.md"}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
