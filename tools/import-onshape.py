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
import importlib.util
import json
import math
import shutil
import subprocess
import sys
from pathlib import Path

TOOLS = Path(__file__).resolve().parent
ROOT = TOOLS.parent
SOURCE_SUFFIXES = {'.c', '.cc', '.cpp', '.cxx', '.h', '.hh', '.hpp', '.hxx'}
SKIP_FOLDERS = {'.git', '.deps', 'build', 'build-release', 'node_modules', '__pycache__'}


def program_sources(files, root):
    """List source files deterministically without flattening different directories."""
    found, seen = [], set()
    if root:
        root = root.resolve()
        if not root.is_dir():
            raise ValueError(f'program root is not a directory: {root}')
        directories = [root / name for name in ('src', 'include', 'lib') if (root / name).is_dir()]
        directories = directories or [root]
        for directory in directories:
            try:
                directory.resolve().relative_to(root)
            except ValueError:
                raise ValueError(f'project source directory points outside the selected repository: {directory}')
            for path in sorted(directory.rglob('*')):
                if not path.is_file() or path.suffix.lower() not in SOURCE_SUFFIXES:
                    continue
                if any(part in SKIP_FOLDERS or part.startswith('.') for part in path.relative_to(root).parts):
                    continue
                resolved = path.resolve()
                try:
                    resolved.relative_to(root)
                except ValueError:
                    raise ValueError(f'project source points outside the selected repository: {path}')
                if resolved not in seen:
                    found.append((resolved, Path('project') / path.relative_to(root)))
                    seen.add(resolved)
    for path in files:
        resolved = path.resolve()
        if not resolved.is_file():
            raise ValueError(f'program source does not exist: {path}')
        if resolved.suffix.lower() not in SOURCE_SUFFIXES:
            raise ValueError(f'program source is not a C/C++ file: {path}')
        if resolved not in seen:
            found.append((resolved, Path('explicit') / f'{len(found) + 1:03d}' / resolved.name))
            seen.add(resolved)
    if len(found) > 300 or sum(path.stat().st_size for path, _ in found) > 5_000_000:
        raise ValueError('program selection is too large (300 files or 5 MB); pass only the robot source '
                         'and headers with --program')
    return found


def checked_controls(path):
    """A hand-authored or externally generated controls proposal for custom code."""
    try:
        data = json.loads(path.read_text())
    except (OSError, ValueError) as error:
        raise ValueError(f'cannot read controls file {path}: {error}')
    if not isinstance(data, dict) or data.get('schema_version') != 1:
        raise ValueError('controls file must be a schema_version 1 JSON object')
    if not isinstance(data.get('motors'), list) or not isinstance(data.get('bindings'), list):
        raise ValueError('controls file needs motors and bindings arrays')
    for motor in data['motors']:
        if not isinstance(motor, dict) or not isinstance(motor.get('name'), str) or not motor['name'] \
                or not isinstance(motor.get('ports'), list) or not motor['ports'] \
                or any(type(port) is not int or port < 1 or port > 21 for port in motor['ports']):
            raise ValueError('each controls motor needs a name and V5 smart ports 1-21')
        if motor.get('cartridge') not in ('red', 'green', 'blue'):
            raise ValueError(f'motor {motor["name"]} needs cartridge red, green or blue')
        if motor.get('wheel') is not None and motor['wheel'] not in (
                'front_left', 'front_right', 'rear_left', 'rear_right', 'back_left', 'back_right'):
            raise ValueError(f'motor {motor["name"]} names an unknown drive wheel')
        if motor.get('wheel') is not None and len(motor['ports']) != 1:
            raise ValueError(f'motor {motor["name"]} needs one port for its drive wheel')
    for binding in data['bindings']:
        if not isinstance(binding, dict) or not all(k in binding for k in ('motor', 'button', 'direction')):
            raise ValueError('each controls binding needs motor, button and direction')
        if binding['direction'] not in (-1, 1):
            raise ValueError('controls binding direction must be +1 or -1')
    data.setdefault('axes', {})
    data.setdefault('drivetrain', {})
    data.setdefault('pistons', [])
    data.setdefault('piston_bindings', [])
    if not isinstance(data['pistons'], list):
        raise ValueError('pistons must be an array')
    piston_names, piston_ports = set(), set()
    for piston in data['pistons']:
        if not isinstance(piston, dict) or not isinstance(piston.get('name'), str) or not piston['name'] \
                or piston['name'] in piston_names or piston.get('port') not in tuple('ABCDEFGH') \
                or piston['port'] in piston_ports:
            raise ValueError('each pneumatic output needs a unique name and 3-wire port A-H')
        piston_names.add(piston['name'])
        piston_ports.add(piston['port'])
    if not isinstance(data['piston_bindings'], list):
        raise ValueError('piston_bindings must be an array')
    for binding in data['piston_bindings']:
        if not isinstance(binding, dict) or binding.get('piston') not in piston_names \
                or binding.get('button') not in ('a', 'b', 'x', 'y', 'l1', 'l2', 'r1', 'r2',
                                                'up', 'down', 'left', 'right') \
                or binding.get('action') not in ('toggle', 'extend', 'retract'):
            raise ValueError('each pneumatic binding needs a known piston, V5 button and action')
    data.setdefault('reviewed', False)
    return data


def write_package_manifest(package, proof):
    """package.json in tools/robot-package.py's format, so verify and seal work on an import.

    Provenance is the files inside the package (the fetched document when it was
    fetched into the package, the converted assembly and the program copies). The
    review starts unreviewed and lists what the import could not confirm: every
    provisional profile value, unreviewed program controls and each "Check these" item.
    A re-import resets the review, because the profile it covered has been rebuilt.
    """
    spec = importlib.util.spec_from_file_location('robot_package', TOOLS / 'robot-package.py')
    robot_package = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(robot_package)
    manifest_path = package / 'package.json'
    try:
        previous = json.loads(manifest_path.read_text()) if manifest_path.exists() else {}
    except ValueError:
        previous = {}
    if (previous.get('review') or {}).get('state') == 'reviewed':
        print(f'\nnote: {manifest_path} recorded a review of the previous profile; this import rebuilt the '
              'profile, so the review is reset to unreviewed')
    profile = json.loads((package / 'robot.json').read_text())
    sources = {}
    for label, path in (('onshape document', package / 'onshape' / 'assembly.json'),
                        ('converted assembly', package / 'cad' / 'assembly.json'),
                        ('onshape mates', package / 'cad' / 'mates.json')):
        if path.is_file():
            sources[label] = robot_package.record(package, path)
    if (package / 'program').is_dir():
        for path in sorted(p for p in (package / 'program').rglob('*') if p.is_file()):
            sources[f'program {path.relative_to(package / "program")}'] = robot_package.record(package, path)
    unreviewed = list(profile.get('provisional') or [])
    controls_path = package / 'controls.json'
    if controls_path.exists() and not json.loads(controls_path.read_text()).get('reviewed'):
        unreviewed.append('controls.json: ports, cartridges and buttons read from the program')
    reasoning_path = package / 'mechanisms.json'
    checks = json.loads(reasoning_path.read_text()).get('checks', []) if reasoning_path.exists() else []
    unreviewed += [f'check: {text}' for text in checks]
    manifest = {
        'package_version': robot_package.PACKAGE_VERSION,
        'name': profile.get('name', package.name),
        'created': previous.get('created') or robot_package.today(),
        'tool': robot_package.VERSION,
        'importer': 'tools/import-onshape.py',
        '_paths': 'every path below is relative to this file, so the package can be copied '
                  'to another computer and still work',
        'source': sources,
        'artifacts': {},
        'assets': {},
        'physics_proof': proof,
        'review': {'state': 'unreviewed', 'unresolved': None, 'reviewed_by': None, 'reviewed_at': None,
                   'unreviewed': unreviewed,
                   '_note': 'taken from CAD or code without a measurement. robot-package.py seal refuses '
                            'while this list is not empty unless --accept-review records that a person '
                            'looked at each item; sealing does not make a value measured'},
    }
    manifest = robot_package.refresh(package, manifest)
    manifest_path.write_text(json.dumps(manifest, indent=2) + '\n')
    return unreviewed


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
    parser.add_argument('--program-root', type=Path,
                        help='a local PROS/VEXcode project or library checkout; scan src/, include/ and lib/')
    parser.add_argument('--controls-file', type=Path,
                        help='normalized controls JSON when a custom code library cannot be parsed')
    parser.add_argument('--field', type=Path, help='a field.json to drive on (copied into the package)')
    parser.add_argument('--robot-name', help='display name supplied in Robot Studio')
    parser.add_argument('--mass-kg', type=float, help='measured whole-robot mass, including battery')
    parser.add_argument('--external-ratio', type=float,
                        help='drive motor revolutions per wheel revolution')
    parser.add_argument('--simulator', type=Path, default=ROOT / 'build' / 'vex-sim-headless')
    parser.add_argument('--max-calls', type=int, default=40,
                        help='most Onshape API calls this import may spend (default 40; a robot is usually 8-15)')
    parser.add_argument('--per-part', action='store_true',
                        help='fetch one mesh per distinct part instead of one glTF export (hundreds of calls)')
    parser.add_argument('--rebuild', action='store_true',
                        help='keep assignments.json and setup.json as edited; redo only what follows them')
    args = parser.parse_args()
    if args.robot_name is not None and (not args.robot_name.strip() or
                                        len(args.robot_name) > 80 or
                                        any(ord(c) < 32 for c in args.robot_name)):
        parser.error('--robot-name must be 1-80 printable characters')
    if args.mass_kg is not None and (not math.isfinite(args.mass_kg) or
                                     not 1 <= args.mass_kg <= 30):
        parser.error('--mass-kg must be between 1 and 30')
    if args.external_ratio is not None and (not math.isfinite(args.external_ratio) or
                                           not 0.1 <= args.external_ratio <= 20):
        parser.error('--external-ratio must be between 0.1 and 20')
    try:
        sources = program_sources(args.program, args.program_root)
        controls_override = checked_controls(args.controls_file) if args.controls_file else None
    except ValueError as error:
        parser.error(str(error))
    if args.rebuild and args.controls_file:
        parser.error('--controls-file changes wiring; import normally instead of using --rebuild')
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
        if sources:
            (package / 'program').mkdir(exist_ok=True)
            copies = []
            for path, relative in sources:
                copy = package / 'program' / relative
                copy.parent.mkdir(parents=True, exist_ok=True)
                if path != copy.resolve():
                    shutil.copyfile(path, copy)
                copies.append(copy)
            if not controls_override:
                if run('parse-opcontrol', [python, TOOLS / 'parse-opcontrol.py', *copies,
                                           '--out', package / 'controls.json'], quiet=True):
                    return 1
                controls = package / 'controls.json'
        if controls_override is not None:
            controls = package / 'controls.json'
            controls.write_text(json.dumps(controls_override, indent=2) + '\n')
            print('\nusing the supplied controls mapping for this codebase')
        elif not sources:
            print('\nno program source given: mechanisms will have no buttons until setup.json names their motors')
        command = [python, TOOLS / 'mates-to-bodies.py', package]
        if controls:
            command += ['--controls', controls]
        code = run('mates-to-bodies', command)
        if code:
            print(f'\nmates-to-bodies found things it cannot decide; see {package / "IMPORT_REPORT.md"}. '
                  'Fix the CAD and re-import, or edit setup.json / assignments.json and run with --rebuild.')
            return 1
    if args.robot_name is not None or args.mass_kg is not None or args.external_ratio is not None:
        setup_file = package / 'setup.json'
        setup = json.loads(setup_file.read_text())
        changes = []
        if args.robot_name is not None:
            setup['name'] = args.robot_name.strip()
            changes.append(f'- Display name: {setup["name"]}')
        if args.mass_kg is not None:
            setup['mass_kg'] = args.mass_kg
            # A weighing replaces Onshape's sum, so the total is no longer a guess.
            setup['provisional'] = [name for name in setup.get('provisional') or [] if name != 'mass_kg']
            changes.append(f'- Measured mass: {args.mass_kg:g} kg')
        if args.external_ratio is not None:
            setup.setdefault('drivetrain', {})['external_ratio'] = args.external_ratio
            changes.append(f'- Drive motor revolutions per wheel: {args.external_ratio:g}')
        setup_file.write_text(json.dumps(setup, indent=2) + '\n')
        report_file = package / 'IMPORT_REPORT.md'
        if report_file.exists():
            report = report_file.read_text().split('\n## Robot Studio setup\n', 1)[0]
            report_file.write_text(report.rstrip() + '\n\n## Robot Studio setup\n\n' +
                                   '\n'.join(changes) + '\n')
        print('\nRobot Studio setup: ' + '; '.join(line[2:] for line in changes))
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

    proof = 'skipped: simulator not built'
    if args.simulator.exists():
        for mode in ('forward', 'mechanisms'):
            if run(f'prove it: {mode}', [args.simulator, package / 'robot.json', mode, '2'], quiet=True):
                print(f'\nthe profile was written but the robot failed "{mode}"; see above')
                return 1
        proof = 'forward and mechanisms passed (buildable, not measured)'
    else:
        print(f'\n{args.simulator} not built; skipping the physics proof')
    unreviewed = write_package_manifest(package, proof)
    print(f'\nimported. Drive it:  ./build/vex-sim {package / "robot.json"}')
    print(f'Decisions to look over: {package / "IMPORT_REPORT.md"}')
    print(f'{len(unreviewed)} item(s) are unreviewed (package.json review.unreviewed). Check each on the robot, '
          'remove what you measured from setup.json "provisional" and re-run with --rebuild; then record the '
          f'review with: tools/robot-package.py seal {package} --reviewed-by "NAME"')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
