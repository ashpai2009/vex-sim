#!/usr/bin/env python3
"""Create, verify and seal a robot package: one directory that is the whole robot.

A robot profile on its own is not portable. It points at meshes, a field, a body
manifest and the CAD those came from, and the moment any of that is outside the
directory -- or named by an absolute path -- the robot works on one computer and
nowhere else. A package fixes that by holding everything and saying so:

    robots/<team>/
      package.json     this manifest: what is here, where it came from, and its state
      robot.json       the profile the simulator loads
      bodies.json      the reviewed component-to-body assignment and its joints
      proposal.json    what the CAD stated (tools/propose-mechanisms.py)
      controls.json    what the program stated (tools/parse-opcontrol.py)
      setup.json       the measured answers
      cad/             the converted assembly and its source
      program/         the source file the ports and bindings were read from
      local-assets/    render meshes

Every path in package.json is relative to the package directory, and `verify`
refuses any that is not, or that points outside it. Provenance is a SHA-256 of
each input plus the version of the tool that read it, so "which CAD is this
profile actually from" has an answer a year later.

    robot-package.py new  robots/myteam --name "My team" --cad my.step --program opcontrol.cpp
    robot-package.py verify robots/myteam
    robot-package.py seal robots/myteam --reviewed-by "your name"
    robot-package.py bundle robots/myteam [--include-source]
    robot-package.py install myteam.vexrobot.zip robots/myteam-copy
"""
import argparse
import datetime
import hashlib
import json
import math
import shutil
import subprocess
import tempfile
import zipfile
from pathlib import Path

VERSION = 'vexsim robot-package.py v1'
PACKAGE_VERSION = 1
# Named here rather than discovered, so a package missing one of them is a package
# with a hole in it and not merely a package that happens to look different.
ARTIFACTS = {
    'profile': ('robot.json', True),
    'bodies': ('bodies.json', False),
    'proposal': ('proposal.json', False),
    'controls': ('controls.json', False),
    'answers': ('setup.json', False),
    'assignments': ('assignments.json', False),
}


def digest(path):
    h = hashlib.sha256()
    with open(path, 'rb') as handle:
        for block in iter(lambda: handle.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def today():
    return datetime.date.today().isoformat()


def relative(package, path):
    """A path inside the package, or a refusal saying why it is not."""
    resolved = Path(path).resolve()
    root = package.resolve()
    try:
        return str(resolved.relative_to(root))
    except ValueError:
        raise SystemExit(f'{path} is outside the package directory {package}. Everything a robot '
                         'needs has to live in its own package, or the package is not portable.')


def record(package, path):
    return {'path': relative(package, path), 'sha256': digest(path),
            'bytes': Path(path).stat().st_size}


def create(args):
    package = args.directory
    if package.exists() and any(package.iterdir()):
        raise SystemExit(f'{package} already exists and is not empty; choose a new directory')
    for folder in ('cad', 'program', 'local-assets'):
        (package / folder).mkdir(parents=True, exist_ok=True)
    manifest = {
        'package_version': PACKAGE_VERSION,
        'name': args.name,
        'created': today(),
        'tool': VERSION,
        '_paths': 'every path below is relative to this file, so the package can be copied '
                  'to another computer and still work',
        'source': {},
        'artifacts': {},
        'assets': {'root': 'local-assets', 'files': 0, 'sha256': None},
        'review': {'state': 'unreviewed', 'unresolved': None, 'reviewed_by': None,
                   'reviewed_at': None,
                   '_note': 'unreviewed until robot-package.py seal is run, and seal refuses '
                            'while the body manifest still lists assignments needing review'},
    }
    if args.cad:
        target = package / 'cad' / Path(args.cad).name
        shutil.copy2(args.cad, target)
        manifest['source']['cad'] = record(package, target)
    if args.program:
        target = package / 'program' / Path(args.program).name
        shutil.copy2(args.program, target)
        manifest['source']['program'] = record(package, target)
    (package / 'package.json').write_text(json.dumps(manifest, indent=2) + '\n')
    print(f'{VERSION}\npackage created at {package}')
    print('  next: convert the CAD into cad/, then propose-mechanisms, parse-opcontrol,')
    print('        map-bodies and setup-robot, then robot-package.py verify')
    return 0


def refresh(package, manifest):
    """Re-record whatever is actually present, so the manifest follows the package."""
    for key, (filename, _) in ARTIFACTS.items():
        path = package / filename
        if path.exists():
            manifest['artifacts'][key] = record(package, path)
        else:
            manifest['artifacts'].pop(key, None)
    assets = sorted(p for p in (package / 'local-assets').rglob('*') if p.is_file()) \
        if (package / 'local-assets').exists() else []
    combined = hashlib.sha256()
    for asset in assets:
        combined.update(relative(package, asset).encode())
        combined.update(digest(asset).encode())
    manifest['assets'] = {'root': 'local-assets', 'files': len(assets),
                          'sha256': combined.hexdigest() if assets else None}
    for source in manifest.get('source', {}).values():
        path = package / source['path']
        if path.exists():
            source['bytes'] = path.stat().st_size
    return manifest


def check_paths(package, problems):
    """No absolute paths and no escapes, anywhere a robot profile points."""
    profile_path = package / 'robot.json'
    if not profile_path.exists():
        problems.append('no robot.json: the package has no profile to load')
        return
    profile = json.loads(profile_path.read_text())
    referenced = []
    if profile.get('field_file'):
        referenced.append(('field_file', profile['field_file']))
    for index, mesh in enumerate(profile.get('visual_meshes') or []):
        referenced.append((f'visual_meshes[{index}]', mesh.get('file', '')))
    for where, text in referenced:
        path = Path(text)
        if path.is_absolute():
            problems.append(f'{where} is an absolute path ({text}); it will not exist on anyone '
                            'else\'s computer')
        elif '..' in path.parts:
            problems.append(f'{where} climbs out of the package with "..": {text}')
        elif not (package / path).exists():
            problems.append(f'{where} points at {text}, which is not in the package')


def audit_bodies(package, problems, notes):
    """What a package can still get wrong after every individual tool was happy.

    The mapper proves its own manifest and the simulator validates its own profile,
    but neither sees the other. A component nobody assigned, a joint axis that is not
    a direction, or a moving body with no render geometry each produce a package that
    loads and is wrong on the field, so they are caught here rather than at launch.
    """
    bodies_path, profile_path = package / 'bodies.json', package / 'robot.json'
    if not bodies_path.exists() or not profile_path.exists():
        return
    manifest = json.loads(bodies_path.read_text())
    profile = json.loads(profile_path.read_text())

    coverage = manifest.get('coverage') or {}
    if coverage:
        unaccounted = coverage['components'] - coverage['assigned'] - coverage['excluded']
        if unaccounted:
            problems.append(f'{unaccounted} CAD component(s) are neither assigned to a body nor '
                            'excluded with a reason; re-run map-bodies.py')
        else:
            notes.append(f'{coverage["assigned"]} component(s) assigned, {coverage["excluded"]} '
                         f'excluded, {coverage["components"]} in the assembly: all accounted for')
    if manifest.get('review'):
        notes.append(f'{len(manifest["review"])} assignment(s) are still marked for review')

    for body in profile.get('bodies', []):
        name = body.get('name', '?')
        if body.get('joint', 'hinge') == 'fixed':
            continue
        axis = body.get('axis') or []
        if len(axis) != 3 or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in axis):
            problems.append(f'{name}: joint axis is not three finite numbers')
            continue
        length = math.sqrt(sum(v * v for v in axis))
        if length < 1e-9:
            problems.append(f'{name}: joint axis has no direction, so the joint has no axis to turn about')
        elif abs(length - 1) > .01:
            notes.append(f'{name}: joint axis is not a unit vector (length {length:.4f}); the '
                         'simulator normalises it on load, so the direction is what counts')
        if body.get('min') is None or body.get('max') is None or body['min'] >= body['max']:
            problems.append(f'{name}: travel does not increase, so nothing can move')

    meshes = profile.get('visual_meshes') or []
    if meshes:
        attached = {mesh['body'] for mesh in meshes}
        for body in profile.get('bodies', []):
            if body['name'] not in attached:
                notes.append(f'{body["name"]} has no render mesh of its own, so it draws as a '
                             'placeholder box while the rest of the robot is CAD')
        known = {'chassis', 'field'} | {f'wheel{i}' for i in range(max(4, len(profile.get('wheels') or [])))}
        known.update(b['name'] for b in profile.get('bodies', []))
        for mesh in meshes:
            if mesh['body'] not in known:
                problems.append(f'a render mesh is attached to "{mesh["body"]}", which is not a '
                                'body of this robot')


def verify(args):
    package = args.directory
    manifest_path = package / 'package.json'
    if not manifest_path.exists():
        raise SystemExit(f'{package} has no package.json; run robot-package.py new first')
    manifest = json.loads(manifest_path.read_text())
    problems, notes = [], []
    if manifest.get('package_version') != PACKAGE_VERSION:
        problems.append(f'package_version {manifest.get("package_version")} is not '
                        f'{PACKAGE_VERSION}')

    # Provenance: the inputs still hash to what they hashed to when recorded.
    for kind, source in (manifest.get('source') or {}).items():
        path = package / source['path']
        if not path.exists():
            problems.append(f'the {kind} this package was built from is gone: {source["path"]}')
        elif digest(path) != source['sha256']:
            problems.append(f'the {kind} at {source["path"]} has changed since the profile was '
                            'built; rebuild the profile or restore the file')
    if not manifest.get('source'):
        notes.append('no source CAD or program is recorded, so nothing states where this robot '
                     'came from')

    for key, (filename, required) in ARTIFACTS.items():
        path = package / filename
        recorded = (manifest.get('artifacts') or {}).get(key)
        if not path.exists():
            if required:
                problems.append(f'{filename} is missing, and a package without one is not a robot')
            continue
        if recorded and digest(path) != recorded['sha256']:
            problems.append(f'{filename} has changed since it was recorded; re-run verify with '
                            '--refresh once you have checked the change was meant')

    check_paths(package, problems)
    audit_bodies(package, problems, notes)

    # The manifest and the profile have to describe the same robot. They are built
    # by different tools at different times, and a package whose profile has bodies
    # its manifest never assigned is a package that was edited by hand and not re-run.
    bodies_path, profile_path = package / 'bodies.json', package / 'robot.json'
    if bodies_path.exists() and profile_path.exists():
        manifest_bodies = {b['name'] for b in json.loads(bodies_path.read_text())['bodies']
                           if b['joint'] not in ('fixed', 'builtin')}
        profile_bodies = {b['name'] for b in json.loads(profile_path.read_text()).get('bodies', [])}
        for name in sorted(profile_bodies - manifest_bodies):
            problems.append(f'the profile has a body "{name}" that the body manifest does not '
                            'assign any components to')
        for name in sorted(manifest_bodies - profile_bodies):
            notes.append(f'the manifest assigns components to "{name}", which the profile does '
                         'not simulate')

    # Does it load, and does it drive? The only check that is about the robot
    # rather than about the files.
    if args.simulator:
        for mode, seconds in (('forward', '2'), ('mechanisms', '2')):
            result = subprocess.run([str(args.simulator), str(profile_path), mode, seconds],
                                    capture_output=True, text=True)
            if result.returncode:
                problems.append(f'{mode}: {result.stdout.strip().splitlines()[-1] if result.stdout.strip() else result.stderr.strip()}')
            else:
                notes.append(f'{mode}: ' + (result.stdout.strip().splitlines() or [''])[-1])

    if args.refresh and not problems:
        (package / 'package.json').write_text(
            json.dumps(refresh(package, manifest), indent=2) + '\n')
        notes.append('package.json refreshed to match what is in the package')

    print(VERSION)
    print(f'  package {package} -- {manifest.get("name")}')
    print(f'  review state: {(manifest.get("review") or {}).get("state")}')
    for note in notes:
        print(f'  note: {note}')
    if problems:
        print('\nthis package does not hold together:')
        for problem in problems:
            print(f'  - {problem}')
        return 1
    print('\nevery recorded input still hashes the same, every path stays inside the package')
    return 0


def seal(args):
    package = args.directory
    manifest = json.loads((package / 'package.json').read_text())
    bodies_path = package / 'bodies.json'
    unresolved = []
    if bodies_path.exists():
        unresolved = json.loads(bodies_path.read_text()).get('review') or []
    # What an importer could not confirm (tools/import-onshape.py lists it): provisional
    # values, unreviewed program wiring and the report's "Check these" items.
    unconfirmed = (manifest.get('review') or {}).get('unreviewed') or []
    if (unresolved or unconfirmed) and not args.accept_review:
        print(VERSION)
        if unresolved:
            print(f'{len(unresolved)} assignment(s) are still marked for review. Resolve them in the '
                  'assignment file and re-run map-bodies.py, or pass --accept-review to record that '
                  'you looked at them and left them as they are:')
            for entry in unresolved[:10]:
                print(f'  - {entry["id"]:>4} {entry["name"][:44]:<44} -> {entry["body"]}: {entry["why"]}')
        if unconfirmed:
            print(f'{len(unconfirmed)} imported value(s) were taken from CAD or code without a measurement. '
                  'Measure them and re-import, or pass --accept-review to record that you looked at each '
                  'one (they stay provisional in robot.json either way):')
            for entry in unconfirmed[:40]:
                print(f'  - {entry[:110]}')
        return 1
    manifest = refresh(package, manifest)
    manifest['review'] = {
        'state': 'reviewed',
        'unresolved': [entry['id'] for entry in unresolved],
        'reviewed_by': args.reviewed_by,
        'reviewed_at': today(),
        '_note': ('accepted with the listed assignments left as the mapper placed them'
                  if unresolved else 'no assignment was left in doubt'),
    }
    if unconfirmed:
        manifest['review']['accepted_unverified'] = unconfirmed
        manifest['review']['_note'] += ('; the listed imported values were looked at and accepted '
                                        'unmeasured, and stay provisional in robot.json')
    (package / 'package.json').write_text(json.dumps(manifest, indent=2) + '\n')
    print(f'{VERSION}\nsealed {package} as reviewed by {args.reviewed_by} on {today()}')
    return 0


def bundle(args):
    """Make a portable runtime archive; private source is an explicit opt-in."""
    package = args.directory.resolve()
    profile_path = package / 'robot.json'
    if not profile_path.is_file():
        raise SystemExit(f'{package} has no robot.json to share')
    profile = json.loads(profile_path.read_text())
    files = {'robot.json'}
    if profile.get('field_file'):
        files.add(profile['field_file'])
    for mesh in profile.get('visual_meshes') or []:
        files.add(mesh['file'])
    if args.include_source:
        for name in ('cad', 'program', 'onshape'):
            folder = package / name
            if folder.exists():
                files.update(str(path.relative_to(package)) for path in folder.rglob('*') if path.is_file())
        for name in ('controls.json', 'setup.json', 'bodies.json', 'assignments.json',
                     'proposal.json', 'IMPORT_REPORT.md', 'mechanisms.json'):
            if (package / name).is_file():
                files.add(name)
    destination = (args.out or package.parent / (package.name + '.vexrobot.zip')).resolve()
    try:
        destination.relative_to(package)
        raise SystemExit('put the bundle outside the robot folder so it cannot include itself')
    except ValueError:
        pass
    entries = []
    for name in sorted(files):
        relative = Path(name)
        if relative.is_absolute() or '..' in relative.parts or not relative.parts:
            raise SystemExit(f'robot profile references an unsafe path: {name}')
        path = package / relative
        if path.is_symlink() or not path.is_file():
            raise SystemExit(f'robot bundle needs a regular file at {name}')
        try:
            path.resolve().relative_to(package)
        except ValueError:
            raise SystemExit(f'robot bundle file leaves its folder: {name}')
        entries.append((name, path))
    destination.parent.mkdir(parents=True, exist_ok=True)
    if destination.exists():
        raise SystemExit(f'{destination} already exists; choose --out to avoid replacing it')
    manifest = {'bundle_version': 1, 'robot': profile.get('name', package.name),
                'source_included': args.include_source,
                'files': {name: {'sha256': digest(path), 'bytes': path.stat().st_size}
                          for name, path in entries}}
    with zipfile.ZipFile(destination, 'x', compression=zipfile.ZIP_DEFLATED, compresslevel=6) as archive:
        for name, path in entries:
            archive.write(path, name)
        archive.writestr('bundle.json', json.dumps(manifest, indent=2) + '\n')
    print(f'{VERSION}\nportable robot bundle: {destination}\n'
          f'  {len(entries)} files, {destination.stat().st_size / 1_000_000:.1f} MB; '
          f'source {"included" if args.include_source else "excluded"}')
    print(f'install it with: ./sim install {destination} robots/NEW-NAME')
    return 0


def install(args):
    """Verify a shared bundle and extract it without touching an existing robot."""
    destination = args.directory.resolve()
    if destination.exists():
        raise SystemExit(f'{destination} already exists; choose a new robot folder')
    destination.parent.mkdir(parents=True, exist_ok=True)
    staged = Path(tempfile.mkdtemp(prefix='.vexrobot-install-', dir=destination.parent))
    try:
        with zipfile.ZipFile(args.archive) as archive:
            infos = [info for info in archive.infolist() if not info.is_dir()]
            if len(infos) > 10_000 or sum(info.file_size for info in infos) > 2_000_000_000:
                raise ValueError('bundle is too large (10,000 files or 2 GB uncompressed)')
            names = [info.filename for info in infos]
            if len(names) != len(set(names)) or 'bundle.json' not in names:
                raise ValueError('bundle has duplicate names or no bundle.json manifest')
            manifest = json.loads(archive.read('bundle.json'))
            if manifest.get('bundle_version') != 1 or not isinstance(manifest.get('files'), dict):
                raise ValueError('bundle manifest has an unsupported version or no files table')
            if set(names) != set(manifest['files']) | {'bundle.json'}:
                raise ValueError('bundle files do not match its manifest')
            for info in infos:
                name = info.filename
                path = Path(name)
                mode = info.external_attr >> 16
                if path.is_absolute() or '..' in path.parts or '\\' in name or not path.parts or \
                        (mode & 0o170000) == 0o120000:
                    raise ValueError(f'unsafe path or symbolic link in bundle: {name}')
                output = staged / path
                output.parent.mkdir(parents=True, exist_ok=True)
                h = hashlib.sha256()
                count = 0
                with archive.open(info) as source, output.open('wb') as target:
                    for block in iter(lambda: source.read(1 << 20), b''):
                        count += len(block)
                        h.update(block)
                        target.write(block)
                if name != 'bundle.json':
                    recorded = manifest['files'][name]
                    if count != recorded.get('bytes') or h.hexdigest() != recorded.get('sha256'):
                        raise ValueError(f'file hash or size differs from the bundle manifest: {name}')
        problems = []
        check_paths(staged, problems)
        if problems:
            raise ValueError('; '.join(problems))
        staged.rename(destination)
    except (OSError, ValueError, zipfile.BadZipFile, KeyError) as error:
        raise SystemExit(f'robot bundle could not be installed: {error}')
    finally:
        if staged.exists():
            shutil.rmtree(staged)
    print(f'installed {manifest.get("robot", "robot")} at {destination}\n'
          f'  drive it: ./sim drive {destination}')
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='action', required=True)
    new = sub.add_parser('new', help='scaffold a package')
    new.add_argument('directory', type=Path)
    new.add_argument('--name', required=True)
    new.add_argument('--cad', type=Path, help='the source STEP, copied in')
    new.add_argument('--program', type=Path, help='the source file the ports come from, copied in')
    check = sub.add_parser('verify', help='check the package holds together')
    check.add_argument('directory', type=Path)
    check.add_argument('--refresh', action='store_true', help='re-record hashes after a deliberate change')
    check.add_argument('--simulator', type=Path, help='path to vex-sim-headless, to also drive it')
    sealer = sub.add_parser('seal', help='record that a person reviewed this package')
    sealer.add_argument('directory', type=Path)
    sealer.add_argument('--reviewed-by', required=True)
    sealer.add_argument('--accept-review', action='store_true',
                        help='seal even though the body manifest still lists assignments in doubt')
    bundler = sub.add_parser('bundle', help='make a portable zip for sharing a driveable robot')
    bundler.add_argument('directory', type=Path)
    bundler.add_argument('--out', type=Path, help='destination zip (default: next to the robot folder)')
    bundler.add_argument('--include-source', action='store_true',
                         help='also include CAD, Onshape snapshot and program source; may be private and large')
    installer = sub.add_parser('install', help='verify and install a shared robot bundle')
    installer.add_argument('archive', type=Path)
    installer.add_argument('directory', type=Path, help='new robot folder to create')
    args = parser.parse_args()
    return {'new': create, 'verify': verify, 'seal': seal, 'bundle': bundle, 'install': install}[args.action](args)


if __name__ == '__main__':
    raise SystemExit(main())
