#!/usr/bin/env python3
"""Add an autonomous to a robot's Saved Autons list in the simulator.

SOURCE is a public GitHub URL (its pinned source is saved under the robot's
program/ folder, which Git ignores), a local PROS or VEXcode project folder
(rebuilt automatically whenever you edit it), or a built-in routine .json.
Code autons are built now so the first run from the simulator starts at once.
"""
import argparse
import json
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def slug(text):
    return re.sub(r'-+', '-', re.sub(r'[^a-z0-9]', '-', text.lower())).strip('-') or 'auton'


def detect_kind(folder):
    if (folder / 'project.pros').exists():
        return 'pros'
    if list(folder.glob('*.v5code')):
        return 'vexcode'
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('name', help='name shown in the Saved Autons list')
    parser.add_argument('source', help='GitHub URL, local project folder, or routine .json')
    parser.add_argument('--robot', type=Path, default=ROOT / 'robots/1516X',
                        help='robot folder containing robot.json (default: robots/1516X)')
    parser.add_argument('--sdk', choices=('pros', 'vexcode'), help='override project type detection')
    parser.add_argument('--no-build', action='store_true', help='build on first run instead of now')
    parser.add_argument('--start', help='where the robot lines up, as in setup: QUADRANT,WALL,FRACTION,HEADING '
                        '(e.g. R2,south,0.5,0 is the middle of the south wall facing into the field)')
    args = parser.parse_args()
    robot = args.robot.resolve()
    profile = robot / 'robot.json'
    if not profile.exists():
        parser.error(f'{profile} does not exist')

    if re.match(r'https?://', args.source):
        destination = robot / 'program' / slug(args.name)
        if destination.exists():
            parser.error(f'{destination} already exists; remove it to fetch the repository again')
        subprocess.run([sys.executable, str(ROOT / 'tools/audit-code-repo.py'), args.source, str(destination)],
                       check=True)
        folder = destination / 'source'
        stored = folder.relative_to(robot).as_posix()
    else:
        folder = Path(args.source).expanduser().resolve()
        if not folder.exists():
            parser.error(f'{folder} does not exist')
        stored = str(folder)
    if folder.suffix == '.json':
        kind = 'routine'
    else:
        kind = args.sdk or detect_kind(folder)
        if not kind:
            parser.error(f'{folder} has neither project.pros nor a .v5code file; pass --sdk')

    registry = robot / 'autons.json'
    document = json.loads(registry.read_text()) if registry.exists() else {'autons': []}
    document['autons'] = [entry for entry in document['autons'] if entry['name'] != args.name]
    entry = {'name': args.name, 'kind': kind, 'source': stored}
    if args.start:
        try:
            quadrant, wall, fraction, heading = args.start.split(',')
            entry['start'] = {'quadrant': quadrant.upper(), 'wall': wall.lower(),
                              'fraction': float(fraction), 'heading_deg': float(heading)}
        except ValueError:
            parser.error('--start must be QUADRANT,WALL,FRACTION,HEADING, e.g. R2,south,0.5,0')
    document['autons'].append(entry)
    registry.write_text(json.dumps(document, indent=2) + '\n')
    print(f'Saved "{args.name}" ({kind}) to {registry}')

    if kind != 'routine' and not args.no_build:
        # Same location the simulator computes, so it finds this build.
        executable = ROOT / 'build/autons' / slug(f'{robot.name}-{args.name}') / 'team-program'
        executable.parent.mkdir(parents=True, exist_ok=True)
        result = subprocess.run([sys.executable, str(ROOT / 'tools/build-pros-program.py'), '--sdk', kind,
                                 str(profile), str(folder), '--output', str(executable)])
        if result.returncode != 0:
            print('The auton is saved, but its code does not build yet; the simulator will show the error.',
                  file=sys.stderr)
            return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
