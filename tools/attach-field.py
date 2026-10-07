#!/usr/bin/env python3
"""Give a locally imported robot profile the bundled Override field.

The simulator only loads a field_file beneath the profile's own directory, so a
private robot such as robots/local/1516X-tank cannot point at
robots/1516X/field.json directly. This copies that field next to the robot and
writes a separate launch profile with field_file set. The source robot.json is
never modified, so a CAD rebuild that regenerates it is picked up on the next
launch; the field copy is refreshed from the bundled file every time, so there
is still only one maintained field definition.

Fields taken from the reference profile: field_file, the field and wall sizes
when the robot does not set them, and the start pose, because the importer's
default (0, 0) start sits inside the centre Goal structure. A profile that
already names its own field_file is used unchanged.

Prints the path of the profile to launch.
"""
import argparse
import json
import os
import sys
import tempfile
from pathlib import Path

FIELD_SIZE_KEYS = ('field_side_m', 'wall_height_m', 'wall_thickness_m')
START_KEYS = ('start_x_m', 'start_y_m', 'start_heading_deg')


def write_atomic(path: Path, data: bytes) -> None:
    if path.is_file() and path.read_bytes() == data:
        return
    fd, temporary = tempfile.mkstemp(prefix=f'.{path.name}.', dir=path.parent)
    try:
        with os.fdopen(fd, 'wb') as handle:
            handle.write(data)
        os.replace(temporary, path)
    except BaseException:
        os.unlink(temporary)
        raise


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('profile', type=Path, help='local robot.json without a field')
    parser.add_argument('--reference', type=Path, default=Path('robots/1516X/robot.json'),
                        help='profile whose field_file and start pose to reuse')
    parser.add_argument('--output-name', default='robot.field.json',
                        help='generated profile name, written beside PROFILE')
    args = parser.parse_args()

    profile = json.loads(args.profile.read_text())
    if 'field_file' in profile:
        print(args.profile)
        return 0
    reference = json.loads(args.reference.read_text())
    if 'field_file' not in reference:
        print(f'{args.reference} has no field_file to reuse', file=sys.stderr)
        return 1
    field_source = args.reference.parent / reference['field_file']
    json.loads(field_source.read_text())  # refuse to attach a malformed field

    robot_dir = args.profile.parent
    # A dedicated generated name avoids replacing a team's own field.json.
    field_name = 'override-field.generated.json'
    write_atomic(robot_dir / field_name, field_source.read_bytes())

    launch = dict(profile)
    launch['_generated'] = (f'Written by tools/attach-field.py from {args.profile.name} and '
                            f'{field_source}; edit those instead, this file is replaced on launch.')
    launch['field_file'] = field_name
    for key in FIELD_SIZE_KEYS:
        if key not in launch and key in reference:
            launch[key] = reference[key]
    for key in START_KEYS:
        if key in reference:
            launch[key] = reference[key]

    output = robot_dir / args.output_name
    if output.resolve() == args.profile.resolve():
        print('refusing to overwrite the source profile', file=sys.stderr)
        return 1
    write_atomic(output, (json.dumps(launch, indent=1) + '\n').encode())
    print(output)
    return 0


if __name__ == '__main__':
    sys.exit(main())
