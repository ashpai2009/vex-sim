#!/usr/bin/env python3
"""Build original PROS C++ sources for the simulator's virtual V5 devices."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import tempfile
import shutil
import sys

ROOT = Path(__file__).resolve().parents[1]

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sdk', choices=('pros', 'vexcode'), default='pros')
    parser.add_argument('profile', type=Path)
    parser.add_argument('sources', nargs='+', help='Original .cpp source files followed by optional -I/-D flags')
    parser.add_argument('--output', type=Path, default=ROOT / 'build/pros-team-program')
    args, extra = parser.parse_known_args()
    args.sources.extend(extra)
    profile = json.loads(args.profile.read_text())
    ports = [''] * 22
    wheels = [-1] * 22
    reversed_ports = [False] * 22
    rpm = [0] * 22
    for motor in profile.get('motors', []):
        port = motor['port']
        assignment = motor['assignment']
        if not 1 <= port <= 21 or ports[port]:
            parser.error(f'port {port} must be unique and in 1..21')
        if len(assignment.encode()) >= 48:
            parser.error(f'assignment name is too long: {assignment}')
        ports[port] = assignment
        reversed_ports[port] = bool(motor.get('reversed', False))
        rpm[port] = int(motor.get('cartridge_rpm', profile.get('free_speed_rpm', 200)))
        if assignment.startswith('wheel') and assignment[5:].isdigit():
            wheels[port] = int(assignment[5:])
    imu = profile.get('sensors', {}).get('imu', {})
    imu_port = imu.get('port', -1) if imu.get('enabled') else -1
    imu_calibrate_s = float(imu.get('calibrate_s', 0)) if imu.get('enabled') else 0.0
    output = args.output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    header = output.parent / 'pros_port_map.hpp'
    header.write_text('#pragma once\nnamespace vexsim_pros_config {\n'
                      + 'inline constexpr int port_wheel[22]={' + ','.join(map(str, wheels)) + '};\n'
                      + 'inline constexpr const char* port_assignment[22]={'
                      + ','.join(json.dumps(port) for port in ports) + '};\n'
                      + 'inline constexpr bool port_reversed[22]={' + ','.join('true' if value else 'false' for value in reversed_ports) + '};\n'
                      + 'inline constexpr int port_rpm[22]={' + ','.join(map(str, rpm)) + '};\n'
                      + f'inline constexpr int imu_port={imu_port};\n'
                      + f'inline constexpr double imu_calibrate_s={imu_calibrate_s!r};\n' + '}\n')
    sources = []
    options = []
    temporary_projects = []
    for item in args.sources:
        path = Path(item)
        if path.is_dir():
            if args.sdk == 'pros' and not (path / 'project.pros').exists():
                parser.error(f'{path} has no project.pros; use vex-run for VEXcode/JAR/RW projects')
            if args.sdk == 'vexcode' and not list(path.glob('*.v5code')):
                parser.error(f'{path} has no .v5code project; use pros-run for PROS projects')
            # A PROS project includes its ARM SDK under include/pros and api.h.
            # Mirror team source into a temporary host tree, omitting those two
            # files so quoted includes resolve to the simulator facade. The
            # original checkout and audited snapshot are never edited.
            temporary = tempfile.TemporaryDirectory(prefix='vexsim-pros-', dir=output.parent)
            temporary_projects.append(temporary)
            mirror = Path(temporary.name)
            for folder in ('src', 'lib', 'custom', 'include'):
                origin = path / folder
                if origin.is_dir():
                    def ignored(directory, names):
                        skipped = {name for name in names if (Path(directory) / name).is_symlink()}
                        # A vendored library (e.g. src/Hololib) can carry its
                        # own copy of the SDK in a nested include folder.
                        if Path(directory).name == 'include':
                            sdk_headers = {'pros', 'api.h'} if args.sdk == 'pros' else {'v5.h', 'v5_vcs.h'}
                            skipped |= sdk_headers & set(names)
                        return skipped
                    shutil.copytree(origin, mirror / folder, ignore=ignored)
                    options.append('-I' + str(mirror / folder))
            nested_includes = [p for folder in ('src', 'lib', 'custom') for p in (mirror / folder).rglob('include')
                               if p.is_dir()]
            if len(nested_includes) > 40:
                parser.error(f'{path} has too many nested include directories')
            options.extend('-I' + str(p) for p in sorted(nested_includes))
            found = [p for folder in ('src', 'lib', 'custom') for p in (mirror / folder).rglob('*')
                     if p.is_file() and p.suffix.lower() in ('.cpp', '.cc', '.cxx')]
            if not found:
                parser.error(f'{path} has no C++ sources in src/ or lib/')
            if len(found) > 200:
                parser.error(f'{path} has more than 200 C++ sources; specify needed files explicitly')
            sources.extend(map(str, sorted(found)))
        elif item.endswith(('.cpp', '.cc', '.cxx')):
            if not path.is_file():
                parser.error(f'source does not exist: {item}')
            sources.append(item)
        elif item.startswith(('-I', '-D', '-L', '-l')):
            options.append(item)
        else:
            parser.error(f'expected a PROS project folder, C++ source, or compiler flag: {item}')
    if not sources:
        parser.error('at least one original C++ source file is required')
    command = [os.environ.get('CXX', 'clang++'), '-std=c++20', '-O2', '-pthread',
               '-I' + str(ROOT / ('include/vexsim/vexcode_compat' if args.sdk == 'vexcode' else 'include/vexsim/pros_compat')),
               '-I' + str(ROOT / 'include/vexsim/pros_compat'),
               *(['-Dmain=vexsim_team_main'] if args.sdk == 'vexcode' else []),
               '-I' + str(ROOT / 'include'), '-I' + str(output.parent),
               str(ROOT / 'tools/pros-runtime.cpp'), *sources, *options,
               *(['-I' + str(ROOT / 'include/vexsim/vexcode_compat/fallback')] if args.sdk == 'vexcode' else []),
               '-o', str(output)]
    print('Compiling original', args.sdk.upper(), 'source into', output, flush=True)
    try:
        return subprocess.call(command)
    finally:
        for temporary in temporary_projects:
            temporary.cleanup()

if __name__ == '__main__':
    sys.exit(main())
