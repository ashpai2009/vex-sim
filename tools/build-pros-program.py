#!/usr/bin/env python3
"""Build original PROS C++ sources for the simulator's virtual V5 devices."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('profile', type=Path)
    parser.add_argument('sources', nargs='+', help='Original .cpp source files followed by optional -I/-D flags')
    parser.add_argument('--output', type=Path, default=ROOT / 'build/pros-team-program')
    args = parser.parse_args()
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
    output = args.output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    header = output.parent / 'pros_port_map.hpp'
    header.write_text('#pragma once\nnamespace vexsim_pros_config {\n'
                      + 'inline constexpr int port_wheel[22]={' + ','.join(map(str, wheels)) + '};\n'
                      + 'inline constexpr const char* port_assignment[22]={'
                      + ','.join(json.dumps(port) for port in ports) + '};\n'
                      + 'inline constexpr bool port_reversed[22]={' + ','.join('true' if value else 'false' for value in reversed_ports) + '};\n'
                      + 'inline constexpr int port_rpm[22]={' + ','.join(map(str, rpm)) + '};\n'
                      + f'inline constexpr int imu_port={imu_port};\n' + '}\n')
    sources = []
    options = []
    for item in args.sources:
        if item.endswith(('.cpp', '.cc', '.cxx')):
            if not Path(item).is_file():
                parser.error(f'source does not exist: {item}')
            sources.append(item)
        elif item.startswith(('-I', '-D', '-L', '-l')):
            options.append(item)
        else:
            parser.error(f'expected a C++ source or compiler flag: {item}')
    if not sources:
        parser.error('at least one original C++ source file is required')
    command = [os.environ.get('CXX', 'clang++'), '-std=c++20', '-O2', '-pthread',
               '-I' + str(ROOT / 'include/vexsim/pros_compat'),
               '-I' + str(ROOT / 'include'), '-I' + str(output.parent),
               str(ROOT / 'tools/pros-runtime.cpp'), *sources, *options, '-o', str(output)]
    print('Compiling original PROS source into', output, flush=True)
    return subprocess.call(command)

if __name__ == '__main__':
    sys.exit(main())
