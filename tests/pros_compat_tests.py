#!/usr/bin/env python3
"""Original PROS source must command physics and read back virtual sensors."""
import os
from pathlib import Path
import math
import re
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[1]
headless = Path(sys.argv[1]).resolve()
profile = root / 'tests/profiles/pros_basic.json'
source = root / 'tests/fixtures/pros_basic.cpp'
with tempfile.TemporaryDirectory(prefix='vexsim-pros-') as directory:
    work = Path(directory)
    team = work / 'team-program'
    bridge = work / 'bridge.dylib'
    project = work / 'team-repo'
    (project / 'src').mkdir(parents=True)
    (project / 'project.pros').write_text('TARGET=V5\n')
    (project / 'src/main.cpp').write_text('#include \"main.h\"\n#include \"vendored.h\"\n' + source.read_text())
    (project / 'include').mkdir()
    (project / 'include/main.h').write_text('#include \"api.h\"\n')
    (project / 'include/api.h').write_text('#error Original ARM PROS SDK was included\n')
    # A vendored library (HoloLib does this) may carry its own SDK copy. A quoted
    # include beside it would otherwise pick the ARM headers over the facade.
    vendored = project / 'src/vendored/include'
    (vendored / 'pros').mkdir(parents=True)
    (vendored / 'pros/api.hpp').write_text('#error Vendored ARM PROS SDK was included\n')
    (vendored / 'api.h').write_text('#error Vendored ARM PROS SDK was included\n')
    (vendored / 'vendored.h').write_text('#pragma once\n#include "pros/api.hpp"\n')
    subprocess.run([sys.executable, str(root / 'tools/build-pros-program.py'),
                    str(profile), str(project), '--output', str(team)], check=True)
    subprocess.run([str(root / 'tools/build-auton-plugin.sh'), str(bridge),
                    str(root / 'src/pros_bridge.cpp')], check=True)
    env = {**os.environ, 'VEXSIM_PROS_EXECUTABLE': str(team)}
    positions = []
    for _ in range(2):
        run = subprocess.run([str(headless), str(profile), 'auton-plugin', str(bridge), '3'],
                             check=True, capture_output=True, text=True, env=env)
        print(run.stdout.strip())
        match = re.search(r'done at ([\d.]+) s; robot at ([-\deE+.]+), ([-\deE+.]+) m, heading ([-\deE+.]+)', run.stdout)
        assert match, run.stdout
        elapsed, x, y, heading = map(float, match.groups())
        assert 0.49 <= elapsed <= 0.52, elapsed
        assert abs(x) < 0.02 and y > 0.12 and abs(heading) < 2, (x, y, heading)
        positions.append((elapsed, x, y, heading))
    assert positions[0] == positions[1], 'PROS autonomous is not deterministic'

    # A team routine that never yields must not hang the simulator indefinitely.
    hanging = work / 'hanging.cpp'
    # A side-effect-free `while (true) {}` is undefined behaviour that clang turns
    # into a trap (SIGILL), so the loop must do observable work to really hang.
    hanging.write_text('void autonomous() { volatile unsigned spin = 0; while (true) spin = spin + 1; }\n')
    hung_program = work / 'hanging-program'
    subprocess.run([sys.executable, str(root / 'tools/build-pros-program.py'),
                    str(profile), str(hanging), '--output', str(hung_program)], check=True)
    failed = subprocess.run([str(headless), str(profile), 'auton-plugin', str(bridge), '3'],
                            capture_output=True, text=True,
                            env={**env, 'VEXSIM_PROS_EXECUTABLE': str(hung_program)}, timeout=5)
    assert failed.returncode != 0, failed.stdout
    assert 'stopped answering' in failed.stderr, failed.stderr

    # A team program that crashes is reported with its signal, not as a hang.
    crashing = work / 'crashing.cpp'
    crashing.write_text('#include <cstdlib>\nvoid autonomous() { std::abort(); }\n')
    crash_program = work / 'crashing-program'
    subprocess.run([sys.executable, str(root / 'tools/build-pros-program.py'),
                    str(profile), str(crashing), '--output', str(crash_program)], check=True)
    failed = subprocess.run([str(headless), str(profile), 'auton-plugin', str(bridge), '3'],
                            capture_output=True, text=True,
                            env={**env, 'VEXSIM_PROS_EXECUTABLE': str(crash_program)}, timeout=10)
    assert failed.returncode != 0, failed.stdout
    assert 'team program crashed: signal 6' in failed.stderr, failed.stderr

    # PROS 4 facade pieces LemLib and EZ-Template need (Step 11): MotorGroup, Rotation
    # sensors on sensors.rotation tracking wheels, IMU status and acceleration, a
    # static/ asset through a GNU-ld-style ASSET() header, include/<dir>/ quoted
    # headers for src/<dir>/ sources, and bits/stdc++.h.
    lem_profile = root / 'tests/profiles/compat/lemlib_example.json'
    rot = work / 'rotation-repo'
    (rot / 'src/fixturelib').mkdir(parents=True)
    (rot / 'include/fixturelib').mkdir(parents=True)
    (rot / 'static').mkdir()
    (rot / 'project.pros').write_text('TARGET=V5\n')
    (rot / 'include/main.h').write_text('#include "api.h"\n')
    (rot / 'static/path.txt').write_text('0, 0, 100\n1, 2, 100\n')
    # The guard and GNU ld absolute-symbol form LemLib's asset.hpp uses.
    (rot / 'include/fixturelib/asset.hpp').write_text(
        '#pragma once\n#include <cstddef>\n#include <cstdint>\n#ifndef _ASSET_H_\n#define _ASSET_H_\n'
        'extern "C" { typedef struct __attribute__((__packed__)) _asset { uint8_t* buf; size_t size; } asset; }\n'
        '#define ASSET(x) extern "C" { extern uint8_t _binary_static_##x##_start[], _binary_static_##x##_size[]; '
        'static asset x = {_binary_static_##x##_start, (size_t)_binary_static_##x##_size}; }\n#endif\n')
    (rot / 'include/fixturelib/helper.hpp').write_text('#pragma once\nint fixture_helper();\n')
    (rot / 'include/fixturelib/inner.hpp').write_text('#pragma once\ninline int inner_value() { return 42; }\n')
    (rot / 'src/fixturelib/helper.cpp').write_text('#include "inner.hpp"\n#include "fixturelib/helper.hpp"\nint fixture_helper() { return inner_value(); }\n')
    (rot / 'src/main.cpp').write_text((root / 'tests/fixtures/pros_rotation.cpp').read_text())
    rot_program = work / 'rotation-program'
    subprocess.run([sys.executable, str(root / 'tools/build-pros-program.py'), str(lem_profile), str(rot),
                    '--output', str(rot_program)], check=True)
    run = subprocess.run([str(headless), str(lem_profile), 'auton-plugin', str(bridge), '10'], check=True,
                         capture_output=True, text=True, env={**env, 'VEXSIM_PROS_EXECUTABLE': str(rot_program)})
    print(run.stdout.strip())
    screen = dict(re.findall(r'^\s+(\d): (.*)$', run.stdout + run.stderr, re.M))
    assert screen.get('0') == 'asset 20 0', screen  # the 20-byte static/path.txt
    assert screen.get('1') == 'helper 42', screen
    assert screen.get('2') == 'status 0 gears 600', screen
    vertical, horizontal, accel = re.match(r'straight (-?\d+) (-?\d+) accel ([-\d.]+)', screen['3']).groups()
    # The vertical wheel reads positive forward through the code's reversed port (-11),
    # by exactly the ground-truth travel at its 2.75 in diameter; the horizontal one
    # does not roll on a straight drive.
    assert int(vertical) > 0 and abs(int(horizontal)) < 1500, screen["3"]  # 0.36 in: yaw during the drive
    assert float(accel) > 0.1, screen['3']
    turn_v, turn_h, imu_deg = re.match(r'turn (-?\d+) (-?\d+) imu ([-\d.]+)', screen['4']).groups()
    # Counterclockwise in place: the IMU reads negative (clockwise positive), the wheel
    # 2.5 in left of centre rolls backward (reads negative after the reversed port), and
    # the horizontal wheel 5.75 in behind moves right, so its angle_deg 180 reads negative.
    assert float(imu_deg) < -20 and int(turn_v) < 0 and int(turn_h) < 0, screen['4']
    # Each wheel's arc is its offset times the turned angle (2.75 in wheels).
    arc = lambda centideg: abs(centideg) / 36000 * math.pi * 2.75
    turned = math.radians(abs(float(imu_deg)))
    assert abs(arc(int(turn_h)) / (5.75 * turned) - 1) < 0.1, (arc(int(turn_h)), 5.75 * turned, screen['4'])
    assert abs(arc(int(turn_v)) / (2.5 * turned) - 1) < 0.15, (arc(int(turn_v)), 2.5 * turned, screen['4'])
    print('PASS rotation sensors, MotorGroup, IMU status/accel, static asset, include quote path, bits/stdc++.h')

    # Brake modes act at zero command through simulated motor physics: coast
    # keeps rolling, brake shorts the windings, and hold servoes the encoder
    # back to where the motor stopped. The same source is built once per mode.
    stops = {}
    for mode in ('COAST', 'BRAKE', 'HOLD'):
        program = work / f'stop-{mode.lower()}'
        subprocess.run([sys.executable, str(root / 'tools/build-pros-program.py'), str(profile),
                        str(root / 'tests/fixtures/pros_stop_modes.cpp'),
                        f'-DSTOP_MODE=pros::E_MOTOR_BRAKE_{mode}', '--output', str(program)], check=True)
        runs = []
        for _ in range(2 if mode == 'HOLD' else 1):
            run = subprocess.run([str(headless), str(profile), 'auton-plugin', str(bridge), '3'],
                                 check=True, capture_output=True, text=True,
                                 env={**env, 'VEXSIM_PROS_EXECUTABLE': str(program)})
            report = re.search(r'STOP mode=(\d) drift_deg=([\d.]+) speed_rpm=([\d.]+)', run.stderr)
            moved = re.search(r'robot at [-\deE+.]+, ([-\deE+.]+) m', run.stdout)
            assert report and moved, (run.stdout, run.stderr)
            runs.append((float(report[2]), float(report[3]), float(moved[1])))
        assert runs.count(runs[0]) == len(runs), f'{mode} stop is not deterministic: {runs}'
        stops[mode] = runs[0]
        print(mode, 'drift %.3f deg, speed %.3f rpm, y %.3f m' % runs[0])
    coast, brake, hold = stops['COAST'], stops['BRAKE'], stops['HOLD']
    assert coast[0] > 2 * brake[0] and coast[1] > 20 and coast[2] > brake[2] + .1, stops
    assert brake[0] > 20 and brake[1] < 2, stops
    assert hold[0] < 2 and hold[1] < 2 and hold[2] < brake[2], stops

    # Tasks, mutexes, delay_until, remove, join and notifications run in one
    # deterministic order on the simulator clock, including a task started by
    # a global constructor and a background task that drives the motors.
    tasks = work / 'tasks-program'
    subprocess.run([sys.executable, str(root / 'tools/build-pros-program.py'), str(profile),
                    str(root / 'tests/fixtures/pros_tasks.cpp'), '--output', str(tasks)], check=True)
    traces = []
    for _ in range(2):
        run = subprocess.run([str(headless), str(profile), 'auton-plugin', str(bridge), '3'],
                             check=True, capture_output=True, text=True,
                             env={**env, 'VEXSIM_PROS_EXECUTABLE': str(tasks)})
        traces.append(re.search(r'TRACE (.*)', run.stderr)[1].strip())
    assert traces[0] == traces[1], traces
    assert traces[0] == ('0:global-task 0:holder-took 30:holder-gives 30:main-took 30:joined ticks=5 '
                         '250:wait-timeout 280:notified 590:done'), traces[0]

    # Taking a mutex the task already holds deadlocks a V5 Brain; say so.
    recursive = work / 'recursive.cpp'
    recursive.write_text('#include "pros/api.hpp"\npros::Mutex m;\n'
                         'void autonomous() { m.take(); m.take(); }\n')
    recursive_program = work / 'recursive-program'
    subprocess.run([sys.executable, str(root / 'tools/build-pros-program.py'), str(profile),
                    str(recursive), '--output', str(recursive_program)], check=True)
    failed = subprocess.run([str(headless), str(profile), 'auton-plugin', str(bridge), '3'],
                            capture_output=True, text=True,
                            env={**env, 'VEXSIM_PROS_EXECUTABLE': str(recursive_program)})
    assert failed.returncode != 0 and 'already holds' in failed.stderr, failed.stderr

    # Mechanism motors: a two-motor arm with one motor reversed in the profile
    # and compensated in code must push together at the mean command, and read
    # the arm joint through its 20:1 gearing. At 8 V a 100 rpm cartridge cannot
    # exceed about 67 rpm, which caught a summed rather than averaged command.
    arm_profile = root / 'tests/profiles/arm.json'
    arm = work / 'arm-program'
    subprocess.run([sys.executable, str(root / 'tools/build-pros-program.py'), str(arm_profile),
                    str(root / 'tests/fixtures/pros_mechanism.cpp'), '--output', str(arm)], check=True)
    run = subprocess.run([str(headless), str(arm_profile), 'auton-plugin', str(bridge), '3'],
                         check=True, capture_output=True, text=True,
                         env={**env, 'VEXSIM_PROS_EXECUTABLE': str(arm)})
    report = re.search(r'ARM a=([-\d.]+) b=([-\d.]+) speed=([-\d.]+) hold_drift=([\d.]+)', run.stderr)
    assert report, run.stderr
    a, b, speed, drift = map(float, report.groups())
    print(f'ARM encoders {a:.1f}/{b:.1f} deg, {speed:.1f} rpm, hold drift {drift:.2f} deg')
    assert a == b and 200 < a < 260 and 55 < speed < 66.7 and drift < 2, report.groups()
