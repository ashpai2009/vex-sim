#!/usr/bin/env python3
"""The 1516X HoloLib Saved Auton builds through the window's cached build path
and its original autonomous() runs to completion through physics.

Uses the same program and cache the simulator's Saved Autons list uses, so the
first run is a cold build (tens of seconds) and later runs reuse it. Skips
when the private 1516X program checkout is not installed. Completing is not
evidence that the route matches the real robot.
"""
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import time

root = Path(__file__).resolve().parents[1]
headless = Path(sys.argv[1]).resolve()
profile = root / 'robots/1516X/robot.json'
registry = root / 'robots/1516X/autons.json'
entries = json.loads(registry.read_text())['autons'] if registry.exists() else []
entry = next((e for e in entries if e['kind'] == 'pros' and 'hololib' in e['name'].lower()), None)
source = (registry.parent / entry['source']) if entry else None
if not source or not (source / 'project.pros').exists():
    print('SKIP: the private 1516X HoloLib program is not installed')
    sys.exit(0)
# Same location src/saved_autons.cpp computes for this entry.
slug = re.sub(r'-+', '-', re.sub(r'[^a-z0-9]', '-', f'1516X-{entry["name"]}'.lower())).strip('-')
program = root / 'build/autons' / slug / 'team-program'


def build():
    began = time.monotonic()
    run = subprocess.run([sys.executable, str(root / 'tools/build-pros-program.py'), '--sdk', 'pros',
                          str(profile), str(source), '--output', str(program)],
                         capture_output=True, text=True)
    seconds = time.monotonic() - began
    assert run.returncode == 0, run.stdout[-3000:] + run.stderr[-3000:]
    compiled = re.search(r'(\d+) of (\d+) file\(s\) to compile', run.stdout)
    assert compiled, run.stdout
    print(f'build: {compiled[1]} of {compiled[2]} files compiled in {seconds:.1f} s')
    return int(compiled[1]), seconds


build()
compiled, seconds = build()
assert compiled == 0, 'an unchanged HoloLib build recompiled files'
assert seconds < 5, f'an unchanged HoloLib build took {seconds:.1f} s'
assert (program.parent / 'team-program.cache/build.stamp').exists(), 'build stamp missing'

with tempfile.TemporaryDirectory(prefix='vexsim-hololib-') as directory:
    bridge = Path(directory) / 'bridge.dylib'
    subprocess.run([str(root / 'tools/build-auton-plugin.sh'), str(bridge), str(root / 'src/pros_bridge.cpp')],
                   check=True, capture_output=True)
    results = []
    for _ in range(2):
        began = time.monotonic()
        run = subprocess.run([str(headless), str(profile), 'auton-plugin', str(bridge), '15'],
                             capture_output=True, text=True, timeout=300,
                             env={**os.environ, 'VEXSIM_PROS_EXECUTABLE': str(program)})
        assert run.returncode == 0, run.stdout[-2000:] + run.stderr[-2000:]
        done = re.search(r'done at ([\d.]+) s; robot at ([-\deE+.]+), ([-\deE+.]+) m, heading ([-\deE+.]+)', run.stdout)
        assert done, run.stdout[-2000:]
        print(f'HoloLib autonomous() completed at {done[1]} s simulated, robot at ({done[2]}, {done[3]}) m, '
              f'heading {done[4]} deg; {time.monotonic() - began:.1f} s wall')
        results.append(done.groups())
    assert results[0] == results[1], f'HoloLib autonomous is not deterministic: {results}'

    # The same program's original opcontrol(), from a scripted controller.
    run = subprocess.run([str(headless), str(profile), 'driver-plugin', str(bridge),
                          str(root / 'tests/fixtures/hololib_opcontrol.script')],
                         capture_output=True, text=True, timeout=300,
                         env={**os.environ, 'VEXSIM_PROS_EXECUTABLE': str(program)})
    assert run.returncode == 0, run.stdout[-2000:] + run.stderr[-2000:]
    assert 'script finished' in run.stdout, run.stdout[-2000:]
    poses = {float(m[1]): (float(m[2]), float(m[3]), float(m[4])) for m in re.finditer(
        r'until ([\d.]+) s; robot at ([-\deE+.]+), ([-\deE+.]+) m, heading ([-\deE+.]+) deg; lift ([-\deE+.]+)',
        run.stdout)}
    lifts = {float(m[1]): float(m[2]) for m in re.finditer(r'until ([\d.]+) s;.*?lift ([-\deE+.]+) m', run.stdout)}
    forward = poses[1.5][1] - poses[0.5][1]
    print(f'HoloLib opcontrol(): forward stick moved {forward:.2f} m in 1 s; R1 raised the lift to {lifts[6.0]:.3f} m')
    assert forward > .3, 'the forward stick did not drive HoloLib opcontrol()'
    assert lifts[6.0] > lifts[5.0] + .1, 'R1 did not raise the lift through HoloLib opcontrol()'
print('PASS: HoloLib Saved Auton reuses its build, autonomous() completes and opcontrol() drives '
      '(not compared with the real robot)')
