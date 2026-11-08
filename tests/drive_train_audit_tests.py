#!/usr/bin/env python3
"""tools/audit-drive-train.py on a synthetic two-side tank built from VEX catalogue
names, so it needs no private CAD. Each side: two 2.75 in omni wheels on 48T gears,
a 36T idler between them driven directly by an 11 W motor, and a 5.5 W motor whose
36T drives a 12T on the idler shaft. The expected ratios follow from tooth counts,
so this checks the tracing, not any robot."""
import importlib.util
import json
import subprocess
import sys
import tempfile
from pathlib import Path

root = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('audit_drive_train', root / 'tools/audit-drive-train.py')
tool = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tool)
failures = []


def check(okay, why):
    print(('PASS ' if okay else 'FAIL ') + why)
    if not okay:
        failures.append(why)


def part(pid, name, centre, size, transform=None):
    lo = [(c - s / 2) / 1000 for c, s in zip(centre, size)]
    hi = [(c + s / 2) / 1000 for c, s in zip(centre, size)]
    out = {'id': pid, 'name': name, 'bounds_m': [lo, hi]}
    if transform:
        out['transform_mm'] = transform
    return out


def side(sign, base):
    """sign +1 builds the CAD +X side; -1 mirrors it. Motors face inboard."""
    x = lambda v: sign * v
    # Local motor shaft axis (column 1) points along -sign*X: inboard, as in the 1516X CAD.
    facing = [[0, -sign, 0, 0], [1, 0, 0, 0], [0, 0, sign, 0]]
    return [
        part(base + 1, '2.75" Anti-Static Omni-Directional Wheel (276-8106)', (x(138), 44.45, 0), (24.7, 69.9, 69.9)),
        part(base + 2, '48T High Strength Gear V2 (276-7573)', (x(125.6), 44.45, 0), (12.7, 52.9, 52.9)),
        part(base + 3, '2.75" Anti-Static Omni-Directional Wheel (276-8106)', (x(138), -44.45, 0), (24.7, 69.9, 69.9)),
        part(base + 4, '48T High Strength Gear V2 (276-7573)', (x(125.6), -44.45, 0), (12.7, 52.9, 52.9)),
        part(base + 5, '36T Gear (276-2169-002)', (x(121.7), 0, 0), (9.5, 40.1, 40.1)),
        part(base + 6, '12T Gear (276-2169-001)', (x(140.7), 0, 0), (9.5, 14.8, 14.8)),
        part(base + 7, '36T Gear (276-2169-002)', (x(140.7), 0, 25.4), (9.5, 40.1, 40.1)),
        part(base + 8, 'V5 Smart Motor (6:1) (276-4840)', (x(78.5), 12.7, 0), (72.3, 57.3, 33.0), facing),
        part(base + 9, 'V5 Smart Motor (5.5W) (276-4842)', (x(82.8), -9.6, 25.4), (64.4, 57.0, 25.4), facing),
    ]


components = side(+1, 0) + side(-1, 100) + [part(300, '#8-32 Screw', (0, 0, 50), (4, 4, 20))]
profile = {'wheel_radius_m': 0.034925, 'external_ratio': 1.333333,
           'wheels': [{'x_m': -0.138, 'y_m': 0.04}, {'x_m': 0.138, 'y_m': 0.04}],
           'motors': [{'name': f'm{i}', 'port': i, 'power_w': 11, 'cartridge_rpm': 600, 'assignment': f'wheel{w}'}
                      for i, w in ((1, 0), (2, 0), (3, 1), (4, 1))]}
report = tool.audit(components, profile, {'LEFT': [1, -2], 'BAD': [1, 2]})
check(report['drive_wheels'] == 4 and len(report['trains']) == 2, 'two trains of two drive wheels each')
check(report['track_width_mm'] == 276.0, f'track width from wheel centres ({report.get("track_width_mm")} mm)')
for train in report['trains']:
    motors = {m['power_w']: m for m in train['motors']}
    check(set(motors) == {11.0, 5.5}, f'train {train["index"]} finds its 11 W and 5.5 W motors')
    check(abs(motors[11.0]['wheel_turns_per_motor_turn'] + 0.75) < 1e-9 and motors[11.0]['path'] == '36T>48T',
          'the 11 W motor drives 36T>48T: -0.75 wheel turns per motor turn')
    check(abs(motors[5.5]['wheel_turns_per_motor_turn'] - 2.25) < 1e-9 and motors[5.5]['path'] == '36T>12T 36T>48T',
          'the 5.5 W motor steps up 36T>12T then 36T>48T: +2.25 (450 wheel rpm, the same as the 11 W blue)')
    check(motors[11.0]['relative_sign'] == -motors[5.5]['relative_sign'],
          'one extra mesh means the two motors need opposite software signs')
findings = '\n'.join(report['findings'])
check('LEFT signs [1, -2] are consistent' in findings, 'mixed code signs match a train that needs mixed signs')
check('BAD signs [1, 2] cannot match' in findings, 'same-sign code is rejected for that train, whatever the port order')
check(findings.count('CONTRADICTION train') == 2, 'an all-11 W profile contradicts CAD with a 5.5 W drive motor')
check('wheel rpm' not in findings, 'wheel speed agrees: 200 rpm x 2.25 = 600 rpm / 1.333')
wrong = tool.audit(components, dict(profile, external_ratio=1.0))
check(any('CAD gives 450 wheel rpm' in f for f in wrong['findings']), 'a wrong external_ratio is reported')

# A team program's declared cartridge speeds against the CAD motors (fixture: 11 W blue + 5.5 W per side).
ports, rpms = tool.parse_code_ports(['GOOD=-3:600,-5:200', 'BLUE=1:600,2:600', 'PLAIN=1,-2'])
check(ports == {'GOOD': [-3, -5], 'BLUE': [1, 2], 'PLAIN': [1, -2]} and rpms == {'GOOD': [600, 200], 'BLUE': [600, 600]},
      'PORT:RPM parses; plain ports carry no speed')
speeds = tool.audit(components, None, ports, code_rpm=rpms, code_wheel_rpm=450)['findings']
good = [f for f in speeds if f.startswith('code GOOD cartridge')]
check(len(good) == 2 and all('match train' in f and 'giving 450 wheel rpm' in f for f in good),
      'a declared 600 + 200 rpm pair matches each side and gives 450 wheel rpm')
check(all('11 W green or a 5.5 W motor alike' in f for f in good),
      'a declared 200 rpm is reported as unable to tell 11 W green from 5.5 W')
check(sum(f.startswith('code BLUE cartridge speeds [600, 600] rpm cannot match') for f in speeds) == 2,
      'all-blue code is rejected against a side with a 200 rpm motor')
check(not any(f.startswith('code PLAIN cartridge') for f in speeds), 'ports without speeds get no speed finding')
check(sum('code wheel rpm 450 matches' in f for f in speeds) == 2, 'a stated 450 wheel rpm matches the CAD gearing')
fast = tool.audit(components, None, code_wheel_rpm=600)['findings']
check(sum('code wheel rpm 600 differs' in f and '[450.0]' in f for f in fast) == 2, 'a wrong stated wheel rpm is reported')

with tempfile.TemporaryDirectory() as directory:
    path = Path(directory) / 'assembly.json'
    path.write_text(json.dumps({'components': components}))
    (Path(directory) / 'robot.json').write_text(json.dumps(profile))
    run = subprocess.run([sys.executable, str(root / 'tools/audit-drive-train.py'), str(path), '--profile',
                          str(Path(directory) / 'robot.json'), '--strict', '--code-ports', 'L=-3:600,-5:200',
                          '--code-wheel-rpm', '450'], capture_output=True, text=True)
    check(run.returncode == 1 and 'CONTRADICTION' in run.stdout, '--strict exits 1 on a contradiction')
    check('code L cartridge speeds [200, 600] rpm match' in run.stdout and 'code wheel rpm 450 matches' in run.stdout,
          'the command line accepts PORT:RPM and --code-wheel-rpm')

if failures:
    print(f'{len(failures)} drive-train audit check(s) failed')
    sys.exit(1)
print('drive-train audit checks passed')
