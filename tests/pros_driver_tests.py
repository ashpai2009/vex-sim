#!/usr/bin/env python3
"""Original PROS opcontrol() runs from a scripted V5 Controller through the same
virtual motors, 100 Hz control loop and 500 Hz physics as autonomous().

Checks the competition lifecycle (initialize then the selected period), stick
and button reads, get_digital_new_press, controller dropout reading neutral,
determinism, and explicit errors for a program without opcontrol() and for a
plug-in without the driver-control extension.
"""
from pathlib import Path
import re
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[1]
headless = Path(sys.argv[1]).resolve()
sample_plugin = Path(sys.argv[2]).resolve()
profile = root / 'tests/profiles/pros_basic.json'
script = root / 'tests/fixtures/pros_opcontrol.script'
failures = []


def check(okay, why):
    print(('PASS ' if okay else 'FAIL ') + why)
    if not okay:
        failures.append(why)


with tempfile.TemporaryDirectory(prefix='vexsim-driver-') as directory:
    work = Path(directory)
    bridge = work / 'bridge.dylib'
    subprocess.run([str(root / 'tools/build-auton-plugin.sh'), str(bridge), str(root / 'src/pros_bridge.cpp')],
                   check=True, capture_output=True)
    program = work / 'driver-program'
    subprocess.run([sys.executable, str(root / 'tools/build-pros-program.py'), str(profile),
                    str(root / 'tests/fixtures/pros_opcontrol.cpp'), '--output', str(program)],
                   check=True, capture_output=True)
    env = {'VEXSIM_PROS_EXECUTABLE': str(program), 'PATH': '/usr/bin:/bin'}

    def drive(program_path=program, plugin=bridge):
        return subprocess.run([str(headless), str(profile), 'driver-plugin', str(plugin), str(script)],
                              capture_output=True, text=True, timeout=120,
                              env={**env, 'VEXSIM_PROS_EXECUTABLE': str(program_path)})

    runs = [drive(), drive()]
    run = runs[0]
    print(run.stdout + run.stderr)
    check(run.returncode == 0, 'the driver run completes')
    check(runs[0].stdout == runs[1].stdout and runs[0].stderr == runs[1].stderr, 'two driver runs are identical')
    log = run.stderr
    check('LIFECYCLE initialize autonomous=0' in log and 'LIFECYCLE opcontrol autonomous=0 partner=0' in log
          and 'LIFECYCLE autonomous' not in log,
          'driver control runs initialize() then opcontrol(), not autonomous(); no partner controller')
    summary = re.search(r'OPCONTROL presses=(\d+) held_ticks=(\d+) heading=([-\d.]+) partner_axis=(-?\d+)', log)
    check(bool(summary), 'opcontrol() reached its exit button')
    if summary:
        check(summary[1] == '3', f'get_digital_new_press counts each of the three A presses once (got {summary[1]})')
        check(summary[2] == '30', f'get_digital reads A held for 3 x 10 control ticks (got {summary[2]})')
        check(summary[4] == '0', 'the partner controller reads neutral')
    check('CONTROLLER connected=0 at 1400 ms' in log and 'CONTROLLER connected=1 at 1600 ms' in log,
          'a controller dropout is reported by is_connected() at the scripted times')

    poses = {float(m[1]): (float(m[2]), float(m[3]), float(m[4])) for m in re.finditer(
        r'until ([\d.]+) s; robot at ([-\deE+.]+), ([-\deE+.]+) m, heading ([-\deE+.]+)', run.stdout)}
    check(poses.get(0.5, (0, 0, 0))[1] > .2, 'left stick forward drives the robot forward')
    turned = poses.get(1.4, (0, 0, 0))[2] - poses.get(1.0, (0, 0, 0))[2]
    check(turned < -20, f'right stick right turns clockwise (heading changed {turned:.1f} deg)')
    dropout_travel = poses.get(1.6, (0, 0, 0))[1] - poses.get(1.4, (0, 0, 0))[1]
    check(dropout_travel < .05, f'with the controller disconnected a full forward stick is ignored '
                                f'({dropout_travel:.3f} m of coasting)')

    auton = subprocess.run([str(headless), str(profile), 'auton-plugin', str(bridge), '3'],
                           capture_output=True, text=True, timeout=120, env=env)
    check(auton.returncode == 0 and 'LIFECYCLE initialize autonomous=1' in auton.stderr and
          'LIFECYCLE autonomous analog=0' in auton.stderr and 'opcontrol' not in auton.stderr,
          'the same program in autonomous runs autonomous() with the controller neutral')

    no_driver = work / 'auton-only'
    subprocess.run([sys.executable, str(root / 'tools/build-pros-program.py'), str(profile),
                    str(root / 'tests/fixtures/pros_basic.cpp'), '--output', str(no_driver)],
                   check=True, capture_output=True)
    missing = drive(no_driver)
    check(missing.returncode != 0 and 'no opcontrol() (PROS) or usercontrol() (VEXcode)' in missing.stderr,
          'a program without opcontrol() fails with that reason')
    plugin_only = drive(plugin=sample_plugin)
    check(plugin_only.returncode != 0 and 'no driver-control extension' in plugin_only.stderr,
          'an autonomous-only plug-in is refused for driver control')

if failures:
    print(f'{len(failures)} check(s) failed')
    sys.exit(1)
print('PASS: original PROS opcontrol() runs from a scripted controller')
