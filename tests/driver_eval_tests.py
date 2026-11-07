#!/usr/bin/env python3
"""Driver-evaluation workflow: the headless drive-trace recorder.

Runs the tracked six-wheel tank test profile through a direct-voltage script
and checks the trace format (docs/DRIVER_EVALUATION.md), that a direct segment
reaches the motors exactly, that the start line places the robot, and that the
two stop modes behave as the motor law says they should. These are checks of
the simulator against itself; none of them is a real-robot measurement.
"""
from pathlib import Path
import csv
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[1]
headless = Path(sys.argv[1]).resolve()
profile = root / 'tests/profiles/ratchet_claw.json'
fixtures = root / 'tests/fixtures/driver_eval'
failures = []

REQUIRED = ('time_s,segment,stick_left_y,stick_right_x,cmd_left,cmd_right,stop,left_voltage_v,right_voltage_v,'
            'left_current_a,right_current_a,left_rpm,right_rpm,left_encoder_deg,right_encoder_deg,imu_rotation_deg,'
            'imu_yaw_rate_deg_s,x_m,y_m,heading_deg,lift_m,battery_v').split(',')


def check(okay, why):
    print(('PASS ' if okay else 'FAIL ') + why)
    if not okay:
        failures.append(why)


def read_trace(path):
    with open(path) as handle:
        header = handle.readline()
        rows = list(csv.DictReader(handle))
    return header, rows


def travelled(rows, label):
    picked = [r for r in rows if r['segment'] == label]
    return float(picked[-1]['y_m']) - float(picked[0]['y_m']), picked


with tempfile.TemporaryDirectory(prefix='vexsim-driver-eval-') as directory:
    work = Path(directory)
    trace = work / 'straight.csv'
    run = subprocess.run([str(headless), str(profile), 'drive-trace', str(fixtures / 'straight_stop.script'), str(trace)],
                         capture_output=True, text=True)
    check(run.returncode == 0, 'drive-trace runs the tank fixture: ' + run.stderr.strip()[-200:])
    header, rows = read_trace(trace)
    check(header.startswith('# vexsim-driver-trace/1 source=sim'), 'trace starts with its format line')
    check(all(name in rows[0] for name in REQUIRED), 'trace has every required column')
    check(all(f'm{port}_rpm' in rows[0] for port in (1, 2, 3, 8, 9, 10)), 'each drive port has its own columns')
    times = [float(r['time_s']) for r in rows]
    check(abs(times[1] - times[0] - 0.01) < 1e-9 and abs(times[-1] - 4.4) < 1e-6, 'trace is sampled at 100 Hz to the end')
    check(abs(float(rows[0]['y_m']) + 1.2) < 0.01, 'start line places the robot before the first sample')

    drive = [r for r in rows if r['segment'] == 'drive']
    check(all(abs(float(r['left_voltage_v']) - 6) < 1e-9 and abs(float(r['right_voltage_v']) - 6) < 1e-9 for r in drive),
          'left=50 right=50 puts exactly 6 V on each side')
    check(float(drive[-1]['left_rpm']) > 100 and float(drive[-1]['y_m']) > float(drive[0]['y_m']) + 0.3,
          'positive voltage drives forward with positive RPM')
    check(float(drive[0]['left_current_a']) > float(drive[-1]['left_current_a']),
          'modeled current falls as the motor speeds up')
    coast_distance, coast = travelled(rows, 'coast')
    brake_distance, brake = travelled(rows, 'brake')
    check(all(float(r['left_current_a']) == 0 for r in coast), 'coasting with open windings draws no current')
    check(abs(brake_distance) < abs(coast_distance),
          f'braking stops in {abs(brake_distance):.3f} m, shorter than coasting {abs(coast_distance):.3f} m')
    _, reverse = travelled(rows, 'reverse')
    check(float(reverse[-1]['left_rpm']) < -100, 'reverse reads negative RPM')

    # The same script must give the same trace: the comparison depends on it.
    again = work / 'again.csv'
    subprocess.run([str(headless), str(profile), 'drive-trace', str(fixtures / 'straight_stop.script'), str(again)],
                   check=True, capture_output=True)
    check(again.read_text().splitlines()[1:] == trace.read_text().splitlines()[1:], 'drive-trace is deterministic')

    bad = work / 'bad.script'
    bad.write_text('1.0 left=50 right=50 stop=sideways\n')
    run = subprocess.run([str(headless), str(profile), 'drive-trace', str(bad), str(work / 'bad.csv')],
                         capture_output=True, text=True)
    check(run.returncode != 0 and 'stop must be coast or brake' in run.stderr, 'an unknown stop mode is rejected')
    bad.write_text('1.0 left=50 right=50\n')
    run = subprocess.run([str(headless), str(profile), 'controller', str(bad)], capture_output=True, text=True)
    check(run.returncode != 0 and 'only for drive-trace' in run.stderr, 'controller mode rejects direct drive segments')

if failures:
    print(f'{len(failures)} driver-evaluation check(s) failed')
    sys.exit(1)
print('driver-evaluation checks passed')
