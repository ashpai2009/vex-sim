#!/usr/bin/env python3
"""Driver-evaluation workflow: the headless drive-trace recorder and the
real-versus-simulated comparison tool (tools/driver-eval.py).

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
    check(all(f'm{port}_rpm' in rows[0] for port in (3, 4, 5, 6, 7, 8)), 'each drive port has its own columns')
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

# ---- The comparison tool, on synthetic traces with known answers. ----------
# A "real" trace here is generated from a first-order speed model, not recorded:
# it exists to prove the metrics and the held-out gate, nothing about a robot.
import importlib.util
import json
import math

spec = importlib.util.spec_from_file_location('driver_eval', root / 'tools/driver-eval.py')
de = importlib.util.module_from_spec(spec)
spec.loader.exec_module(de)
M_PER_DEG = 2 * math.pi * 0.034925 / 360 / 1.333333


def synthetic(path, v_ss, tau, brake_tau, drive_s=1.6, brake_s=1.5, settle_s=0.3, blank_pose=False, noise=0.0):
    """Straight run: settle, first-order rise to v_ss, exponential brake decay."""
    lines = ['# vexsim-driver-trace/1 source=real synthetic=1', ','.join(de.REQUIRED)]
    y, t, dt, v = 0.0, 0.0, 0.01, 0.0
    total = settle_s + drive_s + brake_s
    i = 0
    while t < total - 1e-9:
        t = round((i + 1) * dt, 6)
        i += 1
        if t <= settle_s:
            label, cmd, v = 'settle', 0.0, 0.0
        elif t <= settle_s + drive_s:
            label, cmd = 'drive', 0.5
            v = v_ss * (1 - math.exp(-(t - settle_s) / tau))
        else:
            label, cmd = 'brake', 0.0
            v_end = v_ss * (1 - math.exp(-drive_s / tau))
            v = v_end * math.exp(-(t - settle_s - drive_s) / brake_tau)
        y += v * dt
        wobble = noise * math.sin(37 * t)
        pose = ('', '', '') if blank_pose else (0.0, y + wobble, 90.0)
        rpm = v / M_PER_DEG / 6
        row = [t, label, cmd, cmd, 'brake', 12 * cmd, 12 * cmd, 1.0, 1.0, rpm, rpm, y / M_PER_DEG, y / M_PER_DEG,
               0.0, 0.0, *pose, 0.0, 12.4]
        lines.append(','.join(str(x) for x in row))
    Path(path).write_text('\n'.join(lines) + '\n')


def manifest(path, runs, source='real'):
    Path(path).write_text(json.dumps({'format': de.RUNS_FORMAT, 'source': source, 'encoder_m_per_deg': M_PER_DEG,
                                      'runs': runs}))


def run_tool(*words):
    return subprocess.run([sys.executable, str(root / 'tools/driver-eval.py'), *map(str, words)],
                          capture_output=True, text=True)


with tempfile.TemporaryDirectory(prefix='vexsim-driver-compare-') as directory:
    work = Path(directory)
    straight = {'maneuver': 'straight', 'input_pct': 50, 'lift': 'down', 'stop_phase': 'brake'}

    # Metrics recover the parameters the synthetic run was built from.
    synthetic(work / 'known.csv', v_ss=0.8, tau=0.2, brake_tau=0.1)
    m = de.metrics(de.load_trace(work / 'known.csv'), straight)
    check(abs(m['steady_speed_m_s'] - 0.8) < 0.01, f'steady speed {m["steady_speed_m_s"]:.4f} recovers 0.8 m/s')
    check(abs(m['t90_s'] - 0.2 * math.log(10)) < 0.03, f't90 {m["t90_s"]:.3f} s recovers tau ln 10 = 0.461 s')
    expected = 0.8 * (1.6 - 0.2 * (1 - math.exp(-8)))
    check(abs(m['drive_distance_m'] - expected) < 0.01, f'drive distance {m["drive_distance_m"]:.4f} m matches {expected:.4f}')
    check(abs(m['stop_distance_m'] - 0.08) < 0.01, f'brake distance {m["stop_distance_m"]:.4f} m matches v tau = 0.080')
    check(abs(m['stop_displacement_m'] - m['stop_distance_m']) < 1e-3, 'a straight stop has no sideways slide')
    check(m['stop_time_s'] is not None and abs(m['stop_time_s'] - 0.1 * math.log(20)) < 0.05,
          f'stop time {m["stop_time_s"]} s matches tau ln 20 = 0.300 s')
    check(abs(m['accel_10_90_m_s2'] - 0.8 * 0.8 / (0.2 * math.log(9))) < 0.1, 'mean 10-90% acceleration matches the model')

    # The simulator side: one profile, one maneuver, through the real recorder.
    result = run_tool('sim', profile, work / 'sim', '--headless', headless, '--only', 'straight_50_down')
    check(result.returncode == 0 and 'wrote 1 simulated runs' in result.stdout, 'sim records the selected maneuver')
    sim_runs = json.loads((work / 'sim/runs.json').read_text())
    check(sim_runs['runs'][0]['id'] == 'straight_50_down' and sim_runs['source'] == 'sim', 'sim manifest names its run')
    result = run_tool('sim', profile, work / 'sim-lift', '--headless', headless, '--only', 'straight_50_up')
    check('skip straight_50_up' in result.stdout, 'a profile with no lift-up button skips lift-raised runs')

    # The simulator compared with itself, relabelled as real: zero error, pass.
    (work / 'real').mkdir()
    sim_text = (work / 'sim/traces/straight_50_down.csv').read_text().replace('source=sim', 'source=real', 1)
    for rep in (1, 2, 3):
        (work / f'real/self_{rep}.csv').write_text(sim_text)
    manifest(work / 'real/self.json', [dict(straight, id=f'self_{rep}', repetition=rep, trace=f'self_{rep}.csv')
                                       for rep in (1, 2, 3)])
    result = run_tool('compare', work / 'real/self.json', work / 'sim/runs.json')
    check('NOT VALIDATED: no held-out real runs' in result.stdout, 'without a split nothing is validated')
    result = run_tool('split', work / 'real/self.json')
    split = json.loads((work / 'real/self.json').read_text())['runs']
    check([r['split'] for r in split] == ['fit', 'fit', 'holdout'], 'split holds out repetition 3')
    result = run_tool('compare', work / 'real/self.json', work / 'sim/runs.json', '--json', work / 'self-report.json')
    report = json.loads((work / 'self-report.json').read_text())
    check(report['verdict'].startswith('PASS: 1 held-out'), 'the simulator matches itself on the held-out run')
    check(all(abs(e['error_over_time']['position_rms_m']) < 1e-9 for e in report['runs']), 'self-comparison has zero position error')

    # A slower "real" robot fails on the held-out run, and fit runs do not count.
    sim_metrics = de.metrics(de.load_trace(work / 'sim/traces/straight_50_down.csv'), straight)
    slow = sim_metrics['steady_speed_m_s'] * 0.8
    for rep in (1, 2, 3):
        synthetic(work / f'real/slow_{rep}.csv', v_ss=slow, tau=0.3, brake_tau=0.15, noise=0.0005 * rep)
    manifest(work / 'real/slow.json', [dict(straight, id=f'slow_{rep}', repetition=rep, trace=f'slow_{rep}.csv',
                                            split='holdout' if rep == 3 else 'fit') for rep in (1, 2, 3)])
    run_tool('compare', work / 'real/slow.json', work / 'sim/runs.json', '--json', work / 'slow-report.json')
    report = json.loads((work / 'slow-report.json').read_text())
    held = [e for e in report['runs'] if e['split'] == 'holdout'][0]
    check(report['verdict'].startswith('FAIL: 1 of 1'), 'a 20% slower held-out run fails')
    check(held['metrics']['steady_speed_m_s']['pass'] is False, 'the failure is attributed to steady speed')
    check(abs(held['metrics']['steady_speed_m_s']['error'] - 0.25 * slow) < 0.02, 'speed error is sim minus real')
    check(held['metrics']['steady_speed_m_s']['real_scatter'] is not None, 'real run-to-run scatter is reported')

    # Only encoder pose: never reported as a validation.
    for rep in (1, 2, 3):
        synthetic(work / f'real/enc_{rep}.csv', v_ss=sim_metrics['steady_speed_m_s'], tau=0.25, brake_tau=0.12,
                  blank_pose=True)
    manifest(work / 'real/enc.json', [dict(straight, id=f'enc_{rep}', repetition=rep, trace=f'enc_{rep}.csv',
                                           split='holdout' if rep == 3 else 'fit') for rep in (1, 2, 3)])
    run_tool('compare', work / 'real/enc.json', work / 'sim/runs.json', '--json', work / 'enc-report.json')
    report = json.loads((work / 'enc-report.json').read_text())
    check(report['runs'][0]['pose_source'].startswith('encoders+imu'), 'blank pose falls back to encoders and IMU')
    check(not report['verdict'].startswith('PASS'), 'encoder-only pose is never a validation PASS')

    # External tracking in its own file and clock.
    synthetic(work / 'real/tracked.csv', v_ss=0.6, tau=0.2, brake_tau=0.1, blank_pose=True)
    pose_rows = ['time_s,x_m,y_m,heading_deg']
    trace = de.load_trace(work / 'known.csv')
    for t, y in zip(trace['time_s'], trace['y_m']):
        pose_rows.append(f'{t + 5.0},{1.0},{y},{90.0}')
    (work / 'real/pose.csv').write_text('\n'.join(pose_rows) + '\n')
    merged = de.load_trace(work / 'real/tracked.csv', work / 'real/pose.csv', -5.0)
    check(merged['pose_source'] == 'tracked' and abs(merged['y_m'][100] - trace['y_m'][100]) < 1e-9,
          'a separate pose file is merged by its time offset')

    # Malformed input fails loudly.
    (work / 'bad.csv').write_text('# vexsim-driver-trace/1 source=real\ntime_s,segment\n0,drive\n')
    try:
        de.load_trace(work / 'bad.csv')
        check(False, 'a trace missing columns is rejected')
    except SystemExit as error:
        check('missing column' in str(error), 'a trace missing columns is rejected')

    result = run_tool('pros-schedule', work / 'schedule.hpp')
    text = (work / 'schedule.hpp').read_text()
    check(result.returncode == 0 and text.count('{"') == len(de.maneuvers()) and '"lift"' not in text,
          'the PROS schedule has every maneuver and no simulator-only lift step')
    check(text == (root / 'tools/driver-eval/drive_schedule.hpp').read_text(),
          'tools/driver-eval/drive_schedule.hpp matches maneuvers() (regenerate with pros-schedule)')

# ---- The on-robot PROS logger, run through the simulator's PROS facade. ----
# Its default ports are the tank's, from the team's code (left -3,-4,-5, right 6,7,8);
# the tracked test profile uses the same ones, and the facade refuses a port it lacks.
# This proves the logger builds, follows the shared schedule and writes a trace
# the tool reads; it does not prove anything about a V5 Brain.
with tempfile.TemporaryDirectory(prefix='vexsim-drive-logger-') as directory:
    work = Path(directory)
    bridge, program = work / 'bridge.dylib', work / 'logger'
    subprocess.run([str(root / 'tools/build-auton-plugin.sh'), str(bridge), str(root / 'src/pros_bridge.cpp')],
                   check=True, capture_output=True)
    build = subprocess.run([sys.executable, str(root / 'tools/build-pros-program.py'), str(profile),
                            str(root / 'tools/driver-eval/drive_logger.cpp'), f'-I{root / "tools/driver-eval"}',
                            '-DVEXSIM_DRIVE_LOGGER_SIM="straight_25_down"', '--output', str(program)],
                           capture_output=True, text=True)
    check(build.returncode == 0, 'the PROS drive logger builds against the facade: ' + build.stderr[-300:])
    logged = subprocess.run([str(headless), str(profile), 'auton-plugin', str(bridge), '15'], capture_output=True,
                            text=True, timeout=120, env={'VEXSIM_PROS_EXECUTABLE': str(program), 'PATH': '/usr/bin:/bin'})
    (work / 'log.txt').write_text(logged.stdout + logged.stderr)
    check(logged.returncode == 0 and '#TRACE-END' in logged.stderr, 'the logger runs its maneuver to the end')
    result = run_tool('extract', work / 'log.txt', work / 'real')
    check(result.returncode == 0 and (work / 'real/dt_straight_25_down_r1.csv').exists(), 'extract splits the log')
    fixture_m_per_deg = 2 * math.pi * 0.0508 / 360 / 1.333333   # the test profile's 4 in wheels and 36:48 gearing
    rows = de.load_trace(work / 'real/dt_straight_25_down_r1.csv', encoder_m_per_deg=fixture_m_per_deg,
                         track_width_m=0.28)
    drive = [i for i, label in enumerate(rows['segment']) if label == 'drive']
    check(abs(rows['left_voltage_v'][drive[-1]] - 3.0) < 1e-6 and abs(rows['m5_voltage_v'][drive[-1]] - 3.0) < 1e-6,
          'the logger commands 25% as 3 V and reads it back on every port, reversed ones included')
    check(rows['pose_source'] == 'encoders only (cannot see slip)', 'with no IMU the logger trace dead-reckons on encoders')
    manifest(work / 'real/runs.json', [dict(straight, id='logger_r3', input_pct=25, repetition=3, split='holdout',
                                            trace='dt_straight_25_down_r1.csv')])
    data = json.loads((work / 'real/runs.json').read_text())
    data.update(encoder_m_per_deg=fixture_m_per_deg, track_width_m=0.28)
    (work / 'real/runs.json').write_text(json.dumps(data))
    run_tool('sim', profile, work / 'sim', '--headless', headless, '--only', 'straight_25_down')
    run_tool('compare', work / 'real/runs.json', work / 'sim/runs.json', '--json', work / 'report.json')
    report = json.loads((work / 'report.json').read_text())
    entry = report['runs'][0]
    check(entry['error_over_time']['position_rms_m'] < 0.02,
          f'logger and drive-trace agree within 2 cm rms ({entry["error_over_time"]["position_rms_m"]:.4f} m)')
    check(report['verdict'].startswith('INDICATIVE ONLY'), 'an encoder-pose comparison is only indicative')

if failures:
    print(f'{len(failures)} driver-evaluation check(s) failed')
    sys.exit(1)
print('driver-evaluation checks passed')
