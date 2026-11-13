#!/usr/bin/env python3
"""Step 7 lift and pivot regressions.

    python3 tests/lift_trial_tests.py build/vex-sim-headless [--tank]

Always runs on the public fixture tests/profiles/lift_cascade.json (no private CAD):
the spool's string geometry, the cascade ratios, the claw following its stage, the
lift stopping on release and holding, payloads, the piston's polarity, stops and
switching time, the rod staying on its pin through the swing (and the linear link it
replaced drifting), the what-if travel, and the validator's refusals. With --tank
and the private 1516X tank package present, it also checks that profile's measured
CAD heights, its piston linkage and (with the CAD Python environment) the carriage's
first obstruction. These are simulator and CAD checks, not hardware measurements.
"""
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FIXTURE = ROOT / 'tests' / 'profiles' / 'lift_cascade.json'
TANK = ROOT / 'robots' / 'local' / '1516X-tank' / 'robot.json'
CAD_PYTHON = ROOT / '.deps' / 'cad-venv' / 'bin' / 'python'
INCH = .0254
failures = 0


def check(ok, what):
    global failures
    print(('PASS ' if ok else 'FAIL ') + what)
    if not ok:
        failures += 1


def lift(binary, profile, **options):
    text = ','.join(f'{k}={v}' for k, v in options.items())
    done = subprocess.run([str(binary), str(profile), 'lift-trial', text], capture_output=True, text=True, timeout=900)
    if done.returncode != 0:
        raise SystemExit(f'lift-trial {profile} {text} failed: {done.stderr.strip()}')
    return json.loads(done.stdout.strip().splitlines()[-1])


def refused(binary, profile, what, change):
    data = json.loads(Path(profile).read_text())
    change(data)
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / 'bad.json'
        for name in ('impact_field.json',):
            (Path(tmp) / name).write_text((ROOT / 'tests' / 'profiles' / name).read_text())
        path.write_text(json.dumps(data))
        done = subprocess.run([str(binary), str(path), 'lift-trial', 'timing=0,piston=0,fractions=0'], capture_output=True, text=True)
    check(done.returncode != 0, f'refused: {what}')


def body(data, name):
    return next(b for b in data['bodies'] if b['name'] == name)


def spool_turns(spool, travel):
    r0, g = spool['radius_m'], spool['growth_m_per_turn']
    return travel / (2 * math.pi * r0) if g == 0 else (-r0 + math.sqrt(r0 * r0 + g * travel / math.pi)) / g


def fixture(binary):
    data = json.loads(FIXTURE.read_text())
    spool = body(data, 'stage1')['spool']
    pin = ':'.join(str(v) for v in body(data, 'rod')['_pin_rod_local_m'])
    r = lift(binary, FIXTURE, rod_tip=pin, turns='1:2:3')
    poses = r['poses']
    full = poses[4]
    x = full['stages']['stage1']['displacement_m']
    check(abs(full['motor_turns'] - spool_turns(spool, x)) < .01 * full['motor_turns'],
          f'motor turns follow the growing spool ({full["motor_turns"]:.3f} for {x:.4f} m)')
    check(abs(x / full['motor_turns'] - 2 * math.pi * spool['radius_m']) > 1e-4,
          'with string growth the travel per turn is not the bare-spool figure')
    for turns, pose in zip((1, 2, 3), poses[5:]):
        check(abs(pose['motor_turns'] - turns) < .05, f'a pose asked for {turns} motor turns reaches {pose["motor_turns"]:.3f}')
    ok_ratio = all(abs(p['stages']['stage2']['displacement_m'] - p['stages']['stage1']['displacement_m']) < .003 and
                   abs(p['stages']['carriage']['displacement_m'] - .4 * p['stages']['stage1']['displacement_m']) < .003 for p in poses)
    check(ok_ratio, 'stage 2 follows stage 1 at 1:1 and the carriage at 0.4 at every pose')
    turns = [p['motor_turns'] for p in poses[:5]]
    check(all(b > a for a, b in zip(turns, turns[1:])), 'motor turns increase with every pose')
    rise = full['heights_m']['claw pivot axis'] - poses[0]['heights_m']['claw pivot axis']
    moved = sum(full['stages'][s]['displacement_m'] for s in ('stage1', 'stage2', 'carriage'))
    check(abs(rise - moved) < .003, f'the claw rises with its stages ({rise:.4f} m vs {moved:.4f} m), nothing left behind')
    overlap = [p['stages']['stage2']['retained_overlap_m'] for p in poses[:5]]
    check(all(b < a for a, b in zip(overlap, overlap[1:])) and overlap[-1] > 0, 'stage 2 keeps a shrinking, positive overlap')
    t = r['timing']
    check(0 < t['rise_to_95pct_s'] < 3 and 0 < t['lower_to_5pct_s'] < 3, 'full-power rise and lower complete')
    check(abs(t['tap_overrun_after_release_m']) < .01 and abs(t['tap_drift_2s_m']) < .01,
          f'releasing the button stops the lift ({t["tap_overrun_after_release_m"] * 1000:.1f} mm overrun)')
    check(all(abs(h['drift_2s_m']) < 1e-4 and abs(h['error_m']) < .005 for h in r['hold']), 'hold keeps station without creeping')
    pair = lift(binary, FIXTURE, piece='pair', piston=0)
    check(pair['timing']['rise_to_95pct_s'] >= t['rise_to_95pct_s'] and
          abs(pair['hold'][2]['error_m']) >= abs(r['hold'][2]['error_m']), 'a carried pair lifts no faster and sags no less')
    p = r['piston']
    check(p['extend_selects'] == 'max' and abs(p['extended_deg'] - 20) < 1 and abs(p['retracted_deg']) < 1,
          'extend drives the pivot to its max stop; both stops reached')
    check(0 < p['extend_90pct_s'] < .2 and 0 < p['retract_90pct_s'] < .2, 'the piston switches within 0.2 s')
    check(p['rod_tip_to_claw_pin_at_rest_extended_m'] < .002 and p['rod_tip_to_claw_pin_max_m'] < .006,
          f'the rod stays on its claw pin ({p["rod_tip_to_claw_pin_at_rest_extended_m"] * 1000:.1f} mm at rest)')
    # Cause test: the linear links it replaced let the rod wander off the pin.
    linear = json.loads(FIXTURE.read_text())
    for name, ratio in (('cylinder', 1.0), ('rod', .03)):
        b = body(linear, name); b.pop('link_polynomial'); b['link_ratio'] = ratio
        b['min'], b['max'] = (-2, 22) if name == 'cylinder' else (-.002, .012)
    with tempfile.TemporaryDirectory() as tmp:
        (Path(tmp) / 'impact_field.json').write_text((ROOT / 'tests' / 'profiles' / 'impact_field.json').read_text())
        path = Path(tmp) / 'linear.json'; path.write_text(json.dumps(linear))
        drift = lift(binary, path, rod_tip=pin, timing=0, fractions=0)['piston']['rod_tip_to_claw_pin_at_rest_extended_m']
    check(drift > .005, f'with fixed-ratio links the rod leaves its pin ({drift * 1000:.1f} mm)')
    what_if = lift(binary, FIXTURE, extend='carriage:0.2', fractions=1, timing=0, piston=0)
    gain = what_if['poses'][0]['heights_m']['claw top (highest collision proxy)'] - full['heights_m']['claw top (highest collision proxy)']
    check(abs(gain - .1) < .01, f'the what-if carriage travel raises the claw by what it adds ({gain:.3f} m)')

    refused(binary, FIXTURE, 'a spool and output_per_motor_rev together', lambda d: body(d, 'stage1').update(output_per_motor_rev=.06))
    refused(binary, FIXTURE, 'a spool radius growing faster than a string can', lambda d: body(d, 'stage1')['spool'].update(growth_m_per_turn=.01))
    refused(binary, FIXTURE, 'spool backlash with no series spring', lambda d: body(d, 'stage1')['spool'].update(backlash_deg=5))
    refused(binary, FIXTURE, 'an unknown spool key', lambda d: body(d, 'stage1')['spool'].update(diameter_m=.02))
    refused(binary, FIXTURE, 'a link_polynomial that disagrees with its start', lambda d: body(d, 'cylinder').update(start=10))
    refused(binary, FIXTURE, 'link_ratio and link_polynomial together', lambda d: body(d, 'rod').update(link_ratio=.03))


def tank(binary):
    if not TANK.exists():
        print('SKIP tank checks: robots/local/1516X-tank is not installed')
        return
    data = json.loads(TANK.read_text())
    stage = body(data, 'lift_stage1')
    check(abs(stage['spool']['radius_m'] - .4 * INCH) < 1e-6, 'the tank lift winds on the owner-stated 0.4 in radius')
    pin = ':'.join(str(v) for v in body(data, 'claw_rod')['_pin_rod_local_m'])
    r = lift(binary, TANK, rod_tip=pin)
    full = r['poses'][4]
    h = {k: v / INCH for k, v in full['heights_m'].items()}
    check(abs(h['claw top (highest collision proxy)'] - 37.8) < .3 and abs(h['claw pivot axis'] - 31.3) < .3,
          f'tank at full travel: claw top {h["claw top (highest collision proxy)"]:.1f} in, pivot {h["claw pivot axis"]:.1f} in (short of 42 in)')
    check(abs(full['stages']['claw_carriage']['displacement_m'] - .079) < .003, 'the tank carriage stops at its 79 mm CAD clearance')
    p = r['piston']
    check(p['rod_tip_to_claw_pin_at_rest_extended_m'] < .002, 'the tank rod stays on its assumed claw pin')
    what_if = lift(binary, TANK, extend='claw_carriage:0.254', fractions=1, timing=0, piston=0)
    top = what_if['poses'][0]['heights_m']['claw top (highest collision proxy)'] / INCH
    check(abs(top - 44.5) < .4, f'carriage at its 254 mm mate limit would put the claw top at {top:.1f} in (what-if)')
    if CAD_PYTHON.exists():
        package = TANK.parent
        # A framework Python passes its launcher path on; the CAD virtualenv must not inherit it.
        import os
        clean_env = {k: v for k, v in os.environ.items() if k not in ('__PYVENV_LAUNCHER__', 'PYTHONHOME', 'PYTHONPATH')}
        def sweep(*extra):
            done = subprocess.run([str(CAD_PYTHON), str(ROOT / 'tools' / 'cad-sweep.py'), str(package), '--move', 'claw_carriage',
                                   '--with-children', '--against', 'lift_stage2', '--max', '.4', *extra],
                                  capture_output=True, text=True, timeout=900, env=clean_env)
            if done.returncode != 0:
                raise SystemExit('cad-sweep failed: ' + done.stderr.strip()[-400:])
            return json.loads(done.stdout)
        first = sweep()['first_hit_m']
        check(first is not None and abs(first - .0792) < .002, f'the carriage first hits CAD parts (shaft collars) at {first * 1000:.1f} mm')
        later = sweep('--ignore', '236', '--ignore', '11')['first_hit_m']
        check(later is not None and later > .2, f'without those collars it next hits at {later * 1000:.1f} mm')
    else:
        print('SKIP CAD sweep: .deps/cad-venv is not installed')


def main():
    binary = Path(sys.argv[1])
    fixture(binary)
    if '--tank' in sys.argv:
        tank(binary)
    if failures:
        print(f'{failures} lift trial check(s) failed', file=sys.stderr)
        return 1
    print('all lift trial checks passed')
    return 0


if __name__ == '__main__':
    sys.exit(main())
