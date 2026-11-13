#!/usr/bin/env python3
"""Step 9 collision-shape audit regressions (docs/COLLISION_AUDIT.md).

    python3 tests/collision_audit_tests.py build/vex-sim-headless [--tank]

The public fixture tests/profiles/collision_audit_tank.json carries three deliberate
render/proxy differences, and the audit must find exactly those, at their size:

  - the chassis render shell reaches 12 mm past its proxy at the front (+y): a gap
  - the shell stops 10 mm short of the proxy at the back (-y): a protrusion
  - the claw mesh has a finger plate at x 50-90 mm with no proxy: missing

and must not invent errors on the wheels, whose render and proxy are the same
cylinder. It also checks the report tool end to end (clean JSON on stdout even
with a warning, per-pose and per-body rows, proxy cost) and option refusals. With
--tank and the private tank installed it runs a coarse audit of that profile and
checks only that it completes with every pose and body reported. These are model
checks, not measurements.
"""
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FIXTURE = ROOT / 'tests' / 'profiles' / 'collision_audit_tank.json'
TANK = ROOT / 'robots' / 'local' / '1516X-tank' / 'robot.json'
TOOL = ROOT / 'tools' / 'collision-audit.py'
failures = 0


def check(ok, what):
    global failures
    print(('PASS ' if ok else 'FAIL ') + what)
    if not ok:
        failures += 1


def audit(binary, profile, options='', env=None):
    done = subprocess.run([str(binary), str(profile), 'collision-audit'] + ([options] if options else []),
                          capture_output=True, text=True, timeout=900, env=env)
    if done.returncode:
        raise SystemExit(f'collision-audit {profile} {options} failed: {done.stderr.strip()}')
    return json.loads(done.stdout), done


def sig(body, category):
    return body['significant'][category]


def main():
    binary = Path(sys.argv[1]).resolve()
    tank = '--tank' in sys.argv[2:]

    # Robot at rest and with the claw opened, field objects once per kind.
    data, done = audit(binary, FIXTURE, 'poses=rest;lift+')
    check(done.stdout.lstrip().startswith('{') and len(done.stdout.strip().splitlines()) == 1,
          'stdout is exactly one JSON document')
    poses = {p['pose']: p for p in data['robot']['poses']}
    check(set(poses) == {'rest', 'lift+'}, f'poses= selects the poses asked for ({sorted(poses)})')
    rest = poses['rest']['bodies']

    chassis = rest['chassis']
    gap = sig(chassis, 'gap')
    check(gap['area_m2'] > 50e-4, f"chassis front shell reported as a significant gap ({gap['area_m2'] * 1e4:.0f} cm2)")
    check(.010 <= gap['median_m'] <= .014 and gap['max_m'] <= .016,
          f"gap size is the 12 mm surface separation, not the oblique ray length "
          f"(median {gap['median_m'] * 1e3:.1f}, max {gap['max_m'] * 1e3:.1f} mm)")
    front = [w for w in chassis['worst'] if w['category'] == 'gap']
    check(front and all(w['body_local_m'][1] > .18 for w in front), 'worst gap points lie on the front (+y) shell')
    prot = sig(chassis, 'protrusion')
    check(prot['area_m2'] > 50e-4 and .008 <= prot['median_m'] <= .012,
          f"chassis back: proxy 10 mm beyond the shell is a protrusion (median {(prot['median_m'] or 0) * 1e3:.1f} mm, "
          f"{prot['area_m2'] * 1e4:.0f} cm2)")
    face = chassis['views']['from 90 deg']
    check(face['significant']['gap'] > 0 and abs(face['median_offset_m'] - .012) < .002,
          f"face-on view of the front measures 12 mm (median {face['median_offset_m'] * 1e3:.1f} mm)")

    # At rest the lowered claw sits behind the chassis shell; raised, the plate shows.
    claw_missing = max(sig(p['bodies']['claw'], 'missing')['area_m2'] for p in poses.values())
    check(claw_missing > 5e-4, f'claw finger plate with no proxy reported missing ({claw_missing * 1e4:.1f} cm2)')
    plate = [w for p in poses.values() for w in p['bodies']['claw']['worst'] if w['category'] == 'missing']
    check(plate and all(w['body_local_m'][0] > .045 for w in plate),
          f"missing points lie on the plate beyond the proxy (x {[round(w['body_local_m'][0], 3) for w in plate]})")

    for name in ('wheel0', 'wheel1', 'wheel2', 'wheel3', 'wheel4', 'wheel5'):
        body = rest[name]
        total = sum(sig(body, c)['area_m2'] for c in ('gap', 'missing', 'protrusion'))
        check(total == 0, f'{name}: render and proxy agree (significant area {total * 1e4:.2f} cm2)')

    cost = data['robot']['cost']
    check(cost['proxies'] == 14 and cost['types'] == {'box': 4, 'cylinder': 10}, f'proxy cost counts every proxy ({cost})')
    check(data['robot']['step_ms_alone'] > 0 and data['step_ms_with_field'] > 0, 'proxy cost timing reported')
    kinds = sorted(o['kind'] for o in data['field'])
    check(set(kinds) == {'override_goal', 'toggle'} and kinds.count('toggle') == 1,
          f"the fixture field's objects audited once per distinct shape ({kinds})")
    goal = next(o for o in data['field'] if o['kind'] == 'override_goal')
    goal_sig = sum(sig(b, c)['area_m2'] for b in goal['bodies'].values() for c in ('gap', 'missing', 'protrusion'))
    check(goal_sig < 10e-4, f'Goal render and proxies agree within the area limit ({goal_sig * 1e4:.1f} cm2)')

    # Pins and Cups, from the shipped Override field: render and proxy within the limit.
    pieces, _ = audit(binary, FIXTURE, f"target=field,field={ROOT / 'robots/1516X/field.json'},objects=override_pin;override_cup,timing_steps=20")
    for obj in pieces['field']:
        area = sum(sig(b, c)['area_m2'] for b in obj['bodies'].values() for c in ('gap', 'missing', 'protrusion'))
        check(area < 10e-4, f"{obj['kind']}: significant render/proxy difference {area * 1e4:.1f} cm2 (limit 10)")
    check(sorted(o['kind'] for o in pieces['field']) == ['override_cup', 'override_pin'], 'Pin and Cup audited once each')

    # The report tool, with a MuJoCo warning forced onto the run: an unwritable model
    # cache used to print a warning to stdout ahead of the JSON.
    with tempfile.TemporaryDirectory() as tmp:
        home = Path(tmp) / 'home'
        cache = home / 'Library' / 'Caches' / 'vex-sim'
        cache.mkdir(parents=True)
        cache.chmod(0o500)   # readable, not writable: the cache write fails and MuJoCo warns
        env = dict(os.environ, HOME=str(home))
        out = Path(tmp) / 'report'
        done = subprocess.run([sys.executable, str(TOOL), 'run', str(FIXTURE), '--headless', str(binary),
                               '--options', 'target=robot,poses=rest', '--out', str(out)],
                              capture_output=True, text=True, timeout=900, env=env)
        check(done.returncode == 0, f'collision-audit.py run parses the audit even when MuJoCo warns ({done.stderr.strip()[-200:]})')
        report = (out / 'report.md').read_text() if (out / 'report.md').exists() else ''
        check('| robot | rest | chassis |' in report and 'review (gap, protrusion)' in report,
              'report flags the chassis for review with its categories')
        check('| robot | rest | wheel0 |' in report and 'Robot proxy cost' in report, 'report lists every body and the proxy cost')
        check('MuJoCo warning' in done.stderr, 'the warning still reaches stderr')
        cache.chmod(0o700)

    for bad in ('grid_m=0.5', 'margin_m=0.03', 'target=wheels', 'nonsense=1'):
        done = subprocess.run([str(binary), str(FIXTURE), 'collision-audit', bad], capture_output=True, text=True, timeout=120)
        check(done.returncode != 0, f'refuses {bad}')

    if tank and TANK.exists():
        data, _ = audit(binary, TANK, 'grid_m=0.02,probe_rays=400,settle_s=1.5,timing_steps=100')
        poses = data['robot']['poses']
        check(len(poses) >= 5 and all(len(p['bodies']) >= 15 for p in poses),
              f'tank: {len(poses)} poses, each with every body reported')
    elif tank:
        print('SKIP private tank not installed')
    print(f'{failures} failure(s)')
    sys.exit(1 if failures else 0)


if __name__ == '__main__':
    main()
