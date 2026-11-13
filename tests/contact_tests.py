#!/usr/bin/env python3
"""Step 4 contact regressions: directional grip, omni lateral slip, rolling resistance,
turning scrub, coast and brake, sustained wall pressure and ordinary wall contact.

    python3 tests/contact_tests.py build/vex-sim-headless

Every check runs `vex-sim-headless PROFILE contact-test ...` or `drive-trace` on the
synthetic fixtures (tests/profiles/contact_tank.json, a six-wheel omni tank whose bumper
meets the wall, and ratchet_claw.json, whose front wheels do) and the public 1516X
X-drive and example profiles. Expected values come from the contact law and the
profile's own coefficients, not from real measurements: these check that the model
does what it states, not that it matches a robot.
"""
import csv
import json
import math
import subprocess
import sys
from pathlib import Path

root = Path(__file__).resolve().parents[1]
headless = str(Path(sys.argv[1]).resolve())
tank = root / 'tests/profiles/contact_tank.json'
wheel_first = root / 'tests/profiles/ratchet_claw.json'
xdrive = root / 'robots/1516X/robot.json'
example = root / 'robots/example/robot.json'
failures, temps = [], []


def check(okay, why):
    print(('PASS ' if okay else 'FAIL ') + why)
    if not okay:
        failures.append(why)


def variant(profile, name, **changes):
    """A copy of a profile beside it (so relative paths resolve) with top-level or block changes."""
    data = json.loads(Path(profile).read_text())
    for key, value in changes.items():
        if key == 'contact_response':
            data[key] = dict({'source': 'contact regression'}, **value)
        elif key == 'tread':
            for wheel in data['wheels']:
                wheel['tread'] = value
        else:
            data[key] = value
    path = Path(profile).parent / f'.tmp-contact-{name}.json'
    path.write_text(json.dumps(data))
    temps.append(path)
    return path


def contact(profile, test, options=''):
    result = subprocess.run([headless, str(profile), 'contact-test', test] + ([options] if options else []),
                            capture_output=True, text=True)
    if result.returncode:
        raise SystemExit(f'{profile} {test}: {result.stderr.strip()}')
    return json.loads(result.stdout)


def point_turn_yaw(profile, seconds=2.0):
    """Steady point-turn yaw rate (deg/s) from a full left/right split with brake mode."""
    script = Path(profile).parent / '.tmp-contact-turn.script'
    out = Path(profile).parent / '.tmp-contact-turn.csv'
    temps.extend([script, out])
    script.write_text(f'start 0 0 0\n0.3 left=0 right=0 stop=brake label=settle\n{0.3 + seconds} left=100 right=-100 stop=brake label=drive\n')
    result = subprocess.run([headless, str(profile), 'drive-trace', str(script), str(out)], capture_output=True, text=True)
    if result.returncode:
        raise SystemExit(result.stderr)
    with open(out) as handle:
        rows = list(csv.DictReader(line for line in handle if not line.startswith('#')))
    late = [r for r in rows if r['segment'] == 'drive' and float(r['time_s']) > 0.3 + seconds - 0.5]
    return abs((float(late[-1]['heading_deg']) - float(late[0]['heading_deg'])) /
               (float(late[-1]['time_s']) - float(late[0]['time_s'])))


try:
    profile = json.loads(tank.read_text())
    W = profile['mass_kg'] * profile['gravity_m_s2']
    mu, roller, rr = profile['drive_friction'], profile['roller_friction'], profile['rolling_resistance']
    slip, roller_slip, rr_speed = profile['slip_speed_m_s'], profile['roller_slip_speed_m_s'], profile['resistance_speed_m_s']

    # ---- directional grip and omni lateral slip -----------------------------------
    locked = contact(tank, 'pull_locked_forward', 'speed=0.2')['force_n']
    expect = mu * W * math.tanh(.2 / slip)
    check(abs(locked - expect) < .05 * expect, f'locked-wheel forward pull follows drive friction ({locked:.2f} N vs {expect:.2f} N)')
    lateral = contact(tank, 'pull_free_lateral', 'speed=0.2')['force_n']
    expect = (roller * math.tanh(.2 / roller_slip) + rr * math.tanh(.2 / rr_speed)) * W
    check(abs(lateral - expect) < .12 * expect,
          f'sideways pull is roller friction plus hub rolling resistance ({lateral:.2f} N vs {expect:.2f} N)')
    check(locked > 10 * lateral, f'omni wheels grip forward far more than sideways ({locked:.1f} vs {lateral:.2f} N)')
    traction = contact(variant(tank, 'traction', tread='traction'), 'pull_locked_lateral', 'speed=0.2')['force_n']
    check(traction > 10 * lateral, f'traction treads resist sideways sliding like forward grip ({traction:.1f} N)')
    slow = contact(tank, 'pull_locked_forward', 'speed=0.05')['force_n']
    check(slow < .6 * locked, f'the slip-speed ramp makes a slow locked pull weaker ({slow:.1f} N at 5 cm/s vs {locked:.1f} N at '
                              '20 cm/s): two pull speeds separate friction from slip speed')

    # ---- rolling resistance acts at the hub ---------------------------------------
    free = contact(tank, 'pull_free_forward')['force_n']
    doubled = contact(variant(tank, 'rr2', contact_response={'rolling_resistance': 2 * rr}), 'pull_free_forward')['force_n']
    added = rr * W * math.tanh(.05 / rr_speed)
    check(abs((doubled - free) - added) < .1 * added,
          f'doubling rolling resistance adds its full force to a free pull ({doubled - free:.3f} N vs {added:.3f} N; '
          'at the contact patch most of it used to cancel)')
    check(free > .9 * added, f'a free forward pull feels the rolling resistance ({free:.3f} N)')

    # ---- omni glide, coast ----------------------------------------------------------
    glide = contact(tank, 'lateral_glide')['distance_m']
    glide2 = contact(variant(tank, 'roller2', contact_response={'roller_friction': 2 * roller}), 'lateral_glide')['distance_m']
    check(glide2 < .7 * glide, f'doubling roller friction shortens the sideways glide ({glide:.3f} -> {glide2:.3f} m)')
    coast = contact(tank, 'forward_glide')['distance_m']
    coast2 = contact(variant(tank, 'rr4', contact_response={'rolling_resistance': 4 * rr}), 'forward_glide')['distance_m']
    check(coast2 < .6 * coast, f'more rolling resistance shortens the free forward glide ({coast:.3f} -> {coast2:.3f} m)')

    # ---- coast versus brake (driven) -------------------------------------------------
    trace_dir = tank.parent
    for mode, label in (('brake', 'brake'), ('coast', 'coast')):
        (trace_dir / f'.tmp-contact-{mode}.script').write_text(
            # 0.6 s at full power then 0.8 s stopped: stays clear of the perimeter.
            f'start 0 -1.3 0\n0.3 left=0 right=0 stop=brake label=settle\n0.9 left=100 right=100 stop={mode} label=drive\n'
            f'1.7 left=0 right=0 stop={mode} label={label}\n')
        temps.extend([trace_dir / f'.tmp-contact-{mode}.script', trace_dir / f'.tmp-contact-{mode}.csv'])
    stops = {}
    for name, prof in (('base', tank), ('rr4', trace_dir / '.tmp-contact-rr4.json')):
        for mode in ('brake', 'coast'):
            subprocess.run([headless, str(prof), 'drive-trace', str(trace_dir / f'.tmp-contact-{mode}.script'),
                            str(trace_dir / f'.tmp-contact-{mode}.csv')], check=True, capture_output=True)
            with open(trace_dir / f'.tmp-contact-{mode}.csv') as handle:
                rows = list(csv.DictReader(line for line in handle if not line.startswith('#')))
            end_drive = [float(r['y_m']) for r in rows if r['segment'] == 'drive'][-1]
            check(max(float(r['y_m']) for r in rows) < 1.2, f'{name} {mode} run stays clear of the perimeter')
            stops[name, mode] = float(rows[-1]['y_m']) - end_drive
    check(stops['base', 'brake'] < stops['base', 'coast'], f'brake stops sooner than coast ({stops["base", "brake"]:.3f} vs '
                                                           f'{stops["base", "coast"]:.3f} m)')
    check(stops['rr4', 'coast'] < stops['base', 'coast'] - .02,
          f'rolling resistance shortens a driven coast-down ({stops["base", "coast"]:.3f} -> {stops["rr4", "coast"]:.3f} m)')

    # ---- turning scrub --------------------------------------------------------------
    yaw = {r: point_turn_yaw(variant(tank, f'yaw{r}', contact_response={'roller_friction': r})) for r in (.005, .035, .1)}
    check(yaw[.005] > yaw[.035] > yaw[.1], 'point turns slow as roller scrub rises ('
          + ', '.join(f'{r:g}: {v:.0f} deg/s' for r, v in yaw.items()) + ')')
    wheels = profile['wheels']
    half_track = (max(w['x_m'] for w in wheels) - min(w['x_m'] for w in wheels)) / 2
    surface = profile['free_speed_rpm'] / profile['external_ratio'] * 2 * math.pi / 60 * profile['wheel_radius_m']
    kinematic = math.degrees(surface / half_track)
    check(yaw[.005] < kinematic, f'no point turn exceeds the free-speed kinematic rate ({yaw[.005]:.0f} < {kinematic:.0f} deg/s)')

    # ---- sustained wall pressure and ordinary contact --------------------------------
    for prof in (tank, xdrive):
        data = json.loads(Path(prof).read_text())
        push = contact(prof, 'wall_push')
        weight = push['weight_n']
        check(push['peak_rise_m'] < .002 and push['peak_tilt_deg'] < 1.5,
              f'{prof.name}: a full-power wall push neither lifts nor tips the chassis '
              f'(rise {push["peak_rise_m"] * 1000:.2f} mm, tilt {push["peak_tilt_deg"]:.2f} deg)')
        check(push['peak_kinetic_energy_late_j'] < .01 and push['peak_speed_late_m_s'] < .05,
              f'{prof.name}: the robot stays pressed against the wall, gaining no energy '
              f'({push["peak_kinetic_energy_late_j"]:.4f} J, {push["peak_speed_late_m_s"]:.3f} m/s)')
        check(.3 * weight < push['wall_force_n'] < data['drive_friction'] * weight * 1.02,
              f'{prof.name}: wall force {push["wall_force_n"]:.1f} N is real pressure but no more than the wheels can grip '
              f'({data["drive_friction"] * weight:.1f} N)')
        check(all(g.split('@')[1] == 'chassis' for g in push['wall_geoms']), f'{prof.name}: the bumper, not a wheel, meets the wall')
    weak = contact(variant(tank, 'grip05', contact_response={'drive_friction': .5}), 'wall_push')['wall_force_n']
    check(weak < contact(tank, 'wall_push')['wall_force_n'], f'less grip pushes the wall less hard ({weak:.1f} N at 0.5)')
    slides = {m: contact(variant(xdrive, f'wall{m}', contact_response={'wall_friction': m}), 'wall_slide') for m in (.2, .4)}
    rise = slides[.4]['force_n'] - slides[.2]['force_n']
    expect = .2 * (slides[.4]['wall_force_n'] + slides[.2]['wall_force_n']) / 2
    check(abs(rise - expect) < .15 * expect, f'wall friction acts on the wall normal force ({rise:.2f} N vs {expect:.2f} N)')
    for prof in (tank, xdrive, example, wheel_first):
        bump = contact(prof, 'wall_bump', 'v0=0.4')
        check(bump['rebound_speed_m_s'] < .3 * bump['impact_speed_m_s'] and
              bump['kinetic_energy_after_max_j'] <= bump['kinetic_energy_before_j'] and bump['peak_rise_m'] < .003,
              f'{prof.name}: a coasting robot meeting the wall at {bump["impact_speed_m_s"]:.2f} m/s rebounds at '
              f'{bump["rebound_speed_m_s"]:.3f} m/s and gains no energy')
    # Wheel-first contact (the example X-drive's wheel treads reach the wall first):
    # tread-on-wall friction makes it judder, bounded; without wall friction it stays pressed.
    judder = contact(example, 'wall_push')
    check(judder['peak_speed_late_m_s'] < .3 and judder['peak_rise_m'] < .005,
          f'example: wheel-on-wall judder stays bounded ({judder["peak_speed_late_m_s"]:.3f} m/s, '
          f'{judder["peak_rise_m"] * 1000:.1f} mm)')
    still = contact(variant(example, 'nowall', contact_response={'wall_friction': 0}), 'wall_push')
    check(still['peak_kinetic_energy_late_j'] < .001, 'example: with no wall friction the same push stays still, so the '
                                                      'judder comes from tread friction on the wall')

    # ---- defaults unchanged ---------------------------------------------------------
    same = variant(tank, 'same', contact_response={k: profile[k] for k in ('drive_friction', 'roller_friction', 'slip_speed_m_s',
                                                                           'roller_slip_speed_m_s', 'rolling_resistance')})
    pose = lambda prof: [l.split(' wall=')[0] for l in subprocess.run([headless, str(prof), 'turn', '1'], capture_output=True,
                                                                       text=True).stdout.splitlines() if l.startswith('time=')]
    check(pose(tank) == pose(same) and pose(tank), 'a contact_response equal to the profile values changes nothing')
finally:
    for path in temps:
        Path(path).unlink(missing_ok=True)

if failures:
    print(f'{len(failures)} contact check(s) failed')
    sys.exit(1)
print('contact checks passed')
