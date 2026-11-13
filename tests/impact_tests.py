#!/usr/bin/env python3
"""Step 5 impact regressions (CTest `impact`).

Runs `vex-sim-headless PROFILE impact ...` on the synthetic impact tank (free to
pitch and roll, with a lift, a bumper and a rear bar at Toggle height) and on the
1516X X-drive, whose rear flexwheels drive the Toggle through the simulator's own
law. These check the model, never the real robot: no impact has been measured.

What must hold in every scenario, gentle or hard:
  * deterministic: the same run twice gives the same final state hash;
  * nothing pushes the robot before its collision proxies touch the target (the
    Toggle flexwheel law: never farther out than the bar's swept blade tips);
  * no unexplained energy: total mechanical energy never rises above its value at
    first contact by more than the motors and test pull paid for, and the tile
    slip law and the Toggle law never return more than they stored;
  * the robot leaves no faster than it arrived and settles;
  * plausible behaviour is kept, not clamped away: a hard hit rebounds, a raised
    lift and a harder hit lift the wheels more, and the Toggle still turns.
"""
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FIXTURE = ROOT / 'tests/profiles/impact_tank.json'
XDRIVE = ROOT / 'robots/1516X/robot.json'
failures = []


def check(condition, message):
    print(('PASS ' if condition else 'FAIL ') + message)
    if not condition:
        failures.append(message)


def run(binary, profile, scenario, options):
    result = subprocess.run([binary, str(profile), 'impact', scenario, options], capture_output=True, text=True, timeout=300)
    if result.returncode:
        raise SystemExit(f'impact {scenario} {options} failed: {result.stderr.strip() or result.stdout.strip()}')
    return json.loads(result.stdout)


def energy_ok(r, label):
    e = r['energy']
    scale = max(e['robot_kinetic_before_j'], .05)
    check(r['pre_contact_impulse_n_s'] == 0, f'{label}: no force before the proxies touch')
    check(e['unexplained_peak_j'] <= max(.02, .01 * scale),
          f'{label}: no unexplained energy gain ({e["unexplained_peak_j"]:.4f} J of {scale:.2f} J)')
    # A friction force booked at the step's mean velocity can show a few microjoules
    # when another force reverses the slip within the step; it is not an injection.
    check(e['tile_friction_positive_j'] <= max(1e-5, 1e-5 * abs(e['tile_friction_j'])),
          f'{label}: the tile slip law only removes energy ({e["tile_friction_positive_j"]:.1e} J)')
    check(e['toggle_law_gain_peak_j'] < 1e-6, f'{label}: the Toggle law never returns more than it stored')
    check(abs(e['residual_j']) <= max(.01, .01 * scale), f'{label}: the energy ledger closes ({e["residual_j"]:.2e} J)')
    after = e['robot_kinetic_after_separation_j']
    if after is not None and r['power'] == 'coast':
        check(after <= e['robot_kinetic_before_j'] * 1.001 + 1e-4,
              f'{label}: leaves with no more kinetic energy than it arrived with ({after:.3f} vs {e["robot_kinetic_before_j"]:.3f} J)')


def settles(r, label, speed=.02):
    s = r['settle']
    check(s['speed_m_s'] < speed and s['vertical_speed_m_s'] < .01 and s['tilt_end_deg'] < 1 and s['tilt_late_spread_deg'] < .5,
          f'{label}: settles (speed {s["speed_m_s"]:.4f} m/s, tilt {s["tilt_end_deg"]:.2f} deg)')


def main():
    binary = sys.argv[1]

    # Determinism: identical runs, identical results, to the last bit of state.
    a = run(binary, FIXTURE, 'wall', 'speed=1.5,lift=1,payload_kg=0.105')
    b = run(binary, FIXTURE, 'wall', 'speed=1.5,lift=1,payload_kg=0.105')
    check(a == b, f'a repeated impact is bit-identical (hash {a["state_hash"]} vs {b["state_hash"]})')

    walls = {}
    for options, label in [('speed=0.3', 'gentle front wall'), ('speed=2', 'hard front wall'),
                           ('speed=1,approach_deg=90,after=6', 'side wall'), ('speed=1,angle_deg=45,after=6', 'oblique wall'),
                           ('speed=1,approach_deg=180', 'rear wall'), ('speed=1,lift=1', 'raised lift, front wall'),
                           ('speed=1.5,lift=1,payload_kg=0.105', 'raised lift with a Pin and Cup, front wall'),
                           ('speed=0.8,power=hold', 'driven into the wall')]:
        r = walls[label] = run(binary, FIXTURE, 'wall', options)
        check(abs(r['pre_impact_speed_m_s'] - r['speed_m_s']) < .05 * r['speed_m_s'] + .01,
              f'{label}: arrives at the requested speed ({r["pre_impact_speed_m_s"]:.3f} m/s)')
        energy_ok(r, label)
        settles(r, label)
        check(r['peak_rise_m'] < .03 and r['peak_tilt_deg'] < 10 and r['airborne_s'] < .1,
              f'{label}: no launch (rise {r["peak_rise_m"] * 1000:.1f} mm, tilt {r["peak_tilt_deg"]:.1f} deg, '
              f'airborne {r["airborne_s"]:.3f} s)')
        check(r['restitution'] < .4, f'{label}: rebound below 0.4 of the impact speed ({r["restitution"]:.3f})')
    hard, gentle = walls['hard front wall'], walls['gentle front wall']
    check(hard['rebound_speed_m_s'] > .05 and hard['restitution'] > .03,
          f'a hard hit still rebounds ({hard["rebound_speed_m_s"]:.3f} m/s)')
    check(hard['peak_contact_force_n'] > 3 * gentle['peak_contact_force_n'] and hard['contact_impulse_n_s'] > 3 * gentle['contact_impulse_n_s'],
          'a harder hit is a harder impact (force and impulse grow with speed)')
    check(hard['peak_wheel_lift_m'] > gentle['peak_wheel_lift_m'], 'a harder hit lifts the wheels more')
    raised, lowered = walls['raised lift, front wall'], run(binary, FIXTURE, 'wall', 'speed=1')
    check(raised['peak_wheel_lift_m'] > 3 * lowered['peak_wheel_lift_m'] and raised['peak_wheel_lift_m'] > .002,
          f'a raised lift tips the robot further on impact ({raised["peak_wheel_lift_m"] * 1000:.1f} vs '
          f'{lowered["peak_wheel_lift_m"] * 1000:.1f} mm wheel lift)')

    for options, label in [('goal=low,speed=1', 'low Goal bump'), ('goal=centre,speed=1', 'centre Goal bump'),
                           ('goal=high,speed=1,offset=0.12', 'glancing high Goal bump'),
                           ('goal=centre,speed=1,lift=1', 'raised lift, centre Goal')]:
        r = run(binary, FIXTURE, 'goal', options)
        energy_ok(r, label)
        settles(r, label, .05)
        check(r['peak_rise_m'] < .03 and r['peak_tilt_deg'] < 10, f'{label}: no launch (rise {r["peak_rise_m"] * 1000:.1f} mm)')

    # Repeated pressure on a wall Toggle with the fixture's rigid rear bar.
    r = run(binary, FIXTURE, 'toggle', 'speed=0.3,approach_deg=180,presses=5,press_effort=1')
    energy_ok(r, 'repeated full-power Toggle pressure')
    settles(r, 'repeated full-power Toggle pressure', .05)
    rises = r['press_rise_m']
    check(max(rises) < .04 and rises[-1] <= rises[0] + .003,
          f'repeated Toggle pressure does not pump the robot higher ({[round(x * 1000, 1) for x in rises]} mm)')
    gentle_toggle = run(binary, FIXTURE, 'toggle', 'speed=0.2,approach_deg=180,presses=3,press_effort=0.2')
    energy_ok(gentle_toggle, 'gentle Toggle pressure')
    check(gentle_toggle['peak_rise_m'] < rises[0] + .001, 'gentle Toggle pressure lifts the robot no more than full power')

    # The 1516X flexwheel law against the triangular bar: its swept-tip envelope is
    # 30.2 mm from the axis, the flat faces 15.1 mm, so no push may start farther
    # than 15.1 mm (plus a step of approach) from the real faces.
    for options in ['speed=0.3,approach_deg=180', 'speed=0.3,approach_deg=180,spin=1,presses=3',
                    'speed=0.3,approach_deg=180,spin=-1,presses=3', 'speed=0.8,approach_deg=180,spin=1,presses=3,press_effort=1']:
        label = f'1516X Toggle law ({options})'
        r = run(binary, XDRIVE, 'toggle', options)
        e = r['energy']
        check(r['pre_contact_widest_gap_m'] <= .0151 + .002,
              f'{label}: pushes only inside the swept blade envelope (widest gap {r["pre_contact_widest_gap_m"] * 1000:.1f} mm)')
        # The law applies its 450 N/m spring from the squeeze at the start of each 2 ms
        # step, while "stored" is the exact 1/2 k s^2; mid-compression they differ by up
        # to one step of spring work, 1/2 k (v dt)^2. Since the Toggles start seated with
        # an edge toward the field (official setup), the window opens exactly at
        # engagement and that discretisation shows (4.0e-4 J at 0.8 m/s). Whole presses
        # are checked for net gain by the unexplained-energy and closing-ledger checks.
        speed = float(dict(item.split('=') for item in options.split(','))['speed'])
        bound = max(1e-6, .5 * 450 * (speed * .002) ** 2)
        check(e['toggle_law_gain_peak_j'] < bound and e['unexplained_peak_j'] <= .02,
              f'{label}: the law returns no more than it stored, within one step of spring work '
              f'({e["toggle_law_gain_peak_j"]:.2e} J, bound {bound:.1e} J)')
        check(e['tile_friction_positive_j'] <= max(1e-5, 1e-5 * abs(e['tile_friction_j'])), f'{label}: tile slip law only removes energy')
        check(r['peak_rise_m'] < .009 and r['peak_tilt_deg'] < .1, f'{label}: no launch')
        if 'spin' in options:
            check(r['toggle_peak_deg'] > 90, f'{label}: the spinning flexwheels still turn the Toggle ({r["toggle_peak_deg"]:.0f} deg)')

    for options, label in [('piece=pin,speed=0.5', 'slow through lying Pins'), ('piece=cup,speed=1', 'through lying Cups'),
                           ('piece=pin,speed=1.4,count=6,lying_deg=0', 'fast through a row of six Pins'),
                           ('piece=pin,speed=1,standing=1', 'through standing Pins'),
                           ('piece=cup,speed=1,lift=1,payload_kg=0.105', 'raised lift through Cups')]:
        r = run(binary, FIXTURE, 'pieces', options)
        energy_ok(r, label)
        check(r['peak_rise_m'] < .02 and r['peak_tilt_deg'] < 6, f'{label}: the robot is not thrown ({r["peak_rise_m"] * 1000:.1f} mm)')
        check(r['peak_piece_rise_m'] < .06, f'{label}: no piece is launched (highest {r["peak_piece_rise_m"] * 1000:.1f} mm)')
        check(r['peak_piece_speed_m_s'] < 2.2 * r['pre_impact_speed_m_s'] + .05,
              f'{label}: pieces leave no faster than an elastic bounce allows ({r["peak_piece_speed_m_s"]:.2f} m/s)')

    if failures:
        print(f'{len(failures)} impact check(s) failed')
        return 1
    print('all impact checks passed')
    return 0


if __name__ == '__main__':
    sys.exit(main())
