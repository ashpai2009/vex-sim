#!/usr/bin/env python3
"""Write a controller sanity script from a profile's own bindings, and optionally run it.

    controller-check.py PROFILE --out check.script
    controller-check.py PROFILE --out check.script --run build/vex-sim-headless

The script drives forward, back and a right turn (and a right strafe on an X-drive)
with the sticks the profile maps, then works every mechanism through the buttons the
profile binds to it: towards its maximum, towards its minimum, and a toggle for a
piston. Hold times come from each mechanism's travel and gearing.

Nothing is invented. A mechanism with no button bound in the profile is listed as
NOT TESTED with the reason; it is not given a binding, and it is not reported as
working. Bodies that follow another joint (linked, ratchet) are moved by their source
and are not tested on their own. A chord preset is listed but not pressed.

With --run, the script goes through `vex-sim-headless PROFILE controller SCRIPT` (the
profile's own driver model, no team code) and each step is checked against the
direction it asked for: the robot moved forward, back, turned clockwise, a joint
moved towards the end its button asks for. This proves the profile's bindings and
directions are self-consistent in the simulator. It says nothing about the real
robot, and nothing about the team's own program (run that with ./sim pros-drive).
"""
import argparse
import json
import math
import re
import subprocess
import sys
from pathlib import Path

VERSION = 'vexsim controller-check.py v1'
SETTLE_S = .6
# What the simulator maps when a profile states no stick (include/vexsim/config.hpp).
DEFAULT_AXES = {'forward': 'left_y', 'strafe': 'left_x', 'turn': 'right_x'}


def hold_time(body):
    """Seconds to cross the joint's travel at its free speed, with margin."""
    if body.get('actuator') == 'pneumatic':
        return .8
    if body.get('continuous'):
        return 1.
    rpm = body.get('cartridge_rpm') or 200
    ratio = abs(body.get('output_per_motor_rev') or 0)
    span = abs(body['max'] - body['min'])
    if not ratio:
        return 2.
    speed = rpm / 60 * ratio * (1 if body.get('joint') == 'slide' else 360)
    return round(min(5., max(.6, 1.6 * span / speed + .3)), 2)


def plan(profile):
    """Steps: (label, controller fields, seconds, expectation) and the untested list."""
    controls = profile.get('controls') or {}
    steps, untested, notes = [], [], []
    axis = {}
    for role, default in DEFAULT_AXES.items():
        stated = (controls.get(role) or {}).get('axis')
        axis[role] = stated or default
        if not stated:
            notes.append(f'{role} uses the simulator\'s default stick, {default}; the profile states none')
        if axis[role] == 'none':
            axis[role] = None
    if axis['forward']:
        steps.append(('drive_forward', f'{axis["forward"]}=127', .8, ('forward', 1)))
        steps.append(('drive_back', f'{axis["forward"]}=-127', .8, ('forward', -1)))
    else:
        untested.append(('drive forward/back', 'the profile maps no forward stick'))
    if axis['turn']:
        steps.append(('turn_right', f'{axis["turn"]}=100', .6, ('turn', -1)))
    else:
        untested.append(('turn', 'the profile maps no turn stick'))
    if profile.get('drivetrain_type') == 'x_drive':
        if axis['strafe']:
            steps.append(('strafe_right', f'{axis["strafe"]}=127', .8, ('strafe', 1)))
        else:
            untested.append(('strafe', 'an X-drive whose profile maps no strafe stick'))

    actions = controls.get('actions') or []
    for body in profile.get('bodies', []):
        name, command = body['name'], body.get('command')
        if not command:
            source = body.get('linked_to') or body.get('ratchet_from')
            if source:
                notes.append(f'{name} follows {source}; it is not tested on its own')
            else:
                untested.append((name, 'it has no command, so no button can reach it'))
            continue
        bound = [a for a in actions if a.get('action') == command]
        singles = [a for a in bound if len(a.get('buttons', [])) == 1]
        for chord in (a for a in bound if len(a.get('buttons', [])) > 1):
            notes.append(f'{name}: chord {"+".join(chord["buttons"]).upper()} '
                         f'(preset {chord.get("target")}) is listed, not pressed')
        seconds = hold_time(body)
        if body.get('actuator') == 'pneumatic':
            toggles = [a for a in singles if a.get('toggle')]
            if not toggles:
                untested.append((name, f'piston "{command}" has no toggle button bound in the profile'))
                continue
            button = toggles[0]['buttons'][0]
            steps.append((f'{name}_toggle', f'buttons={button}', .1, None))
            steps.append((f'{name}_toggled', '', seconds, (name, 'changed')))
            steps.append((f'{name}_toggle_back', f'buttons={button}', .1, None))
            steps.append((f'{name}_restored', '', seconds, (name, 'restored')))
            continue
        up = [a for a in singles if (a.get('value') or 0) > 0 and not a.get('toggle')]
        down = [a for a in singles if (a.get('value') or 0) < 0 and not a.get('toggle')]
        if not up and not down:
            untested.append((name, f'no button in the profile drives "{command}"; bind one in the '
                                   'program or in setup.json mechanisms.' + name + '.buttons'))
            continue
        if up:
            steps.append((f'{name}_up', f'buttons={up[0]["buttons"][0]}', seconds, (name, 1)))
        else:
            untested.append((f'{name} towards its maximum', 'no button is bound that way'))
        if down:
            steps.append((f'{name}_down', f'buttons={down[0]["buttons"][0]}', seconds, (name, -1)))
        else:
            untested.append((f'{name} towards its minimum', 'no button is bound that way'))
    return steps, untested, notes


def write_script(profile_path, profile, steps, untested, notes):
    lines = [f'# {VERSION}: controller sanity script for {profile_path}',
             '# Generated from the profile\'s own stick axes and controls.actions; nothing invented.',
             '# Run: vex-sim-headless PROFILE controller THIS_FILE  (or controller-check.py --run)']
    for name, why in untested:
        lines.append(f'# NOT TESTED: {name}: {why}')
    for note in notes:
        lines.append(f'# note: {note}')
    t = 0.
    t += .3
    lines.append(f'{t:.2f}  label=start')
    for label, fields, seconds, _ in steps:
        t += seconds
        lines.append(f'{t:.2f}  {fields}  label={label}'.replace('   ', '  ') if fields
                     else f'{t:.2f}  label={label}')
        if fields and not label.endswith('_toggle') and not label.endswith('_toggle_back'):
            t += SETTLE_S
            lines.append(f'{t:.2f}  label={label}_settle')
    if t > 60:
        raise SystemExit(f'the script would last {t:.0f} s; controller scripts stop at 60 s')
    return '\n'.join(lines) + '\n'


SEGMENT = re.compile(r'^t=(\S+) \[(.*?)\] (.*)$')


def parse_run(stdout):
    rows = []
    for line in stdout.splitlines():
        match = SEGMENT.match(line)
        if not match:
            continue
        values = dict(item.split('=', 1) for item in match[3].split() if '=' in item)
        label = re.search(r'label=(\S+)', match[2])
        rows.append((label[1] if label else match[2], {k: float(v) for k, v in values.items()}))
    return rows


def check(profile, steps, rows):
    """Each expectation against the state before and after its segment."""
    by_label = {label: (index, values) for index, (label, values) in enumerate(rows)}
    bodies = {body['name']: body for body in profile.get('bodies', [])}
    results = []
    toggled_from = {}
    for label, _, _, expect in steps:
        if expect is None or label not in by_label:
            continue
        index, after = by_label[label]
        what, sense = expect
        # A piston moves during its 0.1 s press, so its change is measured from the
        # row before the press, not from the press itself.
        back = 2 if sense in ('changed', 'restored') else 1
        before = rows[index - back][1] if index >= back else {}
        if what in ('forward', 'strafe'):
            heading = math.radians(before.get('heading', 0))
            dx, dy = after['x'] - before['x'], after['y'] - before['y']
            # Robot forward is (-sin, cos) and right is (cos, sin) in field axes.
            along = (-dx * math.sin(heading) + dy * math.cos(heading)) if what == 'forward' else \
                    (dx * math.cos(heading) + dy * math.sin(heading))
            ok = along * sense > .05
            results.append((label, ok, f'{along:+.3f} m {"along robot forward" if what == "forward" else "to robot right"}'))
            continue
        if what == 'turn':
            turned = (after['heading'] - before['heading'] + 180) % 360 - 180
            ok = turned * sense > 10
            results.append((label, ok, f'heading changed {turned:+.1f} deg (clockwise is negative)'))
            continue
        body = bodies[what]
        start, end = before.get(what), after.get(what)
        if start is None or end is None:
            results.append((label, False, f'{what} is not in the simulator\'s report'))
            continue
        span = abs(body['max'] - body['min'])
        unit = 'm' if body.get('joint') == 'slide' else 'deg'
        if sense == 'changed':
            toggled_from[what] = start
            ok = abs(end - start) > .25 * span
            results.append((label, ok, f'{what} {start:+.3g} -> {end:+.3g} {unit}'))
            continue
        if sense == 'restored':
            origin = toggled_from.get(what, start)
            ok = abs(end - origin) < .1 * span and abs(end - start) > .25 * span
            results.append((label, ok, f'{what} back to {end:+.3g} {unit} (was {origin:+.3g})'))
            continue
        if body.get('continuous'):
            moved = (end - start) * sense
            ok = moved > 90
            results.append((label, ok, f'{what} turned {end - start:+.0f} {unit}'))
            continue
        target = body['max'] if sense > 0 else body['min']
        remaining = abs(target - start)
        if remaining < .02 * span:
            ok = abs(target - end) < .05 * span
            why = f'already at {start:+.3g}; held at {end:+.3g} {unit}'
        else:
            ok = (end - start) * sense > .5 * remaining
            why = f'{what} {start:+.3g} -> {end:+.3g} {unit} (towards {target:g})'
        results.append((label, ok, why))
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('profile', type=Path)
    parser.add_argument('--out', type=Path, required=True, help='controller script to write')
    parser.add_argument('--run', type=Path, help='vex-sim-headless: run the script and check each step')
    parser.add_argument('--force', action='store_true', help='replace --out if it exists')
    args = parser.parse_args()
    profile = json.loads(args.profile.read_text())
    steps, untested, notes = plan(profile)
    if args.out.exists() and not args.force:
        raise SystemExit(f'{args.out} exists; pass --force to replace it')
    args.out.write_text(write_script(args.profile, profile, steps, untested, notes))
    print(f'{VERSION}\nscript written to {args.out}: {sum(1 for s in steps if s[3])} check(s)')
    for name, why in untested:
        print(f'  NOT TESTED: {name}: {why}')
    for note in notes:
        print(f'  note: {note}')
    if not args.run:
        return 0
    result = subprocess.run([str(args.run), str(args.profile), 'controller', str(args.out)],
                            capture_output=True, text=True, timeout=600)
    if result.returncode:
        print(result.stdout[-2000:] + result.stderr[-2000:])
        print('the simulator refused the script')
        return 1
    results = check(profile, steps, parse_run(result.stdout))
    for label, ok, why in results:
        print(f'  {"PASS" if ok else "FAIL"} {label}: {why}')
    peak = re.search(r'peak tilt (\S+) deg', result.stdout)
    if peak:
        print(f'  peak chassis tilt {float(peak[1]):.1f} deg')
    failed = [r for r in results if not r[1]]
    print(f'\n{len(results) - len(failed)} of {len(results)} step(s) moved the way their binding asks'
          + (f'; {len(untested)} not tested (listed above)' if untested else '')
          + '. Simulator only: this checks the profile, not the real robot or the team\'s program.')
    return 1 if failed else 0


if __name__ == '__main__':
    raise SystemExit(main())
