#!/usr/bin/env python3
"""Repeatable acceptance check for an imported robot, before anyone drives it.

    python3 tools/acceptance-check.py ROBOT_DIR [--program PROJECT [--sdk pros|vexcode]]

ROBOT_DIR holds robot.json (and, for an import, IMPORT_REPORT.md, controls.json
and package.json). PROJECT is the team's original PROS or VEXcode project at the
commit that matches the CAD. Every check below runs the simulator headless:

  coverage     CAD parts assigned to bodies; STEP quick-drive is labelled rigid
  settle       the robot rests at its start pose without being pushed (clearance)
  forward      forward command drives the robot along its heading, not sideways
  turn         turn command yaws the way the command says (left/right not swapped)
  strafe       holonomic only: strafe moves sideways
  mechanisms   every moving body reaches both ends of its travel and holds
  bindings     every mechanism has a button, and every button names a mechanism
  review       ports, gearing, ratios, travel and mass the import could not verify
  game pieces  intake/Pin/Cup behaviour is never inferred from mates
  autonomous   the original autonomous() builds and runs to completion
  driver       the original opcontrol() drives forward, turns, and each bound
               button moves the mechanism the profile binds it to

Results are PASS, FAIL, REVIEW (a person must confirm or measure it) or N/A.
The report goes to ROBOT_DIR/ACCEPTANCE.md. Exit status is 1 on any FAIL, and
with --strict also on REVIEW. Passing proves the import is internally
consistent and drivable in simulation; it is not a comparison with the real
robot, which needs the measurements listed at the end of the report.
"""
import argparse
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
BUTTONS = ['l1', 'l2', 'r1', 'r2', 'y', 'b', 'x', 'a', 'up', 'down', 'left', 'right']


class Report:
    def __init__(self):
        self.rows = []

    def add(self, check, status, detail):
        self.rows.append((check, status, detail))
        print(f'{status:7s} {check}: {detail}', flush=True)

    def count(self, status):
        return sum(1 for row in self.rows if row[1] == status)


def headless(binary, profile, *args, env=None, timeout=300):
    run = subprocess.run([str(binary), str(profile), *map(str, args)], capture_output=True, text=True,
                         timeout=timeout, env={**os.environ, **(env or {})})
    return run.returncode, run.stdout, run.stderr


def wrap(degrees):
    """An angle change in (-180, 180], so a fast spin is not read backwards."""
    return (degrees + 180) % 360 - 180


def final_pose(text):
    match = re.findall(r'time=([\d.]+)s x=([-\deE+.]+)m y=([-\deE+.]+)m yaw=([-\deE+.]+)rad', text)
    return tuple(map(float, match[-1])) if match else None


def coverage(robot, profile, report):
    text = (robot / 'IMPORT_REPORT.md').read_text() if (robot / 'IMPORT_REPORT.md').exists() else ''
    if not profile.get('bodies') and 'mechanism_joints' in profile.get('provisional', []):
        report.add('coverage', 'REVIEW', 'STEP quick-drive: every part is RIGID on the chassis and all values are '
                   'provisional; no mates, so no mechanism is simulated. Use a mated Onshape assembly to accept a robot')
        return True
    found = re.search(r'(\d+) parts, (\d+) mates, (\d+) relations', text)
    if not found:
        report.add('coverage', 'N/A', 'no Onshape import report (hand-built profile)')
        return False
    parts = int(found[1])
    assigned = sum(int(m[1]) for m in re.finditer(r'^\| [^|]+\|[^|]*\|[^|]*\| (\d+) \|', text, re.M))
    loose = re.search(r'(\d+) part\(s\) had no mate', text)
    detail = f'{assigned} of {parts} CAD parts assigned to bodies; {found[2]} mates, {found[3]} relations'
    if loose:
        detail += f'; {loose[1]} unmated part(s) ride the body they sit inside (check they belong there)'
    report.add('coverage', 'PASS' if assigned == parts and not loose else 'REVIEW' if assigned == parts else 'FAIL',
               detail)
    return False


def motion(binary, profile_path, profile, report):
    code, out, err = headless(binary, profile_path, 'idle', 1)
    start = final_pose(out)
    if code or not start:
        report.add('settle', 'FAIL', f'headless idle failed: {(err or out)[-300:]}')
        return
    yaw0 = math.radians(profile.get('start_heading_deg', 0))
    x0, y0 = profile.get('start_x_m', 0), profile.get('start_y_m', 0)
    drift = math.hypot(start[1] - x0, start[2] - y0)
    report.add('settle', 'PASS' if drift < .01 and abs(start[3] - yaw0) < .02 else 'FAIL',
               f'after 1 s at rest the robot moved {drift * 1000:.1f} mm and yawed '
               f'{math.degrees(start[3] - yaw0):.2f} deg (a start overlap or collision proxy pushes it)')
    forward_dir = (-math.sin(yaw0), math.cos(yaw0))
    code, out, _ = headless(binary, profile_path, 'forward', 1)
    pose = final_pose(out)
    if code or not pose:
        report.add('forward', 'FAIL', 'forward drive did not run')
    else:
        dx, dy = pose[1] - x0, pose[2] - y0
        along = dx * forward_dir[0] + dy * forward_dir[1]
        across = abs(dx * forward_dir[1] - dy * forward_dir[0])
        okay = along > .15 and across < .25 * along and abs(math.degrees(pose[3] - yaw0)) < 10
        report.add('forward', 'PASS' if okay else 'FAIL',
                   f'1 s at 65% effort: {along:.2f} m along the heading, {across:.3f} m sideways, '
                   f'{math.degrees(pose[3] - yaw0):.1f} deg yaw')
    code, out, _ = headless(binary, profile_path, 'turn', .6)
    pose = final_pose(out)
    if code or not pose:
        report.add('turn', 'FAIL', 'turn did not run')
    else:
        yawed = wrap(math.degrees(pose[3] - yaw0))
        report.add('turn', 'PASS' if yawed > 5 else 'FAIL',
                   f'positive turn (counter-clockwise from above) yawed {yawed:.1f} deg in 0.6 s')
    if profile.get('drivetrain_type') in ('x_drive', 'mecanum', 'h_drive'):
        code, out, _ = headless(binary, profile_path, 'strafe', 1)
        pose = final_pose(out)
        if pose:
            dx, dy = pose[1] - x0, pose[2] - y0
            right = (math.cos(yaw0), math.sin(yaw0))
            sideways = dx * right[0] + dy * right[1]
            report.add('strafe', 'PASS' if sideways > .1 else 'FAIL',
                       f'positive strafe moved {sideways:.2f} m to the robot\'s right')
    else:
        report.add('strafe', 'N/A', f'{profile.get("drivetrain_type")} drive does not strafe')


def mechanisms(binary, profile_path, profile, report):
    if not profile.get('bodies'):
        report.add('mechanisms', 'N/A', 'no imported moving bodies' +
                   (' (built-in lift/claw are covered by the native test suite)' if profile.get('lift') else ''))
        return {}
    code, out, err = headless(binary, profile_path, 'mechanisms', timeout=600)
    results = {}
    for line in out.splitlines():
        found = re.match(r'(PASS|FAIL) (\S+): (.*)', line)
        if found:
            results[found[2]] = found[1]
            report.add(f'mechanism {found[2]}', found[1], found[3])
    if code or not results:
        report.add('mechanisms', 'FAIL', f'mechanism check failed: {(err or out)[-300:]}')
    return results


def bindings(profile, report):
    bodies = {b['name']: b for b in profile.get('bodies', [])}
    actions = profile.get('controls', {}).get('actions', [])
    commands = {b.get('command', b['name']) for b in bodies.values() if b.get('output_per_motor_rev') or b.get('command')}
    bound = {a['action'] for a in actions}
    unknown = sorted(bound - {b.get('command', n) for n, b in bodies.items()})
    unreachable = sorted(c for c in commands if c not in bound)
    if not bodies:
        report.add('bindings', 'N/A', 'no imported bodies; the profile\'s fixed lift/claw keys apply')
        return
    detail = ', '.join(f'{"/".join(a.get("buttons", [])) or a.get("axis", "?")} -> {a["action"]}' for a in actions)
    if unknown:
        report.add('bindings', 'FAIL', f'buttons name missing mechanisms: {unknown}')
    elif unreachable:
        report.add('bindings', 'FAIL', f'no button reaches: {unreachable}')
    else:
        report.add('bindings', 'PASS', detail)


def review(robot, profile, report):
    provisional = profile.get('provisional', [])
    groups = {
        'ports and cartridges': [p for p in provisional if 'port' in p or 'cartridge' in p or p.startswith('motors')],
        'gearing and ratios': [p for p in provisional if 'ratio' in p or 'output_per_motor_rev' in p or 'gear' in p],
        'joint travel': [p for p in provisional if p.endswith(('.min', '.max', '.travel_m')) or 'travel' in p],
        'mass': [p for p in provisional if 'mass' in p],
        'drive reversal': [p for p in provisional if 'reversed' in p],
    }
    controls = robot / 'controls.json'
    if controls.exists() and json.loads(controls.read_text()).get('reviewed') is False:
        groups['ports and cartridges'].append('controls.json reviewed: false')
    package = robot / 'package.json'
    manifest = json.loads(package.read_text()) if package.exists() else None
    for name, keys in groups.items():
        if keys:
            report.add(f'review {name}', 'REVIEW', 'not verified against the robot: ' + ', '.join(sorted(set(keys))))
        else:
            report.add(f'review {name}', 'PASS', 'nothing in this group is marked provisional')
    rest = [p for p in provisional if not any(p in keys for keys in groups.values())]
    if rest:
        report.add('review other estimates', 'REVIEW', ', '.join(rest))
    if manifest is None:
        report.add('review record', 'REVIEW', 'no package.json: no recorded human review of this import')
    else:
        unreviewed = manifest.get('unreviewed') or manifest.get('review', {}).get('unreviewed')
        report.add('review record', 'REVIEW' if unreviewed or not manifest.get('reviewed', manifest.get('review')) else 'PASS',
                   f'package.json present; unreviewed: {unreviewed or "none listed"}')


def build(project, profile_path, sdk, output, report, check):
    run = subprocess.run([sys.executable, str(ROOT / 'tools/build-pros-program.py'), '--sdk', sdk, str(profile_path),
                          str(project), '--output', str(output)], capture_output=True, text=True)
    if run.returncode:
        errors = [line for line in (run.stdout + run.stderr).splitlines() if 'error' in line][:3]
        report.add(check, 'FAIL', 'original source does not build against the simulator SDK: ' + ' | '.join(errors))
        return False
    return True


def program_checks(binary, robot, profile_path, profile, project, sdk, report, work):
    program = work / 'team-program'
    bridge = work / 'bridge.dylib'
    subprocess.run([str(ROOT / 'tools/build-auton-plugin.sh'), str(bridge), str(ROOT / 'src/pros_bridge.cpp')],
                   check=True, capture_output=True)
    if not build(project, profile_path, sdk, program, report, 'autonomous build'):
        report.add('driver', 'FAIL', 'not run: the program did not build')
        return
    env = {'VEXSIM_PROS_EXECUTABLE': str(program)}
    code, out, err = headless(binary, profile_path, 'auton-plugin', bridge, 15, env=env)
    done = re.search(r'done at ([\d.]+) s; robot at ([-\deE+.]+), ([-\deE+.]+) m, heading ([-\deE+.]+)', out)
    if done:
        report.add('autonomous', 'PASS', f'original autonomous() completed at {done[1]} s; robot at ({float(done[2]):.3f}, '
                   f'{float(done[3]):.3f}) m, heading {float(done[4]):.1f} deg. Completion is not route accuracy')
    elif 'exceeded' in err:
        report.add('autonomous', 'REVIEW', 'still running after 15 s; run it in the window to judge')
    else:
        report.add('autonomous', 'FAIL', (err or out).strip().splitlines()[-1][:300] if (err or out).strip() else 'no output')

    # Driver code: sticks, then each button the profile binds, one at a time.
    # The turn is short so that even a light, fast robot turns less than half a
    # revolution, which keeps the direction unambiguous.
    segments = [(1.0, ''), (2.0, 'left_y=127'), (2.5, ''), (3.0, 'right_x=100'), (4.0, '')]
    pressed = []
    t = 4.0
    actions = profile.get('controls', {}).get('actions', [])
    for action in actions:
        for button in action.get('buttons', []):
            if button in BUTTONS:
                t += 1.0
                segments.append((t, f'buttons={button}'))
                pressed.append((t, button, action['action'], action.get('value', 1)))
                t += .5
                segments.append((t, ''))
    script = work / 'acceptance.script'
    script.write_text('# generated by tools/acceptance-check.py\n' +
                      ''.join(f'{until:.2f} {state}\n' for until, state in segments))
    code, out, err = headless(binary, profile_path, 'driver-plugin', bridge, script, env=env, timeout=600)
    if code:
        report.add('driver', 'FAIL', (err or out).strip().splitlines()[-1][:300] if (err or out).strip() else 'failed')
        return
    states = {}
    for line in out.splitlines():
        found = re.search(r'until ([\d.]+) s; robot at ([-\deE+.]+), ([-\deE+.]+) m, heading ([-\deE+.]+) deg(.*)', line)
        if found:
            joints = dict((m[1], float(m[2])) for m in re.finditer(r'; (\S+) ([-\deE+.]+)', found[5]))
            states[round(float(found[1]), 2)] = (float(found[2]), float(found[3]), float(found[4]), joints)
    if 'returned' in out and not states:
        report.add('driver', 'FAIL', 'opcontrol() returned before the controller script ran')
        return
    def at(time):
        return states.get(round(time, 2))
    before, after = at(1.0), at(2.0)
    yaw0 = math.radians(profile.get('start_heading_deg', 0))
    if before and after:
        dx, dy = after[0] - before[0], after[1] - before[1]
        along = -dx * math.sin(yaw0) + dy * math.cos(yaw0)
        report.add('driver forward', 'PASS' if along > .15 else 'FAIL',
                   f'left stick forward for 1 s moved the robot {along:.2f} m along its heading')
    else:
        report.add('driver forward', 'FAIL', 'driver run omitted the 1.0 or 2.0 s controller telemetry')
    turned_from, turned_to = at(2.5), at(3.0)
    if turned_from and turned_to:
        yawed = wrap(turned_to[2] - turned_from[2])
        report.add('driver turn', 'PASS' if yawed < -3 else 'FAIL',
                   f'right stick right for 0.5 s yawed {yawed:.1f} deg (clockwise is negative, as on a V5)')
    else:
        report.add('driver turn', 'FAIL', 'driver run omitted the 2.5 or 3.0 s controller telemetry')
    bodies = {b.get('command', b['name']): b['name'] for b in profile.get('bodies', [])}
    # Carried bodies swing a little when their parent moves; only count clear motion.
    slides = {b['name'] for b in profile.get('bodies', []) if b.get('joint') == 'slide' or b.get('type') == 'slide'}
    def clear(name, delta):
        return abs(delta) > (.01 if name in slides else 5.0)
    for until, button, action, value in pressed:
        start, end = at(until - 1.0), at(until)
        if not start or not end:
            report.add(f'driver button {button}', 'FAIL',
                       f'driver run omitted the {until - 1.0:.2f} or {until:.2f} s mechanism telemetry')
            continue
        body = bodies.get(action, action)
        moved = {name: end[3][name] - start[3].get(name, 0) for name in end[3]}
        mine = moved.get(body, 0)
        others = [name for name, delta in moved.items() if name != body and clear(name, delta)]
        # A slide counts from 1 cm and a hinge from 5 deg; a carried body may also
        # swing, which is worth a look but not a failure.
        mine_moved = clear(body, mine) if body in end[3] else False
        right_way = mine_moved and math.copysign(1, mine) == math.copysign(1, value)
        status = 'PASS' if right_way and not others else 'REVIEW' if right_way else 'FAIL'
        report.add(f'driver button {button}', status,
                   f'expected {body} to move {"+" if value > 0 else "-"}; it moved {mine:+.4g}' +
                   (f'; also moved: {others}' if others else ''))


def write_markdown(robot, report, args):
    lines = ['# Acceptance check', '',
             f'Robot: `{robot}`  ', f'Program: `{args.program or "none given"}`', '',
             'Simulation-only evidence. PASS means the import is internally consistent and drivable in the '
             'simulator; it does not mean the simulator matches the real robot.', '',
             '| check | result | detail |', '| --- | --- | --- |']
    lines += [f'| {check} | **{status}** | {detail.replace("|", "/")} |' for check, status, detail in report.rows]
    lines += ['', f'{report.count("PASS")} pass, {report.count("FAIL")} fail, {report.count("REVIEW")} need review, '
              f'{report.count("N/A")} not applicable.', '',
              '## Not yet validated against the real robot', '',
              '- weigh the robot with battery (`mass_kg`), and measure track width and wheel diameter',
              '- straight-line speed and stopping distance at a fixed voltage; a timed 90 deg turn',
              '- each mechanism\'s travel limits and time to cross its travel at full voltage',
              '- run the same original autonomous on the field and record the final pose',
              '- intake/Pin/Cup behaviour: configured by hand and tested with real pieces, never inferred from mates']
    output = args.out or robot / 'ACCEPTANCE.md'
    output.write_text('\n'.join(lines) + '\n')
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('robot', type=Path, help='folder holding robot.json')
    parser.add_argument('--program', type=Path, help="the team's original PROS/VEXcode project")
    parser.add_argument('--sdk', choices=('pros', 'vexcode'), help='default: detected from the project')
    parser.add_argument('--headless', type=Path, default=ROOT / 'build/vex-sim-headless')
    parser.add_argument('--strict', action='store_true', help='fail on REVIEW items too')
    parser.add_argument('--out', type=Path, help='report path (default ROBOT_DIR/ACCEPTANCE.md)')
    args = parser.parse_args()
    robot = args.robot.resolve()
    profile_path = robot / 'robot.json'
    if not profile_path.exists():
        parser.error(f'{profile_path} does not exist')
    if not args.headless.exists():
        parser.error(f'{args.headless} is missing; run ./sim build')
    profile = json.loads(profile_path.read_text())
    report = Report()
    rigid = coverage(robot, profile, report)
    motion(args.headless, profile_path, profile, report)
    if rigid:
        report.add('mechanisms', 'N/A', 'STEP quick-drive has no moving bodies')
    else:
        mechanisms(args.headless, profile_path, profile, report)
        bindings(profile, report)
    review(robot, profile, report)
    report.add('game pieces', 'REVIEW', 'intake/Pin/Cup handling is not inferred from mates: configure the intake path '
               'and test it with pieces by hand')
    if args.program:
        sdk = args.sdk or ('vexcode' if list(args.program.glob('*.v5code')) else 'pros')
        with tempfile.TemporaryDirectory(prefix='vexsim-acceptance-') as directory:
            program_checks(args.headless, robot, profile_path, profile, args.program.resolve(), sdk, report,
                           Path(directory))
    else:
        report.add('autonomous', 'N/A', 'no --program given')
        report.add('driver', 'N/A', 'no --program given')
    output = write_markdown(robot, report, args)
    print(f'\n{report.count("PASS")} pass, {report.count("FAIL")} fail, {report.count("REVIEW")} review; '
          f'report: {output}')
    return 1 if report.count('FAIL') or (args.strict and report.count('REVIEW')) else 0


if __name__ == '__main__':
    sys.exit(main())
