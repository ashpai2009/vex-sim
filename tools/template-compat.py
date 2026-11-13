#!/usr/bin/env python3
"""Step 11 compatibility matrix for public team-code templates (docs/TEMPLATE_COMPATIBILITY.md).

    tools/template-compat.py [--out DIR] [--only NAME,...] [--headless BIN] [--check]

Clones each template at a pinned commit into build/compat-src (once), builds its
original source unchanged with tools/build-pros-program.py against the profile in
tests/profiles/compat/ that matches what the template declares, runs its original
autonomous() headless twice, and writes a matrix (report.md, matrix.json):

  compiles  the unchanged source compiled and linked against the facade
  runs      autonomous() returned within the time limit, twice, identically
  stopped   the run stopped with the reason given (an unsupported device, a
            profile mismatch, a crash)

A template whose declared robot cannot be matched without editing its source (JAR's
empty drive groups, RW's High Stakes mechanisms) is reported as such: its run is
recorded against the closest drive-only profile and never counted as a pass. A run
that completes is evidence about the simulator, not about any real robot. With
--check, exits 1 unless the LemLib and EZ-Template rows compile and run; exits 77
(skipped) when the templates cannot be cloned (no network).
"""
import argparse
import json
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TEMPLATES = [
    dict(name='LemLib', version='v0.5.6', url='https://github.com/LemLib/LemLib', commit='3388145',
         sdk='pros', profile='lemlib_example.json', routine='example autonomous(): moveToPose, turnToPoint, '
         'turnToHeading, follow(example.txt)', matching=True),
    dict(name='EZ-Template', version='v3.2.2', url='https://github.com/EZ-Robotics/EZ-Template', commit='de32291',
         sdk='pros', profile='ez_example.json', routine='autonomous() via the auton selector page 1: drive_example '
         '(+24, -12, -12 in)', matching=True),
    dict(name='JAR-Template', version='0e8c9ce', url='https://github.com/JacksonAreaRobotics/JAR-Template',
         commit='0e8c9ce', sdk='vexcode', profile='rw_template.json', routine='autonomous(): default selection',
         matching=False, why='declares empty drive motor_groups and placeholder ports; no profile can match '
                             'without editing team source'),
    dict(name='RW-Template', version='1110923', url='https://github.com/richardbwang/RW-Template', commit='1110923',
         sdk='vexcode', profile='rw_template.json', routine='autonomous() -> redGoalRush() (auton_selected = 3)',
         matching=False, why='its High Stakes arm, intake, pistons, optical and distance sensors are not in the '
                             'drive-only profile, and the facade does not simulate them'),
]


def clone(t, cache):
    target = cache / t['name']
    if not (target / '.git').exists():
        if subprocess.call(['git', 'clone', '-q', t['url'], str(target)]) != 0:
            return None
    if subprocess.call(['git', '-C', str(target), 'checkout', '-q', t['commit']]) != 0:
        subprocess.call(['git', '-C', str(target), 'fetch', '-q', '--tags', 'origin'])
        if subprocess.call(['git', '-C', str(target), 'checkout', '-q', t['commit']]) != 0:
            return None
    return target


def run_once(headless, profile, program, limit):
    done = subprocess.run([str(headless), str(profile), 'auton-plugin', str(ROOT / 'build/pros/bridge.dylib'), str(limit)],
                          capture_output=True, text=True, timeout=600, env={'VEXSIM_PROS_EXECUTABLE': str(program),
                                                                           'PATH': '/usr/bin:/bin'})
    text = done.stdout + done.stderr
    end = re.search(r'done at ([\d.]+) s; robot at ([-\deE+.]+), ([-\deE+.]+) m, heading ([-\deE+.]+) deg', text)
    error = re.search(r'ERROR: (.*)', text)
    cause = re.search(r'(?:uncaught exception of type \S+: |PROS program failed: |VEXcode program failed: )(.*)', text)
    screen = re.findall(r'^\s+(\d): (.*)$', text, re.M)
    return dict(ok=done.returncode == 0 and end is not None,
                end=None if not end else dict(time_s=float(end.group(1)), x_m=float(end.group(2)), y_m=float(end.group(3)),
                                              heading_deg=float(end.group(4))),
                error=(cause.group(1).strip() if cause else '') or (error.group(1).strip() if error else ''),
                screen=dict(screen))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--out', type=Path, default=ROOT / 'build/template-compat')
    parser.add_argument('--only', default='')
    parser.add_argument('--headless', type=Path, default=ROOT / 'build/vex-sim-headless')
    parser.add_argument('--limit', type=float, default=30)
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    cache = ROOT / 'build/compat-src'
    cache.mkdir(parents=True, exist_ok=True)
    args.out.mkdir(parents=True, exist_ok=True)
    wanted = set(filter(None, args.only.split(',')))
    if not (ROOT / 'build/pros/bridge.dylib').exists():
        subprocess.check_call([str(ROOT / 'tools/build-auton-plugin.sh'), 'build/pros/bridge.dylib', 'src/pros_bridge.cpp'], cwd=ROOT)
    rows = []
    for t in TEMPLATES:
        if wanted and t['name'] not in wanted:
            continue
        row = dict(t)
        source = clone(t, cache)
        if source is None:
            if args.check:
                print(f'SKIP could not clone {t["url"]} (no network?)')
                sys.exit(77)
            row.update(compiles=False, runs=False, note='could not clone')
            rows.append(row)
            continue
        row['commit_full'] = subprocess.run(['git', '-C', str(source), 'rev-parse', 'HEAD'], capture_output=True, text=True).stdout.strip()
        profile = ROOT / 'tests/profiles/compat' / t['profile']
        program = args.out / t['name'] / 'team-program'
        program.parent.mkdir(parents=True, exist_ok=True)
        build = subprocess.run([sys.executable, str(ROOT / 'tools/build-pros-program.py'), '--sdk', t['sdk'], str(profile),
                                str(source), '--output', str(program)], capture_output=True, text=True)
        (args.out / t['name'] / 'build.log').write_text(build.stdout + build.stderr)
        errors = sorted(set(re.findall(r'error: (.*)', build.stdout + build.stderr)) - {''})
        row['compiles'] = build.returncode == 0
        row['build_errors'] = [e for e in errors if not e.startswith('compiling ')][:10]
        runs = [run_once(args.headless, profile, program, args.limit) for _ in range(2)] if row['compiles'] else []
        row['runs'] = bool(runs) and all(r['ok'] for r in runs)
        row['deterministic'] = len(runs) == 2 and runs[0]['end'] == runs[1]['end'] and runs[0]['screen'] == runs[1]['screen']
        row['run'] = runs[0] if runs else None
        rows.append(row)
        status = 'runs' if row['runs'] else 'compiles, stops' if row['compiles'] else 'does not compile'
        print(f"{t['name']} {t['version']}: {status}"
              + (f"; ends at {row['run']['end']}" if row['runs'] else f"; {row['run']['error']}" if row.get('run') else ''))
    (args.out / 'matrix.json').write_text(json.dumps(rows, indent=1, default=str) + '\n')
    lines = ['# Template compatibility matrix', '', 'Original source, unchanged, at the pinned commit; simulator only.', '',
             '| template | commit | profile matches its declared robot | compiles | original autonomous | result |',
             '| --- | --- | --- | --- | --- | --- |']
    for r in rows:
        if r.get('runs'):
            e = r['run']['end']
            result = (f"returned at {e['time_s']} s, robot at ({e['x_m'] / .0254:.1f}, {e['y_m'] / .0254:.1f}) in, "
                      f"heading {e['heading_deg']:.1f} deg; identical rerun: {'yes' if r['deterministic'] else 'NO'}")
        elif r.get('run'):
            result = 'stopped: ' + r['run']['error']
        else:
            result = 'not run: ' + '; '.join(r.get('build_errors', [])[:3])
        lines.append(f"| {r['name']} {r['version']} | `{r.get('commit_full', r['commit'])[:10]}` | "
                     f"{'yes (declared values; mass and spacing guessed)' if r['matching'] else 'no: ' + r['why']} | "
                     f"{'yes' if r.get('compiles') else 'no'} | {r['routine']} | {result} |")
    (args.out / 'report.md').write_text('\n'.join(lines) + '\n')
    print(f"report: {args.out / 'report.md'}")
    if args.check:
        need = [r for r in rows if r['matching']]
        bad = [r['name'] for r in need if not (r.get('compiles') and r.get('runs') and r.get('deterministic'))]
        if bad:
            print('FAIL ' + ', '.join(bad))
            sys.exit(1)
        print('PASS matching templates compile and run their original autonomous deterministically')


if __name__ == '__main__':
    main()
