#!/usr/bin/env python3
"""Step 10 code panel, end to end in the real simulator window (docs/CODE_WORKSPACE.md).

    python3 tests/code_panel_smoke.py build/vex-sim [--show] [--frames DIR]

Makes a throwaway robot folder (tests/profiles/pros_basic.json, an autons.json and a
small PROS project), then runs `vex-sim PROFILE --smoke-code=DIR`, which drives the
panel through its own keys: type a compile error, build, see it at src/main.cpp:LINE,
jump to it, fix it, build, run twice with identical traces, stop a run, crash a run,
save to source only on the second press, then create, break, fix and run a routine.
The window is hidden unless --show is given; frames are saved as PPM (and PNG when
Pillow is available) for visual review. Exit code 77 (skipped) when no window can be
opened, such as over SSH without a display.
"""
import hashlib
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PROFILE = ROOT / 'tests' / 'profiles' / 'pros_basic.json'

MAIN = '''#include "main.h"
pros::Motor left_front(1), right_front(-2), left_back(3), right_back(-4);
pros::Imu imu(5);
void initialize() { left_front.tare_position(); }
void autonomous() {
  const auto start = pros::millis();
  while (pros::millis() - start < 1500) {
    left_front.move(60); right_front.move(60); left_back.move(60); right_back.move(60);
    pros::delay(10);
  }
  left_front.move(0); right_front.move(0); left_back.move(0); right_back.move(0);
}
'''


def main():
    binary = Path(sys.argv[1]).resolve()
    show = '--show' in sys.argv
    frames = None
    if '--frames' in sys.argv:
        frames = Path(sys.argv[sys.argv.index('--frames') + 1]).resolve()
    with tempfile.TemporaryDirectory(prefix='vexsim-code-panel-') as tmp:
        work = Path(tmp)
        robot = work / 'robot'
        robot.mkdir()
        shutil.copy(PROFILE, robot / 'robot.json')
        project = work / 'team-project'
        (project / 'src').mkdir(parents=True)
        (project / 'include').mkdir()
        (project / 'project.pros').write_text('TARGET=V5\n')
        (project / 'include/main.h').write_text('#include "api.h"\n')
        (project / 'src/main.cpp').write_text(MAIN)
        (robot / 'autons.json').write_text(json.dumps({'autons': [{'name': 'Panel smoke', 'kind': 'pros', 'source': str(project)}]}) + '\n')
        before = {p: hashlib.sha256(p.read_bytes()).hexdigest() for p in project.rglob('*') if p.is_file()}
        out = frames or work / 'frames'
        out.mkdir(parents=True, exist_ok=True)
        command = [str(binary), str(robot / 'robot.json'), f'--smoke-code={out}'] + (['--show-smoke'] if show else [])
        done = subprocess.run(command, cwd=ROOT, capture_output=True, text=True, timeout=1200)
        print(done.stdout)
        if done.returncode:
            print(done.stderr, file=sys.stderr)
            if 'GLFW' in done.stderr and ('display' in done.stderr.lower() or 'init' in done.stderr.lower()):
                print('SKIP no window available')
                sys.exit(77)
            sys.exit(f'code panel smoke failed ({done.returncode})')
        failures = []
        if 'PASS: code panel' not in done.stdout:
            failures.append('the window did not report PASS')
        after = {p: hashlib.sha256(p.read_bytes()).hexdigest() for p in project.rglob('*') if p.is_file()}
        if after != before:
            failures.append('the team project changed (the smoke restores its one confirmed save)')
        listed = json.loads((robot / 'autons.json').read_text())['autons']
        if [a['name'] for a in listed] != ['Panel smoke', 'New routine'] or not (robot / 'autons/new-routine.json').exists():
            failures.append(f'Cmd+N did not add the routine to Saved Autons: {listed}')
        for name in ('code-edit', 'code-build-failed', 'code-run', 'code-run-failed', 'code-routine-error'):
            path = out / f'{name}.ppm'
            if not path.exists() or path.stat().st_size < 10000:
                failures.append(f'missing frame {path}')
                continue
            try:
                from PIL import Image
                Image.open(path).save(path.with_suffix('.png'))
            except ImportError:
                pass
        # The build cache for this throwaway folder lives under build/autons; drop it.
        for cache in (ROOT / 'build' / 'autons').glob(f'{robot.parent.name}*'):
            shutil.rmtree(cache, ignore_errors=True)
        for cache in (ROOT / 'build' / 'autons').glob('robot-panel-smoke*'):
            shutil.rmtree(cache, ignore_errors=True)
        for failure in failures:
            print('FAIL ' + failure)
        print('PASS code panel smoke' if not failures else f'{len(failures)} failure(s)')
        sys.exit(1 if failures else 0)


if __name__ == '__main__':
    main()
