#!/usr/bin/env python3
"""Original PROS source must command physics and read back virtual sensors."""
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[1]
headless = Path(sys.argv[1]).resolve()
profile = root / 'tests/profiles/pros_basic.json'
source = root / 'tests/fixtures/pros_basic.cpp'
with tempfile.TemporaryDirectory(prefix='vexsim-pros-') as directory:
    work = Path(directory)
    team = work / 'team-program'
    bridge = work / 'bridge.dylib'
    project = work / 'team-repo'
    (project / 'src').mkdir(parents=True)
    (project / 'project.pros').write_text('TARGET=V5\n')
    (project / 'src/main.cpp').write_text('#include \"main.h\"\n' + source.read_text())
    (project / 'include').mkdir()
    (project / 'include/main.h').write_text('#include \"api.h\"\n')
    (project / 'include/api.h').write_text('#error Original ARM PROS SDK was included\n')
    subprocess.run([sys.executable, str(root / 'tools/build-pros-program.py'),
                    str(profile), str(project), '--output', str(team)], check=True)
    subprocess.run([str(root / 'tools/build-auton-plugin.sh'), str(bridge),
                    str(root / 'src/pros_bridge.cpp')], check=True)
    env = {**os.environ, 'VEXSIM_PROS_EXECUTABLE': str(team)}
    positions = []
    for _ in range(2):
        run = subprocess.run([str(headless), str(profile), 'auton-plugin', str(bridge), '3'],
                             check=True, capture_output=True, text=True, env=env)
        print(run.stdout.strip())
        match = re.search(r'done at ([\d.]+) s; robot at ([-\deE+.]+), ([-\deE+.]+) m, heading ([-\deE+.]+)', run.stdout)
        assert match, run.stdout
        elapsed, x, y, heading = map(float, match.groups())
        assert 0.49 <= elapsed <= 0.52, elapsed
        assert abs(x) < 0.02 and y > 0.12 and abs(heading) < 2, (x, y, heading)
        positions.append((elapsed, x, y, heading))
    assert positions[0] == positions[1], 'PROS autonomous is not deterministic'

    # A team routine that never yields must not hang the simulator indefinitely.
    hanging = work / 'hanging.cpp'
    hanging.write_text('void autonomous() { while (true) {} }\n')
    hung_program = work / 'hanging-program'
    subprocess.run([sys.executable, str(root / 'tools/build-pros-program.py'),
                    str(profile), str(hanging), '--output', str(hung_program)], check=True)
    failed = subprocess.run([str(headless), str(profile), 'auton-plugin', str(bridge), '3'],
                            capture_output=True, text=True,
                            env={**env, 'VEXSIM_PROS_EXECUTABLE': str(hung_program)}, timeout=5)
    assert failed.returncode != 0, failed.stdout
    assert 'autonomous plug-in step failed' in failed.stderr, failed.stderr
