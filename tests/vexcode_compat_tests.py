#!/usr/bin/env python3
"""Original VEXcode autonomous source runs against virtual V5 motors and IMU."""
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

root=Path(__file__).resolve().parents[1]
headless=Path(sys.argv[1]).resolve()
profile=root/'tests/profiles/pros_basic.json'
with tempfile.TemporaryDirectory(prefix='vexsim-vexcode-') as directory:
    work=Path(directory)
    project=work/'team-repo'
    (project/'src').mkdir(parents=True)
    (project/'include').mkdir()
    (project/'team.v5code').write_text('{}\n')
    (project/'src/main.cpp').write_bytes((root/'tests/fixtures/vexcode_basic.cpp').read_bytes())
    (project/'include/vex.h').write_text('#include "v5.h"\n#include "v5_vcs.h"\n')
    team=work/'team-program'
    bridge=work/'bridge.dylib'
    subprocess.run([sys.executable,str(root/'tools/build-pros-program.py'),
                    '--sdk','vexcode',str(profile),str(project),'--output',str(team)],check=True)
    subprocess.run([str(root/'tools/build-auton-plugin.sh'),str(bridge),
                    str(root/'src/pros_bridge.cpp')],check=True)
    env={**os.environ,'VEXSIM_PROS_EXECUTABLE':str(team)}
    positions=[]
    for _ in range(2):
        run=subprocess.run([str(headless),str(profile),'auton-plugin',str(bridge),'3'],
                           check=True,capture_output=True,text=True,env=env)
        print(run.stdout.strip())
        match=re.search(r'done at ([\d.]+) s; robot at ([-\deE+.]+), ([-\deE+.]+) m, heading ([-\deE+.]+)',run.stdout)
        assert match,run.stdout
        elapsed,x,y,heading=map(float,match.groups())
        assert 0.49<=elapsed<=0.52 and abs(x)<0.02 and y>0.14 and abs(heading)<2,(elapsed,x,y,heading)
        positions.append((elapsed,x,y,heading))
    assert positions[0]==positions[1], 'VEXcode autonomous is not deterministic'

    # A single-file VEXcode example can use the fallback vex.h, while a full
    # project keeps its own vex.h and library includes.
    single=work/'single-file-program'
    subprocess.run([sys.executable,str(root/'tools/build-pros-program.py'),
                    '--sdk','vexcode',str(profile),
                    str(root/'tests/fixtures/vexcode_basic.cpp'),'--output',str(single)],check=True)
