#!/usr/bin/env python3
"""Check the populated robot's force-driven Pin cycle at smaller timesteps.

Private render-only meshes are omitted. Robot contact proxies, mass, motors,
field objects and controller cadence are preserved. This tests numerical
stability and convergence, not agreement with real measurements.
"""
import argparse
import csv
import json
import math
import re
import subprocess
import tempfile
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]

def check(profile, output):
    source=json.loads(profile.read_text())
    field=json.loads((profile.parent/source['field_file']).read_text())
    source['visual_meshes']=[]
    source['model_cache']=False
    source['field_file']='field.json'
    (output/'field.json').write_text(json.dumps(field))
    results=[]
    for dt in (.002,.001,.0005):
        source['timestep_s']=dt
        name=str(int(dt*1000000))+'us'
        robot=output/(name+'.json');robot.write_text(json.dumps(source))
        trace=output/(name+'.csv')
        process=subprocess.run([str(ROOT/'build/vex-sim-headless'),str(robot),'mechanics-cycle','8',str(trace)],
                               cwd=ROOT,capture_output=True,text=True)
        (output/(name+'.log')).write_text(process.stdout+process.stderr)
        if process.returncode or 'PASS mechanics-cycle' not in process.stdout:
            raise RuntimeError(name+': '+process.stdout+process.stderr)
        with trace.open() as f:rows=list(csv.DictReader(f))
        for row in rows:
            for key,value in row.items():
                if not math.isfinite(float(value)):raise RuntimeError(name+': nonfinite '+key)
        final=rows[-1]
        capture=float(re.search(r'capture=([0-9.]+)s',process.stdout).group(1))
        height=float(re.search(r'carry to ([0-9.]+)m',process.stdout).group(1))
        result={'dt_s':dt,'capture_s':capture,'carried_height_m':height,
                'x_m':float(final['x_m']),'y_m':float(final['y_m']),
                'heading_rad':float(final['heading_rad'])}
        results.append(result)
        print(f'PASS {name}: capture={capture:.6f}s carry={height:.6f}m; physical release and finite trace',flush=True)
    for coarse,fine in zip(results,results[1:]):
        distance=math.hypot(coarse['x_m']-fine['x_m'],coarse['y_m']-fine['y_m'])
        angle=abs(coarse['heading_rad']-fine['heading_rad'])
        height=abs(coarse['carried_height_m']-fine['carried_height_m'])
        print(f"{coarse['dt_s']*1000:g} -> {fine['dt_s']*1000:g} ms: "
              f'chassis difference {distance*1000:.3f}mm / {math.degrees(angle):.3f}deg; '
              f'carry height difference {height*1000:.3f}mm',flush=True)
        # A contact-dominated cycle need not be bit-identical; reject a gross
        # timestep dependence of the robot/payload rather than hiding it.
        if distance>.02 or angle>math.radians(2) or height>.02:
            raise RuntimeError('mechanism timestep difference exceeds 20mm / 2deg acceptance')
    (output/'results.json').write_text(json.dumps(results,indent=2)+'\n')

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile',type=Path,default=ROOT/'robots/1516X/robot.json')
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    if args.output:
        args.output.mkdir(parents=True,exist_ok=True);check(args.profile.resolve(),args.output)
    else:
        with tempfile.TemporaryDirectory(prefix='vexsim-timestep-') as folder:
            check(args.profile.resolve(),Path(folder))
