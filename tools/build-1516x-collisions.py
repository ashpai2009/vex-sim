#!/usr/bin/env python3
"""Fit horizontal structural boxes to reviewed 1516X CAD part membership.

Run with the project's CAD Python environment. Uses source transform directions
and optimized STL vertices, retaining rail gaps instead of filling the chassis.
This estimates contact surfaces; it does not change mass or visual geometry.
"""
import argparse
import json
import math
from pathlib import Path
import numpy as np

def generate(source, inventory, mapping):
    source=Path(source)
    m=json.loads(source.read_text());inv=json.loads(Path(inventory).read_text());a=json.loads(Path(mapping).read_text())
    if len({m['source_sha256'],inv['source_sha256'],a['source_sha256']})!=1:
        raise ValueError('source hashes disagree')
    members=set(next(b['components'] for b in a['bodies'] if b['name']=='chassis'))
    parts={c['id']:c for c in m['components']};transforms={c['id']:c for c in inv['components']}
    selected={i for i in members if any(q in parts[i]['name'].lower() for q in ('channel','aluminum angle','funnel','v5 smart motor','v5 robot brain','v5 robot battery'))}
    points={i:[] for i in selected}
    dt=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attr','<u2')])
    for material,mesh in enumerate(m['visual_meshes']):
        records=np.memmap(source.parent/mesh['file'],dtype=dt,mode='r',offset=84)
        offset=0
        for g in (g for g in m['optimization']['components'] if g['material']==material):
            n=g['output_triangles'];i=g['component']
            if i in selected:points[i].append(np.asarray(records['vertices'][offset:offset+n],dtype=float).reshape(-1,3))
            offset+=n
        if offset!=len(records):raise ValueError('STL component spans differ')
    shift=np.array(a['cad_to_chassis_m'])
    result=[]
    for i in sorted(selected):
        v=np.concatenate(points[i]);t=np.array(transforms[i]['transform_mm'])[:,:3]
        horizontal=[t[:,j] for j in range(3) if abs(t[2,j])<.01]
        if horizontal:
            direction=max(horizontal,key=lambda d:np.ptp(v@d));yaw=math.atan2(direction[1],direction[0])
        else:yaw=0
        # A horizontal rectangle also encloses tilted guide funnels; their
        # height remains the source envelope. Rail holes are still simplified.
        rot=np.array([[math.cos(yaw),-math.sin(yaw),0],[math.sin(yaw),math.cos(yaw),0],[0,0,1]])
        local=v@rot;lo=local.min(axis=0);hi=local.max(axis=0)
        size=hi-lo;centre=rot@((hi+lo)/2)+shift
        if np.any(size<=0):raise ValueError('degenerate structural box')
        result.append(dict(size_m=size.tolist(),position_m=centre.tolist(),heading_deg=math.degrees(yaw),_cad_component=i,_cad_name=parts[i]['name']))
    if not result or len(result)>64:raise ValueError('invalid structural box count')
    return result

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path);p.add_argument('inventory',type=Path);p.add_argument('mapping',type=Path);p.add_argument('profile',type=Path)
    args=p.parse_args();boxes=generate(args.source,args.inventory,args.mapping)
    profile=json.loads(args.profile.read_text());profile['collision_boxes']=boxes
    profile['_collision_boxes_note']='CAD member envelopes replace two solid side slabs. Horizontal box axes follow source part transforms; hollow channel cross-sections, bolt holes and detailed motor housings remain simplified. Original source member dimensions are preserved; the separately configured wrist mount extension is not part of these chassis boxes.'
    args.profile.write_text(json.dumps(profile,indent=2)+'\n');print(f'{len(boxes)} structural contact boxes')
