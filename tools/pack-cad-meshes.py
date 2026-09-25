#!/usr/bin/env python3
"""Split binary STL visual batches for MuJoCo's 200,000-face/file limit.

Copies every triangle unchanged and keeps source metadata/colors. Output must be
new; no geometry is optimized or deleted. Native profiles allow at most 96 files.
With a map-assembly.py body manifest, batches are also split by body so wheel
geometry can be attached to the wheel bodies that rotate.
"""
import argparse
import json
from pathlib import Path
import struct


BODIES = ('chassis', 'wheel0', 'wheel1', 'wheel2', 'wheel3', 'lift', 'claw', 'wrist_mount',
          'lift_stage1', 'lift_stage2', 'lift_stage3', 'lift_stage4', 'lift_stage5', 'floor_left', 'floor_right', 'gripper_left', 'gripper_right', 'gripper_lower_left', 'gripper_lower_right', 'toggle_left', 'toggle_right', 'field')


def body_assignment(path, excluded):
    """Component -> body name from a reviewed manifest, rejecting gaps and overlaps.

    Two manifests are accepted. map-assembly.py writes the 1516X's chassis-and-wheels
    split and its own checks, and its body names have to be ones the built-in model
    has. map-bodies.py writes an arbitrary body tree for an imported robot, and its
    names are whatever that robot's mechanisms are called; they are matched against
    the profile by the `bodies` block instead of against a fixed list here.
    """
    manifest=json.loads(Path(path).read_text(encoding='utf-8'))
    if manifest.get('schema_version')!=1 or 'bodies' not in manifest:raise ValueError('expected a map-assembly.py or map-bodies.py body manifest')
    imported=str(manifest.get('mapper','')).startswith('vexsim map-bodies')
    if imported:
        if manifest.get('review'):raise ValueError(f'{len(manifest["review"])} assignment(s) are still marked for review; resolve them with tools/import-review.py before packing meshes against them')
    else:
        failed=[c['name'] for c in manifest['checks'] if not c['passed']]
        if failed:raise ValueError('body manifest has failing checks: '+', '.join(failed))
    assignment={}
    for body in manifest['bodies']:
        if not imported and body['name'] not in BODIES:raise ValueError('unsupported body name: '+body['name'])
        for component in body['components']:
            if component in assignment:raise ValueError(f'component {component} is claimed by two bodies')
            if component in excluded:raise ValueError(f'component {component} is both excluded and mapped to a body')
            assignment[component]=body['name']
    return assignment, [b['name'] for b in manifest['bodies']] if imported else list(BODIES)


def pack(assembly, output, max_faces=190000, exclude_components=(), bodies=None):
    assembly,output=Path(assembly).resolve(strict=True),Path(output)
    if output.exists():raise ValueError('output exists; select a new directory')
    if not 1 <= max_faces <= 200000:raise ValueError('STL face limit must be 1..200000')
    manifest=json.loads(assembly.read_text())
    excluded=set(exclude_components)
    ids={c['id'] for c in manifest.get('components',[])}
    if excluded-ids:raise ValueError('excluded component ID is absent from manifest')
    if excluded and 'packing' in manifest:raise ValueError('exclude components before packing; use optimized source manifest')
    assignment,body_order=body_assignment(bodies,excluded) if bodies else (None,list(BODIES))
    plans=[]
    for index,mesh in enumerate(manifest['visual_meshes']):
        path=assembly.parent/mesh['file']
        if path.resolve(strict=True).parent != assembly.parent or path.suffix.lower()!='.stl':raise ValueError('only contained binary STL batches are supported')
        with path.open('rb') as stream:
            header=stream.read(84)
        if len(header)!=84:raise ValueError('truncated STL header')
        count=struct.unpack('<I',header[80:84])[0]
        if path.stat().st_size!=84+50*count or count==0:raise ValueError('invalid STL byte/triangle count')
        records=None
        if excluded or assignment:
            groups=[g for g in manifest['optimization']['components'] if g['material']==index]
            if sum(g['output_triangles'] for g in groups)!=count:raise ValueError('component spans do not match STL batch')
            kept={}
            with path.open('rb') as stream:
                stream.read(84)
                for group in groups:
                    data=stream.read(50*group['output_triangles'])
                    if len(data)!=50*group['output_triangles']:raise ValueError('truncated STL component')
                    if group['component'] in excluded:continue
                    if assignment is None:
                        kept.setdefault('chassis',[]).append(data)
                    elif group['component'] not in assignment:
                        raise ValueError(f'component {group["component"]} is not mapped to any body')
                    else:
                        kept.setdefault(assignment[group['component']],[]).append(data)
            for body in body_order:
                if body in kept:
                    joined=b''.join(kept[body])
                    if joined:plans.append((mesh,path,len(joined)//50,joined,body if assignment else mesh['body'],index))
            continue
        if count:plans.append((mesh,path,count,records,mesh['body'],index))
    needed=sum((count+max_faces-1)//max_faces for _,_,count,_,_,_ in plans)
    if needed>96:raise ValueError(f'{needed} files required; optimize further or reduce source palette to fit 96')
    output.mkdir(parents=True)
    assets=[]
    for index,(mesh,path,count,filtered,body,material) in enumerate(plans):
        with path.open('rb') as source:
            original_header=source.read(80);source.read(4)
            chunks=(count+max_faces-1)//max_faces
            balanced=(count+chunks-1)//chunks
            for chunk,start in enumerate(range(0,count,balanced)):
                faces=min(balanced,count-start)
                name=f'{body}-{material:02}-{chunk:02}.stl' if assignment else f'material-{index:02}-{chunk:02}.stl'
                with (output/name).open('xb') as target:
                    target.write(original_header);target.write(struct.pack('<I',faces))
                    records=source.read(50*faces) if filtered is None else filtered[start*50:(start+faces)*50]
                    if len(records)!=50*faces:raise ValueError('truncated STL records')
                    target.write(records)
                assets.append({'body':body,'file':name,'rgba':mesh['rgba'],'bytes':84+50*faces,'triangles':faces})
    total=sum(a['bytes'] for a in assets)
    if total>128*1024**2 or any(a['bytes']>64*1024**2 for a in assets):raise ValueError('packed output exceeds native byte limits')
    if excluded:
        manifest['excluded_components']=[c for c in manifest['components'] if c['id'] in excluded]
        manifest['components']=[c for c in manifest['components'] if c['id'] not in excluded]
        if not manifest['components']:raise ValueError('cannot exclude every component')
        manifest['bounds_m']=[[min(c['bounds_m'][0][i] for c in manifest['components']) for i in range(3)],
                              [max(c['bounds_m'][1][i] for c in manifest['components']) for i in range(3)]]
        manifest['optimization']['components']=[g for g in manifest['optimization']['components'] if g['component'] not in excluded]
        manifest['source_triangles']=sum(c['triangles'] for c in manifest['components'])
    manifest['triangles']=sum(a['triangles'] for a in assets)
    manifest.update({'visual_meshes':assets,'mesh_bytes':total,'native_loadable':True,
                     'packing':{'max_stl_faces':max_faces,'source_manifest':assembly.name,
                                'body_manifest':Path(bodies).name if bodies else None,
                                'note':'triangle records copied unchanged; material batches split only'}})
    (output/'assembly.json').write_text(json.dumps(manifest,indent=2,allow_nan=False)+'\n')
    print(f'Packed {manifest["triangles"]:,} triangles into {len(assets)} native STL files, {total/1024**2:.1f} MiB')
    return manifest


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('assembly',type=Path);parser.add_argument('output',type=Path)
    parser.add_argument('--max-faces',type=int,default=190000)
    parser.add_argument('--exclude-component',type=int,action='append',default=[],help='explicit verified non-robot component ID; may repeat')
    parser.add_argument('--bodies',type=Path,default=None,help='map-assembly.py or map-bodies.py body manifest; splits batches per body')
    args=parser.parse_args();pack(args.assembly,args.output,args.max_faces,args.exclude_component,args.bodies)
