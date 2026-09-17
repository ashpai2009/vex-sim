#!/usr/bin/env python3
"""Split binary STL visual batches for MuJoCo's 200,000-face/file limit.

Copies every triangle unchanged and keeps source metadata/colors. Output must be
new; no geometry is optimized or deleted. Native profiles allow at most 32 files.
"""
import argparse
import json
from pathlib import Path
import struct


def pack(assembly, output, max_faces=190000, exclude_components=()):
    assembly,output=Path(assembly).resolve(strict=True),Path(output)
    if output.exists():raise ValueError('output exists; select a new directory')
    if not 1 <= max_faces <= 200000:raise ValueError('STL face limit must be 1..200000')
    manifest=json.loads(assembly.read_text())
    excluded=set(exclude_components)
    ids={c['id'] for c in manifest.get('components',[])}
    if excluded-ids:raise ValueError('excluded component ID is absent from manifest')
    if excluded and 'packing' in manifest:raise ValueError('exclude components before packing; use optimized source manifest')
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
        if excluded:
            groups=[g for g in manifest['optimization']['components'] if g['material']==index]
            if sum(g['output_triangles'] for g in groups)!=count:raise ValueError('component spans do not match STL batch')
            with path.open('rb') as stream:
                stream.read(84);kept=[]
                for group in groups:
                    data=stream.read(50*group['output_triangles'])
                    if len(data)!=50*group['output_triangles']:raise ValueError('truncated STL component')
                    if group['component'] not in excluded:kept.append(data)
            records=b''.join(kept);count=len(records)//50
        if count:plans.append((mesh,path,count,records))
    needed=sum((count+max_faces-1)//max_faces for _,_,count,_ in plans)
    if needed>32:raise ValueError(f'{needed} files required; optimize further or reduce source palette to fit 32')
    output.mkdir(parents=True)
    assets=[]
    for index,(mesh,path,count,filtered) in enumerate(plans):
        with path.open('rb') as source:
            original_header=source.read(80);source.read(4)
            chunks=(count+max_faces-1)//max_faces
            balanced=(count+chunks-1)//chunks
            for chunk,start in enumerate(range(0,count,balanced)):
                faces=min(balanced,count-start)
                name=f'material-{index:02}-{chunk:02}.stl'
                with (output/name).open('xb') as target:
                    target.write(original_header);target.write(struct.pack('<I',faces))
                    records=source.read(50*faces) if filtered is None else filtered[start*50:(start+faces)*50]
                    if len(records)!=50*faces:raise ValueError('truncated STL records')
                    target.write(records)
                assets.append({'body':mesh['body'],'file':name,'rgba':mesh['rgba'],'bytes':84+50*faces,'triangles':faces})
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
                                'note':'triangle records copied unchanged; material batches split only'}})
    (output/'assembly.json').write_text(json.dumps(manifest,indent=2,allow_nan=False)+'\n')
    print(f'Packed {manifest["triangles"]:,} triangles into {len(assets)} native STL files, {total/1024**2:.1f} MiB')
    return manifest


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('assembly',type=Path);parser.add_argument('output',type=Path)
    parser.add_argument('--max-faces',type=int,default=190000)
    parser.add_argument('--exclude-component',type=int,action='append',default=[],help='explicit verified non-robot component ID; may repeat')
    args=parser.parse_args();pack(args.assembly,args.output,args.max_faces,args.exclude_component)
