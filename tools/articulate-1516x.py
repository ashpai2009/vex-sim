#!/usr/bin/env python3
"""Losslessly regenerate 1516X meshes from the checked-in articulation map."""
import argparse
import importlib.util
import json
from pathlib import Path

def regenerate(source, mapping, output):
    source, mapping, output = Path(source), Path(mapping), Path(output)
    audit=json.loads(mapping.read_text()); assembly=json.loads(source.read_text())
    if audit['source_sha256'] != assembly['source_sha256']:
        raise ValueError('CAD source hash differs from the reviewed articulation map')
    ids=[i for b in audit['bodies'] for i in b['components']]
    if len(ids)!=audit['components'] or len(ids)!=len(set(ids)):
        raise ValueError('component assignments contain gaps or overlaps')
    source_ids={c['id']for c in assembly['components']}
    if set(ids) != source_ids-set(audit['excluded_components']):
        raise ValueError('source component inventory differs from the reviewed map')
    spec=importlib.util.spec_from_file_location('cad_pack',Path(__file__).with_name('pack-cad-meshes.py'))
    pack=importlib.util.module_from_spec(spec);spec.loader.exec_module(pack)
    # pack() accepts a body manifest. Use an adjacent temporary map, removed
    # afterwards; the output must be a new directory, never overwritten.
    import tempfile
    with tempfile.TemporaryDirectory(prefix='vex-articulation-') as tmp:
        bodies=Path(tmp)/'bodies.json'
        bodies.write_text(json.dumps(dict(schema_version=1,bodies=audit['bodies'],checks=[dict(name='reviewed_map',passed=True)])))
        pack.pack(source,output,exclude_components=audit['excluded_components'],bodies=bodies)
    generated=json.loads((output/'assembly.json').read_text())
    if generated['triangles']!=audit['triangles']:
        raise ValueError('generated triangle count differs from the reviewed source')
    print('Use the body transforms in',mapping,'when binding the generated meshes.')

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path,help='optimized, unpacked assembly.json')
    parser.add_argument('mapping',type=Path,help='robots/1516X/articulation.json')
    parser.add_argument('output',type=Path,help='new directory for the generated meshes')
    args=parser.parse_args();regenerate(args.source,args.mapping,args.output)
