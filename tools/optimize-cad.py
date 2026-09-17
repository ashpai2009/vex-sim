#!/usr/bin/env python3
"""Reduce converted CAD per component/material into local binary STL batches.

Reads convert-step.py OBJ groups, retaining disconnected part membership during
simplification. Needs a matching assembly/inventory manifest and refuses export
count mismatches. This is render geometry; not a collision or mass-property mesh.
"""
import argparse
from collections import defaultdict
from contextlib import ExitStack
import hashlib
from importlib.metadata import version
import json
import math
from pathlib import Path
import struct

import numpy as np
import fast_simplification


def obj_components(path):
    vertices, faces, component = [], [], None
    offset = total_vertices = 0
    with Path(path).open() as stream:
        for line in stream:
            if line.startswith('g component_'):
                if component is not None:
                    yield component, np.array(vertices, dtype=np.float64), np.array(faces, dtype=np.int32)
                component = int(line.split('_')[-1])
                vertices, faces = [], []
                offset = total_vertices
            elif line.startswith('v '):
                if component is None:
                    raise ValueError('missing component group before vertices')
                vertices.append(tuple(map(float, line.split()[1:])))
                total_vertices += 1
            elif line.startswith('f '):
                fields = line.split()[1:]
                if len(fields) != 3:
                    raise ValueError('only converted triangular OBJ files are supported')
                faces.append(tuple(int(f.split('/')[0])-1-offset for f in fields))
    if component is not None:
        yield component, np.array(vertices, dtype=np.float64), np.array(faces, dtype=np.int32)


def optimize(vertices, faces, keep_ratio, min_triangles, bounds_tolerance_m):
    if vertices.size == 0 or faces.size == 0 or not np.isfinite(vertices).all() or faces.min() < 0 or faces.max() >= len(vertices):
        raise ValueError('invalid component vertices/indices')
    low, high = vertices.min(axis=0), vertices.max(axis=0)
    # Tessellated CAD shares geometric edges across faces with separate normals.
    # Weld only within this component/material; never join neighboring parts.
    unique, inverse = np.unique(np.round(vertices, 9), axis=0, return_inverse=True)
    welded = inverse[faces].astype(np.int32)
    target = max(min_triangles, int(len(faces)*keep_ratio))
    fallback = False
    if target < len(faces):
        reduced_v, reduced_f = fast_simplification.simplify(unique, welded, target_count=target, agg=7.)
        if (len(reduced_f) == 0 or not np.isfinite(reduced_v).all() or
            np.max(np.abs(reduced_v.min(axis=0)-low)) > bounds_tolerance_m or
            np.max(np.abs(reduced_v.max(axis=0)-high)) > bounds_tolerance_m):
            reduced_v, reduced_f, fallback = vertices, faces, True
    else:
        reduced_v, reduced_f = vertices, faces
    return reduced_v, reduced_f, {'input_triangles': len(faces), 'output_triangles': len(reduced_f),
                                 'bounds_m': [low.tolist(), high.tolist()],
                                 'render_bounds_m': [reduced_v.min(axis=0).tolist(), reduced_v.max(axis=0).tolist()],
                                 'bounds_fallback': fallback}


def append_stl(stream, vertices, faces):
    data = vertices[faces]
    normals = np.cross(data[:, 1]-data[:, 0], data[:, 2]-data[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    normals /= np.maximum(lengths[:, None], 1e-20)
    dtype = np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attribute','<u2')])
    records = np.zeros(len(faces), dtype=dtype)
    records['normal'], records['vertices'] = normals, data
    stream.write(records.tobytes())


def convert(raw_root, assembly, output, keep_ratio=.06, min_triangles=120, bounds_tolerance_mm=1.):
    if not math.isfinite(keep_ratio) or not 0 < keep_ratio <= 1 or min_triangles < 4 or not math.isfinite(bounds_tolerance_mm) or bounds_tolerance_mm < 0:
        raise ValueError('invalid simplification settings')
    raw_root, output = Path(raw_root).resolve(strict=True), Path(output)
    if output.exists():
        raise ValueError('output exists; select a new directory')
    manifest = json.loads(Path(assembly).read_text())
    output.mkdir(parents=True)
    counts, statistics, hashes, assets = [], [], {}, []
    part_triangles = defaultdict(int)
    components = {c['id']: dict(c) for c in manifest['components']}
    low, high = np.full(3, np.inf), np.full(3, -np.inf)
    for index, mesh in enumerate(manifest['visual_meshes']):
        raw_path = raw_root / mesh['file']
        if raw_path.resolve(strict=True).parent != raw_root:
            raise ValueError('raw mesh escapes selected directory')
        with raw_path.open('rb') as source:
            hashes[raw_path.name] = hashlib.file_digest(source, 'sha256').hexdigest()
        target = output / f'material-{index:02}.stl'
        in_count = out_count = 0
        with target.open('wb') as stream:
            stream.write(b'VEXSIM render LOD; original STEP retained'.ljust(80, b'\0'))
            stream.write(struct.pack('<I', 0))
            for component, vertices, faces in obj_components(raw_path):
                if component not in components:
                    raise ValueError('unknown component in raw OBJ')
                reduced_v, reduced_f, stats = optimize(vertices, faces, keep_ratio, min_triangles, bounds_tolerance_mm*.001)
                in_count += len(faces); out_count += len(reduced_f)
                part_triangles[component] += len(faces)
                stats.update({'component': component, 'material': index})
                statistics.append(stats)
                part = components[component]
                if part.get('bounds_m') is None:
                    part['bounds_m'] = stats['bounds_m']
                else:
                    part['bounds_m'] = [np.minimum(part['bounds_m'][0],stats['bounds_m'][0]).tolist(),
                                        np.maximum(part['bounds_m'][1],stats['bounds_m'][1]).tolist()]
                low = np.minimum(low, vertices.min(axis=0)); high = np.maximum(high, vertices.max(axis=0))
                append_stl(stream, reduced_v, reduced_f)
            stream.seek(80); stream.write(struct.pack('<I', out_count))
        if 'triangles' in mesh and in_count != mesh['triangles']:
            raise ValueError(f'raw material {index} count mismatch: {in_count} != {mesh["triangles"]}')
        counts.append(out_count)
        assets.append({'body': 'chassis', 'file': target.name, 'rgba': mesh['rgba'], 'bytes': target.stat().st_size})
        print(f'Material {index:02}: {in_count:,} -> {out_count:,} triangles', flush=True)
    for component, part in components.items():
        if part_triangles[component] != part['triangles']:
            raise ValueError(f'raw component {component} count mismatch; source/settings must match inventory')
    total_bytes = sum(mesh['bytes'] for mesh in assets)
    if any(mesh['bytes'] > 64*1024**2 for mesh in assets) or total_bytes > 128*1024**2:
        raise ValueError('optimized output still exceeds native limits; use a lower ratio/new directory')
    manifest.update({'inventory_only': False, 'native_loadable': True, 'components': list(components.values()), 'bounds_m': [low.tolist(), high.tolist()],
                     'visual_meshes': assets, 'mesh_bytes': total_bytes, 'source_triangles': manifest['triangles'],
                     'triangles': sum(counts), 'optimization': {'fast_simplification': version('fast-simplification'),
                     'keep_ratio': keep_ratio, 'min_triangles': min_triangles, 'bounds_tolerance_mm': bounds_tolerance_mm,
                     'raw_obj_sha256': hashes, 'components': statistics,
                     'note': 'bounds checks do not certify surface error; visual review required; render geometry only'}})
    (output / 'assembly.json').write_text(json.dumps(manifest, indent=2, allow_nan=False)+'\n')
    print(f'Exported {manifest["triangles"]:,} triangles, {total_bytes/1024**2:.1f} MiB; {len(components)} components retained', flush=True)
    return manifest


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('raw_obj_directory', type=Path)
    parser.add_argument('assembly_manifest', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--keep-ratio', type=float, default=.06)
    parser.add_argument('--min-triangles', type=int, default=120)
    parser.add_argument('--bounds-tolerance-mm', type=float, default=1.)
    args = parser.parse_args()
    convert(args.raw_obj_directory, args.assembly_manifest, args.output, args.keep_ratio, args.min_triangles, args.bounds_tolerance_mm)
