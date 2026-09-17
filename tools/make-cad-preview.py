#!/usr/bin/env python3
"""Create a static visual profile from convert-step.py's local assembly.json.

Rotation is explicit intrinsic XYZ, matching the native MJCF compiler. Centers
horizontal bounds and places their bottom on the floor. Does not infer forward,
up, wheels, mechanisms or mass properties. Inspect and verify the chosen rotation.
"""
import argparse
import itertools
import json
import math
from pathlib import Path


def rotation_matrix(degrees):
    x, y, z = map(math.radians, degrees)
    cx, cy, cz = math.cos(x), math.cos(y), math.cos(z)
    sx, sy, sz = math.sin(x), math.sin(y), math.sin(z)
    return ((cy*cz, -cy*sz, sy),
            (cx*sz+sx*sy*cz, cx*cz-sx*sy*sz, -sx*cy),
            (sx*sz-cx*sy*cz, sx*cz+cx*sy*sz, cx*cy))


def make_preview(assembly, base, output, degrees=(0, 0, 0)):
    assembly = Path(assembly).resolve(strict=True)
    root = assembly.parent
    output = Path(output).absolute()
    if output.parent.resolve() != root:
        raise ValueError('preview must be beside assembly.json to keep mesh paths contained')
    if output.exists():
        raise ValueError('output exists; select a new profile filename')
    if not all(math.isfinite(v) for v in degrees):
        raise ValueError('rotation must be finite')
    manifest = json.loads(assembly.read_text())
    if manifest.get('inventory_only') or not manifest.get('native_loadable', True):
        raise ValueError('manifest requires geometry optimization or native STL packing before creating a preview')
    profile = json.loads(Path(base).read_text())
    matrix = rotation_matrix(degrees)
    points = [tuple(sum(matrix[i][j]*point[j] for j in range(3)) for i in range(3))
              for point in itertools.product(*zip(*manifest['bounds_m']))]
    low = [min(p[i] for p in points) for i in range(3)]
    high = [max(p[i] for p in points) for i in range(3)]
    size = [high[i] - low[i] for i in range(3)]
    if not all(math.isfinite(v) and 0 < v < profile['field_side_m'] for v in size):
        raise ValueError('rotated assembly bounds must be positive and fit the field')
    profile['name'] = '1516X CAD preview (physics unmapped)'
    profile['cad_preview'] = True
    profile['start_x_m'] = profile['start_y_m'] = profile['start_heading_deg'] = 0
    offset = [-(low[0]+high[0])/2, -(low[1]+high[1])/2, -low[2]-profile['start_z_m']]
    profile['visual_meshes'] = []
    for mesh in manifest['visual_meshes']:
        path = root / mesh['file']
        if path.resolve(strict=True).parent != root:
            raise ValueError('mesh must be directly beside assembly.json')
        profile['visual_meshes'].append({'body': 'chassis', 'file': mesh['file'],
                                        'rgba': mesh['rgba'], 'rotation_deg': list(degrees),
                                        'position_m': offset})
    profile['camera'] = {'distance_m': max(.8, min(8., max(size)*2.8)),
                         'elevation_deg': -20.,
                         'target_height_m': max(0., size[2]*.5-profile['start_z_m']),
                         'lookahead_m': 0., 'smoothing_s': .08}
    profile['cad_alignment'] = {'rotation_deg': list(degrees), 'position_m': offset,
                                'rotated_size_m': size, 'source_sha256': manifest['source_sha256'],
                                'note': 'bounding-box centered and floor aligned; inspect orientation before body mapping'}
    output.write_text(json.dumps(profile, indent=2, allow_nan=False)+'\n')
    print('Preview profile:', output)
    print('Rotated dimensions (m):', size)
    return profile


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('assembly', type=Path)
    parser.add_argument('base_profile', type=Path)
    parser.add_argument('output_profile', type=Path)
    parser.add_argument('--rotation-deg', nargs=3, type=float, default=(0, 0, 0))
    args = parser.parse_args()
    make_preview(args.assembly, args.base_profile, args.output_profile, args.rotation_deg)
