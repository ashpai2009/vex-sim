#!/usr/bin/env python3
"""Offline CAD-frame and mate-ID regression; run with .deps/cad-venv/bin/python."""
import importlib.util
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / 'tools'
spec = importlib.util.spec_from_file_location('matcher', ROOT / 'match-onshape-step.py')
matcher = importlib.util.module_from_spec(spec)
spec.loader.exec_module(matcher)


def part(identifier, name, x, y, z=0):
    return {'id': identifier, 'name': name,
            'transform_mm': [[1, 0, 0, 1000*x], [0, 1, 0, 1000*y], [0, 0, 1, 1000*z]]}


def main():
    onshape = [part(i, f'Omni-Directional Wheel <{i}>', x, y)
               for i, (x, y) in enumerate(((-.14, -.21), (-.14, -.04), (-.14, .04),
                                             (.14, -.21), (.14, -.04), (.14, .04)))]
    onshape.append(part(6, 'Claw plate <1>', 0, -.25, .18))
    onshape.append(part(7, 'Decorative plate <1>', 0, .1, .2))
    # A right-handed quarter-turn and translation represent a different STEP frame.
    step = [part(100+c['id'], c['name'].split(' <')[0], -.03-point(c)[1], .02+point(c)[0],
                 point(c)[2]) for c in onshape[:-1]]
    error, rotation, offset = matcher.align(onshape, step)
    mapping, methods = matcher.pair(onshape, step, rotation, offset)
    assert error < 1e-9 and len(mapping) == 7 and 7 not in mapping
    assert all(item['distance_mm'] < 1e-6 for item in methods.values())
    mates = {'mates': [
        {'id': 'moving', 'type': 'REVOLUTE', 'name': 'Pivot',
         'sides': [{'components': [6]}, {'components': [0]}],
         'origin_m': [0, -.25, .18], 'axis': [1, 0, 0],
         'frames': [{'origin_m': [0, -.25, .18], 'x': [0, 1, 0], 'z': [1, 0, 0]}]},
        {'id': 'decoration', 'type': 'FASTENED', 'name': 'Decoration',
         'sides': [{'components': [7]}, {'components': [0]}],
         'origin_m': [0, 0, 0], 'axis': [1, 0, 0]}],
        'relations': [], 'mate_groups': [], 'fixed_components': [0],
        'mass_properties': {}, 'problems': []}
    remapped, omitted = matcher.remap_mates(mates, mapping, rotation, offset)
    assert omitted == ['decoration'] and len(remapped['mates']) == 1
    assert remapped['mates'][0]['sides'][0]['components'] == [106]
    assert abs(remapped['mates'][0]['origin_m'][0] - .22) < 1e-9
    assert remapped['mates'][0]['axis'] == [0, 1, 0]
    bad = dict(mates, mates=[dict(mates['mates'][0], sides=[{'components': [7]}, {'components': [0]}])])
    try:
        matcher.remap_mates(bad, mapping, rotation, offset)
    except ValueError as error:
        assert 'moving mate' in str(error)
    else:
        raise AssertionError('missing moving part was silently dropped')
    print('PASS STEP/Onshape frame alignment, exact part matching and mate transfer')


def point(component):
    return matcher.point(component)


if __name__ == '__main__':
    main()
