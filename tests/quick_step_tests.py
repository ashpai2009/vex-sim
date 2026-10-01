"""A clean STEP render pack becomes a driveable robot without editing source files."""
import importlib.util
import json
from pathlib import Path
import struct
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('quick_step', ROOT / 'tools/quick-step.py')
quick = importlib.util.module_from_spec(spec)
spec.loader.exec_module(quick)


def write_box(path):
    lo, hi = (-.17, -.17, 0), (.17, .17, .16)
    corners = [(x, y, z) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
    faces = [(0, 2, 3), (0, 3, 1), (4, 5, 7), (4, 7, 6),
             (0, 1, 5), (0, 5, 4), (2, 6, 7), (2, 7, 3),
             (0, 4, 6), (0, 6, 2), (1, 3, 7), (1, 7, 5)]
    with path.open('wb') as stream:
        stream.write(b'quick STEP fixture'[:80].ljust(80, b'\0'))
        stream.write(struct.pack('<I', len(faces)))
        for a, b, c in faces:
            stream.write(struct.pack('<12fH', *([0., 0., 1.] + list(corners[a]) +
                                                list(corners[b]) + list(corners[c])), 0))


def main():
    with tempfile.TemporaryDirectory(prefix='vex-quick-step-') as directory:
        root = Path(directory)
        source = root / 'source'
        source.mkdir()
        write_box(source / 'body.stl')
        (source / 'assembly.json').write_text(json.dumps({
            'schema_version': 1, 'native_loadable': True,
            'bounds_m': [[-.17, -.17, 0], [.17, .17, .16]],
            'visual_meshes': [{'body': 'chassis', 'file': 'body.stl',
                               'rgba': [.5, .6, .7, 1]}],
        }))
        for drive in ('tank', 'x_drive'):
            target = root / drive
            quick.import_step(target, assembly=source / 'assembly.json', name=drive,
                              drive=drive, forward='+Y', wheel_radius_mm=50.8,
                              mass_kg=8, cartridge='blue', external_ratio=2)
            profile = json.loads((target / 'robot.json').read_text())
            assert profile['drivetrain_type'] == drive
            assert all(w['tread'] == 'omni' for w in profile['wheels'])
            assert profile['cad_preview'] is False
            assert (target / profile['visual_meshes'][0]['file']).is_file()
            assert 'mechanism_joints' in profile['provisional']
            assert (target / 'IMPORT_REPORT.md').is_file()
            try:
                quick.import_step(target, assembly=source / 'assembly.json', name='overwrite',
                                  drive=drive, forward='+Y', wheel_radius_mm=50.8,
                                  mass_kg=8, cartridge='blue', external_ratio=2)
                raise AssertionError('import overwrote an existing robot')
            except ValueError as error:
                assert 'already exists' in str(error)
        traction = root / 'traction-tank'
        quick.import_step(traction, assembly=source / 'assembly.json', name='Traction tank',
                          drive='tank', forward='+Y', wheel_radius_mm=50.8,
                          mass_kg=8, cartridge='blue', external_ratio=2, wheel_tread='traction')
        traction_profile = json.loads((traction / 'robot.json').read_text())
        assert all(w['tread'] == 'traction' for w in traction_profile['wheels'])
        try:
            quick.import_step(root / 'invalid-x', assembly=source / 'assembly.json', name='Invalid X',
                              drive='x_drive', forward='+Y', wheel_radius_mm=50.8,
                              mass_kg=8, cartridge='blue', external_ratio=2, wheel_tread='traction')
            raise AssertionError('traction X-drive was accepted')
        except ValueError as error:
            assert 'X-drive requires omni' in str(error)
        # Six named CAD wheels should become six physics wheels at their measured
        # centres, with radius estimated from geometry instead of four guesses.
        six = dict(json.loads((source / 'assembly.json').read_text()))
        six['components'] = []
        for number, y in enumerate((-.12, 0, .12)):
            for x in (-.11, .11):
                six['components'].append({
                    'id': len(six['components']), 'name': '3.25 inch Omni Wheel',
                    'bounds_m': [[x - .025, y - .025, 0],
                                 [x + .025, y + .025, .082]],
                    'transform_mm': [[1, 0, 0, x * 1000],
                                     [0, 1, 0, y * 1000], [0, 0, 1, 41]],
                })
        (source / 'assembly.json').write_text(json.dumps(six))
        target = root / 'six-wheel-tank'
        quick.import_step(target, assembly=source / 'assembly.json', name='Six-wheel tank',
                          drive='tank', forward='+Y', wheel_radius_mm='auto',
                          mass_kg=8, cartridge='blue', external_ratio=2)
        profile = json.loads((target / 'robot.json').read_text())
        assert len(profile['wheels']) == 6
        assert abs(profile['wheel_radius_m'] - .041) < 1e-6
        assert 'wheel_positions' not in profile['provisional']
        print('PASS: tank/X-drive STEP packages drive; six CAD wheel centres and radius are inferred')


if __name__ == '__main__':
    main()
