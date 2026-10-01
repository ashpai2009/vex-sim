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
        print('PASS: tank and X-drive STEP packages compile, drive and protect existing robots')


if __name__ == '__main__':
    main()
