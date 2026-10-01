"""Robot Studio's no-code port form must drive a mated tank and all its joints."""
import importlib.util
import io
import os
import time
import json
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tests'))
import onshape_fixture

spec = importlib.util.spec_from_file_location('studio', ROOT / 'tools/robot-studio.py')
studio = importlib.util.module_from_spec(spec)
spec.loader.exec_module(studio)


def main():
    assert studio.slug('Team 1516X!') == 'team-1516x'
    for bad in ('../../src/main.cpp', 'other/build/main.cpp', '.hidden/src/main.cpp'):
        try:
            studio.project_name(bad)
            raise AssertionError('unsafe or irrelevant source path accepted: ' + bad)
        except ValueError:
            pass
    assert str(studio.project_name('robot-code/src/main.cpp')) == 'src/main.cpp'
    mechanics = [
        {'name': 'lift', 'ports': '7', 'cartridge': 'green', 'positive': 'r1', 'negative': 'r2'},
        {'name': 'claw', 'ports': '8', 'cartridge': 'red', 'positive': 'l1', 'negative': 'l2'},
        {'name': 'intake', 'ports': '9', 'cartridge': 'blue', 'positive': 'y', 'negative': 'b'},
    ]
    mapping = studio.manual_controls('1,2,3', '4,5,6', 'blue', json.dumps(mechanics))
    x_mapping = studio.manual_controls('', '', 'green', json.dumps([
        {'name': 'arm', 'ports': '5', 'cartridge': 'red',
         'positive': 'r1', 'negative': 'r2'}
    ]), layout='x_drive', x_ports={'front_left': '11', 'front_right': '12',
                                  'rear_left': '20', 'rear_right': '19'},
        pneumatics_text=json.dumps([{'name': 'Clamp', 'port': 'A', 'toggle': 'a'}]))
    assert [motor['ports'][0] for motor in x_mapping['motors'][:4]] == [11, 12, 20, 19]
    assert [motor['wheel'] for motor in x_mapping['motors'][:4]] == [
        'front_left', 'front_right', 'rear_left', 'rear_right']
    assert x_mapping['pistons'] == [{'name': 'Clamp', 'port': 'A'}]
    assert x_mapping['piston_bindings'] == [{'piston': 'Clamp', 'button': 'a',
                                            'action': 'toggle', 'on_press': True}]
    try:
        studio.manual_controls('1', '2', 'blue', '[]', pneumatics_text=json.dumps([
            {'name': 'Clamp', 'port': 'A', 'toggle': 'a'},
            {'name': 'Gate', 'port': 'A', 'toggle': 'b'}]))
        raise AssertionError('duplicate 3-wire port accepted')
    except ValueError:
        pass
    try:
        studio.manual_controls('', '', 'green', '[]', layout='x_drive',
                               x_ports={'front_left': '11', 'front_right': '11',
                                        'rear_left': '20', 'rear_right': '19'})
        raise AssertionError('duplicate X-drive port accepted')
    except ValueError:
        pass
    try:
        studio.manual_controls('', '', 'green', json.dumps([
            {'name': 'drive_front_left', 'ports': '5', 'cartridge': 'red', 'positive': 'r1'}
        ]), layout='x_drive', x_ports={'front_left': '11', 'front_right': '12',
                                      'rear_left': '20', 'rear_right': '19'})
        raise AssertionError('mechanism reused a drive motor name')
    except ValueError:
        pass
    try:
        studio.manual_controls('1,2,3', '3,4,5', 'blue', '[]')
        raise AssertionError('duplicate port accepted')
    except ValueError:
        pass
    boundary = 'vex-studio-test'
    content = ('--' + boundary + '\r\nContent-Disposition: form-data; name="name"\r\n\r\n'
               'My robot\r\n--' + boundary + '\r\nContent-Disposition: form-data; '
               'name="cad"; filename="robot.step"\r\nContent-Type: application/octet-stream\r\n\r\n'
               'STEP\r\n--' + boundary + '--\r\n').encode()
    parser = studio.cgi
    for mode in ('streaming', 'modern Python fallback'):
        if mode != 'streaming':
            studio.cgi = None
        form = studio.parse_upload(io.BytesIO(content), 'multipart/form-data; boundary=' + boundary,
                                   len(content))
        assert form.getfirst('name') == 'My robot'
        assert next(item for item in form.list if item.name == 'cad').file.read() == b'STEP'
    studio.cgi = parser
    with tempfile.TemporaryDirectory(prefix='vex-studio-controls-') as directory:
        root = Path(directory)
        onshape_fixture.tank_robot(root / 'fetched')
        (root / 'controls.json').write_text(json.dumps(mapping))
        result = subprocess.run([sys.executable, str(ROOT / 'tools/import-onshape.py'),
                                 str(root / 'robot'), '--fetched', str(root / 'fetched'),
                                 '--controls-file', str(root / 'controls.json'),
                                 '--field', str(ROOT / 'robots/1516X/field.json')],
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        assert result.returncode == 0, result.stdout[-3000:]
        profile = json.loads((root / 'robot/robot.json').read_text())
        assert profile['drivetrain_type'] == 'tank'
        assert len([motor for motor in profile['motors']
                    if motor['assignment'].startswith('wheel')]) == 6
        assert len(profile['controls']['actions']) >= 6
        # The mated X-drive and the no-code form must agree about wheel wiring,
        # even when the port numbers have a different numerical order.
        onshape_fixture.fourbar_robot(root / 'x-fetched', x_drive=True)
        (root / 'x-controls.json').write_text(json.dumps(x_mapping))
        x_result = subprocess.run([sys.executable, str(ROOT / 'tools/import-onshape.py'),
                                   str(root / 'x-robot'), '--fetched', str(root / 'x-fetched'),
                                   '--controls-file', str(root / 'x-controls.json'),
                                   '--robot-name', 'Team X', '--mass-kg', '7.75',
                                   '--external-ratio', '1.25',
                                   '--field', str(ROOT / 'robots/1516X/field.json')],
                                  stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        assert x_result.returncode == 0, x_result.stdout[-3000:]
        x_profile = json.loads((root / 'x-robot/robot.json').read_text())
        assert x_profile['drivetrain_type'] == 'x_drive'
        assert x_profile['name'] == 'Team X'
        assert x_profile['mass_kg'] == 7.75
        assert x_profile['external_ratio'] == 1.25
        assert 'Drive motor revolutions per wheel: 1.25' in (root / 'x-robot/IMPORT_REPORT.md').read_text()
        assert {motor['assignment']: motor['port'] for motor in x_profile['motors']
                if motor['assignment'].startswith('wheel')} == {
                    'wheel0': 11, 'wheel1': 12, 'wheel2': 20, 'wheel3': 19}
        assert any(action['buttons'] == ['a'] and action.get('toggle')
                   for action in x_profile['controls']['actions'])
        # A bad control program must still yield a clearly provisional robot
        # from the fetched CAD, while keeping the failed assembly for review.
        empty = root / 'empty.cpp'
        empty.write_text('// no motors\n')
        failed = root / 'failed'
        quick = root / 'failed-quick'
        upload = root / 'upload'
        upload.mkdir()
        full_command = [sys.executable, str(ROOT / 'tools/import-onshape.py'), str(failed),
                        '--fetched', str(root / 'fetched'), '--program', str(empty),
                        '--field', str(ROOT / 'robots/1516X/field.json')]
        quick_command = [sys.executable, str(ROOT / 'tools/quick-step.py'), str(quick),
                         '--assembly', str(failed / 'cad/assembly.json'), '--name', 'Fallback',
                         '--drive', 'tank', '--forward', '+Y', '--wheel-radius-mm', '50.8',
                         '--mass-kg', '8', '--cartridge', 'blue', '--external-ratio', '1']
        previous = studio.LOCAL
        studio.LOCAL = root
        try:
            jobs = studio.Jobs()
            job_id = jobs.create(full_command, os.environ.copy(), failed, upload,
                                 (quick_command, quick))
            for _ in range(100):
                status = jobs.status(job_id)
                if status['state'] != 'running':
                    break
                time.sleep(.1)
            assert status['state'] == 'ready', status['log'][-1800:]
            assert status['robot'] == quick.name
            assert (quick / 'robot.json').exists()
            assert not (failed / 'robot.json').exists()
            assert 'rigid quick-drive' in status['log']
            code_source = root / 'team-code'
            (code_source / 'src').mkdir(parents=True)
            (code_source / 'src/main.cpp').write_text('void autonomous() {}\n')
            code_destination = root / 'code-audits/team'
            code_upload = root / 'code-upload'
            code_upload.mkdir()
            job_id = jobs.create([sys.executable, str(ROOT / 'tools/audit-code-repo.py'),
                                  str(code_source), str(code_destination)], os.environ.copy(),
                                 code_destination, code_upload,
                                 result_file=code_destination / 'CODE_AUDIT.md',
                                 success_message='Code audit is ready to review.')
            for _ in range(100):
                status = jobs.status(job_id)
                if status['state'] != 'running':
                    break
                time.sleep(.1)
            assert status['state'] == 'ready', status['log'][-1800:]
            assert 'Code audit is ready to review.' in status['log']
            assert 'src/main.cpp' in (code_destination / 'CODE_AUDIT.md').read_text()
            assert studio.code_audits() == [{'id': 'team', 'name': 'team'}]
            assert studio.audited_source('team') == code_destination / 'source'
            for bad in ('../team', 'missing'):
                try:
                    studio.audited_source(bad)
                    raise AssertionError('unreviewed code audit was accepted')
                except ValueError:
                    pass
        finally:
            studio.LOCAL = previous
    print('PASS: no-code controller setup drives mated tank and X-drive robots')


if __name__ == '__main__':
    main()
