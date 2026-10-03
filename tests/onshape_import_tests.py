"""The Onshape import, end to end, with no Onshape account and no API calls.

Two synthetic fetched documents (tests/onshape_fixture.py) go through
tools/import-onshape.py exactly as a real fetch would, and nothing about either
robot is told to the importer. It has to find out, from mates and the program:

  Tank lift    six omnis on chained sides, a slider lift driven through a rack
               relation, a claw riding the lift, an intake roller mated inside its
               own sub-assembly, unmated screws; a PROS + LemLib program
  Four-bar     four independently driven omnis, a parallelogram four-bar arm (a
               closed loop the engine cannot build as a tree), and a clamp swung by
               a pneumatic cylinder pinned into it; a VEXcode program that toggles
               the clamp's solenoid on A

Then the physics has to agree: the robot drives, and every mechanism reaches both
ends of its travel and holds.

    python3 tests/onshape_import_tests.py [path/to/vex-sim-headless]
"""
import importlib.util
import io
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import urllib.error
import zipfile
from types import SimpleNamespace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT / 'tools'
sys.path.insert(0, str(ROOT / 'tests'))
sys.path.insert(0, str(TOOLS))
import onshape_fixture  # noqa: E402
from onshape_client import Client, OnshapeError, parse_document_url, sign  # noqa: E402

failures = []


def check(condition, why):
    if not condition:
        failures.append(why)
    print(('PASS ' if condition else 'FAIL ') + why)
    return condition


def load_tool(name):
    spec = importlib.util.spec_from_file_location(name.replace('-', '_'), TOOLS / f'{name}.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def importer(work, fixture, simulator):
    fixture(work / 'onshape')
    command = [sys.executable, TOOLS / 'import-onshape.py', work / 'pkg', '--fetched', work / 'onshape',
               '--program', work / 'onshape' / 'program.cpp']
    if simulator:
        command += ['--simulator', simulator]
    else:
        command += ['--simulator', work / 'no-simulator']
    result = subprocess.run([str(c) for c in command], capture_output=True, text=True)
    return result


def units():
    assembly = load_tool('onshape-assembly')
    check(abs(assembly.evaluate('-90 deg') + math.pi / 2) < 1e-12, 'a limit of -90 deg reads as -pi/2 radians')
    check(abs(assembly.evaluate('14 in') - .3556) < 1e-12, 'a limit of 14 in reads as 0.3556 m')
    check(abs(assembly.evaluate('(2 + #extra) * 1 mm', {'extra': 3}) - .005) < 1e-12,
          'variables, parentheses and a trailing unit combine')
    try:
        assembly.evaluate('3 furlongs')
        check(False, 'an unknown unit is refused rather than read as a number')
    except assembly.ExpressionError:
        check(True, 'an unknown unit is refused rather than read as a number')

    link = parse_document_url('https://cad.onshape.com/documents/' + 'a' * 24 + '/w/' + 'b' * 24 + '/e/' + 'c' * 24)
    check(link['did'] == 'a' * 24 and link['wvm'] == 'w' and link['eid'] == 'c' * 24,
          'an assembly tab link splits into document, workspace and element')
    try:
        parse_document_url('https://cad.onshape.com/documents/abc')
        check(False, 'a truncated link is refused with directions')
    except OnshapeError as error:
        check('address bar' in str(error), 'a truncated link is refused with directions')
    header = sign('GET', '/api/x', 'a=1', 'Mon, 01 Jan 2024 00:00:00 GMT', 'n' * 25, 'application/json', 'ACCESS', 'SECRET')
    check(header.startswith('On ACCESS:HmacSHA256:') and len(header) > 40,
          'requests are signed with the documented On <key>:HmacSHA256:<signature> header')


def client_security(work):
    link = 'https://cad.onshape.com/documents/' + 'a' * 24 + '/w/' + 'b' * 24 + '/e/' + 'c' * 24
    for bad in (link.replace('https:', 'http:'), link.replace('cad.onshape.com', 'attacker.example')):
        try:
            parse_document_url(bad)
            check(False, 'a document link cannot send API keys to an untrusted host')
        except OnshapeError:
            check(True, 'a document link cannot send API keys to an untrusted host')
    enterprise = link.replace('cad.onshape.com', 'team.onshape.example')
    before = os.environ.get('ONSHAPE_API')
    try:
        os.environ['ONSHAPE_API'] = 'https://team.onshape.example'
        check(parse_document_url(enterprise)['stack'] == 'https://team.onshape.example',
              'an explicitly configured enterprise host remains available')
    finally:
        if before is None:
            os.environ.pop('ONSHAPE_API', None)
        else:
            os.environ['ONSHAPE_API'] = before

    class Response:
        def __enter__(self):
            return self

        def __exit__(self, *_):
            return False

        def read(self):
            return b'geometry'

    class RedirectingOpener:
        def __init__(self):
            self.requests = []

        def open(self, request, timeout=None):
            self.requests.append(request)
            if len(self.requests) == 1:
                raise urllib.error.HTTPError(request.full_url, 302, 'redirect',
                                             {'Location': 'https://cdn.example.net/file'}, io.BytesIO())
            return Response()

    client = Client(cache_dir=work / 'cache', access_key='ACCESS', secret_key='SECRET')
    opener = RedirectingOpener()
    client._opener = opener
    check(client.get('/api/geometry', binary=True) == b'geometry' and client.calls == 1,
          'a redirected mesh costs one signed Onshape call')
    first_headers = dict(opener.requests[0].header_items())
    second_headers = dict(opener.requests[1].header_items())
    check('Authorization' in first_headers and 'Authorization' not in second_headers,
          'API credentials never follow an export redirect to another host')

    cached = Client(cache_dir=work / 'cache', access_key='OTHER', secret_key='SECRET')
    cached._opener = RedirectingOpener()
    cached.get('/api/geometry', binary=True)
    check(cached.calls == 1, 'cached API responses are isolated by account')


def program_parser():
    parse = load_tool('parse-opcontrol').parse
    lemlib = parse(onshape_fixture.PROGRAM)
    sides = {m['name']: m.get('drive_side') for m in lemlib['motors']}
    check(sides.get('left_mg') == 'left' and sides.get('right_mg') == 'right',
          'LemLib\'s Drivetrain declaration says which motor group is the left side')
    check(abs(lemlib['drivetrain'].get('wheel_rpm', 0) - 600) < 1e-9 and
          abs(lemlib['drivetrain'].get('wheel_diameter_m', 0) - .08255) < 1e-6,
          'it also states the wheel rpm and the 3.25 in wheel')
    check(all(m['cartridge'] for m in lemlib['motors']), 'pros::MotorGearset::<colour> states each cartridge')
    vexcode = parse(onshape_fixture.VEXCODE_PROGRAM)
    sides = {m['name']: m.get('drive_side') for m in vexcode['motors']}
    check(sides.get('LeftFront') == 'left' and sides.get('RightBack') == 'right' and 'Arm' not in
          [n for n, s in sides.items() if s], 'VEXcode stick-driven motors are the drive, and an arm is not')
    arm = [b for b in vexcode['bindings'] if b['motor'] == 'Arm']
    check({(b['button'], b['direction']) for b in arm} == {('r1', 1), ('r2', -1)},
          'spin(reverse, ...) is read as the opposite direction')
    check(vexcode['pistons'] == [{'name': 'Clamp', 'port': 'A'}] and
          any(b['piston'] == 'Clamp' and b['button'] == 'a' and b['action'] == 'toggle'
              for b in vexcode['piston_bindings']),
          'a pneumatic clamp toggled through a flag on a button press is found')


def program_project(work):
    source = load_tool('import-onshape').program_sources
    main = work / 'src' / 'main.cpp'
    header = work / 'include' / 'main.cpp'
    library = work / 'lib' / 'custom.hpp'
    for path in (main, header, library):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text('// source\n')
    (work / 'build' / 'generated.cpp').parent.mkdir()
    (work / 'build' / 'generated.cpp').write_text('// ignored\n')
    project = source([], work)
    check(len(project) == 3 and len({str(relative) for _, relative in project}) == 3,
          'a project keeps same-named sources separate and includes local library headers')
    check(all('build' not in str(path) for path, _ in project),
          'a project skips generated build sources')
    explicit = source([main, header], None)
    check(len(explicit) == 2 and len({str(relative) for _, relative in explicit}) == 2,
          'two explicitly supplied main.cpp files cannot overwrite each other')
    check(len(source([main], work)) == 3, 'a file named twice is parsed only once')
    outside = work.parent / 'private.cpp'
    outside.write_text('// outside the project\n')
    (work / 'src' / 'linked.cpp').symlink_to(outside)
    try:
        source([], work)
        check(False, 'an untrusted project cannot import source through a symlink outside its folder')
    except ValueError:
        check(True, 'an untrusted project cannot import source through a symlink outside its folder')


def custom_controls(work, simulator):
    onshape_fixture.tank_robot(work / 'onshape')
    controls = load_tool('parse-opcontrol').parse(onshape_fixture.PROGRAM)
    mapping = work / 'controls.json'
    mapping.write_text(json.dumps(controls))
    command = [sys.executable, TOOLS / 'import-onshape.py', work / 'package',
               '--fetched', work / 'onshape', '--controls-file', mapping,
               '--simulator', simulator or work / 'no-simulator']
    result = subprocess.run([str(c) for c in command], capture_output=True, text=True)
    if not check(result.returncode == 0, 'custom code can provide a normalized controls mapping directly'):
        print(result.stdout[-2000:] + result.stderr[-1000:])
        return
    profile = json.loads((work / 'package' / 'robot.json').read_text())
    check(len(profile['motors']) >= 8 and any(a['action'] == 'lift' for a in profile['controls']['actions']),
          'the direct mapping wires both drive and mechanism controls')
    archive_path = work / 'portable.zip'
    load_tool('robot-package').bundle(SimpleNamespace(directory=work / 'package',
                                                       out=archive_path, include_source=False))
    load_tool('robot-package').install(SimpleNamespace(archive=archive_path, directory=work / 'portable'))
    if simulator:
        moved = subprocess.run([str(simulator), str(work / 'portable' / 'robot.json'), 'forward', '2'],
                               capture_output=True, text=True)
        check(moved.returncode == 0, 'a bundled imported robot drives after extraction elsewhere')
    bad = dict(controls)
    bad['motors'] = [dict(controls['motors'][0], ports=[22])]
    mapping.write_text(json.dumps(bad))
    try:
        load_tool('import-onshape').checked_controls(mapping)
        check(False, 'a manual mapping refuses an invalid V5 smart port')
    except ValueError:
        check(True, 'a manual mapping refuses an invalid V5 smart port')


def portable_bundle(work):
    packager = load_tool('robot-package')
    robot = work / 'robot'
    (robot / 'local-assets').mkdir(parents=True)
    (robot / 'local-assets' / 'body.stl').write_bytes(b'mesh')
    (robot / 'field.json').write_text('{}')
    (robot / 'program').mkdir()
    (robot / 'program' / 'main.cpp').write_text('// private team source\n')
    (robot / 'robot.json').write_text(json.dumps({
        'name': 'Portable robot', 'field_file': 'field.json',
        'visual_meshes': [{'body': 'chassis', 'file': 'local-assets/body.stl'}]}))
    runtime = work / 'runtime.zip'
    check(packager.bundle(SimpleNamespace(directory=robot, out=runtime, include_source=False)) == 0,
          'a robot can be bundled for another computer')
    with zipfile.ZipFile(runtime) as archive:
        names = set(archive.namelist())
        manifest = json.loads(archive.read('bundle.json'))
    check(names == {'robot.json', 'field.json', 'local-assets/body.stl', 'bundle.json'} and
          not manifest['source_included'], 'the default bundle has working assets but excludes private code')
    installed = work / 'installed'
    packager.install(SimpleNamespace(archive=runtime, directory=installed))
    check((installed / 'robot.json').exists() and (installed / 'local-assets' / 'body.stl').exists() and
          not (installed / 'program').exists(), 'a teammate can install a runtime bundle into a new folder')
    tampered = work / 'tampered.zip'
    with zipfile.ZipFile(runtime) as original, zipfile.ZipFile(tampered, 'w') as altered:
        for name in original.namelist():
            altered.writestr(name, b'changed' if name == 'local-assets/body.stl' else original.read(name))
    try:
        packager.install(SimpleNamespace(archive=tampered, directory=work / 'rejected'))
        check(False, 'a changed mesh cannot be installed using an old bundle manifest')
    except SystemExit:
        check(not (work / 'rejected').exists(), 'a changed mesh cannot be installed using an old bundle manifest')
    source = work / 'source.zip'
    packager.bundle(SimpleNamespace(directory=robot, out=source, include_source=True))
    with zipfile.ZipFile(source) as archive:
        check('program/main.cpp' in archive.namelist(), 'source is shared only when explicitly requested')
    (robot / 'local-assets' / 'body.stl').unlink()
    (robot / 'local-assets' / 'body.stl').symlink_to(work / 'private.stl')
    try:
        packager.bundle(SimpleNamespace(directory=robot, out=work / 'leak.zip', include_source=False))
        check(False, 'a bundle cannot include a mesh through a symlink outside the robot folder')
    except SystemExit:
        check(True, 'a bundle cannot include a mesh through a symlink outside the robot folder')


def export_archive(work):
    fetch = load_tool('fetch-onshape')
    assembly = load_tool('onshape-assembly')
    output = work / 'export'
    document = {'asset': {'version': '2.0'}, 'buffers': [{'uri': 'data/mesh.bin', 'byteLength': 4}]}
    archive_data = io.BytesIO()
    with zipfile.ZipFile(archive_data, 'w') as archive:
        archive.writestr('model/robot.gltf', json.dumps(document))
        archive.writestr('model/data/mesh.bin', b'ABCD')
    fetch.save_export(archive_data.getvalue(), output)
    loaded, buffers = assembly.load_gltf(output)
    check(loaded['asset']['version'] == '2.0' and buffers == [b'ABCD'],
          'a nested glTF archive keeps its relative binary buffer paths')
    try:
        fetch.save_export(b'not geometry', output)
        check(False, 'a damaged replacement cannot erase the last complete CAD export')
    except fetch.OnshapeError:
        check((output / 'model' / 'robot.gltf').exists(),
              'a damaged replacement cannot erase the last complete CAD export')
    try:
        fetch.save_export(b'glTF' + b'\x00' * 12, output)
        check(False, 'a glTF magic prefix alone cannot replace a valid export')
    except fetch.OnshapeError:
        check((output / 'model' / 'robot.gltf').exists(),
              'a glTF magic prefix alone cannot replace a valid export')
    bad = io.BytesIO()
    with zipfile.ZipFile(bad, 'w') as archive:
        archive.writestr('../outside.glb', b'glTF')
    try:
        fetch.save_export(bad.getvalue(), output)
        check(False, 'an export archive cannot write outside the snapshot folder')
    except fetch.OnshapeError:
        check(not (work / 'outside.glb').exists(),
              'an export archive cannot write outside the snapshot folder')


class FakeOnshape:
    """Serves a fixture's responses through the same calls the real client makes, and
    counts them, so the number of API calls an import spends is tested, not claimed."""

    def __init__(self, fixture_dir, polls=2):
        self.d = Path(fixture_dir)
        self.calls, self.polls, self.log = 0, polls, []
        self.budget = None
        record = json.loads((self.d / 'fetch.json').read_text())
        self.features = {k: json.loads((self.d / v).read_text()) for k, v in record['features'].items()}

    def _count(self, what):
        self.calls += 1
        self.log.append(what)

    def assembly(self, *args, **kwargs):
        self._count('assembly')
        return json.loads((self.d / 'assembly.json').read_text())

    def assembly_features(self, did, wvm, wvmid, eid, configuration='default', link=None, version=None):
        self._count('features')
        if eid == onshape_fixture.ELEMENT:
            return self.features['root']
        return next(v for k, v in self.features.items() if k != 'root')

    def mate_values(self, *args, **kwargs):
        self._count('matevalues')
        return {'mateValues': []}

    def variables(self, *args, **kwargs):
        self._count('variables')
        return []

    def assembly_mass(self, *args, **kwargs):
        self._count('mass')
        return json.loads((self.d / 'mass.json').read_text())

    def export_gltf(self, *args, **kwargs):
        self._count('export')
        self.pending = self.polls
        return {'id': 'T1', 'requestState': 'ACTIVE'}

    def translation(self, _):
        self._count('status')
        self.pending -= 1
        return {'id': 'T1', 'requestState': 'ACTIVE' if self.pending > 0 else 'DONE',
                'resultExternalDataIds': ['F1']}

    def external_data(self, *args, **kwargs):
        self._count('download')
        return (self.d / 'export' / 'assembly.glb').read_bytes()


def api_calls(work):
    """The whole robot in a handful of calls, and nothing at all when it has not changed."""
    fetch = load_tool('fetch-onshape')
    fetch.time.sleep = lambda seconds: None
    configured_feature = {'message': {'parameters': [
        {'message': {'expression': '#Piston_Angle + 10 deg'}}]}}
    check(not fetch.needs_variables([[configured_feature]], {'Piston_Angle'}),
          'a configured subassembly value avoids an unnecessary variables API call')
    check(fetch.needs_variables([[configured_feature]]),
          'an unresolved mate expression still fetches its variable')
    onshape_fixture.tank_robot(work / 'source')
    url = f'https://cad.onshape.com/documents/{onshape_fixture.DOC}/w/{onshape_fixture.MICRO}/e/{onshape_fixture.ELEMENT}'
    fake = FakeOnshape(work / 'source')
    record = fetch.fetch(url, work / 'fetched', client=fake, log=lambda text: None)
    print(f'  first fetch: {fake.calls} calls: {", ".join(fake.log)}')
    check(fake.calls <= 12, f'a whole robot is fetched in at most 12 API calls (took {fake.calls})')
    check(fake.log.count('export') == 1 and 'download' in fake.log,
          'every part\'s mesh and colour comes from one glTF export of the assembly')
    check('export/assembly.glb' in record.get('snapshot_sha256', {}),
          'the fetched geometry is recorded with a content hash for offline reuse')
    mates = FakeOnshape(work / 'source')
    mate_record = fetch.fetch(url, work / 'mates', client=mates, log=lambda text: None,
                              max_calls=5, mates_only=True)
    check(mates.calls == 4 and mates.log == ['assembly', 'features', 'features', 'matevalues'],
          f'local STEP mate snapshot costs four GET calls and no export (got {mates.log})')
    check(mate_record['geometry'] == 'none' and 'export/assembly.glb' not in mate_record['snapshot_sha256'],
          'mate-only snapshot records no geometry as verified')
    mate_again = FakeOnshape(work / 'source')
    fetch.fetch(url, work / 'mates', client=mate_again, log=lambda text: None, mates_only=True)
    check(mate_again.calls == 1, 'unchanged mate-only workspace snapshot costs one discovery call')
    mate_immutable_url = url.replace('/w/', '/m/')
    immutable_mates = FakeOnshape(work / 'source')
    fetch.fetch(mate_immutable_url, work / 'immutable-mates', client=immutable_mates,
                log=lambda text: None, mates_only=True)
    immutable_mates_again = FakeOnshape(work / 'source')
    fetch.fetch(mate_immutable_url, work / 'immutable-mates', client=immutable_mates_again,
                log=lambda text: None, mates_only=True)
    check(immutable_mates_again.calls == 0,
          'verified immutable mate-only snapshot costs no repeat API calls')
    mate_feature = work / 'immutable-mates' / 'features' / 'root.json'
    mate_feature.write_text(mate_feature.read_text() + '\n')
    tampered_mates = FakeOnshape(work / 'source')
    fetch.fetch(mate_immutable_url, work / 'immutable-mates', client=tampered_mates,
                log=lambda text: None, mates_only=True)
    check(tampered_mates.calls > 0, 'damaged mate metadata is fetched again')
    again = FakeOnshape(work / 'source')
    fetch.fetch(url, work / 'fetched', client=again, log=lambda text: None)
    check(again.calls == 1, 'fetching an unchanged robot again costs one call, to ask whether it changed')
    immutable_url = url.replace('/w/', '/m/')
    immutable_first = FakeOnshape(work / 'source')
    fetch.fetch(immutable_url, work / 'immutable', client=immutable_first, log=lambda text: None)
    immutable_again = FakeOnshape(work / 'source')
    fetch.fetch(immutable_url, work / 'immutable', client=immutable_again, log=lambda text: None)
    check(immutable_again.calls == 0,
          'an unchanged microversion reuses its verified snapshot without spending an API call')
    incomplete = work / 'immutable' / 'export' / 'assembly.glb'
    incomplete.write_bytes(incomplete.read_bytes() + b'changed')
    tampered_geometry = FakeOnshape(work / 'source')
    fetch.fetch(immutable_url, work / 'immutable', client=tampered_geometry, log=lambda text: None)
    check(tampered_geometry.calls > 0,
          'a damaged geometry file is re-fetched instead of trusted just because it exists')
    incomplete.unlink()
    missing_geometry = FakeOnshape(work / 'source')
    fetch.fetch(immutable_url, work / 'immutable', client=missing_geometry, log=lambda text: None)
    check(missing_geometry.calls > 0,
          'a missing mesh forces an immutable snapshot to be fetched again')
    other_url = url.replace(onshape_fixture.DOC, 'f' * 24)
    other_document = FakeOnshape(work / 'source')
    fetch.fetch(other_url, work / 'fetched', client=other_document, log=lambda text: None)
    check(other_document.calls > 1,
          'a different document cannot reuse an old snapshot even if its microversion string matches')
    capped = FakeOnshape(work / 'source')
    try:
        fetch.fetch(url, work / 'capped', client=capped, log=lambda text: None, max_calls=4)
        check(False, 'a fetch that would pass the call cap stops before spending past it')
    except fetch.BudgetExceeded:
        check(capped.calls == 1, 'a fetch that would pass the call cap stops before spending past it')
    converted = subprocess.run([sys.executable, str(TOOLS / 'onshape-assembly.py'), str(work / 'fetched'),
                                str(work / 'cad')], capture_output=True, text=True)
    check(converted.returncode == 0 and '37 of 37 parts' in converted.stdout and 'Y-up to Z-up' in converted.stdout,
          'the export is matched part by part to the assembly, and its up axis worked out from the mates')
    mates = json.loads((work / 'cad' / 'mates.json').read_text())
    check('shared by part volume' in (mates.get('mass_source') or ''),
          'without per-part mass calls, Onshape\'s total mass is shared out by part volume')


def tank_lift(work, simulator):
    result = importer(work, onshape_fixture.tank_robot, simulator)
    if not check(result.returncode == 0, 'the tank-lift robot imports with nothing told to it'):
        print(result.stdout[-3000:] + result.stderr[-2000:])
        return
    profile = json.loads((work / 'pkg' / 'robot.json').read_text())
    check(profile['drivetrain_type'] == 'tank' and len(profile['wheels']) == 6, 'six wheels on a tank base')
    left = [w for w in profile['wheels'] if w['x_m'] < 0]
    check(len(left) == 3 and all(w['drive_angle_deg'] == 90 for w in profile['wheels']),
          'three a side, every one rolling fore-aft')
    coupled = [w.get('coupled_to', -1) for w in profile['wheels']]
    check(coupled == [-1, 0, 0, -1, 3, 3], 'gear relations chain each side\'s wheels to its first wheel')
    drive = [m for m in profile['motors'] if m['assignment'].startswith('wheel')]
    check(sorted(m['assignment'] for m in drive) == ['wheel0'] * 3 + ['wheel3'] * 3 and
          {m['port'] for m in drive} == {1, 2, 3, 4, 5, 6}, 'the program\'s left and right groups drive their own side')
    bodies = {b['name']: b for b in profile['bodies']}
    check(set(bodies) == {'lift', 'claw_pivot', 'intake_roller'},
          'the lift, the claw and the intake roller are the moving bodies; the sprocket rides its mount')
    lift = bodies.get('lift', {})
    check(lift.get('joint') == 'slide' and abs(lift.get('max', 0) - .3556) < 1e-6,
          'the lift is a slide with the mate\'s 14 in of travel')
    check(abs(lift.get('output_per_motor_rev', 0) - .121894) < 1e-6,
          'the rack relation gives the lift its travel per motor turn')
    check(bodies.get('claw_pivot', {}).get('parent') == 'lift', 'the claw rides the lift, as mated')
    check(bodies.get('intake_roller', {}).get('hold') is False, 'the intake roller spins free, as its unlimited mate says')
    actions = {(a['action'], a['buttons'][0], a['value']) for a in profile['controls']['actions']}
    check({('lift', 'r1', 1), ('lift', 'r2', -1), ('claw_pivot', 'l1', 1), ('intake_roller', 'y', 1)} <= actions,
          'each mechanism takes its buttons from the program motor that matches it')
    report = (work / 'pkg' / 'IMPORT_REPORT.md').read_text()
    check('rack relation' in report and 'faces' in report, 'the report names what it had to judge')
    if simulator:
        check('imported. Drive it' in result.stdout, 'it drives forward and every mechanism reaches its travel and holds')


def four_bar(work, simulator):
    result = importer(work, lambda out: onshape_fixture.fourbar_robot(out, geometry='per-part'), simulator)
    if not check(result.returncode == 0, 'the four-bar robot imports with nothing told to it'):
        print(result.stdout[-3000:] + result.stderr[-2000:])
        return
    profile = json.loads((work / 'pkg' / 'robot.json').read_text())
    check(profile['drivetrain_type'] == 'tank' and len(profile['wheels']) == 4 and
          not any('coupled_to' in w for w in profile['wheels']), 'four independently driven wheels, one motor each')
    bodies = {b['name']: b for b in profile['bodies']}
    driven = [b for b in bodies.values() if b.get('command') and b.get('actuator') != 'pneumatic']
    check(len(driven) == 1 and driven[0]['min'] == -20 and driven[0]['max'] == 70,
          'one driven arm with the lower pivot\'s mate limits')
    followers = sorted((b.get('link_ratio'), b.get('linked_to')) for b in bodies.values() if b.get('linked_to'))
    check([r for r, _ in followers] == [-1, 1] and {n for _, n in followers} == {driven[0]['name']},
          'the loop becomes a second bar that follows 1:1 and a coupler that turns back to stay level')
    check(any(a['buttons'] == ['r1'] and a.get('value') == 1 for a in profile['controls']['actions']),
          'VEXcode\'s R1 raises the arm')
    clamp = [b for b in bodies.values() if b.get('actuator') == 'pneumatic']
    check(len(clamp) == 1 and clamp[0]['joint'] == 'hinge' and clamp[0]['max'] == 60,
          'the piston pinned into the clamp makes the clamp hinge a pneumatic body with its mate limits')
    check(len(clamp) == 1 and any(a['action'] == clamp[0]['command'] and a['buttons'] == ['a'] and a.get('toggle')
                                  for a in profile['controls']['actions']),
          'and the program\'s A toggle fires it')
    check(not any('ylinder' in b['name'] or 'rod' in b['name'].lower() for b in bodies.values()),
          'the barrel and rod ride the parts they are pinned to rather than becoming bodies')
    if simulator:
        check('imported. Drive it' in result.stdout, 'it drives and the arm reaches its travel and holds')


def main():
    simulator = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / 'build' / 'vex-sim-headless'
    simulator = simulator if simulator.exists() else None
    if simulator is None:
        print('note: no simulator binary; the physics checks are skipped')
    units()
    with tempfile.TemporaryDirectory(prefix='vexsim-onshape-client-') as client_dir:
        client_security(Path(client_dir))
        program_project(Path(client_dir) / 'project')
        export_archive(Path(client_dir) / 'geometry')
        portable_bundle(Path(client_dir) / 'bundle')
    program_parser()
    work = Path(tempfile.mkdtemp(prefix='vexsim-onshape-'))
    try:
        (work / 'calls').mkdir()
        api_calls(work / 'calls')
        (work / 'tank').mkdir()
        tank_lift(work / 'tank', simulator)
        (work / 'fourbar').mkdir()
        four_bar(work / 'fourbar', simulator)
        (work / 'custom').mkdir()
        custom_controls(work / 'custom', simulator)
    finally:
        shutil.rmtree(work, ignore_errors=True)
    if failures:
        print(f'\n{len(failures)} check(s) failed')
        return 1
    print('\nPASS the Onshape import, end to end')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
