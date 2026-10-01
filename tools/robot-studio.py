#!/usr/bin/env python3
"""Private localhost CAD uploader and robot library. No third-party web stack."""
import argparse
try:
    import cgi  # Python <=3.12 streams large multipart files to temporary storage.
except ImportError:
    cgi = None  # Python 3.13+: the stdlib email parser is used below.
import io
from email import policy
from email.parser import BytesParser
import json
import math
import os
from pathlib import Path, PurePosixPath
import re
import secrets
import shutil
import subprocess
import sys
import tempfile
import threading
import urllib.parse
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

ROOT = Path(__file__).resolve().parents[1]
LOCAL = ROOT / 'robots/local'
PAGE = ROOT / 'apps/robot-studio.html'
MAX_REQUEST = 250 * 1024 * 1024
MAX_CODE = 5 * 1024 * 1024
SOURCE_SUFFIXES = {'.c', '.cc', '.cpp', '.cxx', '.h', '.hh', '.hpp', '.hxx'}


def slug(name):
    value = re.sub(r'[^a-z0-9]+', '-', name.lower()).strip('-')[:40]
    if not value:
        raise ValueError('Name the robot using letters or numbers.')
    return value


def installed():
    result = []
    profiles = []
    if (ROOT / 'robots/1516X/local-assets').exists():
        profiles.append(('1516X', ROOT / 'robots/1516X/robot.json'))
    profiles.append(('example', ROOT / 'robots/example/robot.json'))
    if LOCAL.exists():
        profiles.extend((p.parent.name, p) for p in sorted(LOCAL.glob('*/robot.json')))
    for identifier, profile in profiles:
        try:
            document = json.loads(profile.read_text())
            report = profile.parent / 'IMPORT_REPORT.md'
            report_text = report.read_text() if report.exists() else ''
            warning = re.search(r'CAD geometry reaches ([0-9.]+) mm below the wheel contact plane',
                                report_text)
            result.append({'id': identifier, 'name': document.get('name', identifier),
                           'drive': document.get('drivetrain_type', 'unknown'),
                           'report': report.exists(),
                           'quick': 'mechanism_joints' in document.get('provisional', []),
                           'warning': (f'CAD part extends {warning.group(1)} mm below the wheels; '
                                       'inspect the report' if warning else '')})
        except (OSError, ValueError):
            continue
    return result


def robot_path(identifier):
    if identifier == 'example':
        path = ROOT / 'robots/example/robot.json'
    elif identifier == '1516X' and (ROOT / 'robots/1516X/local-assets').exists():
        path = ROOT / 'robots/1516X/robot.json'
    elif re.fullmatch(r'[a-z0-9-]{1,40}', identifier or ''):
        path = LOCAL / identifier / 'robot.json'
    else:
        raise ValueError('Unknown robot.')
    if not path.is_file():
        raise ValueError('Robot is not installed.')
    return path


def code_audits():
    directory = LOCAL / 'code-audits'
    if not directory.exists():
        return []
    return [{'id': package.name, 'name': package.name}
            for package in sorted(directory.iterdir())
            if package.is_dir() and re.fullmatch(r'[a-z0-9-]{1,40}', package.name)
            and (package / 'CODE_AUDIT.md').is_file()
            and (package / 'source').is_dir()]


def audited_source(identifier):
    if not re.fullmatch(r'[a-z0-9-]{1,40}', identifier or ''):
        raise ValueError('Choose a completed GitHub code audit.')
    source = LOCAL / 'code-audits' / identifier / 'source'
    if not source.is_dir() or not (source.parent / 'CODE_AUDIT.md').is_file():
        raise ValueError('The selected GitHub code audit is not ready.')
    return source


def project_name(filename):
    """Keep only sources inside src/include/lib; never trust browser path strings."""
    parts = PurePosixPath(str(filename).replace('\\', '/')).parts
    if any(part in ('', '.', '..') or part.startswith('.') for part in parts):
        raise ValueError('Project upload contains an unsafe path.')
    if len(parts) > 16 or any(len(part) > 100 for part in parts):
        raise ValueError('Project upload path is too long.')
    start = next((i for i, part in enumerate(parts) if part in ('src', 'include', 'lib')), None)
    if start is None:
        raise ValueError('Code files must be in src/, include/ or lib/.')
    relative = Path(*parts[start:])
    if relative.suffix.lower() not in SOURCE_SUFFIXES:
        raise ValueError('Only C/C++ project sources can be uploaded.')
    return relative


def copy_upload(item, target, cap):
    if not getattr(item, 'file', None):
        raise ValueError('Upload is missing a file.')
    target.parent.mkdir(parents=True, exist_ok=True)
    size = 0
    with target.open('xb') as output:
        while True:
            data = item.file.read(min(1 << 20, cap + 1 - size))
            if not data:
                break
            size += len(data)
            if size > cap:
                raise ValueError('Uploaded file exceeds its size limit.')
            output.write(data)
    if size == 0:
        raise ValueError('Uploaded file is empty.')
    return size


def manual_controls(left_text, right_text, cartridge, mechanisms_text,
                    layout='tank', x_ports=None, pneumatics_text='[]'):
    """Normalize user-facing port/button fields for the existing Onshape importer."""
    def ports(text):
        try:
            found = [int(part.strip()) for part in text.split(',') if part.strip()]
        except ValueError:
            raise ValueError('Motor ports must be numbers from 1 to 21, separated by commas.')
        if not found or any(port < 1 or port > 21 for port in found):
            raise ValueError('Each motor needs at least one V5 smart port from 1 to 21.')
        return found

    if cartridge not in ('red', 'green', 'blue'):
        raise ValueError('Choose a red, green or blue drive cartridge.')
    if layout == 'tank':
        motors = [
            {'name': 'left_drive', 'ports': ports(left_text), 'cartridge': cartridge, 'drive_side': 'left'},
            {'name': 'right_drive', 'ports': ports(right_text), 'cartridge': cartridge, 'drive_side': 'right'},
        ]
    elif layout == 'x_drive':
        x_ports = x_ports or {}
        motors = [{'name': 'drive_' + role, 'ports': ports(str(x_ports.get(role, ''))),
                   'cartridge': cartridge, 'drive_side': 'left' if 'left' in role else 'right',
                   'wheel': role}
                  for role in ('front_left', 'front_right', 'rear_left', 'rear_right')]
        if any(len(motor['ports']) != 1 for motor in motors):
            raise ValueError('Each X-drive wheel needs exactly one motor port.')
    else:
        raise ValueError('Choose tank or X-drive.')
    try:
        mechanisms = json.loads(mechanisms_text or '[]')
    except ValueError:
        raise ValueError('Mechanism controls are not valid.')
    if not isinstance(mechanisms, list) or len(mechanisms) > 16:
        raise ValueError('Use at most 16 mechanism motor groups.')
    buttons = {'a', 'b', 'x', 'y', 'l1', 'l2', 'r1', 'r2', 'up', 'down', 'left', 'right'}
    bindings = []
    names = {motor['name'] for motor in motors}
    for item in mechanisms:
        if not isinstance(item, dict):
            raise ValueError('Each mechanism needs a name, ports, cartridge and buttons.')
        name = str(item.get('name', '')).strip()
        if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]{0,39}', name) or name in names:
            raise ValueError('Mechanism names must be distinct letters/numbers/underscores.')
        names.add(name)
        colour = item.get('cartridge')
        if colour not in ('red', 'green', 'blue'):
            raise ValueError(f'{name}: choose a cartridge.')
        motors.append({'name': name, 'ports': ports(str(item.get('ports', ''))),
                       'cartridge': colour})
        for key, direction in (('positive', 1), ('negative', -1)):
            button = str(item.get(key, '')).strip().lower()
            if button:
                if button not in buttons:
                    raise ValueError(f'{name}: {button} is not a V5 mechanism button.')
                bindings.append({'motor': name, 'button': button, 'direction': direction})
        if not any(binding['motor'] == name for binding in bindings):
            raise ValueError(f'{name}: assign at least one controller button.')
    all_ports = [port for motor in motors for port in motor['ports']]
    if len(set(all_ports)) != len(all_ports):
        raise ValueError('A V5 smart port is assigned to more than one motor.')
    try:
        pneumatics = json.loads(pneumatics_text or '[]')
    except ValueError:
        raise ValueError('Pneumatic controls are not valid.')
    if not isinstance(pneumatics, list) or len(pneumatics) > 16:
        raise ValueError('Use at most 16 pneumatic outputs.')
    pistons, piston_bindings, three_wire = [], [], set()
    for item in pneumatics:
        if not isinstance(item, dict):
            raise ValueError('Each pneumatic output needs a name, 3-wire port and button.')
        name = str(item.get('name', '')).strip()
        port = str(item.get('port', '')).strip().upper()
        if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]{0,39}', name) or name in names:
            raise ValueError('Pneumatic names must be distinct from all motor names.')
        if port not in 'ABCDEFGH' or len(port) != 1 or port in three_wire:
            raise ValueError(f'{name}: choose an unused 3-wire port A–H.')
        names.add(name)
        three_wire.add(port)
        pistons.append({'name': name, 'port': port})
        for action in ('toggle', 'extend', 'retract'):
            button = str(item.get(action, '')).strip().lower()
            if button:
                if button not in buttons:
                    raise ValueError(f'{name}: {button} is not a V5 controller button.')
                piston_bindings.append({'piston': name, 'button': button,
                                         'action': action, 'on_press': action == 'toggle'})
        if not any(binding['piston'] == name for binding in piston_bindings):
            raise ValueError(f'{name}: assign a toggle, extend or retract button.')
    return {'schema_version': 1, 'reviewed': False, 'motors': motors,
            'bindings': bindings, 'axes': {'left_y': {'present': True},
                                           'right_x': {'present': True}},
            'drivetrain': {}, 'pistons': pistons, 'piston_bindings': piston_bindings}


class UploadedForm:
    def __init__(self, entries):
        self.list = entries

    def getfirst(self, name, default=''):
        return next((item.value for item in self.list if item.name == name and
                     item.filename is None), default)


class UploadedItem:
    def __init__(self, name, filename, value):
        self.name, self.filename, self.value = name, filename, value
        self.file = io.BytesIO(value) if filename else None


def parse_upload(stream, content_type, length):
    if cgi is not None:
        cgi.maxlen = MAX_REQUEST
        return cgi.FieldStorage(fp=stream, headers={'content-type': content_type,
                                                      'content-length': str(length)},
                                environ={'REQUEST_METHOD': 'POST',
                                         'CONTENT_TYPE': content_type,
                                         'CONTENT_LENGTH': str(length)},
                                keep_blank_values=True)
    # cgi was removed in Python 3.13. The fallback is bounded by MAX_REQUEST and
    # uses the maintained stdlib email parser, so new Python releases still work.
    raw = stream.read(length)
    envelope = ('MIME-Version: 1.0\r\nContent-Type: ' + content_type +
                '\r\n\r\n').encode() + raw
    message = BytesParser(policy=policy.default).parsebytes(envelope)
    if not message.is_multipart():
        raise ValueError('Invalid CAD upload form.')
    entries = []
    for part in message.iter_parts():
        name = part.get_param('name', header='content-disposition')
        filename = part.get_filename()
        payload = part.get_payload(decode=True)
        entries.append(UploadedItem(name, filename,
                                    payload if filename else payload.decode('utf-8')))
    return UploadedForm(entries)


class Jobs:
    def __init__(self):
        self.lock = threading.Lock()
        self.items = {}
        self.active = False

    def create(self, command, environment, destination, temporary, fallback=None,
               result_file=None, success_message='Robot is ready to drive.'):
        with self.lock:
            if self.active:
                raise ValueError('Another robot is being imported. Wait for it to finish.')
            identifier = secrets.token_urlsafe(12)
            self.items[identifier] = {'state': 'running', 'log': 'Preparing robot…\n',
                                      'robot': destination.name}
            self.active = True
        threading.Thread(target=self.run, args=(identifier, command, environment, temporary,
                                                 destination, fallback, result_file, success_message),
                         daemon=True).start()
        return identifier

    def run(self, identifier, command, environment, temporary, destination, fallback,
            result_file, success_message):
        def execute(task):
            try:
                process = subprocess.Popen(task, cwd=ROOT, env=environment, text=True,
                                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                           bufsize=1)
                for line in process.stdout:
                    with self.lock:
                        self.items[identifier]['log'] = (self.items[identifier]['log'] + line)[-60000:]
                return process.wait()
            except OSError as error:
                with self.lock:
                    self.items[identifier]['log'] += f'Unable to launch importer: {error}\n'
                return 1

        result = 1
        try:
            result = execute(command)
            if result and fallback:
                # A failed articulated import may have emitted a profile before
                # its physics proof rejected it. Never offer that file to drivers.
                (destination / 'robot.json').unlink(missing_ok=True)
                assembly = destination / 'cad/assembly.json'
                if assembly.exists():
                    with self.lock:
                        self.items[identifier]['log'] += ('\nThe articulated import needs review. '
                            'Building a rigid quick-drive robot from its CAD render so you can practice now.\n')
                    fallback_command, fallback_destination = fallback
                    result = execute(fallback_command)
                    if result == 0:
                        with self.lock:
                            self.items[identifier]['robot'] = fallback_destination.name
            if result == 0:
                ready = result_file or (LOCAL / self.items[identifier]['robot'] / 'robot.json')
                if not ready.is_file():
                    result = 1
                    with self.lock:
                        self.items[identifier]['log'] += 'Importer exited without its expected result.\n'
        finally:
            shutil.rmtree(temporary, ignore_errors=True)
            with self.lock:
                self.items[identifier]['state'] = 'ready' if result == 0 else 'failed'
                self.items[identifier]['log'] += (success_message + '\n' if result == 0 else
                                                   'Import stopped. Check the message above.\n')
                self.active = False

    def status(self, identifier):
        with self.lock:
            job = self.items.get(identifier)
            if not job:
                raise ValueError('Import job not found.')
            return dict(job)


JOBS = Jobs()


class Handler(BaseHTTPRequestHandler):
    server_version = 'VEXRobotStudio/1'

    def log_message(self, _format, *_args):
        # Never log request bodies, keys, local paths or Onshape URLs.
        pass

    def send(self, code, data, kind='application/json; charset=utf-8'):
        body = json.dumps(data).encode() if kind.startswith('application/json') else data.encode()
        self.send_response(code)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Content-Security-Policy', "default-src 'self'; script-src 'self' 'unsafe-inline'; style-src 'self' 'unsafe-inline'; connect-src 'self'; img-src 'self' data:; frame-ancestors 'none'")
        self.end_headers()
        self.wfile.write(body)

    def authorized(self):
        if self.headers.get('X-Studio-Token') != self.server.token:
            self.send(403, {'error': 'Studio session token is missing.'})
            return False
        return True

    def do_GET(self):
        request = urllib.parse.urlsplit(self.path)
        if request.path == '/':
            page = PAGE.read_text().replace('__STUDIO_TOKEN__', json.dumps(self.server.token))
            self.send(200, page, 'text/html; charset=utf-8')
            return
        if not self.authorized():
            return
        query = urllib.parse.parse_qs(request.query)
        try:
            if request.path == '/api/robots':
                self.send(200, {'robots': installed()})
            elif request.path == '/api/code-audits':
                self.send(200, {'audits': code_audits()})
            elif request.path == '/api/status':
                self.send(200, JOBS.status(query.get('id', [''])[0]))
            elif request.path == '/api/report':
                profile = robot_path(query.get('id', [''])[0])
                path = profile.parent / 'IMPORT_REPORT.md'
                self.send(200, {'report': path.read_text() if path.exists() else
                                'No import report for this robot.'})
            elif request.path == '/api/code-report':
                identifier = query.get('id', [''])[0]
                if not re.fullmatch(r'[a-z0-9-]{1,40}', identifier):
                    raise ValueError('Unknown code audit.')
                report = LOCAL / 'code-audits' / identifier / 'CODE_AUDIT.md'
                if not report.is_file():
                    raise ValueError('Code audit is not ready.')
                self.send(200, {'report': report.read_text()})
            else:
                self.send(404, {'error': 'Page not found.'})
        except (OSError, ValueError) as error:
            self.send(400, {'error': str(error)})

    def do_POST(self):
        if not self.authorized():
            return
        try:
            length = int(self.headers.get('Content-Length', '-1'))
            if length < 0 or length > MAX_REQUEST:
                raise ValueError('Upload must be at most 250 MB.')
            if self.path == '/api/import':
                if not self.headers.get('Content-Type', '').startswith('multipart/form-data'):
                    raise ValueError('Import must use a file-upload form.')
                form = parse_upload(self.rfile, self.headers['Content-Type'], length)
                self.import_robot(form)
                return
            if length > 4096 or not self.headers.get('Content-Type', '').startswith('application/json'):
                raise ValueError('Expected a small JSON request.')
            data = json.loads(self.rfile.read(length))
            if self.path == '/api/drive':
                profile = robot_path(data.get('id'))
                subprocess.Popen([str(ROOT / 'build/vex-sim'), str(profile)], cwd=ROOT,
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                self.send(200, {'message': 'Simulator opened.'})
            elif self.path == '/api/code-audit':
                name = str(data.get('name', '')).strip()
                identifier = slug(name)
                url = str(data.get('url', '')).strip()
                if not re.fullmatch(r'https://github\.com/[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+(?:\.git)?/?', url):
                    raise ValueError('Paste a public GitHub repository URL.')
                directory = LOCAL / 'code-audits'
                directory.mkdir(parents=True, exist_ok=True)
                destination = directory / identifier
                if destination.exists():
                    raise ValueError('This code audit name already exists. Choose another name.')
                temporary = Path(tempfile.mkdtemp(prefix='.studio-code-', dir=directory))
                command = [sys.executable, str(ROOT / 'tools/audit-code-repo.py'),
                           url, str(destination)]
                try:
                    job = JOBS.create(command, os.environ.copy(), destination, temporary,
                                      result_file=destination / 'CODE_AUDIT.md',
                                      success_message='Code audit is ready to review.')
                except Exception:
                    shutil.rmtree(temporary, ignore_errors=True)
                    raise
                self.send(202, {'job': job, 'id': identifier})
            else:
                self.send(404, {'error': 'Unknown action.'})
        except (OSError, ValueError, TypeError, KeyError) as error:
            self.send(400, {'error': str(error)})

    def import_robot(self, form):
        def field(key):
            return str(form.getfirst(key, '')).strip()
        name = field('name')
        identifier = slug(name)
        destination = LOCAL / identifier
        source = field('source')
        if source not in ('step', 'onshape'):
            raise ValueError('Choose STEP or Onshape CAD.')
        if destination.exists() and (source == 'step' or (destination / 'robot.json').exists()):
            raise ValueError('That robot name already exists. Choose another name.')
        if JOBS.active:
            raise ValueError('Another robot is being imported. Wait for it to finish.')
        LOCAL.mkdir(parents=True, exist_ok=True)
        temporary = Path(tempfile.mkdtemp(prefix='.studio-upload-', dir=LOCAL))
        command = None
        environment = os.environ.copy()
        environment.pop('__PYVENV_LAUNCHER__', None)
        try:
            if source == 'step':
                items = [item for item in form.list or [] if item.name == 'cad' and item.filename]
                if len(items) != 1 or Path(items[0].filename).suffix.lower() not in ('.step', '.stp'):
                    raise ValueError('Upload one .step or .stp CAD file.')
                cad = temporary / ('robot' + Path(items[0].filename).suffix.lower())
                copy_upload(items[0], cad, 220 * 1024 * 1024)
                command = [sys.executable, str(ROOT / 'tools/quick-step.py'), str(destination),
                           '--cad', str(cad), '--name', name, '--drive', field('drive'),
                           '--forward', field('forward'), '--wheel-radius-mm', field('radius'),
                           '--mass-kg', field('mass'), '--cartridge', field('cartridge'),
                           '--external-ratio', field('ratio'), '--wheel-tread', field('tread')]
            else:
                url = field('url')
                if not url.startswith('https://') or '/documents/' not in url or '/e/' not in url:
                    raise ValueError('Paste an Onshape assembly-tab URL.')
                access, secret = field('access'), field('secret')
                if not access or not secret:
                    raise ValueError('Enter both read-only Onshape API keys for this session.')
                environment['ONSHAPE_ACCESS_KEY'] = access
                environment['ONSHAPE_SECRET_KEY'] = secret
                command = [sys.executable, str(ROOT / 'tools/import-onshape.py'), str(destination),
                           '--url', url, '--field', str(ROOT / 'robots/1516X/field.json'),
                           '--robot-name', name]
                for field_name, option in (('measured_mass', '--mass-kg'),
                                           ('drive_ratio', '--external-ratio')):
                    value = field(field_name)
                    if value:
                        try:
                            number = float(value)
                        except ValueError:
                            raise ValueError(f'{field_name} must be a number.')
                        if not math.isfinite(number):
                            raise ValueError(f'{field_name} must be a finite number.')
                        lower, upper = (1, 30) if field_name == 'measured_mass' else (0.1, 20)
                        if not lower <= number <= upper:
                            raise ValueError(f'{field_name} must be between {lower} and {upper}.')
                        command += [option, value]
                programs = [item for item in form.list or [] if item.name == 'program' and item.filename]
                if len(programs) > 300:
                    raise ValueError('Code upload exceeds 300 files.')
                total = 0
                for item in programs:
                    relative = project_name(item.filename)
                    target = temporary / 'project' / relative
                    total += copy_upload(item, target, MAX_CODE - total)
                if programs:
                    command += ['--program-root', str(temporary / 'project')]
                code_audit = field('code_audit')
                if code_audit:
                    if programs:
                        raise ValueError('Choose either a code folder upload or a saved GitHub audit.')
                    command += ['--program-root', str(audited_source(code_audit))]
                controls = [item for item in form.list or [] if item.name == 'controls' and item.filename]
                if controls:
                    if len(controls) != 1 or Path(controls[0].filename).suffix.lower() != '.json':
                        raise ValueError('Choose one JSON controls file.')
                    target = temporary / 'controls.json'
                    copy_upload(controls[0], target, 256 * 1024)
                    command += ['--controls-file', str(target)]
                manual = field('manual') == 'yes'
                if manual:
                    mapping = manual_controls(field('left_ports'), field('right_ports'),
                                              field('drive_cartridge'), field('mechanisms'),
                                              field('manual_drive'),
                                              {role: field('x_' + role) for role in
                                               ('front_left', 'front_right', 'rear_left', 'rear_right')},
                                              field('pneumatics'))
                    target = temporary / 'manual-controls.json'
                    target.write_text(json.dumps(mapping, indent=2) + '\n')
                    # Explicit manual settings override inferred code mappings.
                    command = [value for index, value in enumerate(command)
                               if not (value == '--controls-file' or
                                       (index > 0 and command[index - 1] == '--controls-file'))]
                    command += ['--controls-file', str(target)]
                if not programs and not code_audit and not controls and not manual:
                    raise ValueError('Upload robot code, select a GitHub audit, provide controls JSON, or use manual setup.')
            fallback = None
            if source == 'onshape':
                candidate = LOCAL / (destination.name + '-quick')
                number = 2
                while candidate.exists():
                    candidate = LOCAL / (destination.name + f'-quick-{number}')
                    number += 1
                fallback = ([sys.executable, str(ROOT / 'tools/quick-step.py'), str(candidate),
                             '--assembly', str(destination / 'cad/assembly.json'),
                             '--name', name + ' (quick drive)', '--drive', field('drive'),
                             '--forward', field('forward'), '--wheel-radius-mm', field('radius'),
                             '--mass-kg', field('mass'), '--cartridge', field('cartridge'),
                             '--external-ratio', field('ratio')], candidate)
            identifier = JOBS.create(command, environment, destination, temporary, fallback)
            self.send(202, {'job': identifier})
        except Exception:
            shutil.rmtree(temporary, ignore_errors=True)
            raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--no-browser', action='store_true', help='print local URL without opening a browser')
    parser.add_argument('--port', type=int, default=0)
    args = parser.parse_args()
    server = ThreadingHTTPServer(('127.0.0.1', args.port), Handler)
    server.token = secrets.token_urlsafe(32)
    url = f'http://127.0.0.1:{server.server_port}/'
    print(f'Robot Studio: {url}', flush=True)
    if not args.no_browser:
        webbrowser.open_new_tab(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == '__main__':
    main()
