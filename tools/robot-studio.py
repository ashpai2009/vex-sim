#!/usr/bin/env python3
"""Private localhost CAD uploader and robot library. No third-party web stack."""
import argparse
import cgi
import json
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
            result.append({'id': identifier, 'name': document.get('name', identifier),
                           'drive': document.get('drivetrain_type', 'unknown'),
                           'report': (profile.parent / 'IMPORT_REPORT.md').exists(),
                           'quick': 'mechanism_joints' in document.get('provisional', [])})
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


class Jobs:
    def __init__(self):
        self.lock = threading.Lock()
        self.items = {}
        self.active = False

    def create(self, command, environment, destination, temporary):
        with self.lock:
            if self.active:
                raise ValueError('Another robot is being imported. Wait for it to finish.')
            identifier = secrets.token_urlsafe(12)
            self.items[identifier] = {'state': 'running', 'log': 'Preparing robot…\n',
                                      'robot': destination.name}
            self.active = True
        threading.Thread(target=self.run, args=(identifier, command, environment, temporary),
                         daemon=True).start()
        return identifier

    def run(self, identifier, command, environment, temporary):
        result = 1
        try:
            process = subprocess.Popen(command, cwd=ROOT, env=environment, text=True,
                                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                       bufsize=1)
            for line in process.stdout:
                with self.lock:
                    self.items[identifier]['log'] = (self.items[identifier]['log'] + line)[-60000:]
            result = process.wait()
        except OSError as error:
            with self.lock:
                self.items[identifier]['log'] += f'Unable to launch importer: {error}\n'
        finally:
            shutil.rmtree(temporary, ignore_errors=True)
            with self.lock:
                self.items[identifier]['state'] = 'ready' if result == 0 else 'failed'
                self.items[identifier]['log'] += ('Robot is ready to drive.\n' if result == 0 else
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
            elif request.path == '/api/status':
                self.send(200, JOBS.status(query.get('id', [''])[0]))
            elif request.path == '/api/report':
                profile = robot_path(query.get('id', [''])[0])
                path = profile.parent / 'IMPORT_REPORT.md'
                self.send(200, {'report': path.read_text() if path.exists() else
                                'No import report for this robot.'})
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
                cgi.maxlen = MAX_REQUEST
                form = cgi.FieldStorage(fp=self.rfile, headers=self.headers,
                                        environ={'REQUEST_METHOD': 'POST',
                                                 'CONTENT_TYPE': self.headers['Content-Type'],
                                                 'CONTENT_LENGTH': str(length)},
                                        keep_blank_values=True)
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
                           '--external-ratio', field('ratio')]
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
                           '--url', url, '--field', str(ROOT / 'robots/1516X/field.json')]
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
                controls = [item for item in form.list or [] if item.name == 'controls' and item.filename]
                if controls:
                    if len(controls) != 1 or Path(controls[0].filename).suffix.lower() != '.json':
                        raise ValueError('Choose one JSON controls file.')
                    target = temporary / 'controls.json'
                    copy_upload(controls[0], target, 256 * 1024)
                    command += ['--controls-file', str(target)]
                if not programs and not controls:
                    raise ValueError('Upload the robot code folder or controls JSON to map motors and buttons.')
            identifier = JOBS.create(command, environment, destination, temporary)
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
