#!/usr/bin/env python3
"""Fetch a public GitHub robot project or inspect a local one; never execute its code.

Writes a bounded source snapshot, a controls proposal, and an honest compatibility
report. A native autonomous plug-in must still be written and built explicitly.
"""
import argparse
import importlib.util
import json
import os
from pathlib import Path
import re
import shutil
import stat
import subprocess
import sys
import tempfile
import urllib.parse
import zipfile

ROOT = Path(__file__).resolve().parents[1]
SOURCE_SUFFIXES = {'.c', '.cc', '.cpp', '.cxx', '.h', '.hh', '.hpp', '.hxx'}
MAX_ARCHIVE = 32 * 1024 * 1024
MAX_SOURCE = 2 * 1024 * 1024
MAX_TOTAL = 32 * 1024 * 1024
MAX_FILES = 2500
GITHUB = re.compile(r'https://github\.com/([A-Za-z0-9_.-]+)/([A-Za-z0-9_.-]+?)(?:\.git)?/?$')


def github_identity(url):
    parsed = urllib.parse.urlsplit(url)
    if parsed.scheme != 'https' or parsed.username or parsed.password or parsed.query or parsed.fragment:
        raise ValueError('Use a public https://github.com/OWNER/REPO URL without credentials.')
    match = GITHUB.fullmatch(url)
    if not match or match.group(1) in ('.', '..') or match.group(2) in ('.', '..'):
        raise ValueError('Use a public https://github.com/OWNER/REPO URL.')
    return match.group(1), match.group(2)


def github_snapshot(url, target):
    owner, repo = github_identity(url)
    remote = f'https://github.com/{owner}/{repo}.git'
    result = subprocess.run(['git', '-c', 'credential.helper=', 'ls-remote', remote, 'HEAD'],
                            text=True, capture_output=True, timeout=25,
                            env={**os.environ, 'GIT_TERMINAL_PROMPT': '0'})
    if result.returncode or not re.fullmatch(r'[a-f0-9]{40}', result.stdout.split()[0] if result.stdout.split() else ''):
        raise ValueError('Could not read the public repository HEAD; use a local checkout for private code.')
    revision = result.stdout.split()[0]
    address = f'https://codeload.github.com/{owner}/{repo}/zip/{revision}'
    archive = target / 'snapshot.zip'
    # macOS curl uses the system certificate store. Python.org Python may lack
    # its own CA bundle even while the repository is perfectly reachable.
    command = ['curl', '--fail', '--location', '--silent', '--show-error',
               '--proto', '=https', '--proto-redir', '=https', '--max-time', '60', address]
    with subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE) as process, archive.open('wb') as output:
        length = 0
        while chunk := process.stdout.read(1 << 20):
            length += len(chunk)
            if length > MAX_ARCHIVE:
                process.kill()
                process.communicate()
                raise ValueError('Repository archive exceeds the 32 MB import limit.')
            output.write(chunk)
        error = process.stderr.read().decode(errors='replace').strip()
        if process.wait() != 0:
            raise ValueError(f'Could not download the public GitHub archive: {error}')
    return archive, revision


def safe_name(path):
    parts = path.parts
    if len(parts) > 16 or not parts or any(part in ('', '.', '..') or part.startswith('.') or len(part) > 100 for part in parts):
        return False
    if any(part.lower() in ('firmware', 'build', '.deps', '__pycache__') for part in parts):
        return False
    if parts[0] in ('src', 'include', 'lib', 'custom', 'vex'):
        return True
    return len(parts) == 1 and (parts[0] in ('project.pros', 'Makefile', 'makefile', 'common.mk',
                                             'README.md', 'LICENSE', 'LICENSE.md') or
                                path.suffix.lower() == '.v5code')


def is_code(path):
    return path.suffix.lower() in SOURCE_SUFFIXES and path.parts[0] in ('src', 'include', 'lib', 'custom')


def collect(source, target):
    """Copy only ordinary C/C++ source files, enforcing limits before writing."""
    count = total = 0
    picked = []
    for path in sorted(source.rglob('*')):
        if path.is_symlink() or not path.is_file():
            continue
        relative = path.relative_to(source)
        if not safe_name(relative):
            continue
        size = path.stat().st_size
        if size > MAX_SOURCE or total + size > MAX_TOTAL or count >= MAX_FILES:
            raise ValueError('Robot source exceeds 2500 files, 2 MB per file or 32 MB total.')
        destination = target / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(path, destination)
        if is_code(relative):
            picked.append(destination)
        count += 1
        total += size
    if not picked:
        raise ValueError('No C/C++ files found under src/, include/, lib/ or custom/.')
    return picked


def collect_zip(archive, target):
    picked = []
    total = count = 0
    with zipfile.ZipFile(archive) as contents:
        for entry in contents.infolist():
            if entry.is_dir() or not entry.filename or entry.flag_bits & 1:
                continue
            # GitHub's archive has one top-level repo-revision directory.
            raw = Path(entry.filename)
            if len(raw.parts) < 2:
                continue
            relative = Path(*raw.parts[1:])
            mode = entry.external_attr >> 16
            if stat.S_ISLNK(mode) or not safe_name(relative):
                continue
            if entry.file_size > MAX_SOURCE or total + entry.file_size > MAX_TOTAL or count >= MAX_FILES:
                raise ValueError('Robot source exceeds 2500 files, 2 MB per file or 32 MB total.')
            data = contents.read(entry)
            if len(data) != entry.file_size:
                raise ValueError('Repository archive contains an invalid source size.')
            destination = target / relative
            destination.parent.mkdir(parents=True, exist_ok=True)
            destination.write_bytes(data)
            if is_code(relative):
                picked.append(destination)
            total += len(data)
            count += 1
    if not picked:
        raise ValueError('No C/C++ files found under src/, include/, lib/ or custom/.')
    return picked


def control_sources(files, snapshot):
    """Keep the regex parser bounded and prioritize team entry points over SDKs."""
    ranked = []
    for path in files:
        relative = path.relative_to(snapshot)
        parts = [part.lower() for part in relative.parts]
        name = parts[-1]
        if any(part in ('eigen', 'pros', 'liblvgl', 'lvgl') for part in parts):
            continue
        score = 0
        if parts[0] == 'src' and len(parts) == 2:
            score += 100
        if name in ('main.cpp', 'main.c', 'robot.cpp', 'robot-config.cpp'):
            score += 90
        if any(word in name for word in ('opcontrol', 'auton', 'motor', 'drive', 'robot', 'config')):
            score += 40
        if parts[0] == 'include' and len(parts) == 2:
            score += 20
        if score:
            ranked.append((-score, str(relative), path))
    selected, total = [], 0
    for _, _, path in sorted(ranked):
        size = path.stat().st_size
        if len(selected) >= 80 or total + size > 384 * 1024:
            continue
        selected.append(path)
        total += size
    return selected


def analyse(files, destination, origin, revision, report_destination=None):
    run_source = (report_destination or destination) / 'source'
    spec = importlib.util.spec_from_file_location('opcontrol_parser', ROOT / 'tools/parse-opcontrol.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    parsed = control_sources(files, destination / 'source')
    text = '\n'.join(path.read_text(errors='replace') for path in parsed)
    proposal = module.parse(text)
    (destination / 'controls-proposal.json').write_text(json.dumps(proposal, indent=2) + '\n')
    libraries = [name for name, pattern in (
        ('PROS', r'\bpros\s*::|["<]pros/'), ('LemLib', r'\blemlib\s*::|["<]lemlib/'),
        ('VEXcode', r'\bvex\s*::|["<]vex\.h[">]'), ('EZ-Template', r'\bez\s*::|["<]EZ-Template/'))
                 if re.search(pattern, text, re.I)]
    entry = [str(path.relative_to(destination / 'source')) for path in files
             if path.relative_to(destination / 'source').parts[0] == 'src'
             and path.suffix.lower() in ('.c', '.cc', '.cpp', '.cxx')
             and not any(part.lower() in ('pros', 'eigen', 'lvgl', 'liblvgl')
                         for part in path.parts)
             and re.search(r'\b(?:void|int)\s+autonomous\s*\([^;{}]*\)\s*\{',
                           path.read_text(errors='replace'))]
    if any('hololib' in part.lower() for path in files for part in path.parts):
        libraries.append('HoloLib')
    drive = proposal.get('drivetrain') or {}
    lines = [f'# Robot code audit: {origin}', '', f'Source revision: `{revision}`.' if revision else 'Source: local folder.',
             f'Saved a bounded project snapshot with {len(files)} C/C++ files; build headers and metadata are retained.',
             f'Parsed {len(parsed)} likely control files (at most 80 / 384 KB); bundled libraries are retained, not inferred.',
             'This import only reads source. It does not build or execute repository code.', '',
             '## What was found', '',
             f'- Libraries: {", ".join(libraries) if libraries else "none recognized"}',
             f'- `autonomous()` found in: {", ".join(entry) if entry else "no scanned source file"}',
             f'- Motor declarations: {len(proposal["motors"])}',
             f'- Button bindings: {len(proposal["bindings"])}',
             f'- Drivetrain declaration: {drive.get("source", "not recognized")}', '',
             '## Review before driving', '',
             'The generated `controls-proposal.json` is unreviewed. Verify ports, motor reversal,',
             'cartridges, external gearing, drivetrain type, mechanism mapping and CAD joints.',
             'The source parser cannot prove that an inferred binding matches the real robot.',
             'Read the original files if important declarations live outside the selected control files.', '']
    if proposal['problems']:
        lines += ['Parser questions:', ''] + [f'- {problem}' for problem in proposal['problems']] + ['']
    lines += ['## Run this team’s autonomous code', '',
              'Source audit never compiles or executes downloaded code. Build and Run is a separate action.', '']
    if (destination / 'source/project.pros').is_file():
        lines += ['This is a PROS project. The simulator now has a limited virtual-PROS',
                  'autonomous path. To try the original source against your reviewed robot profile:', '',
                  '```sh', './sim pros-run --headless robots/YOUR_ROBOT/robot.json ' + str(run_source),
                  './sim pros-run robots/YOUR_ROBOT/robot.json ' + str(run_source),
                  '```', '',
                  'The first command tests without graphics; the second opens the simulator.',
                  'PROS device coverage is currently limited; HoloLib, LemLib and EZ-Template may',
                  'fail to build until their called APIs are implemented. Read the named compiler',
                  'error rather than assuming a parsed control map makes a library runnable.',
                  'See `docs/PROS_COMPATIBILITY.md` for the exact supported calls.', '']
    elif list((destination / 'source').glob('*.v5code')):
        lines += ['This is a VEXcode project. The simulator has a limited virtual-VEXcode',
                  'autonomous path. Try its original source with your reviewed robot profile:', '',
                  '```sh', './sim vex-run --headless robots/YOUR_ROBOT/robot.json ' + str(run_source),
                  './sim vex-run robots/YOUR_ROBOT/robot.json ' + str(run_source),
                  '```', '',
                  'JAR needs configured drive motors before it can move. RW’s default route',
                  'uses threads and sensors outside the current subset. The build or runtime',
                  'will report unsupported calls; do not treat an audit as compatibility proof.',
                  'See `docs/VEXCODE_COMPATIBILITY.md` for exact coverage.', '']
    else:
        lines += ['No `project.pros` or `.v5code` project was found. Portable C++ controllers',
                  'can use the tested native adapter path:', '',
                  '```sh', './sim code-run --headless robots/YOUR_ROBOT/robot.json PATH/TO/adapter.cpp',
                  '```', '',
                  'See `docs/CUSTOM_AUTONOMOUS_CODE.md` and the working adapter in',
                  '`tests/fixtures/sample_auton_plugin.cpp`.', '']
    lines += ['Building team code runs native C++ with your Mac user permissions; only run',
              'source you trust. The simulator never executes a GitHub checkout merely',
              'because it was audited.', '']
    (destination / 'CODE_AUDIT.md').write_text('\n'.join(lines))
    return proposal


def import_code(source, destination):
    destination = destination.resolve()
    if destination.exists():
        raise ValueError(f'Destination already exists: {destination}')
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='.code-audit-', dir=destination.parent) as temp:
        work = Path(temp)
        snapshot = work / 'source'
        snapshot.mkdir()
        if str(source).startswith('https://'):
            archive, revision = github_snapshot(str(source), work)
            files = collect_zip(archive, snapshot)
        else:
            local = Path(source).resolve(strict=True)
            if not local.is_dir():
                raise ValueError('Local source must be a directory.')
            revision = ''
            files = collect(local, snapshot)
        analyse(files, work, str(source), revision, destination)
        work.rename(destination)
    return destination


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', help='public GitHub URL or local robot-code folder')
    parser.add_argument('destination', type=Path, help='new directory for source and audit')
    args = parser.parse_args()
    try:
        destination = import_code(args.source, args.destination)
    except (ValueError, OSError, subprocess.TimeoutExpired, zipfile.BadZipFile) as error:
        parser.exit(1, f'Code audit: {error}\n')
    print(f'Code audit ready: {destination / "CODE_AUDIT.md"}')


if __name__ == '__main__':
    main()
