#!/usr/bin/env python3
"""Build original PROS C++ sources for the simulator's virtual V5 devices.

Each source file is compiled to its own cached object beside the output, in
parallel, and the program is linked only when an object changed. An object is
reused only when its compile command and the content of every file the
compiler read for it (team source and headers, the SDK facade and the
generated port map) are unchanged, so a profile edit that does not change the
port/device map rebuilds nothing. Progress lines start with "[vexsim-build]"
so the simulator can show the current stage.
"""
import argparse
import concurrent.futures
import fcntl
import hashlib
import json
import os
import re
from pathlib import Path
import shutil
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
# Bump when the cache layout or the meaning of a cached object changes.
CACHE_VERSION = 1
started = time.monotonic()


def report(stage, detail=''):
    print(f'[vexsim-build] {stage} {time.monotonic() - started:.2f}s {detail}'.rstrip(), flush=True)


def port_map(profile):
    ports = [''] * 22
    wheels = [-1] * 22
    reversed_ports = [False] * 22
    rpm = [0] * 22
    # A motor is assigned to a body by the body's name, but the simulator moves a body
    # by its command (Simulation actions, external_auton.cpp). The two differ when a
    # team calls its "roller" body's command "intake", so the port map carries the
    # command: one identifier from the program's port to the joint it drives.
    command_of = {body['name']: body['command'] for body in profile.get('bodies', [])
                  if body.get('name') and body.get('command')}
    for motor in profile.get('motors', []):
        port = motor['port']
        assignment = motor['assignment']
        # An unassigned port ("port": null) still drives the simulation, but no
        # team program can address it, so it has no place in the port map.
        if port is None:
            continue
        if not isinstance(port, int) or not 1 <= port <= 21 or ports[port]:
            raise ValueError(f'port {port} must be unique and in 1..21')
        if len(command_of.get(assignment, assignment).encode()) >= 48:
            raise ValueError(f'assignment name is too long: {assignment}')
        ports[port] = command_of.get(assignment, assignment)
        reversed_ports[port] = bool(motor.get('reversed', False))
        rpm[port] = int(motor.get('cartridge_rpm', profile.get('free_speed_rpm', 200)))
        if assignment.startswith('wheel') and assignment[5:].isdigit():
            wheels[port] = int(assignment[5:])
    # The 1516X-style built-in mechanisms answer to these names; an imported
    # body with the same command name (an Onshape "lift") is driven as a body.
    body_commands = {body.get('command', body.get('name')) for body in profile.get('bodies', [])}
    builtin = [name in ('lift', 'claw', 'intake', 'gripper', 'toggle_roller') and name not in body_commands
               for name in ports]
    # Rotation sensors on ideal tracking wheels (sensors.rotation, validated by the
    # simulator): position in the chassis frame, rolling direction, diameter.
    rotation = {'x': [0.0] * 22, 'y': [0.0] * 22, 'angle': [0.0] * 22, 'diameter': [0.0] * 22}
    for sensor in profile.get('sensors', {}).get('rotation', []):
        port = sensor['port']
        if not isinstance(port, int) or not 1 <= port <= 21 or ports[port] or rotation['diameter'][port]:
            raise ValueError(f'rotation sensor port {port} must be unique and in 1..21')
        rotation['x'][port] = float(sensor['x_m'])
        rotation['y'][port] = float(sensor['y_m'])
        rotation['angle'][port] = float(sensor.get('angle_deg', 90))
        rotation['diameter'][port] = float(sensor['diameter_m'])
    # Pistons team code reaches through a 3-wire port: index 1..8 is A..H, the value
    # the piston body's command. A port no body claims stays empty, and the runtime
    # refuses a set_value there rather than pretending a solenoid fired.
    adi = [''] * 9
    for body in profile.get('bodies', []):
        port = body.get('adi_port')
        if port:
            if body.get('actuator') != 'pneumatic' or not body.get('command'):
                raise ValueError(f'adi_port on {body.get("name")} needs a pneumatic body with a command')
            index = ord(port.upper()) - ord('A') + 1
            if not 1 <= index <= 8 or adi[index]:
                raise ValueError(f'3-wire port {port} must be unique and A..H')
            if len(body['command'].encode()) >= 48:
                raise ValueError(f'piston command is too long: {body["command"]}')
            adi[index] = body['command']
    imu = profile.get('sensors', {}).get('imu', {})
    imu_port = imu.get('port', -1) if imu.get('enabled') else -1
    imu_calibrate_s = float(imu.get('calibrate_s', 0)) if imu.get('enabled') else 0.0
    return ('#pragma once\nnamespace vexsim_pros_config {\n'
            + 'inline constexpr int port_wheel[22]={' + ','.join(map(str, wheels)) + '};\n'
            + 'inline constexpr const char* port_assignment[22]={'
            + ','.join(json.dumps(port) for port in ports) + '};\n'
            + 'inline constexpr bool port_reversed[22]={' + ','.join('true' if value else 'false' for value in reversed_ports) + '};\n'
            + 'inline constexpr int port_rpm[22]={' + ','.join(map(str, rpm)) + '};\n'
            + 'inline constexpr bool port_builtin[22]={' + ','.join('true' if value else 'false' for value in builtin) + '};\n'
            + 'inline constexpr const char* adi_assignment[9]={' + ','.join(json.dumps(name) for name in adi) + '};\n'
            + f'inline constexpr int imu_port={imu_port};\n'
            + f'inline constexpr double imu_calibrate_s={imu_calibrate_s!r};\n'
            + ''.join(f'inline constexpr double rotation_{key}{"_deg" if key == "angle" else "_m"}[22]={{' + ','.join(map(repr, values)) + '};\n'
                      for key, values in rotation.items())
            + '}\n')


# The PROS 4 kernel template's include/main.h, without its commented-out lines.
PROS_TEMPLATE_MAIN_H = '''#ifndef _PROS_MAIN_H_
#define _PROS_MAIN_H_
// Stand-in written by vex-sim for a PROS source file supplied without its project:
// the PROS 4 template main.h. A team's own main.h may include more.
#define PROS_USE_SIMPLE_NAMES
#define PROS_USE_LITERALS
#include "api.h"
#ifdef __cplusplus
extern "C" {
#endif
void autonomous(void);
void initialize(void);
void disabled(void);
void competition_initialize(void);
void opcontrol(void);
#ifdef __cplusplus
}
#endif
#endif
'''


def compile_options_of(options):
    return [o for o in options if o.startswith('-I')]


def lone_main_header(sources, include_options, cache):
    """The directory holding a stand-in main.h, or None when none is needed."""
    wanted = False
    for source in sources:
        text = Path(source).read_text(errors='replace')
        if re.search(r'^\s*#\s*include\s*"main\.h"', text, re.M):
            if (Path(source).parent / 'main.h').is_file():
                continue
            wanted = True
    if not wanted:
        return None
    for option in include_options:
        if (Path(option[2:]) / 'main.h').is_file():
            return None
    folder = cache / 'lone-include'
    folder.mkdir(parents=True, exist_ok=True)
    write_if_changed(folder / 'main.h', PROS_TEMPLATE_MAIN_H)
    return folder


def package_program(package, parser):
    """A robot package folder stands for the program it carries (package.json)."""
    try:
        manifest = json.loads((package / 'package.json').read_text())
        relative = manifest['source']['program']['path']
    except (OSError, ValueError, KeyError, TypeError):
        parser.error(f'{package}/package.json names no source.program; pass the program itself')
    program = (package / relative).resolve()
    try:
        program.relative_to(package.resolve())
    except ValueError:
        parser.error(f'{package}: its program {relative} is outside the package')
    if not program.exists():
        parser.error(f'{package}: its program {relative} does not exist')
    report('scan', f'package {package.name}: program {relative}')
    return str(program)


def write_if_changed(path, text):
    """Keep the file (and its timestamp) when the content is the same."""
    if path.exists() and path.read_text() == text:
        return False
    temporary = path.with_name(path.name + '.tmp')
    temporary.write_text(text)
    os.replace(temporary, path)
    return True


def overlay_files(overlay):
    """Edited files from the simulator window's code editor (Step 10), by their
    project-relative path. They replace the original's copy in the mirror only;
    the team's checkout is never written by a build."""
    found = {}
    if overlay is None or not overlay.is_dir():
        return found
    for directory, names, files in os.walk(overlay):
        names[:] = [n for n in names if not n.startswith('.')]
        for name in files:
            source = Path(directory) / name
            if name.endswith('.tmp') or source.is_symlink():
                continue
            relative = source.relative_to(overlay)
            if relative.parts[0] in ('src', 'lib', 'custom', 'include'):
                found[relative] = source
    return found


def mirror_project(origin_root, mirror_root, sdk, overlay=None):
    """Mirror team source into a persistent host tree, omitting the ARM SDK
    headers so quoted includes resolve to the simulator facade. The original
    checkout and audited snapshot are never edited. Unchanged files keep their
    timestamps, so the object cache sees them as unchanged. Files in `overlay`
    (editor edits) take the place of the original's."""
    # PROS 4 ships include/liblvgl (the LVGL-backed pros::lcd) with the kernel.
    sdk_headers = {'pros', 'api.h', 'liblvgl'} if sdk == 'pros' else {'v5.h', 'v5_vcs.h'}
    edits = overlay_files(overlay)
    wanted = set(edits)
    copied = 0
    for relative, source in edits.items():
        target = mirror_root / relative
        data = source.read_bytes()
        if target.is_file() and target.read_bytes() == data:
            continue
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data)
        copied += 1
    for folder in ('src', 'lib', 'custom', 'include'):
        origin = origin_root / folder
        if not origin.is_dir():
            continue
        for directory, names, files in os.walk(origin):
            here = Path(directory)
            # A vendored library (e.g. src/Hololib) can carry its own copy of
            # the SDK in a nested include folder.
            skipped = sdk_headers if here.name == 'include' else set()
            names[:] = [n for n in names if n not in skipped and not (here / n).is_symlink()]
            for name in files:
                source = here / name
                if name in skipped or source.is_symlink():
                    continue
                relative = source.relative_to(origin_root)
                if relative in edits:
                    continue
                wanted.add(relative)
                target = mirror_root / relative
                stat = source.stat()
                try:
                    current = target.stat()
                    # Copies keep timestamps only to the microsecond on macOS.
                    if current.st_size == stat.st_size and current.st_mtime_ns // 1000 == stat.st_mtime_ns // 1000:
                        continue
                except FileNotFoundError:
                    target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(source, target)
                copied += 1
    removed = 0
    if mirror_root.exists():
        for directory, _, files in os.walk(mirror_root, topdown=False):
            for name in files:
                path = Path(directory) / name
                if path.relative_to(mirror_root) not in wanted:
                    path.unlink()
                    removed += 1
            if Path(directory) != mirror_root and not any(Path(directory).iterdir()):
                Path(directory).rmdir()
    return copied, removed


class Digests:
    """Content digests of dependency files, computed once per build."""
    def __init__(self):
        self.cache = {}

    def __call__(self, path):
        if path not in self.cache:
            try:
                self.cache[path] = hashlib.sha1(Path(path).read_bytes()).hexdigest()
            except OSError:
                self.cache[path] = None
        return self.cache[path]


def parse_depfile(text):
    """Prerequisites of a Make-style dependency file written by clang -MD."""
    body = text.split(': ', 1)[1] if ': ' in text else ''
    deps, current, index = [], '', 0
    while index < len(body):
        char = body[index]
        if char == '\\' and index + 1 < len(body) and body[index + 1] in ' \n':
            if body[index + 1] == ' ':
                current += ' '
            elif current:
                deps.append(current)
                current = ''
            index += 2
            continue
        if char in ' \t\n':
            if current:
                deps.append(current)
            current = ''
        else:
            current += char
        index += 1
    if current:
        deps.append(current)
    return deps


def object_fresh(manifest_path, command_key, digest):
    try:
        manifest = json.loads(manifest_path.read_text())
    except (OSError, ValueError):
        return False
    if manifest.get('command') != command_key or not manifest_path.with_suffix('.o').exists():
        return False
    for path, recorded in manifest['deps'].items():
        try:
            stat = os.stat(path)
        except OSError:
            return False
        if [stat.st_size, stat.st_mtime_ns] == recorded[:2]:
            continue
        if digest(path) != recorded[2]:
            return False
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--sdk', choices=('pros', 'vexcode'), default='pros')
    parser.add_argument('profile', type=Path)
    parser.add_argument('sources', nargs='+', help='Original .cpp source files followed by optional -I/-D flags')
    parser.add_argument('--output', type=Path, default=ROOT / 'build/pros-team-program')
    parser.add_argument('--overlay', type=Path, default=None,
                        help='folder of edited project files laid over the mirrored copy (the window editor uses '
                             'PROGRAM.edits); the original project is not changed')
    parser.add_argument('--jobs', type=int, default=os.cpu_count() or 4,
                        help='parallel compiler processes (default: one per CPU)')
    parser.add_argument('--opt', choices=('O0', 'O1', 'O2'), default='O2',
                        help='team-code optimization level (default O2, matching earlier builds)')
    args, extra = parser.parse_known_args()
    args.sources.extend(extra)
    output = args.output.resolve()
    # Everything cached for this program: mirrored source, port map, objects.
    cache = output.parent / (output.name + '.cache')
    cache.mkdir(parents=True, exist_ok=True)
    # The simulator and `./sim save-auton` may both build the same auton.
    lock = open(cache / 'build.lock', 'w')
    fcntl.flock(lock, fcntl.LOCK_EX)

    began_ns = time.time_ns()
    # A previous stamp no longer vouches for the program once a build starts.
    (cache / 'build.stamp').unlink(missing_ok=True)
    report('scan', 'reading profile and sources')
    try:
        header_text = port_map(json.loads(args.profile.read_text()))
    except ValueError as error:
        parser.error(str(error))
    sources = []
    options = []
    static_files = []
    items = [package_program(Path(item), parser) if Path(item).is_dir() and (Path(item) / 'package.json').is_file()
             else item for item in args.sources]
    projects = [Path(item) for item in items if Path(item).is_dir()]
    if len(projects) > 1:
        parser.error('pass one project folder per build')
    for item in items:
        path = Path(item)
        if path.is_dir():
            if args.sdk == 'pros' and not (path / 'project.pros').exists():
                parser.error(f'{path} has no project.pros; pass the PROS project folder, the robot package '
                             'folder, or the .cpp file itself (use vex-run for VEXcode/JAR/RW projects)')
            if args.sdk == 'vexcode' and not list(path.glob('*.v5code')):
                parser.error(f'{path} has no .v5code project; use pros-run for PROS projects')
            mirror = cache / 'mirror'
            report('copy', f'mirroring {path}')
            copied, removed = mirror_project(path.resolve(), mirror, args.sdk, args.overlay)
            report('copy', f'{copied} file(s) updated, {removed} removed')
            for folder in ('src', 'lib', 'custom', 'include'):
                if (mirror / folder).is_dir():
                    options.append('-I' + str(mirror / folder))
            nested_includes = [p for folder in ('src', 'lib', 'custom') for p in (mirror / folder).rglob('include')
                               if p.is_dir()]
            if len(nested_includes) > 40:
                parser.error(f'{path} has too many nested include directories')
            options.extend('-I' + str(p) for p in sorted(nested_includes))
            found = [p for folder in ('src', 'lib', 'custom') for p in (mirror / folder).rglob('*')
                     if p.is_file() and p.suffix.lower() in ('.cpp', '.cc', '.cxx')]
            if not found:
                parser.error(f'{path} has no C++ sources in src/ or lib/')
            if len(found) > 200:
                parser.error(f'{path} has more than 200 C++ sources; specify needed files explicitly')
            sources.extend(map(str, sorted(found)))
            # PROS links static/ files into the program (see vexsim_asset.h).
            if args.sdk == 'pros' and (path / 'static').is_dir():
                static_root = path / 'static'
                static_files = sorted(p for p in static_root.rglob('*') if p.is_file())[:200]
        elif item.endswith(('.cpp', '.cc', '.cxx')):
            if not path.is_file():
                parser.error(f'source does not exist: {item}')
            sources.append(str(path.resolve()))
        elif item.startswith(('-I', '-D', '-L', '-l')):
            options.append(item)
        else:
            parser.error(f'expected a PROS project folder, C++ source, or compiler flag: {item}')
    if not sources:
        parser.error('at least one original C++ source file is required')
    if args.sdk == 'pros' and not projects:
        # Lone source files, as a robot package keeps them: there is no project, so
        # there is no include/main.h. A PROS project's main.h is the template one
        # unless the team edited it; supply that, and say so, because what a team
        # added to its own main.h cannot be known from here.
        stand_in = lone_main_header(sources, compile_options_of(options), cache)
        if stand_in:
            options.append('-I' + str(stand_in))
            report('note', 'no PROS project: "main.h" is the PROS template stand-in '
                   f'({stand_in / "main.h"}); anything the team added to its own main.h is missing')

    header_changed = write_if_changed(cache / 'pros_port_map.hpp', header_text)
    report('portmap', 'changed' if header_changed else 'unchanged')

    compiler = os.environ.get('CXX', 'clang++')
    link_options = [o for o in options if o.startswith(('-L', '-l'))]
    compile_options = [o for o in options if not o.startswith(('-L', '-l'))]
    flags = ['-std=c++20', '-' + args.opt, '-pthread',
             '-I' + str(ROOT / ('include/vexsim/vexcode_compat' if args.sdk == 'vexcode' else 'include/vexsim/pros_compat')),
             '-I' + str(ROOT / 'include/vexsim/pros_compat'),
             *(['-Dmain=vexsim_team_main'] if args.sdk == 'vexcode' else []),
             '-I' + str(ROOT / 'include'), '-I' + str(cache),
             *compile_options,
             *(['-I' + str(ROOT / 'include/vexsim/vexcode_compat/fallback')] if args.sdk == 'vexcode' else [])]
    try:
        version = subprocess.run([compiler, '--version'], capture_output=True, text=True).stdout
    except OSError as error:
        parser.error(f'compiler {compiler} could not run: {error}')
    objects_dir = cache / 'objects'
    objects_dir.mkdir(exist_ok=True)
    units = [str(ROOT / 'tools/pros-runtime.cpp'), *sources]
    asset_content = ''
    if static_files:
        lines = ['.section __DATA,__const']
        for file in static_files:
            name = 'static_' + ''.join(c if c.isalnum() else '_' for c in file.relative_to(static_root).as_posix())
            lines += [f'.globl __binary_{name}_start', f'__binary_{name}_start:', f'.incbin {json.dumps(str(file.resolve()))}',
                      f'.globl __binary_{name}_end', f'__binary_{name}_end:', '.byte 0']
            asset_content += hashlib.sha1(file.read_bytes()).hexdigest()
        write_if_changed(cache / 'static_assets.s', '\n'.join(lines) + '\n')
        flags.append('-include' + str(ROOT / 'include/vexsim/pros_compat/vexsim_asset.h'))
    digest = Digests()
    jobs = []
    objects = []
    for index, unit in enumerate(units):
        name = hashlib.sha1(unit.encode()).hexdigest()[:10] + '-' + Path(unit).stem
        target = objects_dir / (name + '.o')
        objects.append(target)
        # PROS's common.mk adds include/<dir>/ as a quote path for src/<dir>/file.cpp,
        # so a library's "pid.hpp" beside its own headers resolves as it does there.
        quote = []
        mirror_src = cache / 'mirror' / 'src'
        try:
            sub = Path(unit).parent.relative_to(mirror_src) if args.sdk == 'pros' else None
        except ValueError:
            sub = None
        if sub is not None:
            if str(sub) != '.' and (cache / 'mirror' / 'include' / sub).is_dir():
                quote = ['-iquote', str(cache / 'mirror' / 'include' / sub)]
        command = [compiler, *flags, *quote, '-c', unit, '-o', str(target), '-MD', '-MF', str(target.with_suffix('.d'))]
        key = hashlib.sha1(json.dumps([CACHE_VERSION, version, command]).encode()).hexdigest()
        if not object_fresh(target.with_suffix('.json'), key, digest):
            jobs.append((unit, target, command, key))
    if static_files:
        target = objects_dir / 'static-assets.o'
        objects.append(target)
        command = [compiler, '-x', 'assembler', '-c', str(cache / 'static_assets.s'), '-o', str(target)]
        key = hashlib.sha1(json.dumps([CACHE_VERSION, version, command, asset_content]).encode()).hexdigest()
        stamp_file = target.with_suffix('.json')
        if not (target.exists() and stamp_file.exists() and json.loads(stamp_file.read_text()).get('command') == key):
            stamp_file.unlink(missing_ok=True)
            if subprocess.call(command) != 0:
                report('failed', 'static/ assets did not assemble')
                return 1
            stamp_file.write_text(json.dumps({'command': key, 'deps': {}}))
    # Objects of source files that no longer exist.
    kept = {o.stem for o in objects}
    for stale in objects_dir.iterdir():
        if stale.stem not in kept:
            stale.unlink()
    report('compile', f'{len(jobs)} of {len(units)} file(s) to compile, {len(units) - len(jobs)} cached, '
           f'-{args.opt}, {args.jobs} jobs')
    print('Compiling original', args.sdk.upper(), 'source into', output, flush=True)

    def compile_one(job):
        unit, target, command, key = job
        target.with_suffix('.json').unlink(missing_ok=True)
        begun = time.monotonic()
        result = subprocess.run(command, capture_output=True, text=True)
        result.seconds = time.monotonic() - begun
        if result.returncode == 0:
            deps = parse_depfile(target.with_suffix('.d').read_text())
            recorded = {}
            for dep in deps:
                stat = os.stat(dep)
                recorded[dep] = [stat.st_size, stat.st_mtime_ns, digest(dep)]
            target.with_suffix('.json').write_text(json.dumps({'command': key, 'deps': recorded}))
        return unit, result

    failures = 0
    done = 0
    with concurrent.futures.ThreadPoolExecutor(max(1, args.jobs)) as pool:
        for unit, result in pool.map(compile_one, jobs):
            done += 1
            if result.stdout or result.stderr:
                sys.stdout.write(result.stdout + result.stderr)
            if result.returncode != 0:
                failures += 1
                print(f'error: compiling {unit} failed', flush=True)
            report('compile', f'{done}/{len(jobs)} {Path(unit).name} ({result.seconds:.1f}s)')
    if failures:
        report('failed', f'{failures} file(s) did not compile')
        return 1

    link = [compiler, '-pthread', *map(str, objects), *link_options, '-o', str(output)]
    link_key = hashlib.sha1(json.dumps([CACHE_VERSION, version, link]).encode()).hexdigest()
    link_stamp = cache / 'link.key'
    linked_at = output.stat().st_mtime_ns if output.exists() else -1
    if (jobs or not output.exists() or not link_stamp.exists() or link_stamp.read_text() != link_key
            or any(o.stat().st_mtime_ns > linked_at for o in objects)):
        report('link', f'{len(objects)} object(s)')
        link_stamp.unlink(missing_ok=True)
        if subprocess.call(link) != 0:
            report('failed', 'link failed')
            return 1
        link_stamp.write_text(link_key)
    else:
        report('link', 'program is up to date')
    # The simulator's quick check compares file times with this stamp. It is
    # dated when the build began, so an edit made during the build is newer.
    stamp = cache / 'build.stamp'
    stamp.write_text(f'{output}\n')
    os.utime(stamp, ns=(began_ns, began_ns))
    report('done', str(output))
    return 0


if __name__ == '__main__':
    sys.exit(main())
