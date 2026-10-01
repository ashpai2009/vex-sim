#!/usr/bin/env python3
"""Turn a STEP assembly into an immediately driveable, explicitly provisional robot.

STEP contains geometry but no joints, wiring or motor commands. This import deliberately
makes a rigid visual shell on a four-wheel drive. Mated Onshape assemblies use the full
import-onshape.py path instead. User edits are limited to drivetrain inputs in Studio.
"""
import argparse
import fcntl
import hashlib
from collections import Counter
import importlib.util
import json
import math
import os
import shutil
import statistics
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TORQUE = {'red': (100, 2.10), 'green': (200, 1.05), 'blue': (600, .35)}
YAW = {'+Y': 0, '-Y': 180, '+X': 90, '-X': -90}


def run(command, allow_oversize_raw=False):
    environment = os.environ.copy()
    environment.pop('__PYVENV_LAUNCHER__', None)  # macOS may force the caller's Python into the CAD venv.
    process = subprocess.Popen([str(part) for part in command], text=True,
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                               cwd=ROOT, env=environment, bufsize=1)
    tail = ''
    for line in process.stdout:
        print(line, end='', flush=True)
        tail = (tail + line)[-4000:]
    result = process.wait()
    if result and not (allow_oversize_raw and
                       'raw export exceeds native limits' in tail):
        raise RuntimeError(f'{Path(command[1]).name if len(command) > 1 else command[0]} failed')


def number(value, name, low, high):
    value = float(value)
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f'{name} must be between {low} and {high}')
    return value


def cad_wheels(manifest, assembly, drive, forward, centre):
    """Use wheel centres from named CAD parts only when the set is unambiguous."""
    groups = Counter(c.get('name', '') for c in manifest.get('components', [])
                     if 'wheel' in c.get('name', '').lower() and
                     not any(word in c.get('name', '').lower() for word in
                             ('flex', 'pulley', 'sprocket', 'gear', 'insert', 'hub')) and
                     c.get('bounds_m') and c.get('transform_mm'))
    possible = [(name, count) for name, count in groups.items()
                if count == 4 or (drive == 'tank' and count in (6, 8))]
    if len(possible) != 1:
        return None, 'CAD wheel names were absent or ambiguous; four corner positions are provisional', None, None
    wheel_name, count = possible[0]
    parts = [part for part in manifest['components'] if part.get('name') == wheel_name]
    if drive == 'x_drive':
        spec = importlib.util.spec_from_file_location('vexsim_map_assembly',
                                                     ROOT / 'tools/map-assembly.py')
        mapper = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mapper)
        with tempfile.TemporaryDirectory(prefix='vex-wheel-map-') as folder:
            try:
                mapped = mapper.map_assembly(Path(assembly), Path(folder) / 'wheels.json',
                                             wheel_name, forward)
            except (ValueError, OSError) as error:
                return None, f'CAD wheel mapping did not pass its checks: {error}', None, None
        by_id = {part['id']: part for part in parts}
        ordered = [by_id[body['components'][0]] for body in mapped['bodies']
                   if body['name'].startswith('wheel')]
        angles = [body['drive_angle_deg'] for body in mapped['bodies']
                  if body['name'].startswith('wheel')]
        inferred_radius = mapped['drivetrain']['rolling_radius_m']
    else:
        ordered = sorted(parts, key=lambda part: (part['bounds_m'][0][1],
                                                  part['bounds_m'][0][0]))
        angles = [90.] * count
        inferred_radius = statistics.median((part['bounds_m'][1][2] -
                                              part['bounds_m'][0][2]) / 2 for part in parts)
        if not .02 <= inferred_radius <= .1:
            inferred_radius = None
    rad = math.radians(YAW[forward])
    cosine, sine = math.cos(rad), math.sin(rad)
    found = []
    for part, angle in zip(ordered, angles):
        box = part['bounds_m']
        x = (box[0][0] + box[1][0]) / 2 - centre[0]
        y = (box[0][1] + box[1][1]) / 2 - centre[1]
        found.append({'x_m': round(cosine * x - sine * y, 6),
                      'y_m': round(sine * x + cosine * y, 6),
                      'drive_angle_deg': angle})
    if len(found) != count or len({(wheel['x_m'], wheel['y_m']) for wheel in found}) != count:
        return None, 'CAD wheel centres overlap; positions are provisional', None, None
    if drive == 'tank' and (not any(w['x_m'] < -.02 for w in found) or
                            not any(w['x_m'] > .02 for w in found) or
                            max(w['y_m'] for w in found) - min(w['y_m'] for w in found) < .07):
        return None, 'CAD wheels do not span both tank sides and front/rear; positions are provisional', None, None
    axle_z = statistics.median((part['bounds_m'][0][2] + part['bounds_m'][1][2]) / 2
                               for part in ordered)
    return found, f'{count} wheel centres placed from CAD part bounds ({wheel_name}); rolling direction and gearing still need review', inferred_radius, axle_z


def build_profile(assembly, destination, *, name, drive, forward, wheel_radius_mm,
                  mass_kg, cartridge, external_ratio, wheel_tread='omni'):
    if drive not in ('tank', 'x_drive') or forward not in YAW or cartridge not in TORQUE:
        raise ValueError('invalid drivetrain, forward axis or cartridge')
    if wheel_tread not in ('omni', 'traction') or (drive == 'x_drive' and wheel_tread != 'omni'):
        raise ValueError('choose omni or traction tread; X-drive requires omni rollers')
    mass = number(mass_kg, 'robot mass in kg', 1, 30)
    ratio = number(external_ratio, 'external reduction', .1, 20)
    manifest = json.loads(Path(assembly).read_text())
    if not manifest.get('native_loadable', False) or manifest.get('inventory_only'):
        raise ValueError('render assembly must be optimized and native-loadable')
    if not manifest.get('visual_meshes') or len(manifest['visual_meshes']) > 96:
        raise ValueError('STEP render needs 1..96 mesh batches')
    bounds = manifest['bounds_m']
    if len(bounds) != 2 or any(len(row) != 3 for row in bounds):
        raise ValueError('STEP assembly has no usable bounds')
    raw_size = [bounds[1][i] - bounds[0][i] for i in range(3)]
    if any(not math.isfinite(v) or v <= 0 for v in raw_size):
        raise ValueError('STEP assembly bounds are invalid')
    yaw = YAW[forward]
    quarter_turn = forward in ('+X', '-X')
    width, length = (raw_size[1], raw_size[0]) if quarter_turn else raw_size[:2]
    if not (.13 <= width <= 1.8 and .13 <= length <= 1.8 and raw_size[2] <= 1.8):
        raise ValueError('CAD bounds are outside a plausible VEX robot. Export only the robot, '
                         'upright with Z up, or use a mated Onshape assembly.')
    centre = [(bounds[0][i] + bounds[1][i]) / 2 for i in range(3)]
    measured_wheels, wheel_note, cad_radius, cad_axle_z = cad_wheels(manifest, assembly, drive, forward, centre)
    if str(wheel_radius_mm).lower() == 'auto':
        radius = cad_radius or .0508
        radius_note = ('estimated from CAD wheel geometry' if cad_radius else
                       '50.8 mm fallback because CAD wheels could not be identified')
    else:
        radius = number(wheel_radius_mm, 'wheel radius in mm', 20, 100) / 1000
        radius_note = 'entered in Robot Studio'
    axle_z = cad_axle_z if cad_axle_z is not None else bounds[0][2] + radius
    # Extended arms/intakes make the full CAD envelope much larger than the
    # drive base. Collision footprint follows the wheels when identifiable.
    if measured_wheels:
        width = min(width, max(w['x_m'] for w in measured_wheels) -
                    min(w['x_m'] for w in measured_wheels) + 2 * radius + .05)
        length = min(length, max(w['y_m'] for w in measured_wheels) -
                     min(w['y_m'] for w in measured_wheels) + 2 * radius + .05)
    else:
        width, length = min(width, .55), min(length, .55)
    rad = math.radians(yaw)
    cosine, sine = math.cos(rad), math.sin(rad)
    offset = [-(cosine * centre[0] - sine * centre[1]),
              -(sine * centre[0] + cosine * centre[1]), -axle_z]
    rpm, torque = TORQUE[cartridge]
    profile = json.loads((ROOT / 'robots/example/robot.json').read_text())
    field = json.loads((ROOT / 'robots/1516X/field.json').read_text())
    profile.update({
        'name': name, 'cad_preview': False, 'drivetrain_type': drive, 'mass_kg': mass,
        'width_m': round(width, 6), 'length_m': round(length, 6),
        'height_m': round(max(.1, bounds[1][2] - axle_z), 6), 'wheel_radius_m': radius,
        'wheel_width_m': .025, 'wheel_offset_z_m': 0,
        'start_z_m': radius, 'start_x_m': 0, 'start_y_m': -1.2,
        'free_speed_rpm': rpm, 'stall_torque_nm': torque, 'max_torque_nm': torque,
        'external_ratio': ratio, 'keep_upright': True,
        'field_file': 'field.json', 'field_side_m': field['field_side_m'],
        'provisional': ['wheel_positions', 'wheel_radius_m', 'wheel_width_m', 'mass_kg',
                        'external_ratio', 'collision_boxes', 'wheel_contact',
                        'mechanism_joints', 'motor_ports', 'controls'],
    })
    # Every CAD part is rigid on the chassis in this fallback. The physics wheels
    # are provisional and visible, so the team can drive before adding mates.
    sx, sy = max(.045, width / 2 - .037), max(.045, length / 2 - .037)
    angles = [45, 135, 135, 45] if drive == 'x_drive' else [90] * 4
    guessed = [
        {'x_m': x, 'y_m': y, 'drive_angle_deg': angle}
        for (x, y), angle in zip(((-sx, sy), (sx, sy), (-sx, -sy), (sx, -sy)), angles)
    ]
    profile['wheels'] = measured_wheels or guessed
    for wheel in profile['wheels']:
        wheel['tread'] = wheel_tread
    if measured_wheels:
        profile['provisional'].remove('wheel_positions')
    # A reduced box leaves the wheel contact patch to the wheels. It is an
    # approximation, clearly disclosed in the import report.
    bottom = -radius + .015
    top = min(max(.075, raw_size[2] * .35), raw_size[2] - radius)
    if top <= bottom + .01:
        top = bottom + .04
    profile['collision_boxes'] = [{'size_m': [round(width * .76, 6), round(length * .76, 6),
                                               round(top - bottom, 6)],
                                   'position_m': [0, 0, round((top + bottom) / 2, 6)]}]
    profile['camera'] = {'distance_m': max(1., min(3.2, max(raw_size) * 2.2)),
                         'elevation_deg': -20, 'target_height_m': min(.75, raw_size[2] * .38),
                         'lookahead_m': .12, 'smoothing_s': .08}
    render = destination / 'local-assets/render'
    render.mkdir(parents=True)
    profile['visual_meshes'] = []
    for mesh in manifest['visual_meshes']:
        source = Path(assembly).parent / mesh['file']
        if source.resolve().parent != Path(assembly).parent.resolve() or source.suffix.lower() != '.stl':
            raise ValueError('render mesh must be a contained STL batch')
        shutil.copyfile(source, render / source.name)
        profile['visual_meshes'].append({'body': 'chassis', 'file': f'local-assets/render/{source.name}',
                                         'rgba': mesh['rgba'], 'rotation_deg': [0, 0, yaw],
                                         'position_m': offset})
    shutil.copyfile(ROOT / 'robots/1516X/field.json', destination / 'field.json')
    (destination / 'robot.json').write_text(json.dumps(profile, indent=2) + '\n')
    omitted = [area for part in manifest.get('components', [])
               for area in part.get('unmeshed_face_areas_mm2', [])]
    below_wheels = max(0., axle_z - radius - bounds[0][2])
    low_note = (f'CAD geometry reaches {below_wheels*1000:.1f} mm below the wheel contact plane; '
                'inspect the visual assembly pose before trusting it.\n\n' if below_wheels > .005 else '')
    omission_note = (f'{len(omitted)} tiny unmeshable CAD face(s) under 1 mm² were '
                     f'omitted from visuals; combined area {sum(omitted):.3f} mm².\n\n'
                     if omitted else '')
    (destination / 'IMPORT_REPORT.md').write_text(
        f'# {name} quick CAD import\n\n'
        f'You can drive this robot now. CAD orientation: {forward} forward, Z up. '
        f'{drive} drivetrain selected. Cartridge: {cartridge}; '
        f'external reduction: {ratio}:1.\n\n'
        f'Wheel placement: {wheel_note}. Wheel radius: {radius*1000:.1f} mm ({radius_note}). '
        f'Tread: {wheel_tread} (selected, not inferred from STEP).\n\n'
        + omission_note + low_note
        + 'This quick-drive path does not use mates, motor ports, chain links or button bindings. '
        'All parts are rigid on the chassis; moving mechanisms are not simulated. '
        'The chassis contact box, friction and mass distribution are estimates. '
        'For articulated physics, use a complete mated Onshape assembly through Robot Studio.\n')
    return profile


def source_hash(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as source:
        for block in iter(lambda: source.read(1 << 20), b''):
            digest.update(block)
    return digest.hexdigest()


def ensure_cad_kernel():
    """Prepare the pinned STEP converter on first use without editing the repo."""
    kernel = ROOT / '.deps/cad-venv/bin/python'
    def usable():
        if not kernel.exists():
            return False
        environment = os.environ.copy()
        environment.pop('__PYVENV_LAUNCHER__', None)
        check = subprocess.run([str(kernel), '-c',
                                'import OCP, numpy, fast_simplification, scipy'],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                               env=environment)
        return check.returncode == 0
    if usable():
        return kernel
    if not kernel.exists():
        candidates = [shutil.which('python3.12'), '/opt/homebrew/bin/python3.12',
                      '/usr/local/bin/python3.12']
        python = next((path for path in candidates if path and Path(path).exists()), None)
        if not python:
            raise RuntimeError('STEP conversion needs Python 3.12. Install it with '
                               '`brew install python@3.12`, then retry; Studio installs '
                               'the CAD packages itself.')
        print('Installing the CAD converter for this Mac (one time)…', flush=True)
        run([python, '-m', 'venv', ROOT / '.deps/cad-venv'])
    print('Installing pinned CAD libraries (one time)…', flush=True)
    run([kernel, '-m', 'pip', 'install', '-r', ROOT / 'tools/cad-requirements.txt'])
    if not usable():
        raise RuntimeError('CAD libraries did not load after installation')
    return kernel


def cached_assembly(cad, work):
    """A STEP is converted once per content hash, then reused across profiles."""
    identity = source_hash(cad)
    cache_root = ROOT / '.deps/step-cache'
    cache_root.mkdir(parents=True, exist_ok=True)
    cache = cache_root / (identity + '-quick-v2')

    def valid():
        manifest_file = cache / 'assembly.json'
        if not manifest_file.is_file():
            return False
        try:
            manifest = json.loads(manifest_file.read_text())
            return (manifest.get('source_sha256') == identity and
                    manifest.get('native_loadable') is True and
                    bool(manifest.get('visual_meshes')) and
                    all((cache / item['file']).is_file() and
                        (cache / item['file']).stat().st_size == item['bytes']
                        for item in manifest['visual_meshes']))
        except (OSError, ValueError, KeyError, TypeError):
            return False

    # The lock prevents two simultaneously launched imports from doing the same
    # expensive tessellation or seeing an incomplete cache directory.
    with (cache_root / (identity + '-quick-v2.lock')).open('w') as guard:
        fcntl.flock(guard, fcntl.LOCK_EX)
        if valid():
            print('Reusing converted CAD from local cache.', flush=True)
            return cache / 'assembly.json'
        if cache.exists():
            shutil.rmtree(cache)
        kernel = ensure_cad_kernel()
        raw = work / 'raw'
        run([kernel, ROOT / 'tools/convert-step.py', cad, raw,
             '--skip-unmeshed-below-mm2', '1'], allow_oversize_raw=True)
        if not (raw / 'assembly.json').exists():
            raise RuntimeError('STEP conversion did not create an assembly')
        optimized = work / 'optimized'
        run([kernel, ROOT / 'tools/optimize-cad.py', raw, raw / 'assembly.json', optimized,
             '--keep-ratio', '.04'])
        packed = work / 'packed'
        run([sys.executable, ROOT / 'tools/pack-cad-meshes.py',
             optimized / 'assembly.json', packed])
        packed.rename(cache)
        if not valid():
            raise RuntimeError('converted CAD cache did not pass its integrity check')
        return cache / 'assembly.json'


def import_step(destination, *, cad=None, assembly=None, name, drive, forward,
                wheel_radius_mm, mass_kg, cartridge, external_ratio, prove=True,
                wheel_tread='omni'):
    destination = Path(destination).resolve()
    if destination.exists():
        raise ValueError(f'robot already exists: {destination}')
    destination.parent.mkdir(parents=True, exist_ok=True)
    if bool(cad) == bool(assembly):
        raise ValueError('give exactly one STEP file or preconverted assembly')
    with tempfile.TemporaryDirectory(prefix='.step-import-', dir=destination.parent) as temporary:
        work = Path(temporary)
        if cad:
            cad = Path(cad).resolve(strict=True)
            if cad.suffix.lower() not in ('.step', '.stp'):
                raise ValueError('choose a .step or .stp file')
            (work / 'cad').mkdir()
            local_cad = work / 'cad' / cad.name
            shutil.copyfile(cad, local_cad)
            assembly = cached_assembly(local_cad, work)
        build_profile(assembly, work, name=name, drive=drive, forward=forward,
                      wheel_radius_mm=wheel_radius_mm, mass_kg=mass_kg,
                      cartridge=cartridge, external_ratio=external_ratio,
                      wheel_tread=wheel_tread)
        if prove:
            simulator = ROOT / 'build/vex-sim-headless'
            if not simulator.exists():
                raise RuntimeError('simulator is not built. Run ./sim build first.')
            run([simulator, work / 'robot.json', 'forward', '2'])
        for temporary_assets in ('raw', 'optimized', 'packed'):
            if (work / temporary_assets).exists():
                shutil.rmtree(work / temporary_assets)
        work.rename(destination)
    print(f'\nReady to drive: {destination / "robot.json"}')
    return destination


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('destination', type=Path)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--cad', type=Path)
    source.add_argument('--assembly', type=Path, help=argparse.SUPPRESS)
    parser.add_argument('--name', required=True)
    parser.add_argument('--drive', choices=('tank', 'x_drive'), default='tank')
    parser.add_argument('--forward', choices=tuple(YAW), default='+Y')
    parser.add_argument('--wheel-radius-mm', default='auto', help='millimetres, or auto from named CAD wheels')
    parser.add_argument('--mass-kg', type=float, default=8.0)
    parser.add_argument('--cartridge', choices=tuple(TORQUE), default='blue')
    parser.add_argument('--external-ratio', type=float, default=1.0)
    parser.add_argument('--wheel-tread', choices=('omni', 'traction'), default='omni')
    parser.add_argument('--no-prove', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    try:
        import_step(args.destination, cad=args.cad, assembly=args.assembly,
                    name=args.name, drive=args.drive, forward=args.forward,
                    wheel_radius_mm=args.wheel_radius_mm, mass_kg=args.mass_kg,
                    cartridge=args.cartridge, external_ratio=args.external_ratio,
                    prove=not args.no_prove, wheel_tread=args.wheel_tread)
    except (OSError, ValueError, RuntimeError) as error:
        parser.exit(1, f'Quick STEP import: {error}\n')


if __name__ == '__main__':
    main()
