#!/usr/bin/env python3
"""Turn a STEP assembly into an immediately driveable, explicitly provisional robot.

STEP contains geometry but no joints, wiring or motor commands. This import deliberately
makes a rigid visual shell on a four-wheel drive. Mated Onshape assemblies use the full
import-onshape.py path instead. User edits are limited to drivetrain inputs in Studio.
"""
import argparse
import json
import math
import os
import shutil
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
    result = subprocess.run([str(part) for part in command], text=True, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, cwd=ROOT, env=environment)
    print(result.stdout, end='', flush=True)
    if result.returncode and not (allow_oversize_raw and
                                   'raw export exceeds native limits' in result.stdout):
        raise RuntimeError(f'{Path(command[1]).name if len(command) > 1 else command[0]} failed')


def number(value, name, low, high):
    value = float(value)
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f'{name} must be between {low} and {high}')
    return value


def build_profile(assembly, destination, *, name, drive, forward, wheel_radius_mm,
                  mass_kg, cartridge, external_ratio):
    if drive not in ('tank', 'x_drive') or forward not in YAW or cartridge not in TORQUE:
        raise ValueError('invalid drivetrain, forward axis or cartridge')
    radius = number(wheel_radius_mm, 'wheel radius in mm', 20, 100) / 1000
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
    if not (.13 <= width <= .9 and .13 <= length <= .9 and raw_size[2] <= 1.8):
        raise ValueError('CAD bounds are outside a plausible VEX robot. Export only the robot, '
                         'upright with Z up, or use a mated Onshape assembly.')
    centre = [(bounds[0][i] + bounds[1][i]) / 2 for i in range(3)]
    axle_z = bounds[0][2] + radius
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
        'height_m': round(raw_size[2], 6), 'wheel_radius_m': radius,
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
    profile['wheels'] = [
        {'x_m': x, 'y_m': y, 'drive_angle_deg': angle}
        for (x, y), angle in zip(((-sx, sy), (sx, sy), (-sx, -sy), (sx, -sy)), angles)
    ]
    # A reduced box leaves the wheel contact patch to the wheels. It is an
    # approximation, clearly disclosed in the import report.
    bottom = -radius + .015
    top = min(max(.075, raw_size[2] * .35), raw_size[2] - radius)
    if top <= bottom + .01:
        top = bottom + .04
    profile['collision_boxes'] = [{'size_m': [round(width * .76, 6), round(length * .76, 6),
                                               round(top - bottom, 6)],
                                   'position_m': [0, 0, round((top + bottom) / 2, 6)]}]
    profile['camera'] = {'distance_m': max(1., min(2.5, max(width, length) * 3.2)),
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
    (destination / 'IMPORT_REPORT.md').write_text(
        f'# {name} quick CAD import\n\n'
        f'You can drive this robot now. CAD orientation: {forward} forward, Z up. '
        f'{drive} wheels are provisional at four corners. Cartridge: {cartridge}; '
        f'external reduction: {ratio}:1.\n\n'
        'This quick-drive path does not use mates, motor ports, chain links or button bindings. '
        'All parts are rigid on the chassis; moving mechanisms are not simulated. '
        'The chassis contact box, wheel positions, friction and mass distribution are estimates. '
        'For articulated physics, use a complete mated Onshape assembly through Robot Studio.\n')
    return profile


def import_step(destination, *, cad=None, assembly=None, name, drive, forward,
                wheel_radius_mm, mass_kg, cartridge, external_ratio, prove=True):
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
            kernel = ROOT / '.deps/cad-venv/bin/python'
            if not kernel.exists():
                raise RuntimeError('CAD tools are missing. Run ./sim build first, then try again.')
            raw = work / 'raw'
            run([kernel, ROOT / 'tools/convert-step.py', local_cad, raw], allow_oversize_raw=True)
            if not (raw / 'assembly.json').exists():
                raise RuntimeError('STEP conversion did not create an assembly')
            optimized = work / 'optimized'
            run([kernel, ROOT / 'tools/optimize-cad.py', raw, raw / 'assembly.json', optimized,
                 '--keep-ratio', '.04'])
            packed = work / 'packed'
            run([sys.executable, ROOT / 'tools/pack-cad-meshes.py',
                 optimized / 'assembly.json', packed])
            assembly = packed / 'assembly.json'
        build_profile(assembly, work, name=name, drive=drive, forward=forward,
                      wheel_radius_mm=wheel_radius_mm, mass_kg=mass_kg,
                      cartridge=cartridge, external_ratio=external_ratio)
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
    parser.add_argument('--wheel-radius-mm', type=float, default=50.8)
    parser.add_argument('--mass-kg', type=float, default=8.0)
    parser.add_argument('--cartridge', choices=tuple(TORQUE), default='blue')
    parser.add_argument('--external-ratio', type=float, default=1.0)
    parser.add_argument('--no-prove', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    try:
        import_step(args.destination, cad=args.cad, assembly=args.assembly,
                    name=args.name, drive=args.drive, forward=args.forward,
                    wheel_radius_mm=args.wheel_radius_mm, mass_kg=args.mass_kg,
                    cartridge=args.cartridge, external_ratio=args.external_ratio,
                    prove=not args.no_prove)
    except (OSError, ValueError, RuntimeError) as error:
        parser.exit(1, f'Quick STEP import: {error}\n')


if __name__ == '__main__':
    main()
