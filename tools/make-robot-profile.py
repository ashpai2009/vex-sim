#!/usr/bin/env python3
"""Build a robot profile from a reviewed body manifest and explicit drivetrain inputs.

Geometry comes from map-assembly.py. Everything the CAD cannot establish -- motor
cartridge, external reduction, mass, centre of mass, inertia -- must be supplied
on the command line and is recorded, so an unmeasured profile names its own
unmeasured parameters instead of looking calibrated.
"""
import argparse
import json
import math
from pathlib import Path

VERSION = 'vexsim make-robot-profile.py v1'
# V5 smart motor cartridges: free speed at the output shaft and its stall torque.
CARTRIDGES = {100: 2.10, 200: 1.05, 600: 0.35}


def make_profile(manifest, base, output, cartridge_rpm, external_ratio, mass_kg,
                 name, com_offset_m=(0., 0., 0.), inertia_kg_m2=None, measured=(),
                 efficiency=None, drive_motor_count=4, collision_boxes=None, proxy_floor_mm=0.,
                 visual_assembly=None):
    manifest_path = Path(manifest).resolve(strict=True)
    output = Path(output).absolute()
    if output.exists():
        raise ValueError('output exists; select a new profile filename')
    bodies = json.loads(manifest_path.read_text())
    if bodies.get('schema_version') != 1 or 'drivetrain' not in bodies:
        raise ValueError('expected a map-assembly.py body manifest')
    failed = [c['name'] for c in bodies['checks'] if not c['passed']]
    if failed:
        raise ValueError('body manifest has failing checks: ' + ', '.join(failed))
    if cartridge_rpm not in CARTRIDGES:
        raise ValueError('cartridge must be one of ' + ', '.join(str(k) for k in sorted(CARTRIDGES)))
    if not 0 < external_ratio <= 20:
        raise ValueError('external_ratio must be in (0, 20]')
    if not 0 < mass_kg <= 30:
        raise ValueError('mass_kg must be in (0, 30]')
    if drive_motor_count != 4:
        raise ValueError('the x_drive model uses one motor per wheel; other counts need a drivetrain change')

    profile = json.loads(Path(base).read_text())
    drivetrain = bodies['drivetrain']
    wheels = [b for b in bodies['bodies'] if b['name'].startswith('wheel')]
    radius = drivetrain['rolling_radius_m']

    profile['name'] = name
    profile['cad_preview'] = False
    profile['drivetrain_type'] = drivetrain['type']
    profile['wheels'] = [{'x_m': round(w['position_m'][0], 6), 'y_m': round(w['position_m'][1], 6),
                          'drive_angle_deg': w['drive_angle_deg']} for w in wheels]
    profile['wheel_radius_m'] = radius
    profile['wheel_width_m'] = round(max(w['width_m'] for w in wheels), 6)
    chassis = next(b for b in bodies['bodies'] if b['name'] == 'chassis')
    low, high = chassis['bounds_m']
    profile['width_m'] = round(high[0]-low[0], 6)
    profile['length_m'] = round(high[1]-low[1], 6)
    profile['height_m'] = round(high[2]-low[2], 6)
    # The chassis frame sits at axle height, so the wheels need no vertical offset
    # and the robot starts exactly one rolling radius above the floor.
    profile['wheel_offset_z_m'] = 0.0
    profile['start_z_m'] = radius
    profile['mass_kg'] = mass_kg
    profile['free_speed_rpm'] = float(cartridge_rpm)
    profile['stall_torque_nm'] = CARTRIDGES[cartridge_rpm]
    profile['max_torque_nm'] = CARTRIDGES[cartridge_rpm]
    profile['external_ratio'] = float(external_ratio)
    if efficiency is not None:
        profile['efficiency'] = efficiency
    # Collision proxies are boxes, not render triangles. The mapped envelope is
    # conservative, and its floor is the wheel contact plane so the robot is
    # always carried by its wheels; clipped hardware is reported, not hidden.
    contact_plane = -radius
    if not 0 <= proxy_floor_mm <= 100:
        raise ValueError('proxy floor must be 0..100 mm above the wheel contact plane')
    proxy_floor = contact_plane+proxy_floor_mm/1000
    ground = bodies['ground_contact']
    excluded = sum(bin['components'] for bin in ground['chassis_underside_histogram']
                   if bin['height_above_contact_mm'] < proxy_floor_mm)
    excluded += len([c for c in ground['components_below_wheels'] if c['component'] not in
                     {w['components'][0] for w in wheels}])
    if collision_boxes:
        proxies = [{'size_m': [round(v, 6) for v in box[:3]], 'position_m': [round(v, 6) for v in box[3:]]}
                   for box in collision_boxes]
    else:
        bottom = max(low[2], proxy_floor)
        proxies = [{'size_m': [round(high[i]-low[i], 6) for i in range(2)]+[round(high[2]-bottom, 6)],
                    'position_m': [round((high[0]+low[0])/2, 6), round((high[1]+low[1])/2, 6),
                                   round((high[2]+bottom)/2, 6)]}]
    for box in proxies:
        depth = contact_plane-(box['position_m'][2]-box['size_m'][2]/2)
        if depth > 1e-6:
            raise ValueError(f'collision box reaches {depth*1000:.2f} mm below the wheel contact plane')
    profile['collision_boxes'] = proxies
    profile['com_offset_m'] = [round(v, 6) for v in com_offset_m]
    if inertia_kg_m2:
        profile['chassis_inertia_kg_m2'] = [round(v, 6) for v in inertia_kg_m2]
    elif 'chassis_inertia_kg_m2' in profile:
        del profile['chassis_inertia_kg_m2']

    known = {'mass_kg', 'com_offset_m', 'chassis_inertia_kg_m2', 'efficiency', 'free_speed_rpm',
             'external_ratio', 'wheel_mass_kg', 'drive_friction', 'roller_friction',
             'rolling_resistance', 'bearing_drag_nm_per_rad_s', 'stall_torque_nm'}
    unknown = set(measured)-known
    if unknown:
        raise ValueError('measured parameters must be profile keys: ' + ', '.join(sorted(unknown)))
    if not inertia_kg_m2:
        known.discard('chassis_inertia_kg_m2')
    profile['provisional'] = sorted(known-set(measured))

    profile['cad_body_mapping'] = {
        'generator': VERSION, 'body_manifest': manifest_path.name,
        'source_sha256': bodies.get('source_sha256'),
        'forward_axis_in_cad': bodies['frame']['forward_axis_in_cad'],
        'track_m': drivetrain['track_m'], 'wheelbase_m': drivetrain['wheelbase_m'],
        'rolling_radius_source': drivetrain['rolling_radius_source'],
        'drive_motor_count': drive_motor_count,
        'cartridge_rpm': cartridge_rpm, 'external_ratio': external_ratio,
        'note': 'geometry from the reviewed body manifest; motor, gearing and mass inputs '
                'were supplied explicitly and are not derived from CAD'}

    # Visual meshes stay in CAD coordinates, so each body places its own batches
    # with that body's mapped transform. Wheel batches then rotate with the wheel.
    if visual_assembly:
        visual_path = Path(visual_assembly).resolve(strict=True)
        if output.parent.resolve() != visual_path.parent:
            raise ValueError('profile must be written beside the packed meshes to keep paths contained')
        packed = json.loads(visual_path.read_text())
        if packed.get('packing', {}).get('body_manifest') != manifest_path.name:
            raise ValueError('packed meshes were not split with this body manifest; re-run pack-cad-meshes.py --bodies')
        frames = {b['name']: b['cad_to_body'] for b in bodies['bodies']}
        meshes = []
        for asset in packed['visual_meshes']:
            frame = frames.get(asset['body'])
            if frame is None:
                raise ValueError('packed mesh names a body that is not in the manifest: '+asset['body'])
            meshes.append({'body': asset['body'], 'file': asset['file'], 'rgba': asset['rgba'],
                           'rotation_deg': frame['rotation_deg'], 'position_m': frame['translation_m']})
        if len(meshes) > 64:
            raise ValueError('native profiles load at most 64 visual meshes')
        profile['visual_meshes'] = meshes
    else:
        profile.pop('visual_meshes', None)

    free_speed = cartridge_rpm/external_ratio*2*math.pi/60*radius
    output.write_text(json.dumps(profile, indent=2, allow_nan=False)+'\n')
    print('Robot profile:', output)
    print(f'X-drive: radius {radius*1000:.2f} mm, track {drivetrain["track_m"]*1000:.1f} mm, '
          f'wheelbase {drivetrain["wheelbase_m"]*1000:.1f} mm')
    print(f'{cartridge_rpm} rpm cartridge through {external_ratio}:1 gives '
          f'{cartridge_rpm/external_ratio:.0f} rpm wheels, {free_speed:.2f} m/s unloaded straight-line speed')
    clearance = (proxies[0]['position_m'][2]-proxies[0]['size_m'][2]/2+radius)*1000
    print(f'Collision proxies: {len(proxies)} box(es); lowest sits {clearance:.2f} mm above the wheel contact plane')
    if excluded and not collision_boxes:
        print(f'WARNING: {excluded} chassis component(s) reach below the proxy floor and are not represented in '
              'collision; review docs/BODY_MAPPING.md before trusting contact results')
    if clearance < 1:
        print('WARNING: the proxy has no ground clearance and will scrape once the wheels deflect under load')
    print('Provisional parameters:', ', '.join(profile['provisional']) or 'none')
    if visual_assembly:
        per_body = {}
        for mesh in profile['visual_meshes']:
            per_body[mesh['body']] = per_body.get(mesh['body'], 0)+1
        print('Visual meshes:', ', '.join(f'{k} {v}' for k, v in sorted(per_body.items())))
    print('This profile is not calibrated; compare against measured runs before trusting it.')
    return profile


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('body_manifest', type=Path)
    parser.add_argument('base_profile', type=Path)
    parser.add_argument('output_profile', type=Path)
    parser.add_argument('--name', required=True)
    parser.add_argument('--cartridge-rpm', type=int, required=True, choices=sorted(CARTRIDGES))
    parser.add_argument('--external-ratio', type=float, required=True,
                        help='wheel-side reduction, e.g. 2.0 for a 36T driving a 72T')
    parser.add_argument('--mass-kg', type=float, required=True)
    parser.add_argument('--com-offset-m', nargs=3, type=float, default=(0., 0., 0.))
    parser.add_argument('--chassis-inertia-kg-m2', nargs=3, type=float, default=None)
    parser.add_argument('--measured', action='append', default=[],
                        help='profile key confirmed by measurement; may repeat')
    parser.add_argument('--efficiency', type=float, default=None)
    parser.add_argument('--visual-assembly', type=Path, default=None,
                        help='assembly.json from pack-cad-meshes.py --bodies; binds meshes to their bodies')
    parser.add_argument('--proxy-floor-mm', type=float, default=0.,
                        help='height above the wheel contact plane where the derived chassis proxy starts')
    parser.add_argument('--collision-box', nargs=6, type=float, action='append', default=None,
                        metavar=('SX', 'SY', 'SZ', 'PX', 'PY', 'PZ'),
                        help='explicit chassis proxy box, size then position in metres; may repeat')
    args = parser.parse_args()
    make_profile(args.body_manifest, args.base_profile, args.output_profile, args.cartridge_rpm,
                 args.external_ratio, args.mass_kg, args.name, args.com_offset_m,
                 args.chassis_inertia_kg_m2, args.measured, args.efficiency,
                 collision_boxes=args.collision_box, proxy_floor_mm=args.proxy_floor_mm,
                 visual_assembly=args.visual_assembly)
