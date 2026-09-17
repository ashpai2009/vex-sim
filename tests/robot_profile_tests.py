"""Profile generation regression: drivetrain inputs, proxies, mesh binding, refusals.

Synthetic manifests only; runs on a plain python3 interpreter.
"""
import importlib.util
import json
import math
from pathlib import Path
import tempfile

spec = importlib.util.spec_from_file_location('generator', Path(__file__).resolve().parents[1]/'tools/make-robot-profile.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
RADIUS = 0.26/(2*math.pi)
BASE = Path(__file__).resolve().parents[1]/'robots/example/robot.json'


def manifest(radius=RADIUS, low_z=None):
    wheels = []
    for index, (role, sx, sy) in enumerate((('front_left', -1, 1), ('front_right', 1, 1),
                                            ('rear_left', -1, -1), ('rear_right', 1, -1))):
        wheels.append({'name': f'wheel{index}', 'role': role, 'components': [index],
                       'position_m': [sx*.115, sy*.128, 0.], 'axle_axis': [sx*.7071, sy*.7071, 0.],
                       'drive_angle_deg': 135. if sx == sy else 45., 'width_m': .018,
                       'outer_diameter_m': 2*radius,
                       'cad_to_body': {'rotation_deg': [0., 0., 0.], 'translation_m': [-sx*.115, -sy*.128, 0.]},
                       'bounds_m': [[-radius, -radius, -radius], [radius, radius, radius]],
                       'coaxial_review_candidates': [], 'external_ratio_evidence': None})
    chassis = {'name': 'chassis', 'role': 'frame', 'components': [10, 11],
               'cad_to_body': {'rotation_deg': [0., 0., 0.], 'translation_m': [0., 0., -.04]},
               'bounds_m': [[-.2, -.22, low_z if low_z is not None else -.02], [.2, .2, .42]]}
    return {'schema_version': 1, 'source_sha256': 'a'*64,
            'frame': {'forward_axis_in_cad': '+Y', 'yaw_deg': 0.},
            'drivetrain': {'type': 'x_drive', 'wheel_count': 4, 'rolling_radius_m': radius,
                           'rolling_radius_source': 'fixture', 'track_m': .23, 'wheelbase_m': .256},
            'bodies': [chassis]+wheels,
            'ground_contact': {'chassis_underside_histogram': [{'height_above_contact_mm': 0, 'components': 2},
                                                              {'height_above_contact_mm': 20, 'components': 3}],
                               'components_below_wheels': []},
            'checks': [{'name': 'wheel_count', 'passed': True}]}


def expect_failure(call, fragment, message):
    try:
        call()
    except ValueError as error:
        assert fragment in str(error), f'{message}: unexpected error {error}'
    else:
        raise AssertionError(message)


def run():
    with tempfile.TemporaryDirectory(prefix='vex-profile-test-') as tmp:
        root = Path(tmp)
        source = root/'bodies.json'
        source.write_text(json.dumps(manifest()))
        profile = m.make_profile(source, BASE, root/'robot.json', 600, 2.0, 7.5, 'Fixture robot')

        assert profile['drivetrain_type'] == 'x_drive' and profile['cad_preview'] is False
        assert [w['drive_angle_deg'] for w in profile['wheels']] == [45., 135., 135., 45.]
        assert profile['wheel_radius_m'] == RADIUS
        assert profile['free_speed_rpm'] == 600 and profile['stall_torque_nm'] == m.CARTRIDGES[600]
        assert profile['external_ratio'] == 2.0 and profile['mass_kg'] == 7.5
        # The chassis frame is at axle height, so the robot rests exactly on its wheels.
        assert profile['wheel_offset_z_m'] == 0.0 and profile['start_z_m'] == RADIUS
        assert abs(profile['width_m']-.4) < 1e-9 and abs(profile['length_m']-.42) < 1e-9
        assert 'mass_kg' in profile['provisional'] and 'com_offset_m' in profile['provisional']
        assert 'chassis_inertia_kg_m2' not in profile['provisional'], 'absent inertia is not claimed'
        assert profile['cad_body_mapping']['cartridge_rpm'] == 600
        box = profile['collision_boxes'][0]
        assert box['position_m'][2]-box['size_m'][2]/2 >= -RADIUS-1e-6, 'proxy stays above the contact plane'
        assert 'visual_meshes' not in profile, 'no meshes unless an assembly is supplied'

        measured = m.make_profile(source, BASE, root/'measured.json', 200, 1.0, 7.5, 'Measured',
                                  com_offset_m=(0., -.01, .05), inertia_kg_m2=(.05, .05, .08),
                                  measured=['mass_kg', 'com_offset_m', 'chassis_inertia_kg_m2'])
        assert measured['com_offset_m'] == [0., -.01, .05]
        assert measured['chassis_inertia_kg_m2'] == [.05, .05, .08]
        for name in ('mass_kg', 'com_offset_m', 'chassis_inertia_kg_m2'):
            assert name not in measured['provisional'], 'measured parameters are not listed as provisional'
        assert 'efficiency' in measured['provisional']

        # Chassis geometry below the wheels is clipped out of the proxy, never
        # modelled as a surface the robot would rest on.
        deep = root/'deep.json'
        deep.write_text(json.dumps(manifest(low_z=-.05)))
        clipped = m.make_profile(deep, BASE, root/'deep-robot.json', 600, 2., 7.5, 'Deep')
        box = clipped['collision_boxes'][0]
        assert abs(box['position_m'][2]-box['size_m'][2]/2+RADIUS) < 1e-6, 'proxy floor is the contact plane'
        expect_failure(lambda: m.make_profile(source, BASE, root/'low-box.json', 600, 2., 7.5, 'Low',
                                              collision_boxes=[[.3, .3, .3, 0., 0., 0.]]),
                       'below the wheel contact plane', 'explicit box below the contact plane accepted')
        lifted = m.make_profile(deep, BASE, root/'lifted.json', 600, 2., 7.5, 'Lifted', proxy_floor_mm=20)
        box = lifted['collision_boxes'][0]
        assert abs(box['position_m'][2]-box['size_m'][2]/2-(-RADIUS+.02)) < 1e-6

        explicit = m.make_profile(source, BASE, root/'explicit.json', 600, 2., 7.5, 'Explicit',
                                  collision_boxes=[[.3, .3, .1, 0., 0., .1], [.2, .2, .2, 0., 0., .3]])
        assert len(explicit['collision_boxes']) == 2

        # Packed meshes bind to the body they were split for, with that body's transform.
        packed = {'packing': {'body_manifest': 'bodies.json'},
                  'visual_meshes': [{'body': 'chassis', 'file': 'chassis-00-00.stl', 'rgba': [.5, .5, .5, 1]},
                                    {'body': 'wheel1', 'file': 'wheel1-04-00.stl', 'rgba': [.1, .1, .1, 1]}]}
        (root/'packed.json').write_text(json.dumps(packed))
        bound = m.make_profile(source, BASE, root/'bound.json', 600, 2., 7.5, 'Bound',
                               visual_assembly=root/'packed.json')
        assert [mesh['body'] for mesh in bound['visual_meshes']] == ['chassis', 'wheel1']
        assert bound['visual_meshes'][0]['position_m'] == [0., 0., -.04]
        assert bound['visual_meshes'][1]['position_m'] == [-.115, -.128, 0.], 'wheel meshes centre on their own body'

        stale = {'packing': {'body_manifest': 'other.json'}, 'visual_meshes': []}
        (root/'stale.json').write_text(json.dumps(stale))
        expect_failure(lambda: m.make_profile(source, BASE, root/'stale-robot.json', 600, 2., 7.5, 'Stale',
                                              visual_assembly=root/'stale.json'),
                       're-run pack-cad-meshes.py', 'meshes from another manifest accepted')

        expect_failure(lambda: m.make_profile(source, BASE, root/'robot.json', 600, 2., 7.5, 'Existing'),
                       'output exists', 'existing profile overwritten')
        expect_failure(lambda: m.make_profile(source, BASE, root/'bad-cart.json', 350, 2., 7.5, 'Cartridge'),
                       'cartridge must be', 'unsupported cartridge accepted')
        expect_failure(lambda: m.make_profile(source, BASE, root/'bad-ratio.json', 600, 0., 7.5, 'Ratio'),
                       'external_ratio', 'zero reduction accepted')
        expect_failure(lambda: m.make_profile(source, BASE, root/'bad-mass.json', 600, 2., 0., 'Mass'),
                       'mass_kg', 'zero mass accepted')
        expect_failure(lambda: m.make_profile(source, BASE, root/'bad-measured.json', 600, 2., 7.5, 'Measured',
                                              measured=['top_speed']),
                       'must be profile keys', 'unknown measured parameter accepted')
        failing = root/'failing.json'
        data = manifest()
        data['checks'][0]['passed'] = False
        failing.write_text(json.dumps(data))
        expect_failure(lambda: m.make_profile(failing, BASE, root/'failing-robot.json', 600, 2., 7.5, 'Failing'),
                       'failing checks', 'manifest with failing checks accepted')
    print('PASS: drivetrain inputs and cartridge torque, wheel layout, contact-plane proxies and explicit boxes, '
          'measured vs provisional parameters, per-body mesh binding, stale/invalid input refusals')


if __name__ == '__main__':
    run()
