"""Body-mapping regression: axle recovery, quadrant roles, refusals and evidence.

Uses synthetic placements only; no private CAD is required. Runs on a plain
python3 interpreter because the mapper has no third-party dependencies.
"""
import importlib.util
import json
import math
from pathlib import Path
import tempfile

spec = importlib.util.spec_from_file_location('mapper', Path(__file__).resolve().parents[1]/'tools/map-assembly.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)

DIAMETER, WIDTH = 0.0825, 0.018


def wheel_component(identifier, position, axle, diameter=DIAMETER, width=WIDTH, name='3.25" Omni Wheel'):
    """A disc whose world bounding box matches its axle direction exactly."""
    size = [diameter*math.sqrt(max(0., 1-v*v))+width*abs(v) for v in axle]
    bounds = [[position[i]-size[i]/2 for i in range(3)], [position[i]+size[i]/2 for i in range(3)]]
    up = (0., 0., 1.)
    cross = [up[1]*axle[2]-up[2]*axle[1], up[2]*axle[0]-up[0]*axle[2], up[0]*axle[1]-up[1]*axle[0]]
    length = math.sqrt(sum(v*v for v in cross))
    first = [v/length for v in cross]
    second = [axle[1]*first[2]-axle[2]*first[1], axle[2]*first[0]-axle[0]*first[2], axle[0]*first[1]-axle[1]*first[0]]
    transform = [[second[r], axle[r], first[r], position[r]*1000] for r in range(3)]
    return {'id': identifier, 'name': name, 'triangles': 100,
            'bounds_m': bounds, 'transform_mm': transform}


def block(identifier, name, position, size=(0.02, 0.02, 0.02)):
    bounds = [[position[i]-size[i]/2 for i in range(3)], [position[i]+size[i]/2 for i in range(3)]]
    return {'id': identifier, 'name': name, 'triangles': 10, 'bounds_m': bounds,
            'transform_mm': [[1., 0., 0., position[0]*1000], [0., 1., 0., position[1]*1000],
                             [0., 0., 1., position[2]*1000]]}


def x_drive_components(height=0.04125, half_track=0.115, half_base=0.128, parallel_axles=False):
    """Four corner wheels with radial 45 degree axles, or a non-drivable variant.

    The parallel variant gives every wheel the same axle, so neither horizontal
    local axis can produce strafe and yaw independently.
    """
    components = []
    for index, (sx, sy) in enumerate(((-1, 1), (1, 1), (-1, -1), (1, -1))):
        position = (sx*half_track, sy*half_base, height)
        axle = (1., 0., 0.) if parallel_axles else (sx*math.sqrt(.5), sy*math.sqrt(.5), 0.)
        components.append(wheel_component(index, position, axle))
    return components


def build(root, components, name='assembly.json', **extra):
    manifest = {'schema_version': 1, 'source_file': 'fixture.step', 'source_sha256': 'f'*64,
                'components': components, 'native_loadable': True}
    manifest.update(extra)
    path = root/name
    path.write_text(json.dumps(manifest))
    return path


def expect_failure(call, fragment, message):
    try:
        call()
    except ValueError as error:
        assert fragment in str(error), f'{message}: unexpected error {error}'
    else:
        raise AssertionError(message)


def run():
    with tempfile.TemporaryDirectory(prefix='vex-map-test-') as tmp:
        root = Path(tmp)
        chassis = [block(10, '1 x 2 x 1 x 12 Aluminum C-Channel', (0., 0., .08)),
                   block(11, 'V5 Smart Motor (276-4840)', (.1, .05, .02))]
        source = build(root, x_drive_components()+chassis)
        result = m.map_assembly(source, root/'bodies.json', 'Omni', '+Y', 260.0)

        assert all(check['passed'] for check in result['checks']), result['checks']
        names = [body['name'] for body in result['bodies']]
        assert names == ['chassis', 'wheel0', 'wheel1', 'wheel2', 'wheel3'], names
        roles = [body['role'] for body in result['bodies'][1:]]
        assert roles == list(m.ROLES), roles
        # Tangential axles fit the same bounding boxes but would yield 135/45/45/135,
        # so these angles also prove the correct local axis was selected.
        assert [body['drive_angle_deg'] for body in result['bodies'][1:]] == [45., 135., 135., 45.]
        for body in result['bodies'][1:]:
            angle = math.radians(body['drive_angle_deg'])
            axle = body['axle_axis']
            assert abs(math.cos(angle)*axle[0]+math.sin(angle)*axle[1]) < 1e-9, 'drive must be perpendicular to axle'
            assert abs(body['outer_diameter_m']-DIAMETER) < 1e-6 and abs(body['width_m']-WIDTH) < 1e-6
            assert body['position_m'][2] == 0., 'wheel centres define the chassis frame height'
        assert result['bodies'][0]['components'] == [10, 11], 'unmapped parts stay rigid on the chassis'
        assert result['drivetrain']['rolling_radius_m'] == round(.26/(2*math.pi), 6)
        assert abs(result['drivetrain']['track_m']-.23) < 1e-6
        assert abs(result['drivetrain']['wheelbase_m']-.256) < 1e-6
        # Quadrant roles must follow the declared forward axis, not the CAD axes.
        rotated = m.map_assembly(source, root/'bodies-x.json', 'Omni', '+X', 260.0)
        assert rotated['frame']['yaw_deg'] == 90.
        assert rotated['bodies'][1]['components'] == [1], 'front-left changes with the forward axis'
        assert abs(rotated['drivetrain']['track_m']-.256) < 1e-6, 'track follows the chassis frame'

        # Mechanism components are assigned explicitly and leave the chassis.
        geared_parts = [block(12, '1 x 2 x 1 x 28 Aluminum C-Channel', (.11, .05, .25), (.014, .025, .356)),
                        block(13, '1 x 2 x 1 x 28 Aluminum C-Channel', (-.11, .05, .25), (.014, .025, .356))]
        mech_source = build(root, x_drive_components()+chassis+geared_parts, 'mech.json')
        mapped = m.map_assembly(mech_source, root/'mech-bodies.json', 'Omni', '+Y', 260.0,
                                mechanism_bodies=['lift:12,13'])
        lift = next(b for b in mapped['bodies'] if b['name'] == 'lift')
        assert lift['components'] == [12, 13], 'named components land on the mechanism body'
        assert lift['role'] == 'mechanism' and lift['bounds_m'][1][2] > lift['bounds_m'][0][2]
        chassis_body = mapped['bodies'][0]
        assert 12 not in chassis_body['components'] and 10 in chassis_body['components'], \
            'assigned parts leave the chassis and the rest stay'
        expect_failure(lambda: m.map_assembly(mech_source, root/'bad-body.json', 'Omni', '+Y', 260.0,
                                              mechanism_bodies=['turret:12']),
                       'assignable bodies are', 'unknown mechanism body accepted')
        expect_failure(lambda: m.map_assembly(mech_source, root/'dup-body.json', 'Omni', '+Y', 260.0,
                                              mechanism_bodies=['lift:12', 'claw:12']),
                       'claimed by both', 'component claimed by two bodies accepted')
        expect_failure(lambda: m.map_assembly(mech_source, root/'ghost-body.json', 'Omni', '+Y', 260.0,
                                              mechanism_bodies=['lift:999']),
                       'absent from the manifest', 'unknown component accepted')
        expect_failure(lambda: m.map_assembly(mech_source, root/'wheel-body.json', 'Omni', '+Y', 260.0,
                                              mechanism_bodies=['lift:0']),
                       'cannot also be mechanism parts', 'drive wheel reassigned to a mechanism')

        # A layout whose wheels share one axle keeps its bounding boxes but loses a
        # degree of freedom, and must be refused rather than mapped to an X-drive.
        degenerate = build(root, x_drive_components(parallel_axles=True)+chassis, 'parallel.json')
        expect_failure(lambda: m.map_assembly(degenerate, root/'parallel-bodies.json', 'Omni', '+Y'),
                       'axle_axis_margin', 'layout without yaw authority accepted')

        expect_failure(lambda: m.map_assembly(source, root/'bodies.json', 'Omni', '+Y'),
                       'output exists', 'existing manifest overwritten')
        expect_failure(lambda: m.map_assembly(source, root/'none.json', 'Flywheel', '+Y'),
                       'matched 0 components', 'missing wheel part accepted')
        expect_failure(lambda: m.map_assembly(source, root/'bad-axis.json', 'Omni', '+Z'),
                       'forward axis', 'vertical forward axis accepted')

        tilted = x_drive_components()
        camber = math.radians(8)
        tilted[0] = wheel_component(0, (-.115, .128, .04125),
                                    (-math.sqrt(.5)*math.cos(camber), math.sqrt(.5)*math.cos(camber), math.sin(camber)))
        expect_failure(lambda: m.map_assembly(build(root, tilted+chassis, 'tilted.json'),
                                              root/'tilted-bodies.json', 'Omni', '+Y'),
                       'axles_horizontal', 'cambered wheel accepted')

        stepped = x_drive_components()
        stepped[1] = wheel_component(1, (.115, .128, .045), (math.sqrt(.5), math.sqrt(.5), 0.))
        expect_failure(lambda: m.map_assembly(build(root, stepped+chassis, 'stepped.json'),
                                              root/'stepped-bodies.json', 'Omni', '+Y'),
                       'axles_coplanar', 'wheel at a different height accepted')

        mixed = x_drive_components()
        mixed[2] = wheel_component(2, (-.115, -.128, .04125), (-math.sqrt(.5), -math.sqrt(.5), 0.), diameter=.1016)
        expect_failure(lambda: m.map_assembly(build(root, mixed+chassis, 'mixed.json'),
                                              root/'mixed-bodies.json', 'Omni', '+Y'),
                       'wheel_diameters_agree', 'mismatched wheel sizes accepted')

        expect_failure(lambda: m.map_assembly(build(root, x_drive_components()+chassis, 'travel.json'),
                                              root/'travel-bodies.json', 'Omni', '+Y', 320.0),
                       'rolling_radius_vs_geometry', 'travel contradicting the geometry accepted')

        # Geometric gear evidence: a 36T driving a 72T on the wheel axle meshes at
        # the sum of pitch radii, and the wheel-axle gear is not assigned to the wheel.
        geared = x_drive_components()
        axle = (math.sqrt(.5), math.sqrt(.5), 0.)
        hub = (.115+axle[0]*.017, .128+axle[1]*.017, .04125)
        pinion = (hub[0]+2.25*.0254, hub[1], .04125)
        evidence_source = build(root, geared+chassis+[block(20, '72T High Strength Gear V2', hub, (.03, .03, .01)),
                                                      block(21, '36T Gear (276-2169-002)', pinion, (.03, .03, .01))],
                                'geared.json')
        geared_result = m.map_assembly(evidence_source, root/'geared-bodies.json', 'Omni', '+Y', 260.0)
        evidence = geared_result['bodies'][2]['external_ratio_evidence']
        assert evidence['candidate_external_ratio'] == 2.0, evidence
        assert evidence['wheel_gear_teeth'] == 72 and evidence['driving_gear_teeth'] == 36
        assert evidence['centre_error_m'] < 1.5e-3
        assert 20 in geared_result['bodies'][0]['components'], 'coaxial gear must stay under review'
        assert any(part['component'] == 20 for part in geared_result['bodies'][2]['coaxial_review_candidates'])

        # Ground contact follows the wheels; low hardware is reported, never silently kept.
        dragging = build(root, x_drive_components()+chassis+[block(30, '8T Sprocket, 6P', (.13, -.17, -.002), (.02, .02, .02))],
                         'dragging.json')
        contact = m.map_assembly(dragging, root/'dragging-bodies.json', 'Omni', '+Y', 260.0)
        assert contact['ground_contact']['components_below_wheels'][0]['component'] == 30
        floor = .04125-.26/(2*math.pi)
        assert abs(contact['ground_contact']['hardware_below_wheels_m']-(floor+.012)) < 1e-6
        assert abs(contact['ground_contact']['wheel_bottom_in_cad_m']-floor) < 1e-6
    print('PASS: axle recovery from oblique placements, quadrant roles and drive angles, forward-axis '
          'rotation, degenerate/cambered/stepped/mismatched refusals, mechanism body assignment and its refusals, gear-mesh evidence, ground-contact report')


if __name__ == '__main__':
    run()
