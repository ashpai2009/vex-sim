"""Moving-part mapper: exhaustive assignment, honest doubt, and motion proofs.

Synthetic components only; no private CAD is needed. The point of each case is
that the mapper refuses or flags rather than quietly producing a manifest that
looks finished, because a manifest that looks finished and is wrong is the
failure this tool exists to catch.
"""
import importlib.util
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('mapper', ROOT/'tools/map-bodies.py')
M = importlib.util.module_from_spec(spec)
spec.loader.exec_module(M)

failures = []


def check(condition, why):
    if not condition:
        failures.append(why)
    print(('PASS ' if condition else 'FAIL ') + why)
    return condition


def part(identifier, name, centre, size=.02):
    half = size / 2
    return {'id': identifier, 'name': name, 'path': [name], 'triangles': 24,
            'bounds_m': [[c - half for c in centre], [c + half for c in centre]],
            'transform_mm': [[1, 0, 0, centre[0]*1000], [0, 1, 0, centre[1]*1000],
                             [0, 0, 1, centre[2]*1000], [0, 0, 0, 1]]}


def assembly(components, path):
    path.write_text(json.dumps({'schema_version': 1, 'source_file': 'synthetic.step',
                                'source_sha256': '0'*64, 'components': components}))
    return path


def run(components, bodies, tmp):
    report = M.Report()
    assembly(components, tmp)
    manifest = M.build(tmp, {'bodies': bodies}, None, report)
    return manifest, report


def main(tmp):
    frame = [part(i, f'C-Channel {i}', (.05 * i - .1, 0, .02)) for i in range(4)]
    arm_parts = [part(10 + i, f'Arm plate {i}', (0, .05 + .04 * i, .30)) for i in range(3)]
    arm = {'name': 'arm', 'parent': 'chassis', 'joint': 'hinge',
           'axis': [1, 0, 0], 'pivot_m': [0, 0, .30], 'min': 0, 'max': 90, 'start': 0,
           'command': 'arm', 'motors': 1, 'cartridge_rpm': 200, 'output_per_motor_rev': .2,
           'region': {'min_m': [-.1, .02, .26], 'max_m': [.1, .2, .34]}}
    chassis = {'name': 'chassis', 'joint': 'fixed'}

    # --- every component lands exactly once ----------------------------------
    manifest, report = run(frame + arm_parts, [chassis, dict(arm)], tmp)
    placed = [i for body in manifest['bodies'] for i in body['components']]
    check(sorted(placed) == sorted(c['id'] for c in frame + arm_parts),
          'every component is assigned to exactly one body')
    check(not report.problems, 'a sound assignment reports no problems')
    check(len(manifest['bodies'][1]['components']) == 3, 'a region claims the parts inside it')

    # --- doubt is reported, not resolved -------------------------------------
    straddler = part(99, 'Screw through the joint', (0, .021, .30), size=.04)
    manifest, _ = run(frame + arm_parts + [straddler], [chassis, dict(arm)], tmp)
    flagged = {entry['id'] for entry in manifest['review']}
    check(99 in flagged, 'a part crossing a body boundary is flagged for review')
    near = part(98, 'Nut beside the arm', (0, .0, .245))
    manifest, _ = run(frame + arm_parts + [near], [chassis, dict(arm)], tmp)
    check(98 in {e['id'] for e in manifest['review']},
          'a part left on the frame but sitting against a moving body is flagged too')

    # --- the decisions a reviewer makes outrank the geometry ------------------
    explicit = dict(arm, components=[0])
    manifest, _ = run(frame + arm_parts, [chassis, explicit], tmp)
    check(0 in manifest['bodies'][1]['components'], 'an explicitly listed id goes where it is told')
    patterned = dict(arm, name_patterns=[r'^C-Channel 3$'])
    manifest, _ = run(frame + arm_parts, [chassis, patterned], tmp)
    check(3 in manifest['bodies'][1]['components'], 'a name pattern claims what it matches')
    _, report = run(frame + arm_parts, [chassis, dict(arm, name_patterns=['Sprocket'])], tmp)
    check(any('matched nothing' in p for p in report.problems),
          'a pattern that matches nothing is reported rather than ignored')

    # --- refusals -------------------------------------------------------------
    _, report = run(frame + arm_parts, [chassis, dict(arm, min=None)], tmp)
    check(any('travel is not measured' in p for p in report.problems),
          'a joint with no measured travel is refused: CAD never states how far it turns')
    _, report = run(frame + arm_parts, [chassis, dict(arm, output_per_motor_rev=None)], tmp)
    check(any('output_per_motor_rev' in p for p in report.problems),
          'a driven joint with no ratio is refused')
    _, report = run(frame + arm_parts, [chassis, dict(arm, axis=None, pivot_m=None)], tmp)
    check(any('no axis or pivot' in p for p in report.problems), 'a joint with no axis is refused')
    _, report = run(frame + arm_parts, [chassis, dict(arm, pivot_from_proposal=[1, 2])], tmp)
    check(any('not one of the CAD proposal' in p for p in report.problems),
          'a pivot that is not in the proposal is refused rather than invented')
    empty = {'name': 'ghost', 'parent': 'chassis', 'joint': 'hinge', 'axis': [1, 0, 0],
             'pivot_m': [0, 0, .5], 'min': 0, 'max': 10,
             'region': {'min_m': [9, 9, 9], 'max_m': [10, 10, 10]}}
    _, report = run(frame + arm_parts, [chassis, dict(arm), empty], tmp)
    check(any('floats' in p for p in report.problems), 'a body with no components is refused')

    # --- the contract: every component assigned once, or excluded with a reason
    manifest, report = run(frame + arm_parts, [chassis, dict(arm)], tmp)
    coverage = manifest['coverage']
    check(coverage['assigned'] + coverage['excluded'] == coverage['components'],
          'assigned plus excluded accounts for the whole assembly')

    def with_exclude(exclusion, bodies=None):
        report = M.Report()
        assembly(frame + arm_parts, tmp)
        spec = {'bodies': bodies or [chassis, dict(arm)], 'exclude': [exclusion]}
        return M.build(tmp, spec, None, report), report

    manifest, report = with_exclude({'components': [0],
                                     'reason': 'a shipping brace that came along in the export'})
    check(manifest and not report.problems and manifest['coverage']['excluded'] == 1,
          'a component can be excluded from the robot outright')
    check(manifest and 0 not in [i for b in manifest['bodies'] for i in b['components']],
          'an excluded component is in no body at all')
    check(manifest and manifest['excluded'][0]['reason'].startswith('a shipping brace'),
          'the exclusion keeps the reason it was given')
    _, report = with_exclude({'components': [0], 'reason': 'junk'})
    check(any('needs a reason of its own' in p for p in report.problems),
          'an exclusion without a real reason is refused')
    _, report = with_exclude({'components': [4242], 'reason': 'not part of this robot at all'})
    check(any('does not contain' in p for p in report.problems),
          'excluding a component the assembly does not have is refused')
    _, report = with_exclude({'name_patterns': ['Nothing matches this'],
                              'reason': 'field tiles that came along in the export'})
    check(any('matched nothing' in p for p in report.problems),
          'an exclusion pattern that matches nothing is refused')
    _, report = with_exclude({'components': [10], 'reason': 'not part of this robot at all'},
                             bodies=[chassis, dict(arm, components=[10])])
    check(any('both excluded and assigned' in p for p in report.problems),
          'a component both excluded and assigned is refused rather than silently resolved')

    # --- unknown, duplicate and missing references ----------------------------
    def with_bodies(bodies):
        report = M.Report()
        assembly(frame + arm_parts, tmp)
        return M.build(tmp, {'bodies': bodies}, None, report), report

    _, report = with_bodies([chassis, dict(arm), dict(arm)])
    check(any('two bodies are both called' in p for p in report.problems),
          'two bodies with one name are refused')
    _, report = with_bodies([chassis, dict(arm, wrist_angle=5)])
    check(any('unknown key' in p for p in report.problems),
          'a key nothing reads is refused rather than silently ignored')
    _, report = with_bodies([chassis, dict(arm, parent='nowhere')])
    check(any('not a body in this file' in p for p in report.problems),
          'a parent that is not a body in the file is refused')
    _, report = with_bodies([chassis, dict(arm, components=[4242])])
    check(any('does not contain' in p for p in report.problems),
          'assigning a component the assembly does not have is refused')
    _, report = with_bodies([dict(arm)])
    check(any('needs a chassis body' in p for p in report.problems),
          'an assignment with no chassis is refused')
    _, report = with_bodies([chassis, dict(arm, components=[10]), dict(arm, name='other',
                                                                       components=[10])])
    check(any('listed explicitly under both' in p for p in report.problems),
          'one component explicitly claimed by two bodies is refused')
    _, report = with_bodies([chassis, dict(arm, parent='second'),
                             dict(arm, name='second', parent='arm')])
    check(any('loops back on itself' in p for p in report.problems),
          'a parent chain that loops is refused as a bad assignment, not as a crash')

    # --- motion proofs --------------------------------------------------------
    # A pivot metres away from the parts it supposedly turns: every pose is
    # individually plausible, and the sweep is not.
    far = dict(arm, pivot_m=[0, 0, -2.0])
    _, report = run(frame + arm_parts, [chassis, far], tmp)
    check(any('below the wheel contact plane' in p or 'from the robot origin' in p or 'jumps' in p
              for p in report.problems),
          'a pivot in the wrong place is caught by replaying the travel, not by looking at rest')
    # A bearing sitting on the pivot turns with the arm and never translates. That
    # is what a bearing on its own axis does, so it is noted and not called an error;
    # calling it one would train a reviewer to ignore the report.
    on_axis = part(50, 'Bearing on the pivot', (0, 0, .30))
    _, report = run(frame + arm_parts + [on_axis], [chassis, dict(arm, components=[50])], tmp)
    check(not report.problems and any('on the joint axis' in line for line in report.lines),
          'a part on the joint axis is noted as turning in place, not reported as misassigned')
    # A slide translates everything it carries, so a part that holds still under one
    # is genuinely on the parent.
    stuck = {'name': 'tray', 'parent': 'chassis', 'joint': 'slide', 'axis': [0, 0, 1],
             'pivot_m': [0, 0, .1], 'min': .2, 'max': .2, 'components': [50]}
    _, report = run(frame + arm_parts + [on_axis], [chassis, stuck], tmp)
    check(any('travel' in p for p in report.problems),
          'a slide with no travel at all is refused before anything is replayed')
    # A slide is replayed the same way.
    slide = {'name': 'lift', 'parent': 'chassis', 'joint': 'slide', 'axis': [0, 0, 1],
             'pivot_m': [0, 0, .1], 'min': 0, 'max': .5, 'command': 'lift', 'motors': 1,
             'cartridge_rpm': 600, 'output_per_motor_rev': .04,
             'region': {'min_m': [-.1, .02, .26], 'max_m': [.1, .2, .34]}}
    _, report = run(frame + arm_parts, [chassis, slide], tmp)
    check(not report.problems, 'a sound slide replays cleanly through its travel')
    # Stacked joints: the arm hangs off the lift, so the arm's parts have to be
    # carried by both. A manifest that only applies the nearest joint is wrong.
    stacked_arm = dict(arm, parent='lift', region={'min_m': [-.1, .04, .26], 'max_m': [.1, .2, .34]})
    stacked_lift = dict(slide, region={'min_m': [-.1, .02, .26], 'max_m': [.1, .039, .34]})
    manifest, report = run(frame + arm_parts + [part(60, 'Lift rail', (0, .03, .30))],
                           [chassis, stacked_lift, stacked_arm], tmp)
    rest = M.pose_positions({**manifest, 'bodies': [dict(b, _centres={
        i: M.centre(next(c for c in frame + arm_parts + [part(60, 'Lift rail', (0, .03, .30))]
                         if c['id'] == i)) for i in b['components']}) for b in manifest['bodies']]},
        {'lift': 1., 'arm': 0.})
    check(abs(rest[10][2] - (.30 + .5)) < 1e-6,
          'a joint on top of another carries its parts through both')

    if failures:
        print(f'\n{len(failures)} body-mapping test(s) failed')
        return 1
    print('\nPASS: exhaustive assignment, reported doubt, refusals and motion proofs')
    return 0


if __name__ == '__main__':
    import tempfile
    with tempfile.TemporaryDirectory() as directory:
        raise SystemExit(main(Path(directory)/'assembly.json'))
