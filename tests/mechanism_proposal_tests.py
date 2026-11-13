"""Mechanism-proposal regression: catalogue reading, pivot axes, drive layout, refusals.

Uses synthetic placements only; no private CAD is required. When a converted local
assembly happens to be present it is additionally checked against the hand-built
1516X answers, because a proposer that cannot reproduce a known robot is not useful.
Runs on a plain python3 interpreter; the proposer has no third-party dependencies.
"""
import importlib.util
import json
import math
from pathlib import Path
import tempfile

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('proposer', ROOT/'tools/propose-mechanisms.py')
P = importlib.util.module_from_spec(spec)
spec.loader.exec_module(P)

failures = []


def check(condition, why):
    if not condition:
        failures.append(why)
        print(f'FAIL {why}')
    return condition


def component(identifier, name, position, axes=None):
    """A component whose transform columns are the given local axes."""
    axes = axes or [(1., 0., 0.), (0., 1., 0.), (0., 0., 1.)]
    transform = [[axes[c][r] for c in range(3)] + [position[r]*1000] for r in range(3)]
    transform.append([0., 0., 0., 1.])
    return {'id': identifier, 'name': name, 'path': [name], 'triangles': 100,
            'bounds_m': [[p-.02 for p in position], [p+.02 for p in position]],
            'transform_mm': transform}


def frame_for(axle):
    """A right-handed frame whose local X is `axle`."""
    up = (0., 0., 1.)
    y = [up[1]*axle[2]-up[2]*axle[1], up[2]*axle[0]-up[0]*axle[2], up[0]*axle[1]-up[1]*axle[0]]
    length = math.sqrt(sum(v*v for v in y)) or 1
    y = [v/length for v in y]
    z = [axle[1]*y[2]-axle[2]*y[1], axle[2]*y[0]-axle[0]*y[2], axle[0]*y[1]-axle[1]*y[0]]
    return [tuple(axle), tuple(y), tuple(z)]


OMNI = '3.25" Anti-Static Omni-Directional Wheel (260mm Travel) (276-8026)'
MOTOR6 = 'V5 Smart Motor (6:1) (276-4840)'
MOTOR18 = 'V5 Smart Motor (18:1) (276-4840)'
GEAR60 = '60T High Strength Gear V2 (276-7748)'
GEAR12 = '12T High Strength Gear (276-2251)'


def wheel_vertices(components):
    """The corners of a 28 mm wide, 82.5 mm across disc for every wheel, in its own
    frame, whose local X is the axle (frame_for). The proposer measures a wheel's axle
    as its thinnest local dimension; a fixture has to state that geometry rather than
    rely on which horizontal axis is listed first."""
    vertices = {}
    for c in components:
        if 'Wheel' not in c['name']:
            continue
        t = c['transform_mm']
        axes = [[t[r][k] for r in range(3)] for k in range(3)]
        centre = [t[r][3] / 1000 for r in range(3)]
        half = (.014, .04125, .04125)
        vertices[c['id']] = [[centre[a] + sum((1 if n >> i & 1 else -1) * half[i] * axes[i][a] for i in range(3))
                              for a in range(3)] for n in range(8)]
    return vertices


def propose(components, bounds=None, vertices=None):
    report = P.Report()
    found = P.catalogue(components, report)
    drivetrain = P.propose_drivetrain(found['wheels'], report,
                                      wheel_vertices(components) if vertices is None else vertices)
    module, meshes = P.solve_module(found['gears'], report, .03)
    pivots = P.propose_pivots(found['gears'], report, .002)
    return found, drivetrain, module, pivots, report


# --- the catalogue states things outright -------------------------------------
found, _, _, _, report = propose([
    component(0, OMNI, (.11, .13, .0413), frame_for((.707, .707, 0.))),
    component(1, MOTOR6, (0., 0., .1)),
    component(2, MOTOR18, (0., .05, .1)),
    component(3, 'V5 Smart Motor (5.5W) (276-4842)', (0., .1, .1)),
])
check(abs(found['wheels'][0]['diameter_m']-3.25*.0254) < 1e-9,
      'wheel diameter comes from the part name')
rpm = {m['name']: m['free_rpm'] for m in found['motors']}
check(rpm[MOTOR6] == 600 and rpm[MOTOR18] == 200,
      'cartridge ratio in the part name gives the free speed')
colours = {m['free_rpm']: m['colour'] for m in found['motors'] if m['colour']}
check(colours[600] == 'blue' and colours[200] == 'green', 'cartridge colours follow the ratio')
check(not any('11W motors do not state a cartridge' in p for p in report.problems),
      'a 5.5W motor without a cartridge is not reported as a defect')

# --- an 11W motor with no cartridge IS a gap ----------------------------------
_, _, _, _, report = propose([
    component(0, OMNI, (.11, .13, .0413), frame_for((.707, .707, 0.))),
    component(1, 'V5 Smart Motor (276-4840)', (0., 0., .1)),
])
check(any('11W motors do not state a cartridge' in p for p in report.problems),
      'an 11W motor with no stated cartridge is reported')

# --- drive layout: X-drive, parallel, and a refusal ---------------------------
def wheels_with(axles):
    corners = [(.11, .13), (.11, -.13), (-.11, -.13), (-.11, .13)]
    return [component(i, OMNI, (corners[i][0], corners[i][1], .0413), frame_for(axles[i]))
            for i in range(4)]


d = 1/math.sqrt(2)
_, drivetrain, _, _, report = propose(wheels_with([(d, d, 0.), (d, -d, 0.), (d, d, 0.), (d, -d, 0.)]))
check(drivetrain['layout'] == 'x_drive', 'four axles on two perpendicular diagonals is an X-drive')
# A wheels-only fixture legitimately has no gears, so only drivetrain problems matter.
check(not [p for p in report.problems if 'drive' in p or 'level' in p or 'wheel' in p],
      f'a clean X-drive raises no drivetrain problems, got {report.problems}')
check(abs(drivetrain['wheel_radius_m']-3.25*.0254/2) < 1e-9, 'wheel radius is half the named diameter')

_, drivetrain, _, _, _ = propose(wheels_with([(1., 0., 0.)]*4))
check(drivetrain['layout'] == 'parallel', 'four parallel axles is a tank drive')

_, drivetrain, _, _, report = propose(wheels_with(
    [(1., 0., 0.), (d, d, 0.), (0., 1., 0.), (d, -d, 0.)]))
check(drivetrain['layout'] is None and any('neither an X-drive' in p for p in report.problems),
      'three axle directions is refused rather than guessed')

# --- a wheel set at different heights is refused ------------------------------
mixed = wheels_with([(d, d, 0.), (d, -d, 0.), (d, d, 0.), (d, -d, 0.)])
mixed[2]['transform_mm'][2][3] += 20
_, _, _, _, report = propose(mixed)
check(any('sitting level' in p for p in report.problems),
      'wheel centres at different heights are reported')

# --- pivots: a coaxial identical pair is a joint, one gear is not -------------
base = wheels_with([(d, d, 0.), (d, -d, 0.), (d, d, 0.), (d, -d, 0.)])
_, _, _, pivots, _ = propose(base + [
    component(10, GEAR60, (+.0811, .0979, .1862)),
    component(11, GEAR60, (-.0845, .0979, .1862)),
])
check(len(pivots) == 1, f'one pivot from one coaxial pair, got {len(pivots)}')
if pivots:
    p = pivots[0]
    check(abs(abs(p['axis'][0])-1) < 1e-6 and abs(p['axis'][1]) < 1e-6 and abs(p['axis'][2]) < 1e-6,
          f'the pivot axis is the shared gear axis, got {p["axis"]}')
    check(abs(p['origin_m'][1]-.0979) < 1e-4 and abs(p['origin_m'][2]-.1862) < 1e-4,
          f'the pivot passes through the gear centres, got {p["origin_m"]}')
    check(abs(p['span_m']-.1656) < 1e-3, f'the span is the axial separation, got {p["span_m"]}')
    check(p['teeth'] == 60, 'the pivot records the tooth count it was found by')

_, _, _, pivots, report = propose(base + [component(10, GEAR60, (0., .0979, .1862))])
check(not pivots and any('no coaxial identical-gear pair' in p for p in report.problems),
      'a single gear is not a pivot, and the absence is reported')

# --- two different gears on one axis are a compound, not a pivot --------------
_, _, _, pivots, _ = propose(base + [
    component(10, GEAR60, (+.05, .0979, .1862)),
    component(11, GEAR12, (-.05, .0979, .1862)),
])
check(not pivots, 'two different tooth counts on one axis is not proposed as a pivot')

# --- gear ratios: implausible spacing must not produce a module ---------------
_, _, module, _, report = propose(base + [
    component(10, GEAR60, (0., .10, .20)),
    component(11, '72T High Strength Gear V2 (276-7573)', (0., .40, .20)),
])
check(module is None and any('gear ratios not derived' in p for p in report.problems),
      'gears 300 mm apart do not establish a gear module')

# --- against the real robot, when its converted assembly is present -----------
real = sorted(ROOT.glob('robots/*/local-assets/*/assembly.json'))
if real:
    data = json.loads(real[-1].read_text())
    wheels = {c['id'] for c in data['components'] if 'Wheel' in c['name']}
    measured = P.component_vertices(real[-1], data, wheels)
    check(set(measured) == wheels, f'every real wheel is measured from its own mesh ({len(measured)} of {len(wheels)})')
    _, drivetrain, _, pivots, _ = propose(data['components'], data.get('bounds_m'), measured)
    print(f'\nreal assembly: {real[-1].relative_to(ROOT)}')
    check(drivetrain and drivetrain['layout'] == 'x_drive', 'the real robot reads as an X-drive')
    # The profile documents the wrist pivot as the common axis of the two 60T gears
    # at CAD Y=97.882 mm, Z=186.166 mm.
    wrist = next((p for p in pivots if p['teeth'] == 60), None)
    if check(wrist is not None, 'the real wrist pivot is proposed'):
        dy = abs(wrist['origin_m'][1]-.097882)
        dz = abs(wrist['origin_m'][2]-.186166)
        print(f'  wrist pivot off by {dy*1000:.3f} mm in Y, {dz*1000:.3f} mm in Z')
        check(dy < .0005 and dz < .0005, 'the proposed wrist pivot matches the documented one')
        check(abs(abs(wrist['axis'][0])-1) < 1e-3, 'the proposed wrist axis is X')
    profile = json.loads((real[-1].parents[2]/'robot.json').read_text())
    derived, declared = drivetrain['wheel_radius_m'], profile['wheel_radius_m']
    print(f'  wheel radius: catalogue {derived:.5f} m vs profile {declared:.5f} m '
          f'({abs(derived-declared)*1000:.3f} mm apart)')
    check(abs(derived-declared) < .0005, 'the catalogue wheel radius matches the profile')
else:
    print('\nno converted local assembly present; synthetic checks only')

if failures:
    print(f'\n{len(failures)} mechanism-proposal test(s) failed')
    raise SystemExit(1)
print('\nPASS: mechanism proposal reads the catalogue, derives pivots and layout, and refuses')
