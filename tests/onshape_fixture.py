"""A synthetic fetched Onshape document, shaped like what fetch-onshape.py writes.

The robot is the kind the import has to handle without being told anything about it:
a six-omni tank drive (three wheels a side, each side chained with gear relations,
a motor per wheel), a slider lift driven through a rack-and-pinion relation, a claw
on the lift with mate limits, an intake roller mated inside its own sub-assembly,
and screws nobody mated. Every response follows the structure of Onshape's real
assembly, feature and mass-property responses, so the converter reads it through the
same code paths it uses for a real document.

    python3 tests/onshape_fixture.py OUT_DIR     # write one to look at
"""
import hashlib
import json
import math
import struct
import sys
from pathlib import Path

DOC = 'a' * 24
MICRO = 'b' * 24
ELEMENT = 'c' * 24
LINKED = 'd' * 24      # the VEX parts library lives in another document
INTAKE_ELEMENT = 'e' * 24

OMNI = '3.25" Omni-Directional Wheel (276-8026)'
MOTOR_BLUE = 'V5 Smart Motor (6:1) (276-4840)'
MOTOR_GREEN = 'V5 Smart Motor (18:1) (276-4840)'
MOTOR_RED = 'V5 Smart Motor (36:1) (276-4840)'
CHANNEL = '1 x 2 x 1 x 25 Aluminum C-Channel (276-2289)'
SCREW = '8-32 x 0.375" Star Drive Screw (276-4990)'
SPROCKET = '12T High Strength Sprocket (276-7843)'
FLEX = '2" Flex Wheel (60A Durometer) (217-6451)'

PROGRAM = '''#include "main.h"
#include "lemlib/api.hpp"
pros::Controller master(pros::E_CONTROLLER_MASTER);
pros::MotorGroup left_mg({-1, -2, -3}, pros::MotorGearset::blue);
pros::MotorGroup right_mg({4, 5, 6}, pros::MotorGearset::blue);
pros::Motor lift(7, pros::MotorGearset::green);
pros::Motor claw(8, pros::MotorGearset::red);
pros::Motor intake(9, pros::MotorGearset::blue);
lemlib::Drivetrain drivetrain(&left_mg, &right_mg, 11.0, lemlib::Omniwheel::NEW_325, 600, 2);

void opcontrol() {
  while (true) {
    int dir = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int turn = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
    left_mg.move(dir + turn);
    right_mg.move(dir - turn);
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) lift.move(127);
    else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) lift.move(-127);
    else lift.move(0);
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) claw.move(100);
    else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) claw.move(-100);
    else claw.move(0);
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_Y)) intake.move(127);
    else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_B)) intake.move(-127);
    else intake.move(0);
    pros::delay(20);
  }
}
'''


def box_stl(size):
    """A closed box centred on the part origin, binary STL, metres."""
    hx, hy, hz = (s / 2 for s in size)
    corners = [(x, y, z) for x in (-hx, hx) for y in (-hy, hy) for z in (-hz, hz)]
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    records = b''
    for a, b, c, d in quads:
        for tri in ((a, b, c), (a, c, d)):
            records += struct.pack('<12fH', 0, 0, 0, *corners[tri[0]], *corners[tri[1]], *corners[tri[2]], 0)
    return b'fixture'.ljust(80, b'\0') + struct.pack('<I', len(records) // 50) + records


def box_triangles(size):
    hx, hy, hz = (v / 2 for v in size)
    corners = [(x, y, z) for x in (-hx, hx) for y in (-hy, hy) for z in (-hz, hz)]
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    return corners, [t for a, b, c, d in quads for t in ((a, b, c), (a, c, d))]


def write_glb(path, nodes, roots, meshes):
    """A minimal binary glTF: `meshes` are (corners, triangles, rgba)."""
    binary, accessors, views, gltf_meshes, materials = b'', [], [], [], []
    for corners, triangles, rgba in meshes:
        start = len(binary)
        binary += b''.join(struct.pack('<3f', *c) for c in corners)
        views.append({'buffer': 0, 'byteOffset': start, 'byteLength': len(binary) - start})
        accessors.append({'bufferView': len(views) - 1, 'componentType': 5126, 'count': len(corners), 'type': 'VEC3',
                          'min': [min(c[a] for c in corners) for a in range(3)],
                          'max': [max(c[a] for c in corners) for a in range(3)]})
        start = len(binary)
        binary += b''.join(struct.pack('<3H', *t) for t in triangles)
        binary += b'\0' * (-len(binary) % 4)
        views.append({'buffer': 0, 'byteOffset': start, 'byteLength': 6 * len(triangles)})
        accessors.append({'bufferView': len(views) - 1, 'componentType': 5123, 'count': 3 * len(triangles),
                          'type': 'SCALAR'})
        materials.append({'pbrMetallicRoughness': {'baseColorFactor': list(rgba)}})
        gltf_meshes.append({'primitives': [{'attributes': {'POSITION': len(accessors) - 2},
                                            'indices': len(accessors) - 1, 'material': len(materials) - 1}]})
    document = {'asset': {'version': '2.0', 'generator': 'vex-sim fixture'}, 'scene': 0,
                'scenes': [{'nodes': roots}], 'nodes': nodes, 'meshes': gltf_meshes, 'materials': materials,
                'accessors': accessors, 'bufferViews': views, 'buffers': [{'byteLength': len(binary)}]}
    text = json.dumps(document).encode('utf-8')
    text += b' ' * (-len(text) % 4)
    body = struct.pack('<II', len(text), 0x4E4F534A) + text + struct.pack('<II', len(binary), 0x004E4942) + binary
    Path(path).write_bytes(struct.pack('<4sII', b'glTF', 2, 12 + len(body)) + body)


def frame_z(axis):
    """A right-handed coordinate system whose z is `axis`."""
    z = axis
    helper = (0., 0., 1.) if abs(z[2]) < .9 else (1., 0., 0.)
    x = (helper[1]*z[2]-helper[2]*z[1], helper[2]*z[0]-helper[0]*z[2], helper[0]*z[1]-helper[1]*z[0])
    n = math.sqrt(sum(c*c for c in x))
    x = tuple(c / n for c in x)
    return x, z


class Document:
    def __init__(self):
        self.root_instances, self.occurrences, self.features, self.full_features = [], [], [], []
        self.sub_instances, self.sub_features, self.sub_full_features = [], [], []
        self.parts = {}          # part_key -> (instance, size, mass, colour)
        self.positions = {}      # occurrence path tuple -> world position
        self.count = 0

    def _instance(self, name, size, mass, colour, part_id, document):
        self.count += 1
        instance = {'id': f'I{self.count:04d}', 'name': name, 'type': 'Part', 'suppressed': False,
                    'partId': part_id, 'documentId': document, 'documentMicroversion': MICRO,
                    'elementId': ELEMENT, 'configuration': 'default',
                    'isStandardContent': False}
        key = hashlib.sha256('|'.join(str(instance.get(k) or '') for k in
                                      ('documentId', 'documentVersion', 'documentMicroversion', 'elementId', 'partId',
                                       'configuration')).encode()).hexdigest()[:20]
        self.parts.setdefault(key, (instance, size, mass, colour))
        return instance

    def part(self, name, position, size, mass=.05, colour=(180, 180, 185), fixed=False, part_id=None,
             document=LINKED, inside=None):
        """Place a part. `inside` puts it in the intake sub-assembly instead of the root."""
        # One Onshape part is one shape: a part id names a geometry, so two sizes are two parts.
        base = part_id or name[:12].replace(' ', '_')
        instance = self._instance(name, size, mass, colour, f'{base}_{"x".join(f"{v:g}" for v in size)}', document)
        if inside is None:
            self.root_instances.append(instance)
            path = (instance['id'],)
        else:
            self.sub_instances.append(instance)
            path = (inside, instance['id'])
        self.occurrences.append({'path': list(path), 'transform': [1, 0, 0, position[0], 0, 1, 0, position[1],
                                                                   0, 0, 1, position[2], 0, 0, 0, 1],
                                 'fixed': fixed, 'hidden': False})
        self.positions[path] = position
        return path

    def mate(self, kind, name, a, b, origin, axis=(0., 0., 1.), limits=None, scope=None):
        """A mate between occurrences a and b, with its connector at `origin` (world)."""
        self.count += 1
        fid = f'M{self.count:04d}'
        x, z = frame_z(axis)
        entities = []
        prefix = 0 if scope is None else 1
        for path in (a, b):
            local = [origin[i] - self.positions[path][i] for i in range(3)]
            entities.append({'matedOccurrence': list(path[prefix:]),
                             'matedCS': {'origin': local, 'xAxis': list(x), 'yAxis':
                                         [z[1]*x[2]-z[2]*x[1], z[2]*x[0]-z[0]*x[2], z[0]*x[1]-z[1]*x[0]],
                                         'zAxis': list(z)}})
        feature = {'id': fid, 'featureType': 'mate', 'suppressed': False,
                   'featureData': {'name': name, 'mateType': kind, 'matedEntities': entities}}
        parameters = [{'typeName': 'BTMParameterBoolean',
                       'message': {'parameterId': 'limitsEnabled', 'value': limits is not None}}]
        if limits:
            keys = ('limitAxialZMin', 'limitAxialZMax') if kind == 'REVOLUTE' else ('limitZMin', 'limitZMax')
            for key, expression in zip(keys, limits):
                parameters.append({'typeName': 'BTMParameterNullableQuantity',
                                   'message': {'parameterId': key, 'expression': expression}})
        full = {'typeName': 'BTMMate', 'message': {'featureId': fid, 'name': name, 'parameters': parameters}}
        (self.features if scope is None else self.sub_features).append(feature)
        (self.full_features if scope is None else self.sub_full_features).append(full)
        return fid

    def instance_counts(self):
        counts = {}
        for instance in self.root_instances + self.sub_instances:
            key = hashlib.sha256('|'.join(str(instance.get(k) or '') for k in
                                          ('documentId', 'documentVersion', 'documentMicroversion', 'elementId',
                                           'partId', 'configuration')).encode()).hexdigest()[:20]
            counts[key] = counts.get(key, 0) + 1
        return counts

    def relation(self, kind, name, first, second, ratio=None, length=None, reverse=False):
        self.count += 1
        parameters = [{'typeName': 'BTMParameterEnum', 'message': {'parameterId': 'relationType', 'value': kind}},
                      {'typeName': 'BTMParameterQueryWithOccurrenceList',
                       'message': {'parameterId': 'matesQuery',
                                   'queries': [{'message': {'featureId': first}}, {'message': {'featureId': second}}]}},
                      {'typeName': 'BTMParameterBoolean', 'message': {'parameterId': 'reverseDirection', 'value': reverse}}]
        if ratio is not None:
            parameters.append({'typeName': 'BTMParameterQuantity', 'message': {'parameterId': 'relationRatio', 'expression': ratio}})
        if length is not None:
            parameters.append({'typeName': 'BTMParameterQuantity', 'message': {'parameterId': 'relationLength', 'expression': length}})
        self.full_features.append({'typeName': 'BTMMateRelation',
                                   'message': {'featureId': f'R{self.count:04d}', 'name': name, 'parameters': parameters}})

    def write(self, out, intake_id, geometry='gltf'):
        """geometry 'gltf' is what fetch-onshape.py writes by default (one export, a
        total mass); 'per-part' is its --per-part mode (one STL per distinct part)."""
        out = Path(out)
        (out / 'parts').mkdir(parents=True, exist_ok=True)
        (out / 'features').mkdir(exist_ok=True)
        sub = {'documentId': DOC, 'documentMicroversion': MICRO, 'elementId': INTAKE_ELEMENT,
               'configuration': 'default', 'instances': self.sub_instances, 'features': self.sub_features,
               'fullConfiguration': 'default'}
        intake_instance = {'id': intake_id, 'name': 'Intake', 'type': 'Assembly', 'suppressed': False,
                           'documentId': DOC, 'documentMicroversion': MICRO, 'elementId': INTAKE_ELEMENT,
                           'configuration': 'default'}
        assembly = {'rootAssembly': {'instances': self.root_instances + [intake_instance],
                                     'occurrences': self.occurrences + [
                                         {'path': [intake_id], 'transform': [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1],
                                          'fixed': False, 'hidden': False}],
                                     'features': self.features, 'fullConfiguration': 'default',
                                     'documentId': DOC, 'elementId': ELEMENT, 'documentMicroversion': MICRO},
                    'subAssemblies': [sub]}
        (out / 'assembly.json').write_text(json.dumps(assembly, indent=1))
        (out / 'features' / 'root.json').write_text(json.dumps({'features': self.full_features}, indent=1))
        sub_key = '|'.join([DOC, MICRO, INTAKE_ELEMENT, 'default'])
        (out / 'features' / 'intake.json').write_text(json.dumps({'features': self.sub_full_features}, indent=1))
        # Onshape's own total, which fetch-onshape.py asks for in either mode.
        total = sum(self.parts[k][2] * n for k, n in self.instance_counts().items())
        (out / 'mass.json').write_text(json.dumps({'bodies': {'-all-': {'mass': [total, total, total]}}}))
        if geometry == 'per-part':
            for key, (instance, size, mass, colour) in self.parts.items():
                (out / 'parts' / (key + '.stl')).write_bytes(box_stl(size))
        else:
            # The export as Onshape's glTF is expected to look: Y-up under a root node,
            # one node per instance named as the instance, sub-assemblies nested.
            nodes, meshes, mesh_of = [], [], {}
            for key, (instance, size, mass, colour) in self.parts.items():
                corners, triangles = box_triangles(size)
                mesh_of[instance['partId']] = len(meshes)
                meshes.append((corners, triangles, [c / 255 for c in colour] + [1.]))
            placed = {tuple(o['path']): o for o in self.occurrences}

            def part_node(instance, path):
                t = placed[path]['transform']
                nodes.append({'name': instance['name'], 'mesh': mesh_of[instance['partId']],
                              'matrix': [t[0], t[4], t[8], 0, t[1], t[5], t[9], 0, t[2], t[6], t[10], 0,
                                         t[3], t[7], t[11], 1]})
                return len(nodes) - 1
            children = [part_node(i, (i['id'],)) for i in self.root_instances]
            inner = [part_node(i, (intake_id, i['id'])) for i in self.sub_instances]
            nodes.append({'name': 'Intake', 'children': inner})
            children.append(len(nodes) - 1)
            nodes.append({'name': 'Robot', 'children': children, 'rotation': [-math.sqrt(.5), 0, 0, math.sqrt(.5)]})
            (out / 'export').mkdir(exist_ok=True)
            write_glb(out / 'export' / 'assembly.glb', nodes, [len(nodes) - 1], meshes)

        (out / 'fetch.json').write_text(json.dumps({
            'tool': 'synthetic fixture', 'url': f'https://cad.onshape.com/documents/{DOC}/w/{MICRO}/e/{ELEMENT}',
            'features': {'root': 'features/root.json', sub_key: 'features/intake.json'},
            'geometry': geometry}, indent=1))
        (out / 'program.cpp').write_text(PROGRAM)


def tank_robot(out, chained=True, geometry='gltf'):
    d = Document()
    X = (1., 0., 0.)
    # Frame: a fixed base channel, the rest fastened to it, and a tower.
    base = d.part(CHANNEL, (0, 0, .06), (.30, .025, .025), .12, fixed=True, part_id='chan')
    frame = [base]
    for x in (-.14, .14):
        frame.append(d.part(CHANNEL, (x, 0, .06), (.025, .30, .025), .12, part_id='chan'))
    for y in (.13, -.13):
        frame.append(d.part(CHANNEL, (0, y, .06), (.30, .025, .025), .12, part_id='chan'))
    tower = [d.part(CHANNEL, (x, -.10, .25), (.025, .025, .38), .15, part_id='chan') for x in (-.08, .08)]
    for part in frame[1:] + tower:
        d.mate('FASTENED', 'Fastened', base, part, d.positions[part])
    # Screws nobody mated: they sit inside the channels and ride with them.
    for x in (-.14, .14):
        for y in (.10, -.10):
            d.part(SCREW, (x, y, .07), (.004, .004, .01), .002, colour=(40, 40, 40), part_id='screw')

    # Drive: three omnis a side on X axles, a motor on each, sides chained.
    wheel_mates = {}
    for side, x in (('left', -.16), ('right', .16)):
        mates = []
        for y in (.12, 0., -.12):
            wheel = d.part(OMNI, (x, y, .0413), (.025, .083, .083), .12, colour=(60, 60, 60), part_id='omni')
            gear = d.part('48T High Strength Gear (276-7747)', (x + (.015 if x > 0 else -.015), y, .0413),
                          (.006, .1, .1), .03, colour=(90, 90, 95), part_id='gear48')
            d.mate('FASTENED', 'Fastened', wheel, gear, d.positions[gear])
            fid = d.mate('REVOLUTE', f'{side} wheel', frame[1 if x < 0 else 2], wheel, (x, y, .0413), X)
            motor = d.part(MOTOR_BLUE, (x + (.05 if x < 0 else -.05), y, .0413), (.05, .06, .06), .155,
                           colour=(30, 30, 30), part_id='motor')
            d.mate('FASTENED', 'Fastened', base, motor, d.positions[motor])
            mates.append(fid)
        if chained:
            d.relation('GEAR', f'{side} chain front', mates[0], mates[1], ratio='1', reverse=True)
            d.relation('GEAR', f'{side} chain back', mates[0], mates[2], ratio='1', reverse=True)
        wheel_mates[side] = mates

    # Lift: a carriage on a vertical slider, driven by a sprocket on a motor.
    carriage = d.part('Lift carriage plate', (0, -.07, .20), (.20, .01, .08), .30, colour=(200, 40, 40), part_id='carriage')
    lift_slide = d.mate('SLIDER', 'Lift', tower[0], carriage, (0, -.07, .20), (0., 0., 1.), limits=('0 in', '14 in'))
    sprocket = d.part(SPROCKET, (0, -.10, .40), (.006, .03, .03), .01, part_id='sprocket')
    sprocket_turn = d.mate('REVOLUTE', 'Lift sprocket', tower[0], sprocket, (0, -.10, .40), X)
    d.relation('RACK_AND_PINION', 'Lift chain', sprocket_turn, lift_slide, length=f'{2*math.pi*0.0194:.6f} m')
    lift_motor = d.part(MOTOR_GREEN, (.05, -.10, .40), (.05, .06, .06), .155, colour=(30, 30, 30), part_id='motor')
    d.mate('FASTENED', 'Fastened', tower[0], lift_motor, d.positions[lift_motor])

    # Claw: a plate on a hinge at the carriage, with its own motor.
    claw = d.part('Claw plate', (0, .02, .20), (.12, .10, .01), .12, colour=(240, 200, 30), part_id='claw')
    d.mate('REVOLUTE', 'Claw pivot', carriage, claw, (0, -.03, .20), X, limits=('-90 deg', '10 deg'))
    claw_motor = d.part(MOTOR_RED, (-.08, -.03, .20), (.05, .06, .06), .155, colour=(30, 30, 30), part_id='motor')
    d.mate('FASTENED', 'Fastened', carriage, claw_motor, d.positions[claw_motor])

    # Intake: a sub-assembly with its own bracket and a flex-wheel roller mated inside it.
    intake_id = 'SUBINTAKE'
    bracket = d.part('Intake bracket', (0, .17, .08), (.24, .02, .04), .08, part_id='bracket', inside=intake_id)
    roller = d.part(FLEX, (0, .19, .05), (.20, .05, .05), .06, colour=(20, 160, 60), part_id='flex', inside=intake_id)
    d.mate('REVOLUTE', 'Intake roller', bracket, roller, (0, .19, .05), X, scope=intake_id)
    intake_motor = d.part(MOTOR_BLUE, (.13, .19, .05), (.05, .06, .06), .155, colour=(30, 30, 30),
                          part_id='motor', inside=intake_id)
    d.mate('FASTENED', 'Fastened', bracket, intake_motor, d.positions[intake_motor], scope=intake_id)
    d.positions[(intake_id,)] = (0, 0, 0)
    d.mate('FASTENED', 'Intake mount', frame[3], bracket, (0, .15, .07))
    d.write(out, intake_id, geometry)
    return d


VEXCODE_PROGRAM = '''#include "vex.h"
using namespace vex;
brain Brain;
controller Controller1 = controller(primary);
motor LeftFront = motor(PORT1, ratio18_1, true);
motor LeftBack = motor(PORT2, ratio18_1, true);
motor RightFront = motor(PORT3, ratio18_1, false);
motor RightBack = motor(PORT4, ratio18_1, false);
motor Arm = motor(PORT5, ratio36_1, false);
digital_out Clamp = digital_out(Brain.ThreeWirePort.A);
bool clamped = false;
void usercontrol(void) {
  while (true) {
    LeftFront.spin(forward, Controller1.Axis3.position() + Controller1.Axis1.position(), percent);
    LeftBack.spin(forward, Controller1.Axis3.position() + Controller1.Axis1.position(), percent);
    RightFront.spin(forward, Controller1.Axis3.position() - Controller1.Axis1.position(), percent);
    RightBack.spin(forward, Controller1.Axis3.position() - Controller1.Axis1.position(), percent);
    if (Controller1.ButtonR1.pressing()) Arm.spin(forward, 100, percent);
    else if (Controller1.ButtonR2.pressing()) Arm.spin(reverse, 100, percent);
    else Arm.stop(hold);
    if (Controller1.ButtonA.PRESSED) { clamped = !clamped; }
    Clamp.set(clamped);
    wait(20, msec);
  }
}
'''


def fourbar_robot(out, geometry='gltf', x_drive=False):
    """Four wheels, a motor on each, and a parallelogram four-bar arm: a closed loop."""
    d = Document()
    X = (1., 0., 0.)
    base = d.part(CHANNEL, (0, 0, .06), (.30, .025, .025), .12, fixed=True, part_id='chan')
    rails = [d.part(CHANNEL, (x, 0, .06), (.025, .30, .025), .12, part_id='chan') for x in (-.14, .14)]
    tower = d.part(CHANNEL, (0, -.10, .22), (.025, .025, .30), .15, part_id='chan')
    for part in rails + [tower]:
        d.mate('FASTENED', 'Fastened', base, part, d.positions[part])
    for side, x in (('left', -.16), ('right', .16)):
        for y in (.11, -.11):
            wheel = d.part('4" Omni-Directional Wheel (276-3526)', (x, y, .0508), (.025, .1016, .1016), .15,
                           colour=(60, 60, 60), part_id='omni4')
            # Opposite diagonal bearings make a four-wheel X-drive. Wheel order in
            # the assembly is intentionally unrelated to the smart port order.
            axle = ((1., 1. if x * y < 0 else -1., 0.) if x_drive else X)
            axle = tuple(value / math.sqrt(2) for value in axle) if x_drive else axle
            d.mate('REVOLUTE', f'{side} wheel', rails[0 if x < 0 else 1], wheel,
                   (x, y, .0508), axle)
            motor = d.part(MOTOR_GREEN, (x + (.05 if x < 0 else -.05), y, .0508), (.05, .06, .06), .155,
                           colour=(30, 30, 30), part_id='motor')
            d.mate('FASTENED', 'Fastened', base, motor, d.positions[motor])
    lower = d.part('Arm bar lower', (0, 0, .20), (.02, .20, .02), .10, colour=(200, 40, 40), part_id='bar')
    upper = d.part('Arm bar upper', (0, 0, .30), (.02, .20, .02), .10, colour=(200, 40, 40), part_id='bar')
    coupler = d.part('Arm end plate', (0, .10, .25), (.10, .02, .14), .12, colour=(240, 200, 30), part_id='plate')
    d.mate('REVOLUTE', 'Arm lower pivot', tower, lower, (0, -.10, .20), X, limits=('-20 deg', '70 deg'))
    d.mate('REVOLUTE', 'Arm upper pivot', tower, upper, (0, -.10, .30), X)
    d.mate('REVOLUTE', 'Revolute 7', lower, coupler, (0, .10, .20), X)
    d.mate('REVOLUTE', 'Revolute 8', upper, coupler, (0, .10, .30), X)
    arm_motor = d.part(MOTOR_RED, (.05, -.10, .20), (.05, .06, .06), .155, colour=(30, 30, 30), part_id='motor')
    d.mate('FASTENED', 'Fastened', tower, arm_motor, d.positions[arm_motor])
    # A pneumatic clamp at the front: the barrel pivots on the frame, the rod slides in
    # it, and the rod is pinned to the clamp arm -- a slider-crank, a closed loop.
    front = d.part(CHANNEL, (0, .13, .06), (.30, .025, .025), .12, part_id='chan')
    d.mate('FASTENED', 'Fastened', base, front, d.positions[front])
    clamp = d.part('Clamp arm', (0, .19, .10), (.08, .08, .015), .08, colour=(20, 160, 60), part_id='clamp')
    d.mate('REVOLUTE', 'Clamp hinge', front, clamp, (0, .15, .10), X, limits=('0 deg', '60 deg'))
    barrel = d.part('Pneumatic Cylinder, 25mm Stroke (276-8783)', (0, .05, .13), (.02, .09, .02), .06,
                    colour=(200, 200, 210), part_id='cylinder')
    d.mate('REVOLUTE', 'Revolute 20', front, barrel, (0, .01, .13), X)
    rod = d.part('Pneumatic Cylinder Rod', (0, .13, .13), (.008, .07, .008), .01, colour=(220, 220, 225), part_id='rod')
    d.mate('SLIDER', 'Slider 1', barrel, rod, (0, .10, .13), (0., 1., 0.), limits=('0 in', '1 in'))
    d.mate('REVOLUTE', 'Revolute 21', rod, clamp, (0, .165, .13), X)
    intake_id = 'SUBINTAKE'
    d.positions[(intake_id,)] = (0, 0, 0)
    d.write(out, intake_id, geometry)
    (Path(out) / 'program.cpp').write_text(VEXCODE_PROGRAM)
    return d


if __name__ == '__main__':
    tank_robot(Path(sys.argv[1]))
    print(f'wrote a synthetic Onshape fetch into {sys.argv[1]}')
