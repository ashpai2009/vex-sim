#!/usr/bin/env python3
"""Turn a fetched Onshape assembly into the import pipeline's own files. Offline.

    onshape-assembly.py robots/myteam/onshape robots/myteam/cad

Reads the folder tools/fetch-onshape.py wrote and writes, into the output folder:

  assembly.json   the same converted-assembly format tools/convert-step.py writes, so
                  every downstream tool reads an Onshape robot exactly as a STEP one;
                  one component per placed part, meshes batched by colour into STL
  mates.json      what STEP loses and this import exists for: every mate, with its
                  type, its axis and pivot in assembly metres, which components sit on
                  each side of it, its limits in metres or radians, and the gear and
                  rack relations between mates; plus mate groups, fixed parts, and each
                  part's mass properties from its Onshape material

Nothing here decides what moves. mates-to-bodies.py reads mates.json and does that.
Mates inside sub-assemblies are read too, with their parts placed where the parent
assembly puts them, because a team that mates an intake roller inside its intake
sub-assembly means the roller to turn.
"""
import argparse
import json
import math
import re
import struct
import sys
from pathlib import Path

VERSION = 'vexsim onshape-assembly.py v1'
MAX_MATERIALS = 24

# --------------------------------------------------------------------------- #
# Onshape expressions, e.g. "-90 deg", "12.5 in", "#lift_travel * 2"
# --------------------------------------------------------------------------- #
UNITS = {'mm': 1e-3, 'millimeter': 1e-3, 'millimeters': 1e-3, 'cm': 1e-2, 'centimeter': 1e-2,
         'm': 1.0, 'meter': 1.0, 'meters': 1.0, 'in': .0254, 'inch': .0254, 'inches': .0254,
         'ft': .3048, 'foot': .3048, 'feet': .3048, 'yd': .9144, 'yard': .9144,
         'deg': math.pi / 180, 'degree': math.pi / 180, 'degrees': math.pi / 180,
         'rad': 1.0, 'radian': 1.0, 'radians': 1.0}
FUNCTIONS = {'sin': math.sin, 'cos': math.cos, 'tan': math.tan, 'sqrt': math.sqrt, 'abs': abs,
             'asin': math.asin, 'acos': math.acos, 'atan': math.atan, 'floor': math.floor,
             'ceil': math.ceil, 'round': round, 'min': min, 'max': max}
TOKEN = re.compile(r'\s*(?:(\d+\.?\d*(?:[eE][-+]?\d+)?|\.\d+(?:[eE][-+]?\d+)?)|(#?[A-Za-z_][A-Za-z_0-9]*)|(\*\*|[-+*/^(),]))')


class ExpressionError(ValueError):
    pass


def evaluate(expression, variables=None):
    """An Onshape numeric expression in SI units (metres, radians)."""
    variables = dict(variables or {})
    variables.setdefault('pi', math.pi)
    variables.setdefault('PI', math.pi)
    text = str(expression).strip()
    tokens, at = [], 0
    while at < len(text):
        match = TOKEN.match(text, at)
        if not match or match.end() == at:
            if text[at:].strip() == '':
                break
            raise ExpressionError(f'cannot read "{text}" at "{text[at:]}"')
        number, name, op = match.groups()
        tokens.append(('n', float(number)) if number else ('i', name) if name else ('o', op))
        at = match.end()
    position = [0]

    def peek():
        return tokens[position[0]] if position[0] < len(tokens) else (None, None)

    def take():
        token = peek()
        position[0] += 1
        return token

    def primary():
        kind, value = take()
        if kind == 'n':
            result = value
        elif kind == 'o' and value == '(':
            result = additive()
            if take() != ('o', ')'):
                raise ExpressionError(f'unbalanced parentheses in "{text}"')
        elif kind == 'o' and value in '+-':
            result = -factor() if value == '-' else factor()
            return result
        elif kind == 'i':
            name = value.lstrip('#')
            if peek() == ('o', '('):
                take()
                args = [additive()]
                while peek() == ('o', ','):
                    take()
                    args.append(additive())
                if take() != ('o', ')'):
                    raise ExpressionError(f'unbalanced call in "{text}"')
                if name not in FUNCTIONS:
                    raise ExpressionError(f'unknown function {name} in "{text}"')
                result = FUNCTIONS[name](*args)
            elif name in variables:
                result = variables[name]
            elif name in UNITS:
                result = UNITS[name]
            else:
                raise ExpressionError(f'unknown name "{value}" in "{text}"')
        else:
            raise ExpressionError(f'cannot read "{text}"')
        # A unit written after a value multiplies it: "12.5 in", "(a+b) mm".
        while peek()[0] == 'i' and peek()[1] in UNITS:
            result *= UNITS[take()[1]]
        return result

    def factor():
        base = primary()
        if peek() in (('o', '^'), ('o', '**')):
            take()
            return base ** factor()
        return base

    def term():
        result = factor()
        while peek() in (('o', '*'), ('o', '/')):
            op = take()[1]
            right = factor()
            result = result * right if op == '*' else result / right
        return result

    def additive():
        result = term()
        while peek() in (('o', '+'), ('o', '-')):
            op = take()[1]
            right = term()
            result = result + right if op == '+' else result - right
        return result

    if not tokens:
        raise ExpressionError('empty expression')
    value = additive()
    if position[0] != len(tokens):
        raise ExpressionError(f'unexpected text in "{text}"')
    return float(value)


# --------------------------------------------------------------------------- #
# geometry
# --------------------------------------------------------------------------- #
def matrix(values):
    if len(values) != 16:
        raise ValueError('an occurrence transform has 16 entries')
    return [values[0:4], values[4:8], values[8:12], values[12:16]]


def apply(t, p):
    return [t[r][0]*p[0] + t[r][1]*p[1] + t[r][2]*p[2] + t[r][3] for r in range(3)]


def rotate(t, v):
    return [t[r][0]*v[0] + t[r][1]*v[1] + t[r][2]*v[2] for r in range(3)]


def unit(v):
    length = math.sqrt(sum(c*c for c in v))
    return [c/length for c in v] if length > 1e-12 else [0., 0., 0.]


def read_stl(data):
    """Triangles as [(normal, a, b, c)] from binary or ASCII STL."""
    if data[:5].lower() == b'solid' and b'facet' in data[:512]:
        triangles, vertices = [], []
        for line in data.decode('utf-8', 'replace').splitlines():
            words = line.split()
            if words[:1] == ['vertex']:
                vertices.append([float(w) for w in words[1:4]])
                if len(vertices) == 3:
                    triangles.append(vertices)
                    vertices = []
        return triangles
    if len(data) < 84:
        raise ValueError('truncated STL')
    count = struct.unpack('<I', data[80:84])[0]
    if len(data) < 84 + 50*count:
        raise ValueError('STL shorter than its triangle count')
    triangles = []
    for i in range(count):
        values = struct.unpack_from('<12f', data, 84 + 50*i)
        triangles.append([list(values[3:6]), list(values[6:9]), list(values[9:12])])
    return triangles


# --------------------------------------------------------------------------- #
# glTF: the whole robot in one export
# --------------------------------------------------------------------------- #
COMPONENTS = {5120: ('b', 1), 5121: ('B', 1), 5122: ('h', 2), 5123: ('H', 2), 5125: ('I', 4), 5126: ('f', 4)}
WIDTH = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4, 'MAT4': 16}


def load_gltf(directory):
    """(document, binary buffers) from an exported .glb, or a .gltf with its buffers."""
    import base64
    directory = Path(directory)
    glb = next(iter(sorted(directory.rglob('*.glb'))), None)
    if glb is not None:
        data = glb.read_bytes()
        if data[:4] != b'glTF':
            raise ValueError(f'{glb.name} is not a binary glTF file')
        at, document, binary = 12, None, b''
        while at < len(data):
            length, kind = struct.unpack_from('<II', data, at)
            chunk = data[at + 8:at + 8 + length]
            if kind == 0x4E4F534A:
                document = json.loads(chunk.decode('utf-8'))
            elif kind == 0x004E4942:
                binary = chunk
            at += 8 + length
        buffers = [binary] + [b''] * (len(document.get('buffers', [])) - 1)
        return document, buffers
    gltf = next(iter(sorted(directory.rglob('*.gltf'))), None)
    if gltf is None:
        raise ValueError('no .glb or .gltf file in the export folder')
    document = json.loads(gltf.read_text())
    buffers = []
    for buffer in document.get('buffers', []):
        uri = buffer.get('uri', '')
        if uri.startswith('data:'):
            buffers.append(base64.b64decode(uri.split(',', 1)[1]))
        else:
            from urllib.parse import unquote, urlparse
            decoded = unquote(uri)
            location = urlparse(decoded)
            path = Path(decoded)
            if location.scheme or path.is_absolute() or '..' in path.parts:
                raise ValueError(f'unsafe external glTF buffer reference: {uri}')
            buffers.append((gltf.parent / path).read_bytes())
    return document, buffers


def accessor(document, buffers, index):
    item = document['accessors'][index]
    view = document['bufferViews'][item['bufferView']]
    code, size = COMPONENTS[item['componentType']]
    width = WIDTH[item['type']]
    stride = view.get('byteStride') or size * width
    start = view.get('byteOffset', 0) + item.get('byteOffset', 0)
    data = buffers[view.get('buffer', 0)]
    return [struct.unpack_from('<' + code * width, data, start + i * stride) for i in range(item['count'])]


def node_matrix(node):
    if 'matrix' in node:
        m = node['matrix']      # column-major
        return [[m[c * 4 + r] for c in range(4)] for r in range(4)]
    tx, ty, tz = node.get('translation', [0, 0, 0])
    qx, qy, qz, qw = node.get('rotation', [0, 0, 0, 1])
    sx, sy, sz = node.get('scale', [1, 1, 1])
    r = [[1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qz*qw), 2*(qx*qz + qy*qw)],
         [2*(qx*qy + qz*qw), 1 - 2*(qx*qx + qz*qz), 2*(qy*qz - qx*qw)],
         [2*(qx*qz - qy*qw), 2*(qy*qz + qx*qw), 1 - 2*(qx*qx + qy*qy)]]
    return [[r[0][0]*sx, r[0][1]*sy, r[0][2]*sz, tx], [r[1][0]*sx, r[1][1]*sy, r[1][2]*sz, ty],
            [r[2][0]*sx, r[2][1]*sy, r[2][2]*sz, tz], [0, 0, 0, 1]]


def multiply(a, b):
    return [[sum(a[r][k] * b[k][c] for k in range(4)) for c in range(4)] for r in range(4)]


def gltf_meshes(directory):
    """Every mesh-bearing node: its ancestors' names, world matrix, triangles, colour."""
    document, buffers = load_gltf(directory)
    if 'KHR_draco_mesh_compression' in document.get('extensionsUsed', []):
        raise ValueError('the export is Draco-compressed, which plain Python cannot read; fetch with --per-part')
    scene = document.get('scenes', [{}])[document.get('scene', 0)]
    found = []

    def visit(index, parent, names):
        node = document['nodes'][index]
        world = multiply(parent, node_matrix(node))
        here = names + [node.get('name', '')]
        if 'mesh' in node:
            triangles, rgba = [], [.62, .64, .68, 1.]
            for primitive in document['meshes'][node['mesh']].get('primitives', []):
                if primitive.get('mode', 4) != 4:
                    continue
                points = accessor(document, buffers, primitive['attributes']['POSITION'])
                order = [i[0] for i in accessor(document, buffers, primitive['indices'])] \
                    if 'indices' in primitive else list(range(len(points)))
                triangles += [[list(points[order[i]]), list(points[order[i + 1]]), list(points[order[i + 2]])]
                              for i in range(0, len(order) - 2, 3)]
                material = document.get('materials', [])[primitive['material']] if 'material' in primitive else {}
                colour = material.get('pbrMetallicRoughness', {}).get('baseColorFactor')
                if colour:
                    rgba = [float(c) for c in colour]
            found.append({'names': here, 'world': world, 'triangles': triangles, 'rgba': rgba})
        for child in node.get('children', []):
            visit(child, world, here)
    identity = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
    for root_node in scene.get('nodes', []):
        visit(root_node, identity, [])
    return found


# glTF is Y-up by specification; Onshape is Z-up. Which one an export used is tested,
# not assumed: both are tried and the mates decide.
UP_CONVERSIONS = {'as exported': [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
                  'Y-up to Z-up': [[1, 0, 0], [0, 0, -1], [0, 1, 0]]}


def clean_name(name):
    return re.sub(r'\s+', ' ', str(name)).strip()


def map_gltf(directory, parts, occurrences, assembly, instances, log):
    """Assign the export's meshes to the assembly's placed parts, in assembly metres.

    parts: path tuple -> instance for every placed part. Returns path -> (triangles, rgba)
    and a report. A mesh is matched by the chain of instance names above it, and failing
    that by its placement; then every moving mate's pivot has to land on the parts it
    joins, which is what shows the mapping and the up axis are right."""
    meshes = gltf_meshes(directory)
    by_names = {}
    for path in parts:
        key = tuple(clean_name(instances[path[:i]].get('name', '')) for i in range(1, len(path) + 1))
        by_names.setdefault(key, []).append(path)
    known = {clean_name(i.get('name', '')) for i in instances.values()}
    assigned, unmatched = {}, []
    for mesh in meshes:
        chain = [clean_name(n) for n in mesh['names'] if clean_name(n) in known]
        chain = [n for i, n in enumerate(chain) if i == 0 or n != chain[i - 1]]
        match = None
        for start in range(len(chain)):   # extra wrapper nodes above the robot are ignored
            candidates = by_names.get(tuple(chain[start:]))
            if candidates:
                match = candidates
                break
        if match and len(match) == 1:
            assigned.setdefault(match[0], []).append(mesh)
        else:
            unmatched.append((mesh, match))

    def placed(mesh, conversion):
        """The mesh in assembly metres under one up-axis reading."""
        w = mesh['world']
        out = []
        for triangle in mesh['triangles']:
            corners = []
            for p in triangle:
                q = [w[r][0]*p[0] + w[r][1]*p[1] + w[r][2]*p[2] + w[r][3] for r in range(3)]
                corners.append([sum(conversion[r][k] * q[k] for k in range(3)) for r in range(3)])
            out.append(corners)
        return out

    def origin_of(mesh, conversion):
        w = mesh['world']
        return [sum(conversion[r][k] * w[k][3] for k in range(3)) for r in range(3)]

    # Placement settles what names cannot: the same part name twice in one sub-assembly.
    best, scores = None, {}
    for label, conversion in UP_CONVERSIONS.items():
        result = {p: list(m) for p, m in assigned.items()}
        for mesh, candidates in unmatched:
            pool = candidates or [p for p in parts if p not in result]
            here = origin_of(mesh, conversion)
            near = [p for p in pool
                    if math.dist(here, [matrix(occurrences[p]['transform'])[r][3] for r in range(3)]) < 1e-3]
            if len(near) == 1:
                result.setdefault(near[0], []).append(mesh)
        geometry = {p: [t for m in ms for t in placed(m, conversion)] for p, ms in result.items()}
        score, checked = mate_score(geometry, assembly, occurrences, instances)
        scores[label] = score
        if best is None or score > best[0]:
            best = (score, checked, label, geometry, result)
    score, checked, label, geometry, result = best
    coverage = len(geometry) / max(len(parts), 1)
    log(f'  glTF export: {len(meshes)} meshes onto {len(geometry)} of {len(parts)} parts ({coverage:.0%}), '
        f'{label}; {score:.0%} of {checked} moving mates land on their parts '
        f'({", ".join(f"{k}: {v:.0%}" for k, v in scores.items())})')
    if coverage < .9 or (checked and score < .8):
        raise ValueError(f'the glTF export could not be matched to the assembly reliably ({coverage:.0%} of parts, '
                         f'{score:.0%} of mates). Fetch again with --per-part, which asks for each part by name')
    colours = {p: result[p][0]['rgba'] for p in result}
    return {p: (geometry[p], colours[p]) for p in geometry}


def line_hits_box(origin, axis, box):
    t0, t1 = -1e9, 1e9
    for i in range(3):
        if abs(axis[i]) < 1e-12:
            if not box[0][i] <= origin[i] <= box[1][i]:
                return False
            continue
        u, v = (box[0][i] - origin[i]) / axis[i], (box[1][i] - origin[i]) / axis[i]
        t0, t1 = max(t0, min(u, v)), min(t1, max(u, v))
    return t0 <= t1


def mate_score(geometry, assembly, occurrences, instances):
    """Fraction of moving mates whose pivot lands on a part they join. Meshes placed
    wrongly, or read with the wrong up axis, land almost none."""
    margin = .012
    boxes = {}
    for path, triangles in geometry.items():
        if triangles:
            points = [p for t in triangles for p in t]
            boxes[path] = ([min(p[a] for p in points) - margin for a in range(3)],
                           [max(p[a] for p in points) + margin for a in range(3)])
    _, assemblies = instance_tree(assembly)
    passed = checked = 0
    for prefix, definition in assemblies.items():
        for feature in definition.get('features', []):
            data = feature.get('featureData', {})
            if feature.get('featureType') != 'mate' or str(data.get('mateType', '')).upper() not in ('REVOLUTE', 'SLIDER', 'CYLINDRICAL'):
                continue
            entities = data.get('matedEntities') or []
            if len(entities) != 2:
                continue
            sides, origin, axis = [], None, None
            for entity in entities:
                full = prefix + tuple(entity.get('matedOccurrence', []))
                if full not in occurrences:
                    break
                t = matrix(occurrences[full]['transform'])
                cs = entity.get('matedCS') or {}
                if origin is None:
                    origin = apply(t, cs.get('origin', [0, 0, 0]))
                    axis = unit(rotate(t, cs.get('zAxis', [0, 0, 1])))
                sides.append([b for p, b in boxes.items() if p[:len(full)] == full])
            if len(sides) != 2:
                continue
            checked += 1
            # A pivot sits on a part it joins: the axle in its bearing, the hinge pin in
            # its plate. Where exactly a slider's connector sits along its travel, or
            # whether a hinge's second side reaches the pin through a spacer the mate
            # does not name, varies from CAD to CAD, so one side is what is asked for.
            passed += any(any(all(b[0][a] <= origin[a] <= b[1][a] for a in range(3)) for b in side)
                          for side in sides)
    return (passed / checked if checked else 1.), checked


def enclosed_volume(triangles):
    """Volume of a closed mesh by signed tetrahedra; a sheet gives about zero."""
    total = 0.
    for a, b, c in triangles:
        total += (a[0]*(b[1]*c[2]-b[2]*c[1]) - a[1]*(b[0]*c[2]-b[2]*c[0]) + a[2]*(b[0]*c[1]-b[1]*c[0])) / 6
    return abs(total)


# --------------------------------------------------------------------------- #
# the Onshape tree
# --------------------------------------------------------------------------- #
def assembly_key(entry):
    return '|'.join(str(entry.get(k) or '') for k in ('documentId', 'documentMicroversion', 'elementId', 'configuration'))


def part_key(instance):
    import hashlib
    text = '|'.join(str(instance.get(k) or '') for k in
                    ('documentId', 'documentVersion', 'documentMicroversion', 'elementId', 'partId', 'configuration'))
    return hashlib.sha256(text.encode('utf-8')).hexdigest()[:20]


def instance_tree(assembly):
    """(path tuple) -> instance, and (path tuple of an assembly) -> its definition."""
    definitions = {assembly_key(s): s for s in assembly.get('subAssemblies', [])}
    instances, assemblies = {}, {(): assembly['rootAssembly']}

    def walk(prefix, entries):
        for instance in entries:
            path = prefix + (instance['id'],)
            instances[path] = instance
            if instance.get('type') == 'Assembly' and not instance.get('suppressed'):
                definition = definitions.get(assembly_key(instance))
                if definition is not None:
                    assemblies[path] = definition
                    walk(path, definition.get('instances', []))
    walk((), assembly['rootAssembly'].get('instances', []))
    return instances, assemblies


def color_of(meta):
    for entry in (meta or {}).get('properties', []):
        value = entry.get('value')
        if isinstance(value, dict) and 'color' in value:
            c = value['color']
            return [c.get('red', 128)/255, c.get('green', 128)/255, c.get('blue', 128)/255,
                    value.get('opacity', 255)/255]
    return [.62, .64, .68, 1.]


def parameters_of(feature):
    return {p['message'].get('parameterId'): p for p in feature.get('message', {}).get('parameters', [])}


def parameter_value(parameter, variables, configuration):
    """A feature parameter as a number in SI units, or None when it cannot be read."""
    if parameter is None:
        return None
    kind, message = parameter.get('typeName'), parameter.get('message', {})
    if kind == 'BTMParameterConfigured':
        chosen = configuration.get(message.get('configurationParameterId'))
        for option in message.get('values', []):
            m = option.get('message', {})
            if (option.get('typeName') == 'BTMConfiguredValueByBoolean' and str(m.get('booleanValue')).lower() == str(chosen).lower()) or \
               (option.get('typeName') == 'BTMConfiguredValueByEnum' and m.get('enumValue') == chosen):
                return parameter_value(m.get('value'), variables, configuration)
        return None
    if 'expression' in message:
        return evaluate(message['expression'], variables)
    if 'value' in message and isinstance(message['value'], (int, float)):
        return float(message['value'])
    return None


def convert(source, out, log=print):
    source, out = Path(source), Path(out)
    assembly = json.loads((source / 'assembly.json').read_text())
    fetch_record = json.loads((source / 'fetch.json').read_text()) if (source / 'fetch.json').exists() else {}
    metadata_only = fetch_record.get('geometry') == 'none'
    root = assembly['rootAssembly']
    instances, assemblies = instance_tree(assembly)
    problems = []

    configuration = {}
    for item in str(root.get('fullConfiguration') or '').split(';'):
        if '=' in item:
            key, value = item.split('=', 1)
            configuration[key] = value.replace('+', ' ')
    variables = {}
    if (source / 'variables.json').exists():
        for entry in json.loads((source / 'variables.json').read_text()):
            for variable in entry.get('variables', []):
                if variable.get('value') is not None:
                    try:
                        variables[variable['name']] = evaluate(variable['value'], variables)
                    except ExpressionError:
                        pass
    for key, value in configuration.items():
        try:
            variables.setdefault(key, evaluate(value, variables))
        except ExpressionError:
            pass

    # --- one component per placed part -----------------------------------------
    occurrences = {tuple(o['path']): o for o in root.get('occurrences', [])}
    placed_parts = {}
    for path, instance in instances.items():
        if instance.get('type') != 'Part' or instance.get('suppressed') or path not in occurrences:
            continue
        if any(instances.get(path[:i], {}).get('suppressed') for i in range(1, len(path))):
            continue
        placed_parts[path] = instance
    exported = None
    if (source / 'export').is_dir() and any((source / 'export').iterdir()):
        try:
            exported = map_gltf(source / 'export', placed_parts, occurrences, assembly, instances, log)
        except ValueError as error:
            raise SystemExit(f'onshape-assembly: {error}')
    components, part_triangles = [], {}
    palette, batches, spans = [], [], []
    mass_properties, volumes = {}, {}
    for path, instance in sorted(instances.items(), key=lambda item: [str(p) for p in item[0]]):
        if instance.get('type') != 'Part' or instance.get('suppressed'):
            continue
        if any(instances.get(path[:i], {}).get('suppressed') for i in range(1, len(path))):
            continue
        occurrence = occurrences.get(path)
        if occurrence is None:
            problems.append(f'part "{instance.get("name")}" has no placement in the response; left out')
            continue
        t = matrix(occurrence['transform'])
        key = part_key(instance)
        identity = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
        if exported is not None:
            # Already in assembly metres; placing it again would move it twice.
            world, colour = exported.get(path, ([], None))
            source_triangles, placement = world, identity
            if not world:
                problems.append(f'part "{instance.get("name")}" has no mesh in the export; it will not render')
        else:
            if key not in part_triangles:
                stl = source / 'parts' / (key + '.stl')
                part_triangles[key] = read_stl(stl.read_bytes()) if stl.exists() else []
                if not part_triangles[key] and not metadata_only:
                    problems.append(f'part "{instance.get("name")}" has no geometry file; it will not render')
            source_triangles, placement = part_triangles[key], t
            meta_path = source / 'parts' / (key + '.meta.json')
            colour = color_of(json.loads(meta_path.read_text())) if meta_path.exists() else None
        rgba = [round(c, 3) for c in (colour or [.62, .64, .68, 1.])]
        # Colours are binned so a robot of three hundred slightly different greys
        # renders as a handful of batches rather than hundreds of draw calls.
        binned = [round(c*6)/6 for c in rgba[:3]] + [1. if rgba[3] > .6 else .4]
        if binned not in palette:
            if len(palette) < MAX_MATERIALS:
                palette.append(binned)
                batches.append([])
            else:
                binned = min(palette, key=lambda p: sum((p[i]-binned[i])**2 for i in range(3)))
        material = palette.index(binned)
        records = []
        low, high = [math.inf]*3, [-math.inf]*3
        world_triangles = []
        for triangle in source_triangles:
            points = [apply(placement, p) for p in triangle]
            world_triangles.append(points)
            for p in points:
                for a in range(3):
                    low[a], high[a] = min(low[a], p[a]), max(high[a], p[a])
            e1 = [points[1][a]-points[0][a] for a in range(3)]
            e2 = [points[2][a]-points[0][a] for a in range(3)]
            normal = unit([e1[1]*e2[2]-e1[2]*e2[1], e1[2]*e2[0]-e1[0]*e2[2], e1[0]*e2[1]-e1[1]*e2[0]])
            records.append(struct.pack('<12fH', *normal, *points[0], *points[1], *points[2], 0))
        if not records:   # still a component, so assignment coverage can name it
            origin = apply(t, [0, 0, 0])
            low, high = list(origin), list(origin)
        cid = len(components)
        names = [instances[path[:i]].get('name', '?') for i in range(1, len(path) + 1)]
        components.append({
            'id': cid, 'name': instance.get('name', f'part {cid}'), 'path': names,
            'onshape_path': list(path), 'part_key': key, 'part_id': instance.get('partId'),
            'fixed': bool(occurrence.get('fixed')), 'hidden': bool(occurrence.get('hidden')),
            'standard_content': bool(instance.get('isStandardContent')),
            'triangles': len(records), 'bounds_m': [low, high],
            'transform_mm': [[t[r][0], t[r][1], t[r][2], t[r][3]*1000] for r in range(3)] + [[0., 0., 0., 1.]]})
        batches[material].append(b''.join(records))
        spans.append({'component': cid, 'material': material, 'output_triangles': len(records)})
        volumes[cid] = (enclosed_volume(world_triangles), low, high, world_triangles)

        mass_path = source / 'parts' / (key + '.mass.json')
        if mass_path.exists():
            body = (json.loads(mass_path.read_text()).get('bodies') or {}).get(instance.get('partId'))
            if not body:
                bodies = json.loads(mass_path.read_text()).get('bodies') or {}
                body = next(iter(bodies.values()), None) if len(bodies) == 1 else None
            if body and body.get('hasMass', True) and body.get('mass') and body['mass'][0] > 0:
                centroid = apply(t, body['centroid'][:3])
                rotation = [row[:3] for row in t[:3]]
                inertia = body.get('inertia', [0]*9)[:9]
                local = [inertia[0:3], inertia[3:6], inertia[6:9]]
                world = [[sum(rotation[r][i]*local[i][j]*rotation[c][j] for i in range(3) for j in range(3))
                          for c in range(3)] for r in range(3)]
                mass_properties[cid] = {'mass_kg': body['mass'][0], 'centroid_m': centroid, 'inertia_kg_m2': world}

    if not components:
        raise SystemExit('onshape-assembly: the assembly has no parts')
    # Per-part masses cost an API call each. Without them, the robot's total from Onshape
    # is shared out by each part's enclosed volume: VEX aluminium, steel and plastic
    # differ, so it is an estimate and is said to be one.
    mass_source = 'per-part mass properties' if mass_properties else None
    total = None
    if not mass_properties and (source / 'mass.json').exists():
        data = json.loads((source / 'mass.json').read_text())
        bodies = data.get('bodies') or {}
        entry = bodies.get('-all-') or (next(iter(bodies.values())) if len(bodies) == 1 else None) or data
        if isinstance(entry.get('mass'), list) and entry['mass'] and entry['mass'][0] > 0:
            total = entry['mass'][0]
    if total:
        shares = {cid: max(v[0], 1e-9) for cid, v in volumes.items()}
        whole = sum(shares.values())
        for cid, (volume, low, high, tris) in volumes.items():
            if not tris:
                continue
            m = total * shares[cid] / whole
            size = [high[a] - low[a] for a in range(3)]
            mass_properties[cid] = {'mass_kg': m, 'centroid_m': [(low[a] + high[a]) / 2 for a in range(3)],
                                    'inertia_kg_m2': [[m*(size[1]**2+size[2]**2)/12, 0, 0], [0, m*(size[0]**2+size[2]**2)/12, 0],
                                                      [0, 0, m*(size[0]**2+size[1]**2)/12]],
                                    'estimated': True}
        mass_source = "Onshape's %.3f kg total, shared by part volume" % total
    # Spans must follow the batch order, material by material, as the STL files are.
    spans.sort(key=lambda s: (s['material'], s['component']))
    out.mkdir(parents=True, exist_ok=True)
    meshes, renumber = [], {}
    for index, rgba in enumerate(palette):
        # Components are appended in id order within each batch, matching the spans.
        joined = b''.join(batches[index])
        if not joined:
            continue
        # The packer numbers materials by their place in visual_meshes, so a colour
        # whose parts had no geometry must not leave a gap in that numbering.
        renumber[index] = len(meshes)
        name = f'onshape-{len(meshes):02}.stl'
        (out / name).write_bytes(b'vex-sim onshape import'.ljust(80, b'\0') + struct.pack('<I', len(joined)//50) + joined)
        meshes.append({'body': 'chassis', 'file': name, 'rgba': rgba, 'bytes': 84 + len(joined)})
    spans = [dict(s, material=renumber[s['material']]) for s in spans if s['output_triangles'] > 0]
    low = [min(c['bounds_m'][0][a] for c in components) for a in range(3)]
    high = [max(c['bounds_m'][1][a] for c in components) for a in range(3)]
    manifest = {
        'schema_version': 1, 'source_file': fetch_record.get('url', str(source)),
        'source_sha256': '0'*64, 'converter': VERSION, 'system_unit': 'meter', 'output_unit': 'meter',
        'bounds_m': [low, high], 'components': components, 'native_loadable': not metadata_only,
        'triangles': sum(c['triangles'] for c in components), 'visual_meshes': meshes,
        'optimization': {'components': spans},
        'physics': ('mate metadata only; supply local STEP render geometry' if metadata_only else
                    'visual assembly; joints come from mates.json, not from this file')}
    (out / 'assembly.json').write_text(json.dumps(manifest, indent=1, allow_nan=False) + '\n')

    # --- mates, limits, relations, groups ---------------------------------------
    by_path = {tuple(c['onshape_path']): c['id'] for c in components}

    def components_under(path):
        path = tuple(path)
        return [cid for p, cid in by_path.items() if p[:len(path)] == path]

    feature_files = fetch_record.get('features') or {'root': 'features/root.json'}
    feature_lists = {}
    for key, relative in feature_files.items():
        path = source / relative
        if path.exists():
            feature_lists[key] = json.loads(path.read_text()).get('features', [])
    mate_values = {}
    if (source / 'matevalues.json').exists():
        for entry in json.loads((source / 'matevalues.json').read_text()).get('mateValues', []):
            mate_values[entry.get('featureId') or entry.get('mateName')] = entry

    mates, relations, groups = [], [], []
    for prefix, definition in sorted(assemblies.items(), key=lambda item: len(item[0])):
        scope_key = 'root' if prefix == () else assembly_key(instances[prefix])
        features_by_id = {f.get('message', {}).get('featureId'): f for f in feature_lists.get(scope_key, [])}
        scope_name = '/'.join(instances[prefix[:i]].get('name', '?') for i in range(1, len(prefix) + 1)) or 'root'
        for feature in definition.get('features', []):
            if feature.get('suppressed'):
                continue
            kind, data = feature.get('featureType'), feature.get('featureData', {})
            fid = feature.get('id')
            uid = '/'.join(list(prefix) + [str(fid)])
            if kind == 'mateGroup':
                members = []
                for entry in data.get('occurrences', []):
                    members += components_under(prefix + tuple(entry.get('occurrence', [])))
                if members:
                    groups.append({'id': uid, 'name': data.get('name'), 'components': sorted(set(members))})
                continue
            if kind != 'mate':
                continue
            entities = data.get('matedEntities') or []
            if len(entities) != 2 or not all(e.get('matedOccurrence') for e in entities):
                continue
            sides, frames = [], []
            for entity in entities:
                full = prefix + tuple(entity['matedOccurrence'])
                occurrence = occurrences.get(full)
                if occurrence is None:
                    break
                cs = entity.get('matedCS') or {}
                t = matrix(occurrence['transform'])
                frames.append({'origin_m': apply(t, cs.get('origin', [0, 0, 0])),
                               'x': unit(rotate(t, cs.get('xAxis', [1, 0, 0]))),
                               'z': unit(rotate(t, cs.get('zAxis', [0, 0, 1])))})
                sides.append({'occurrence': list(full), 'components': components_under(full)})
            if len(sides) != 2:
                problems.append(f'mate "{data.get("name")}" in {scope_name} names a part that is not placed; ignored')
                continue
            if not sides[0]['components'] or not sides[1]['components']:
                continue
            mate = {'id': uid, 'feature_id': fid, 'name': data.get('name') or fid,
                    'type': str(data.get('mateType', '')).upper(), 'scope': scope_name,
                    'sides': sides, 'origin_m': frames[0]['origin_m'], 'axis': frames[0]['z'],
                    'frames': frames, 'limits': None, 'offset': None}
            # Two frames that do not coincide mean the assembly is not solved at its
            # own mates; the joint axis would be ambiguous, so it is reported.
            gap = math.dist(frames[0]['origin_m'], frames[1]['origin_m'])
            if gap > .002 and mate['type'] in ('REVOLUTE', 'SLIDER', 'CYLINDRICAL'):
                problems.append(f'mate "{mate["name"]}": its two connectors are {gap*1000:.1f} mm apart; '
                                'the assembly is not solved at this mate')
            full_feature = features_by_id.get(fid)
            if full_feature is not None:
                parameters = parameters_of(full_feature)
                enabled = parameters.get('limitsEnabled', {}).get('message', {}).get('value')
                if enabled:
                    low_key, high_key = (('limitAxialZMin', 'limitAxialZMax') if mate['type'] in ('REVOLUTE', 'CYLINDRICAL')
                                         else ('limitZMin', 'limitZMax'))
                    try:
                        lo = parameter_value(parameters.get(low_key), variables, configuration)
                        hi = parameter_value(parameters.get(high_key), variables, configuration)
                    except ExpressionError as error:
                        problems.append(f'mate "{mate["name"]}": limit expression unreadable ({error})')
                        lo = hi = None
                    if lo is not None and hi is not None:
                        mate['limits'] = {'min': lo, 'max': hi, 'unit': 'rad' if mate['type'] != 'SLIDER' else 'm'}
            value = mate_values.get(fid) or mate_values.get(mate['name'])
            if value is not None:
                mate['offset'] = value.get('rotationZ', value.get('translationZ'))
            mates.append(mate)
        # Relations are features too, but only the full feature list carries them.
        for feature in feature_lists.get(scope_key, []):
            if feature.get('typeName') != 'BTMMateRelation' or feature.get('message', {}).get('suppressed'):
                continue
            message = feature['message']
            parameters = parameters_of(feature)
            kind = (parameters.get('relationType', {}).get('message', {}).get('value') or '').upper()
            queries = parameters.get('matesQuery', {}).get('message', {}).get('queries', [])
            linked = ['/'.join(list(prefix) + [q.get('message', {}).get('featureId')]) for q in queries]
            reverse = bool(parameters.get('reverseDirection', {}).get('message', {}).get('value'))
            entry = {'id': '/'.join(list(prefix) + [message.get('featureId', '?')]), 'name': message.get('name'),
                     'type': kind or 'UNKNOWN', 'mates': linked, 'reverse': reverse}
            for key, field in (('relationRatio', 'ratio'), ('relationLength', 'length_m')):
                try:
                    value = parameter_value(parameters.get(key), variables, configuration)
                except ExpressionError as error:
                    problems.append(f'relation "{entry["name"]}": {key} unreadable ({error})')
                    value = None
                if value is not None:
                    entry[field] = value
            relations.append(entry)

    result = {'schema_version': 1, 'tool': VERSION, 'source': fetch_record.get('url', str(source)),
              'mates': mates, 'relations': relations, 'mate_groups': groups,
              'fixed_components': [c['id'] for c in components if c['fixed']],
              'mass_properties': {str(k): v for k, v in mass_properties.items()}, 'mass_source': mass_source,
              'problems': problems}
    (out / 'mates.json').write_text(json.dumps(result, indent=1, allow_nan=False) + '\n')
    counts = {}
    for mate in mates:
        counts[mate['type']] = counts.get(mate['type'], 0) + 1
    if manifest['triangles'] > 2_500_000:
        log(f'  warning: {manifest["triangles"]:,} triangles is heavy to render. Reduce them with '
            'tools/optimize-cad.py (see docs/CAD_IMPORT.md), or hide cosmetic parts (screws, stickers) '
            'in the Onshape assembly before importing')
    log(f'{len(components)} parts, {manifest["triangles"]:,} triangles in {len(meshes)} colour batches; '
        f'{len(mates)} mates ({", ".join(f"{v} {k.lower()}" for k, v in sorted(counts.items()))}), '
        f'{len(relations)} relations, {len(mass_properties)} parts with mass')
    for problem in problems:
        log('  warning: ' + problem)
    return manifest, result


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('source', type=Path, help='the folder fetch-onshape.py wrote')
    parser.add_argument('out', type=Path, help='the package cad/ folder')
    args = parser.parse_args()
    convert(args.source, args.out)


if __name__ == '__main__':
    main()
