#!/usr/bin/env python3
"""Offline STEP assembly -> material-batched OBJ + component inventory (meters).

Requires tools/cad-requirements.txt; no Python or CAD kernel is used by the simulator.
Keeps assembly transforms/names/colors. Output is visual geometry, not a joint or
mass manifest. Existing output directories are rejected to protect local assets.
"""
import argparse
from collections import defaultdict
from contextlib import ExitStack
import hashlib
from importlib.metadata import version
import json
import math
from pathlib import Path

from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.Quantity import Quantity_ColorRGBA
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ColorSurf, XCAFDoc_ColorGen

DEFAULT_COLOR = (.65, .67, .70, 1.)


def label_name(label):
    attr = TDataStd_Name()
    return attr.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), attr) else 'unnamed'


def source_color(tool, labels=(), shapes=(), default=DEFAULT_COLOR):
    color = Quantity_ColorRGBA()
    # Surface styles override general shape colors. Component labels override
    # definitions; face styles are looked up separately while tessellating.
    for label in labels:
        for kind in (XCAFDoc_ColorSurf, XCAFDoc_ColorGen):
            if tool.GetColor_s(label, kind, color):
                rgb = color.GetRGB()
                return (rgb.Red(), rgb.Green(), rgb.Blue(), color.Alpha())
    for shape in shapes:
        for kind in (XCAFDoc_ColorSurf, XCAFDoc_ColorGen):
            if tool.GetColor(shape, kind, color):
                rgb = color.GetRGB()
                return (rgb.Red(), rgb.Green(), rgb.Blue(), color.Alpha())
    return default


def assembly_leaves(doc):
    shapes = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    colors = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    roots = TDF_LabelSequence()
    shapes.GetFreeShapes(roots)
    leaves = []

    def visit(label, parent, path, inherited, depth=0):
        if depth > 100:
            raise ValueError('assembly hierarchy exceeds 100 levels')
        definition = TDF_Label()
        reference = shapes.GetReferredShape_s(label, definition)
        if not reference:
            definition = label
        placement = parent.Multiplied(shapes.GetLocation_s(label))
        name = label_name(label)
        if name == 'unnamed':
            name = label_name(definition)
        branch = path + [name]
        color = source_color(colors, (label, definition), default=inherited)
        children = TDF_LabelSequence()
        if shapes.GetComponents_s(definition, children):
            for i in range(1, children.Length() + 1):
                visit(children.Value(i), placement, branch, color, depth + 1)
        else:
            shape = shapes.GetShape_s(definition)
            if shape.IsNull():
                raise ValueError('null component: ' + '/'.join(branch))
            leaves.append((shape, placement, branch, color))

    for i in range(1, roots.Length() + 1):
        visit(roots.Value(i), TopLoc_Location(), [], DEFAULT_COLOR)
    if not leaves:
        raise ValueError('STEP contains no assembly components')
    return leaves, colors


def finite_positive(value):
    result = float(value)
    if not math.isfinite(result) or result <= 0:
        raise argparse.ArgumentTypeError('must be finite and positive')
    return result


def convert(source, output, linear_mm=.25, angular_deg=15., max_materials=24, skip_unmeshed_below_mm2=0., inventory_only=False):
    source = Path(source).resolve(strict=True)
    output = Path(output)
    # A robot package's cad/ already holds the STEP it was created with
    # (robot-package.py new), and the import guide converts into that folder. Anything
    # else in it may be an earlier conversion, which is never overwritten.
    if output.exists() and any(entry.resolve() != source for entry in output.iterdir()):
        raise ValueError('output already exists; select a new directory: ' + str(output))
    if source.suffix.lower() not in ('.step', '.stp'):
        raise ValueError('source must be a STEP file')
    if not (math.isfinite(linear_mm) and linear_mm > 0 and
            math.isfinite(angular_deg) and 0 < angular_deg <= 90 and 1 <= max_materials <= 32 and
            math.isfinite(skip_unmeshed_below_mm2) and 0 <= skip_unmeshed_below_mm2 <= 1.):
        raise ValueError('invalid tessellation/material limits')
    print('Reading STEP...', flush=True)
    reader = STEPCAFControl_Reader()
    reader.SetColorMode(True)
    reader.SetNameMode(True)
    if reader.ReadFile(str(source)) != IFSelect_RetDone:
        raise ValueError('OpenCascade could not read STEP')
    # System unit is millimeters, regardless of source STEP unit declarations.
    reader.Reader().SetSystemLengthUnit(1.)
    doc = TDocStd_Document(TCollection_ExtendedString('vexsim-cad'))
    if not reader.Transfer(doc):
        raise ValueError('OpenCascade could not transfer STEP assembly')
    leaves, colors = assembly_leaves(doc)
    print(f'Tessellating {len(leaves)} component instances...', flush=True)
    components, faces, failures = [], [], []
    material_counts = defaultdict(int)
    bounds_min, bounds_max = [math.inf] * 3, [-math.inf] * 3
    # Repeated component definitions share tessellation, but each occurrence
    # receives its own accumulated assembly placement in the exported vertices.
    for number, (shape, placement, branch, inherited) in enumerate(leaves):
        mesh = BRepMesh_IncrementalMesh(shape, linear_mm, False, math.radians(angular_deg), True)
        if not mesh.IsDone():
            raise ValueError('tessellation failed: ' + '/'.join(branch))
        component = {'id': number, 'name': branch[-1], 'path': branch, 'zero_area_faces': 0, 'unmeshed_face_areas_mm2': [],
                     'triangles': 0, 'bounds_m': [[math.inf] * 3, [-math.inf] * 3]}
        transform = placement.Transformation()
        component['transform_mm'] = [[transform.Value(row, col) for col in range(1, 5)] for row in range(1, 4)]
        explorer = TopExp_Explorer(shape, TopAbs_FACE)
        while explorer.More():
            face = TopoDS.Face_s(explorer.Current())
            location = TopLoc_Location()
            tri = BRep_Tool.Triangulation_s(face, location)
            if tri is None or tri.NbTriangles() == 0:
                properties = GProp_GProps()
                BRepGProp.SurfaceProperties_s(face, properties)
                area = properties.Mass()
                if math.isfinite(area) and area <= 1e-6:
                    component['zero_area_faces'] += 1
                    explorer.Next()
                    continue
                # Retry small/sliver faces independently at a tighter tolerance.
                BRepMesh_IncrementalMesh(face, linear_mm / 10, False, math.radians(angular_deg) / 2, False)
                tri = BRep_Tool.Triangulation_s(face, location)
                if tri is None or tri.NbTriangles() == 0:
                    if math.isfinite(area) and 0 < area <= skip_unmeshed_below_mm2:
                        component['unmeshed_face_areas_mm2'].append(area)
                        explorer.Next()
                        continue
                    failures.append({'component': '/'.join(branch), 'area_mm2': area})
                    explorer.Next()
                    continue
            if not tri.HasNormals():
                tri.ComputeNormals()
            color = tuple(round(v, 6) for v in source_color(colors, shapes=(face,), default=inherited))
            if inventory_only:
                component['triangles'] += tri.NbTriangles()
                material_counts[color] += tri.NbTriangles()
                explorer.Next()
                continue
            world = placement.Multiplied(location).Transformation()
            reverse = face.Orientation() == TopAbs_REVERSED
            flip_winding = reverse != world.IsNegative()
            vertices, normals, triangles = [], [], []
            for i in range(1, tri.NbNodes() + 1):
                point = tri.Node(i).Transformed(world)
                xyz = tuple(point.Coord(j) * .001 for j in range(1, 4))
                if not all(math.isfinite(v) for v in xyz):
                    raise ValueError('non-finite mesh vertex')
                vertices.append(xyz)
                normal = tri.Normal(i).Transformed(world)
                sign = -1 if reverse else 1
                normals.append(tuple(normal.Coord(j) * sign for j in range(1, 4)))
                for j in range(3):
                    component['bounds_m'][0][j] = min(component['bounds_m'][0][j], xyz[j])
                    component['bounds_m'][1][j] = max(component['bounds_m'][1][j], xyz[j])
                    bounds_min[j] = min(bounds_min[j], xyz[j])
                    bounds_max[j] = max(bounds_max[j], xyz[j])
            for i in range(1, tri.NbTriangles() + 1):
                a, b, c = tri.Triangle(i).Get()
                triangles.append((a, c, b) if flip_winding else (a, b, c))
            component['triangles'] += len(triangles)
            material_counts[color] += len(triangles)
            faces.append((number, color, vertices, normals, triangles))
            explorer.Next()
        if component['triangles'] == 0:
            raise ValueError('component has no faces: ' + '/'.join(branch))
        if inventory_only:
            component['bounds_m'] = None
        components.append(component)
        if (number + 1) % 100 == 0:
            print(f'  {number + 1}/{len(leaves)} instances', flush=True)
    if failures:
        raise ValueError('unmeshable faces above explicit tolerance: ' + json.dumps(failures))
    # Keep the most-used styles; explicitly record any nearest-color merge to
    # respect the simulator's 32-entry maximum without flattening all colors.
    palette = sorted(material_counts, key=lambda c: (-material_counts[c], c))[:max_materials]
    mapped = {c: min(range(len(palette)), key=lambda i: sum((c[k] - palette[i][k]) ** 2 for k in range(4)))
              for c in material_counts}
    output.mkdir(parents=True, exist_ok=True)
    if inventory_only:
        with source.open('rb') as source_stream:
            source_hash = hashlib.file_digest(source_stream, 'sha256').hexdigest()
        manifest = {'schema_version': 1, 'source_file': source.name, 'source_sha256': source_hash,
                    'converter': 'vexsim convert-step.py v1', 'cadquery_ocp': version('cadquery-ocp-novtk'),
                    'system_unit': 'millimeter', 'output_unit': 'meter', 'inventory_only': True,
                    'tessellation': {'linear_mm': linear_mm, 'angular_deg': angular_deg,
                                     'skip_unmeshed_below_mm2': skip_unmeshed_below_mm2},
                    'components': components, 'triangles': sum(c['triangles'] for c in components),
                    'visual_meshes': [{'body': 'chassis', 'file': f'material-{i:02}.obj', 'rgba': rgba,
                                      'triangles': sum(material_counts[c] for c in material_counts if mapped[c] == i)}
                                     for i, rgba in enumerate(palette)],
                    'color_mapping': [{'source_rgba': c, 'material': mapped[c]} for c in sorted(material_counts)],
                    'physics': 'visual-only inventory; no mass, joints or drivetrain inferred'}
        (output / 'assembly.json').write_text(json.dumps(manifest, indent=2, allow_nan=False) + '\n')
        print(f'Inventoried {len(components)} parts, {manifest["triangles"]:,} triangles and {len(palette)} material batches', flush=True)
        return manifest
    assets, vertex_counts = [], [0] * len(palette)
    byte_total = 0
    native_loadable = True
    with ExitStack() as stack:
        streams = [stack.enter_context((output / f'material-{i:02}.obj').open('w')) for i in range(len(palette))]
        for stream in streams:
            stream.write('# STEP visual geometry in meters; not collision/mass data\n')
        last_component = [-1] * len(palette)
        for component, color, vertices, normals, triangles in faces:
            index = mapped[color]
            stream = streams[index]
            if last_component[index] != component:
                stream.write(f'g component_{component}\n')
                last_component[index] = component
            offset = vertex_counts[index]
            for v in vertices:
                stream.write('v ' + ' '.join(f'{x:.9g}' for x in v) + '\n')
            for n in normals:
                stream.write('vn ' + ' '.join(f'{x:.9g}' for x in n) + '\n')
            for triangle in triangles:
                stream.write('f ' + ' '.join(f'{offset + i}//{offset + i}' for i in triangle) + '\n')
            vertex_counts[index] += len(vertices)
    for index, rgba in enumerate(palette):
        path = output / f'material-{index:02}.obj'
        size = path.stat().st_size
        byte_total += size
        if size > 64 * 1024 * 1024 or byte_total > 128 * 1024 * 1024:
            native_loadable = False
        assets.append({'body': 'chassis', 'file': path.name, 'rgba': rgba, 'bytes': size})
    with source.open('rb') as source_stream:
        source_hash = hashlib.file_digest(source_stream, 'sha256').hexdigest()
    manifest = {'schema_version': 1, 'source_file': source.name,
                'source_sha256': source_hash,
                'converter': 'vexsim convert-step.py v1', 'cadquery_ocp': version('cadquery-ocp-novtk'),
                'system_unit': 'millimeter', 'output_unit': 'meter',
                'tessellation': {'linear_mm': linear_mm, 'angular_deg': angular_deg,
                                 'skip_unmeshed_below_mm2': skip_unmeshed_below_mm2},
                'bounds_m': [bounds_min, bounds_max], 'components': components, 'native_loadable': native_loadable,
                'triangles': sum(c['triangles'] for c in components), 'mesh_bytes': byte_total,
                'visual_meshes': assets,
                'color_mapping': [{'source_rgba': c, 'material': mapped[c]} for c in sorted(material_counts)],
                'physics': 'visual-only rigid assembly; no mass, joints or drivetrain inferred'}
    (output / 'assembly.json').write_text(json.dumps(manifest, indent=2, allow_nan=False) + '\n')
    print(f'Exported {len(components)} parts, {manifest["triangles"]:,} triangles, '
          f'{len(assets)} materials, {byte_total / 1024**2:.1f} MiB', flush=True)
    print('Bounds (m):', manifest['bounds_m'], flush=True)
    missing = [area for c in components for area in c['unmeshed_face_areas_mm2']]
    if missing:
        print(f'WARNING: explicitly omitted {len(missing)} unmeshable tiny faces, total {sum(missing):.6g} mm^2; see component inventory', flush=True)
    if not native_loadable:
        raise ValueError('raw export exceeds native limits; assembly.json retained for offline optimize-cad.py processing')
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('output', type=Path, help='new local output directory')
    parser.add_argument('--linear-mm', type=finite_positive, default=.25)
    parser.add_argument('--angular-deg', type=finite_positive, default=15.)
    parser.add_argument('--max-materials', type=int, default=24)
    parser.add_argument('--inventory-only', action='store_true', help='export names/styles/tessellation counts without vertex extraction or OBJ output')
    parser.add_argument('--skip-unmeshed-below-mm2', type=float, default=0.,
                        help='explicitly omit and inventory failed visual sliver faces up to this area (0..1 mm^2, default strict)')
    args = parser.parse_args()
    convert(args.source, args.output, args.linear_mm, args.angular_deg, args.max_materials, args.skip_unmeshed_below_mm2, args.inventory_only)


if __name__ == '__main__':
    main()
