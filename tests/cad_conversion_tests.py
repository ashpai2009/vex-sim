"""Offline converter regression: nested placements, instances, colors and units."""
import importlib.util
import json
import math
from pathlib import Path
import tempfile

from OCP.BRep import BRep_Builder
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.IFSelect import IFSelect_RetDone
from OCP.Quantity import Quantity_Color, Quantity_TOC_RGB
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS_Compound
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ColorGen
from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec

spec = importlib.util.spec_from_file_location('converter', Path(__file__).resolve().parents[1] / 'tools/convert-step.py')
converter = importlib.util.module_from_spec(spec)
spec.loader.exec_module(converter)
preview_spec = importlib.util.spec_from_file_location('preview', Path(__file__).resolve().parents[1] / 'tools/make-cad-preview.py')
preview = importlib.util.module_from_spec(preview_spec)
preview_spec.loader.exec_module(preview)


def empty_assembly(tool, name):
    compound = TopoDS_Compound()
    BRep_Builder().MakeCompound(compound)
    label = tool.AddShape(compound, True)
    TDataStd_Name.Set_s(label, TCollection_ExtendedString(name))
    return label


def run():
    with tempfile.TemporaryDirectory(prefix='vex-cad-test-') as tmp:
        root = Path(tmp)
        doc = TDocStd_Document(TCollection_ExtendedString('test'))
        tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
        colors = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
        box = tool.AddShape(BRepPrimAPI_MakeBox(10, 20, 30).Shape(), False)
        TDataStd_Name.Set_s(box, TCollection_ExtendedString('test block'))
        colors.SetColor(box, Quantity_Color(1., 0., 0., Quantity_TOC_RGB), XCAFDoc_ColorGen)
        nested = empty_assembly(tool, 'nested')
        first = tool.AddComponent(nested, box, TopLoc_Location())
        TDataStd_Name.Set_s(first, TCollection_ExtendedString('first occurrence'))
        offset = gp_Trsf()
        offset.SetTranslation(gp_Vec(40, 0, 0))
        second = tool.AddComponent(nested, box, TopLoc_Location(offset))
        TDataStd_Name.Set_s(second, TCollection_ExtendedString('second occurrence'))
        colors.SetColor(second, Quantity_Color(0., 0., 1., Quantity_TOC_RGB), XCAFDoc_ColorGen)
        assembly = empty_assembly(tool, 'root')
        parent = gp_Trsf()
        parent.SetRotation(gp_Ax1(gp_Pnt(), gp_Dir(0, 0, 1)), math.pi / 2)
        parent.SetTranslationPart(gp_Vec(100, 200, 300))
        tool.AddComponent(assembly, nested, TopLoc_Location(parent))
        tool.UpdateAssemblies()
        writer = STEPCAFControl_Writer()
        assert writer.Transfer(doc, STEPControl_AsIs)
        source = root / 'fixture.step'
        assert writer.Write(str(source)) == IFSelect_RetDone
        result = converter.convert(source, root / 'converted')
        assert len(result['components']) == 2
        assert {c['name'] for c in result['components']} == {'first occurrence', 'second occurrence'}
        expected = [[.08, .2, .3], [.1, .25, .33]]
        for actual, target in zip(result['bounds_m'], expected):
            assert all(abs(a - b) < 1e-8 for a, b in zip(actual, target)), (actual, target)
        assert len(result['visual_meshes']) == 2, 'instance colors preserved'
        assert result['triangles'] == 24
        assert len(result['source_sha256']) == 64
        inventory = converter.convert(source, root / 'inventory', inventory_only=True)
        assert inventory['triangles'] == result['triangles']
        assert [m['rgba'] for m in inventory['visual_meshes']] == [m['rgba'] for m in result['visual_meshes']]
        assert [c['name'] for c in inventory['components']] == [c['name'] for c in result['components']]
        total_volume = 0.
        for mesh in result['visual_meshes']:
            vertices, normals = [], []
            for line in (root / 'converted' / mesh['file']).read_text().splitlines():
                fields = line.split()
                if not fields:
                    continue
                if fields[0] == 'v':
                    vertices.append(tuple(map(float, fields[1:])))
                if fields[0] == 'vn':
                    normals.append(tuple(map(float, fields[1:])))
                if fields[0] == 'f':
                    indices = [int(f.split('//')[0]) - 1 for f in fields[1:]]
                    a, b, c = [vertices[i] for i in indices]
                    cross = (b[1]*c[2]-b[2]*c[1], b[2]*c[0]-b[0]*c[2], b[0]*c[1]-b[1]*c[0])
                    total_volume += sum(a[i]*cross[i] for i in range(3)) / 6
                    u, v = [b[i]-a[i] for i in range(3)], [c[i]-a[i] for i in range(3)]
                    direction = (u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0])
                    assert sum(direction[i]*normals[indices[0]][i] for i in range(3)) > 0, 'normal agrees with winding'
        assert abs(total_volume - .000012) < 1e-10, total_volume
        profile = preview.make_preview(root / 'converted/assembly.json',
                                       Path(__file__).resolve().parents[1] / 'robots/example/robot.json',
                                       root / 'converted/preview.json', (90, 0, 0))
        assert profile['cad_preview']
        assert all(abs(a-b) < 1e-8 for a,b in zip(profile['cad_alignment']['rotated_size_m'], [.02, .03, .05]))
        import itertools
        matrix = preview.rotation_matrix((90, 0, 0))
        offset = profile['cad_alignment']['position_m']
        points = [[sum(matrix[i][j]*p[j] for j in range(3))+offset[i] for i in range(3)]
                  for p in itertools.product(*zip(*result['bounds_m']))]
        assert abs(min(p[2] for p in points)+profile['start_z_m']) < 1e-8
        for i in (0, 1):
            assert abs(min(p[i] for p in points)+max(p[i] for p in points)) < 1e-8
        try:
            converter.convert(source, root / 'converted')
            raise AssertionError('existing output must be rejected')
        except ValueError as e:
            assert 'already exists' in str(e)
        for linear, angular in [(float('nan'), 15), (.25, 100)]:
            try:
                converter.convert(source, root / 'other', linear, angular)
                raise AssertionError('invalid tolerance must be rejected')
            except ValueError:
                pass
        print('PASS: nested placements, repeated instances, names/colors, meters, winding/normals and output protection')


if __name__ == '__main__':
    run()
