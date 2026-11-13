#!/usr/bin/env python3
"""Write the synthetic 88X robot as a STEP assembly: a LABELLED FIXTURE.

There is no team 88X and no robot. This is the second import-rehearsal fixture,
chosen to differ from the 99R fixture (four-wheel tank, arm and roller, PROS) and
the 1516X robots in everything the importer has to read:

  * an X-drive: four 3.25" omni wheels at the corners, axles on the diagonals;
  * a two-motor slide lift (100 rpm motors on fixed towers, a moving carriage);
  * a pneumatic clamp plate hinged on the carriage, with its cylinder;
  * driver code in VEXcode (main.cpp beside this file), not PROS.

Parts carry VEX catalogue names where the importer reads them (wheels, motors)
and plain descriptive names elsewhere. Units are millimetres; +Y is the front.

    .deps/cad-venv/bin/python tests/fixtures/synthetic_88x/make_step.py OUT.step
"""
import math
import sys
from pathlib import Path

from OCP.BRep import BRep_Builder
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.IFSelect import IFSelect_RetDone
from OCP.Quantity import Quantity_Color, Quantity_TOC_RGB
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS_Compound
from OCP.XCAFDoc import XCAFDoc_ColorGen, XCAFDoc_DocumentTool
from OCP.gp import gp_Ax1, gp_Ax2, gp_Ax3, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec

OMNI = '3.25" Anti-Static Omni-Directional Wheel (260mm Travel) (276-8026)'
MOTOR18 = 'V5 Smart Motor (18:1) (276-4840)'
MOTOR36 = 'V5 Smart Motor (36:1) (276-4840)'
CHANNEL = '1 x 2 x 1 x 25 Aluminum C-Channel (276-2289)'

GREY, BLACK, RED, BLUE = (.75, .76, .78), (.08, .08, .08), (.80, .10, .10), (.15, .35, .80)


def box(size):
    """A box centred on its own origin."""
    shape = BRepPrimAPI_MakeBox(gp_Pnt(-size[0] / 2, -size[1] / 2, -size[2] / 2), *size).Shape()
    return shape


def wheel():
    """82.55 mm across, 28 mm wide, its axle along local Z, centred."""
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -14), gp_Dir(0, 0, 1)), 41.275, 28).Shape()


def placement(position, axis_z=(0, 0, 1), axis_x=None):
    trsf = gp_Trsf()
    z = gp_Dir(*axis_z)
    if axis_x is None:
        axis_x = (1, 0, 0) if abs(axis_z[0]) < .9 else (0, 1, 0)
        # Make x perpendicular to z.
        dot = sum(a * b for a, b in zip(axis_x, axis_z))
        axis_x = [a - dot * b for a, b in zip(axis_x, axis_z)]
    trsf.SetTransformation(gp_Ax3(gp_Pnt(*position), z, gp_Dir(*axis_x)), gp_Ax3())
    return TopLoc_Location(trsf)


def parts():
    s = math.sqrt(.5)
    items = []
    # Chassis frame: two side rails and two cross rails.
    for x in (-150, 150):
        items.append((CHANNEL, box((25, 300, 25)), (x, 0, 57), GREY, None))
    for y in (-150, 150):
        items.append((CHANNEL, box((275, 25, 25)), (0, y, 57), GREY, None))
    # X-drive: wheels at the corners, axles radial (on the diagonals).
    for x, y in ((-160, 160), (160, 160), (-160, -160), (160, -160)):
        radial = (s if x > 0 else -s, s if y > 0 else -s, 0)
        items.append((OMNI, wheel(), (x, y, 41.275), BLACK, radial))
        items.append((MOTOR18, box((55, 65, 45)), (x * .62, y * .62, 50), RED, None))
    # Lift towers (fixed) and their two 100 rpm motors.
    for x in (-110, 110):
        items.append(('Lift tower ' + ('left' if x < 0 else 'right'), box((25, 25, 380)), (x, -40, 260), GREY, None))
        items.append((MOTOR36, box((55, 65, 45)), (x, -80, 95), RED, None))
    # Lift carriage (slides on Z): cross bar and two plates.
    items.append(('Lift carriage cross bar', box((245, 25, 25)), (0, -10, 160), BLUE, None))
    for x in (-110, 110):
        items.append(('Lift carriage plate', box((30, 30, 80)), (x, -10, 160), BLUE, None))
    # Clamp plate hinged on the carriage about X, and its cylinder.
    items.append(('Clamp plate', box((180, 90, 6)), (0, 45, 160), BLUE, None))
    items.append(('Pneumatic Cylinder 25mm stroke (synthetic)', box((20, 20, 90)), (0, 0, 205), GREY, None))
    return items


def write(out):
    doc = TDocStd_Document(TCollection_ExtendedString('88X'))
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    colors = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    compound = TopoDS_Compound()
    BRep_Builder().MakeCompound(compound)
    root = tool.AddShape(compound, True)
    TDataStd_Name.Set_s(root, TCollection_ExtendedString('88X synthetic robot (labelled fixture)'))
    for name, shape, position, rgb, axis in parts():
        label = tool.AddShape(shape, False)
        TDataStd_Name.Set_s(label, TCollection_ExtendedString(name))
        colors.SetColor(label, Quantity_Color(*rgb, Quantity_TOC_RGB), XCAFDoc_ColorGen)
        location = placement(position, axis) if axis else placement(position)
        occurrence = tool.AddComponent(root, label, location)
        TDataStd_Name.Set_s(occurrence, TCollection_ExtendedString(name))
    tool.UpdateAssemblies()
    writer = STEPCAFControl_Writer()
    writer.SetNameMode(True)
    writer.SetColorMode(True)
    writer.Transfer(doc, STEPControl_AsIs)
    if writer.Write(str(out)) != IFSelect_RetDone:
        raise SystemExit(f'could not write {out}')
    print(f'wrote {out}')


if __name__ == '__main__':
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    write(Path(sys.argv[1]))
