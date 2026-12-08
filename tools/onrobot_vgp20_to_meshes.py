#!/usr/bin/env python3
"""OnRobot VGP20 vacuum gripper: manufacturer STEP -> OBJ meshes + JSON + protos/SheetVacuumGripper.proto.

    uv run --no-project --python 3.12 --with cadquery-ocp --with numpy --with fast-simplification \
        python -I tools/onrobot_vgp20_to_meshes.py cad/onrobot/315_vgp20_tool.step

Manufacturer CAD (SolidWorks export of OnRobot): do not publish the STEP, the meshes or the PROTO.

STEP frame (mm): y = tool axis, mounting face of the Quick Changer at y = +26, suction cups towards -y, lips at
y = -77; x = short side (4 cups, pitch 48), z = long side (4 channels at z = -112, -37.3, 37.3, 112). The flange axis is
at x = 0, z = -36 (offset 36 mm from the middle of the cup field).
toolSlot frame (written, m; +y out of the UR flange):  x = z_s + 0.036,  y = 0.026 - y_s,  z = x_s  (a rotation:
triangle winding kept). So the lips are 103 mm out of the flange.

Only the visible parts are kept (the pump, valves, hoses and electronics inside the housing are dropped). The cup and its
fitting are written once and instanced 16 times. Meshes are decimated to stay under about 30 k triangles.
"""
import json
import math
import os
import sys

import numpy as np
import fast_simplification
from OCP.BRep import BRep_Tool
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.Bnd import Bnd_Box
from OCP.IFSelect import IFSelect_RetDone
from OCP.Quantity import Quantity_Color
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label
try:
    from OCP.TDF import TDF_LabelSequence
except ImportError:
    from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_ColorType, XCAFDoc_DocumentTool

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
MESH_DIR = os.path.join(ROOT, "protos", "meshes", "onrobot_vgp20")
PROTO = os.path.join(ROOT, "protos", "SheetVacuumGripper.proto")

MOUNT_Y, AXIS_Z, LIPS_Y = 26.0, -36.0, -77.0          # mm, STEP frame
CUP_X = (-72.0, -24.0, 24.0, 72.0)                    # short side (STEP x)
CUP_Z = (-112.0, -37.3, 37.3, 112.0)                  # long side (STEP z), one vacuum channel each
CHANNELS = "ABCD"                                     # along STEP +z (datasheet v1.7 p. 3; which end is A: assumed)
CUP_DIAMETER = 40.0                                   # datasheet: 40 mm silicone cups
MASS = 2.55                                           # kg, datasheet v1.7

# part number (last element of the assembly path) -> group
BODY_PARTS = {"106589", "107215", "107232", "106993", "101315", "103927"}
CHANGER_PARTS = {"101143", "101164", "100720"}        # Quick Changer (assembly 104281)
CUP_PART = "101019"
FITTING_PARTS = {"100141", "100142", "100129", "106988"}
MATERIALS = {                                          # name: (rgb, roughness, metalness)
    "housing": ((0.78, 0.80, 0.82), 0.45, 0.2),
    "black": ((0.05, 0.05, 0.055), 0.6, 0.1),
    "blue": ((0.07, 0.34, 0.70), 0.4, 0.1),
    "metal": ((0.55, 0.56, 0.58), 0.35, 0.8),
    "cup": ((0.80, 0.80, 0.82), 0.85, 0.0),
}
TARGET = {"body": 8000, "changer": 1800, "cup": 640, "fitting": 130}     # triangles per mesh group
HOUSING_TARGET = 10000                                 # white housing shell


def material_of(rgb):
    if rgb is None:
        return "metal"
    r, g, b = rgb
    if max(rgb) < 0.1:
        return "black"
    if b > 0.6 and r < 0.2:
        return "blue"
    if r > 0.7 and g > 0.75:
        return "housing"
    return "metal"


# ----------------------------------------------------------------------------------------------- STEP reading
def read_parts(path):
    """[(part number, solid shape in the assembly frame, colour or None)] in a deterministic order."""
    doc = TDocStd_Document(TCollection_ExtendedString("doc"))
    reader = STEPCAFControl_Reader()
    reader.SetColorMode(True)
    reader.SetNameMode(True)
    if reader.ReadFile(path) != IFSelect_RetDone:
        sys.exit("cannot read " + path)
    reader.Transfer(doc)
    shapes = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    colours = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())

    def name_of(label):
        attr = TDataStd_Name()
        return attr.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), attr) else "part"

    def colour_of(label):
        c = Quantity_Color()
        for kind in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
            if colours.GetColor_s(label, kind, c):
                return (c.Red(), c.Green(), c.Blue())
        return None

    out = []

    def walk(label, loc, colour):
        colour = colour_of(label) or colour
        if shapes.IsReference_s(label):
            ref = TDF_Label()
            shapes.GetReferredShape_s(label, ref)
            walk(ref, loc.Multiplied(shapes.GetLocation_s(label)), colour)
            return
        if shapes.IsAssembly_s(label):
            seq = TDF_LabelSequence()
            shapes.GetComponents_s(label, seq)
            for i in range(1, seq.Length() + 1):
                walk(seq.Value(i), loc, colour)
            return
        e = TopExp_Explorer(shapes.GetShape_s(label), TopAbs_SOLID)
        while e.More():
            out.append((name_of(label).split("/")[-1].strip(), e.Current().Moved(loc), colour))
            e.Next()

    roots = TDF_LabelSequence()
    shapes.GetFreeShapes(roots)
    for i in range(1, roots.Length() + 1):
        walk(roots.Value(i), TopLoc_Location(), None)
    return out


def bbox_mm(shape):
    b = Bnd_Box()
    BRepBndLib.Add_s(shape, b, False)
    lo, hi = b.CornerMin(), b.CornerMax()
    return np.array([lo.X(), lo.Y(), lo.Z()]), np.array([hi.X(), hi.Y(), hi.Z()])


def tessellate(shape, defl=0.15, ang=0.5):
    """Triangles (N, 3, 3) in mm, outward winding."""
    BRepMesh_IncrementalMesh(shape, defl, False, ang, True)
    tris = []
    e = TopExp_Explorer(shape, TopAbs_FACE)
    while e.More():
        face = TopoDS.Face(e.Current())
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is not None:
            T = loc.Transformation()
            pts = []
            for i in range(1, tri.NbNodes() + 1):
                p = tri.Node(i).Transformed(T)
                pts.append((p.X(), p.Y(), p.Z()))
            flip = face.Orientation() == TopAbs_REVERSED
            for i in range(1, tri.NbTriangles() + 1):
                a, b, c = tri.Triangle(i).Get()
                if flip:
                    b, c = c, b
                tris.append((pts[a - 1], pts[b - 1], pts[c - 1]))
        e.Next()
    return np.array(tris, dtype=float).reshape(-1, 3, 3)


# ----------------------------------------------------------------------------------------------- mesh processing
def to_slot(points_mm):
    """STEP mm -> toolSlot metres."""
    p = np.asarray(points_mm, dtype=float)
    return np.stack([p[..., 2] - AXIS_Z, MOUNT_Y - p[..., 1], p[..., 0]], axis=-1) / 1000.0


def weld_decimate(tris, target):
    V, F = np.unique(np.round(tris.reshape(-1, 3), 5), axis=0, return_inverse=True)
    F = F.reshape(-1, 3)
    F = F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]
    if len(F) > target:
        V, F = fast_simplification.simplify(V.astype(np.float64), F.astype(np.int64),
                                            target_reduction=1.0 - target / len(F))
    return np.asarray(V), np.asarray(F, dtype=int)


def write_obj(path, V, F):
    with open(path, "w") as fh:
        fh.write("# OnRobot VGP20 (manufacturer CAD, do not publish); toolSlot frame, metres\n")
        for v in V:
            fh.write("v %.5f %.5f %.5f\n" % tuple(v))
        for f in F:
            fh.write("f %d %d %d\n" % tuple(f + 1))


# ----------------------------------------------------------------------------------------------- PROTO
def appearance(material):
    rgb, rough, metal = MATERIALS[material]
    return "PBRAppearance { baseColor %g %g %g roughness %g metalness %g }" % (rgb + (rough, metal))


def mesh_shape(name, material, def_=None):
    d = "DEF %s " % def_ if def_ else ""
    return ('%sShape { appearance %s geometry Mesh { url "meshes/onrobot_vgp20/%s" } }'
            % (d, appearance(material), name))


def write_proto(meta):
    tcp = meta["tcp"]
    body = ["      " + mesh_shape(f["file"], f["material"]) for f in meta["files"] if f["group"] in ("body", "changer")]
    cups = []
    names = {f["group"]: f for f in meta["files"] if f["group"] in ("cup", "fitting")}
    first = True
    for z in CUP_Z:
        for x in CUP_X:
            t = "%g 0 %g" % (z / 1000.0, x / 1000.0)
            if first:
                inner = "%s %s" % (mesh_shape(names["fitting"]["file"], names["fitting"]["material"], "VG_FITTING"),
                                   mesh_shape(names["cup"]["file"], names["cup"]["material"], "VG_CUP"))
                first = False
            else:
                inner = "USE VG_FITTING USE VG_CUP"
            cups.append("      Pose { translation %s children [ %s ] }" % (t, inner))
    leds = []
    lb = meta["led_face"]                 # toolSlot (y, z) of the long side face carrying the channel letters
    for name, x in zip(CHANNELS, CUP_Z):
        leds.append(
            '      LED { name "vacuum led %s" translation %.4f %.4f %.4f color [ 0.1 1 0.2 ]\n        children [ Shape { '
            'appearance PBRAppearance { baseColor 0.2 0.25 0.2 roughness 0.3 metalness 0 } geometry Box { size 0.012 '
            '0.006 0.002 } } ] }' % (name, (x - AXIS_Z) / 1000.0, lb[0], lb[1]))
    boxes = "\n".join("        Pose { translation %.5f %.5f %.5f children [ Box { size %.5f %.5f %.5f } ] }" % tuple(
        [(a + b) / 2 for a, b in zip(lo, hi)] + [b - a for a, b in zip(lo, hi)])
        for name, lo, hi in meta["boxes"] if name != "cups")
    text = """#VRML_SIM R2025a utf8
# OnRobot VGP20 vacuum gripper with 16 x 40 mm cups, on the UR20 toolSlot (Quick Changer mounting face on the flange).
# Generated by tools/onrobot_vgp20_to_meshes.py from the manufacturer STEP, do not edit by hand.
# Manufacturer CAD: do not publish this PROTO or its meshes.
# NOT named VacuumGripper: that is a built-in Webots node, which silently takes precedence over a PROTO.
# Frame = toolSlot: +y out of the flange = suction direction, x = long side of the cup field.
# Interface:
#   devices  LED "vacuum led" (holding), LED "vacuum led A".."D" (state of the four vacuum channels)
#   DEF      TCP  (Solid, middle of the cup field at the plane of the lips; z = suction, x = long side, channel A at
#                  the -x end)
# Place it first in toolSlot with no translation or rotation.

PROTO SheetVacuumGripper [
  field SFVec3f    translation 0 0 0
  field SFRotation rotation    0 0 1 0
  field SFString   name        "vacuum gripper"
  field SFFloat    mass        %g
]
{
  Solid {
    translation IS translation
    rotation IS rotation
    name IS name
    children [
%s
%s
%s
      LED { name "vacuum led" translation %.4f %.4f %.4f color [ 0.1 1 0.2 ]
        children [ Shape { appearance PBRAppearance { baseColor 0.2 0.25 0.2 roughness 0.3 metalness 0 } geometry Box { size 0.05 0.006 0.002 } } ] }
      DEF TCP Solid {
        translation %g %g %g
        rotation 1 0 0 -1.57079633
        name "tcp"
      }
    ]
    # collision envelope without the cups (their lips touch the sheet)
    boundingObject Group {
      children [
%s
      ]
    }
    physics Physics {
      density -1
      mass IS mass
      centerOfMass [ %.4f 0.045 0 ]
    }
  }
}
""" % (meta["mass"], "\n".join(body), "\n".join(cups), "\n".join(leds), tcp[0], lb[0] - 0.012, lb[1],
       tcp[0], tcp[1], tcp[2], boxes, tcp[0])
    with open(PROTO, "w") as fh:
        fh.write(text)


# ----------------------------------------------------------------------------------------------- main
def main():
    step = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "cad", "onrobot", "315_vgp20_tool.step")
    parts = read_parts(step)
    print("read %d solids" % len(parts))
    groups = {}                                           # (group, material) -> [triangles mm]
    seen = {"cup": 0, "fitting": 0}
    for name, shape, colour in parts:
        if name in BODY_PARTS:
            key = ("body", material_of(colour))
        elif name in CHANGER_PARTS:
            key = ("changer", material_of(colour))
        elif name == CUP_PART or name in FITTING_PARTS:
            lo, hi = bbox_mm(shape)
            c = (lo + hi) / 2
            cx = min(CUP_X, key=lambda v: abs(v - c[0]))
            cz = min(CUP_Z, key=lambda v: abs(v - c[2]))
            if abs(c[0] - cx) > 1.0 or abs(c[2] - cz) > 1.0:
                sys.exit("cup part %s away from the 4 x 4 pattern: %s" % (name, c))
            group = "cup" if name == CUP_PART else "fitting"
            seen[group] += 1
            if (cx, cz) != (CUP_X[0], CUP_Z[0]):
                continue                                  # one instance is enough
            key = (group, "cup" if group == "cup" else "metal")
            tris = tessellate(shape) - np.array([cx, 0.0, cz])
            groups.setdefault(key, []).append(tris)
            continue
        else:
            continue
        groups.setdefault(key, []).append(tessellate(shape, 0.4, 0.8))
    if seen["cup"] != 16:
        sys.exit("expected 16 suction cups, found %d" % seen["cup"])

    os.makedirs(MESH_DIR, exist_ok=True)
    totals = {}
    for (group, _), tris in groups.items():
        totals[group] = totals.get(group, 0) + sum(len(t) for t in tris)
    files, extents = [], {}
    for (group, material), tris in sorted(groups.items()):
        tris = np.concatenate(tris)
        # the housing is made of large flat faces: decimate it only moderately, or cracks become visible
        target = HOUSING_TARGET if material == "housing" else max(60, int(TARGET[group] * len(tris) / totals[group]))
        # the cup and fitting instance meshes are centred on x_s = z_s = 0 and translated in the PROTO
        V, F = weld_decimate(to_slot(tris) * 1000.0, target)
        V = V / 1000.0
        if len(F) > 21845:
            sys.exit("mesh too large for shadows: %s %s %d" % (group, material, len(F)))
        fname = "vgp20_%s_%s.obj" % (group, material)
        write_obj(os.path.join(MESH_DIR, fname), V, F)
        files.append(dict(file=fname, group=group, material=material, triangles=int(len(F))))
        lo, hi = V.min(0), V.max(0)
        e = extents.setdefault(group, [lo, hi])
        extents[group] = [np.minimum(e[0], lo), np.maximum(e[1], hi)]

    tcp = [-AXIS_Z / 1000.0, (MOUNT_Y - LIPS_Y) / 1000.0, 0.0]
    cup_lo, cup_hi = extents["cup"]
    cups_lo = [CUP_Z[0] / 1000.0 + cup_lo[0], cup_lo[1], CUP_X[0] / 1000.0 + cup_lo[2]]
    cups_hi = [CUP_Z[-1] / 1000.0 + cup_hi[0], cup_hi[1], CUP_X[-1] / 1000.0 + cup_hi[2]]
    boxes = [("body", *[list(map(float, v)) for v in extents["body"]]),
             ("changer", *[list(map(float, v)) for v in extents["changer"]]),
             ("cups", list(map(float, cups_lo)), list(map(float, cups_hi)))]
    body_lo, body_hi = extents["body"]
    led_face = [float(body_lo[1] + 0.022), float(body_hi[2])]
    rendered = sum(f["triangles"] * (16 if f["group"] in ("cup", "fitting") else 1) for f in files)
    meta = dict(source=os.path.basename(step), notice="OnRobot manufacturer CAD: do not publish",
                frame="toolSlot: x = z_step + 0.036, y = 0.026 - y_step, z = x_step (m)",
                tcp=tcp, mass=MASS, cup_diameter=CUP_DIAMETER / 1000.0,
                channels={c: [[(z - AXIS_Z) / 1000.0 - tcp[0], -x / 1000.0] for x in CUP_X]
                          for c, z in zip(CHANNELS, CUP_Z)},           # cup centres (x, y) in the TCP frame
                boxes=boxes, led_face=led_face, files=files, rendered_triangles=rendered)
    with open(os.path.join(MESH_DIR, "vgp20.json"), "w") as fh:
        json.dump(meta, fh, indent=1)
    write_proto(meta)
    print("rendered triangles: %d" % rendered)
    for f in files:
        print("  %-28s %6d" % (f["file"], f["triangles"]))
    for name, lo, hi in boxes:
        print("  box %-8s x [%.1f, %.1f] y [%.1f, %.1f] z [%.1f, %.1f] mm"
              % ((name,) + tuple(1000 * v for i in range(3) for v in (lo[i], hi[i]))))
    print("lowest point of the cups: y = %.2f mm (TCP plane %.2f)" % (1000 * cups_hi[1], 1000 * tcp[1]))
    print("wrote", PROTO)


if __name__ == "__main__":
    main()
