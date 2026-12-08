#!/usr/bin/env python3
"""Amada 100 t / 3 m press brake STEP -> grouped OBJ meshes + protos/PressBrake.proto (owner: agent A).

    uv run --no-project --python 3.12 --with cadquery-ocp python -I tools/amada_to_meshes.py \
        "cad/amada/Amada 100-3 Bending Machine.stp" protos/meshes/amada --proto protos/PressBrake.proto [--check]
    PROTO only, from the existing meshes and JSON (stdlib; after a change of layout.py or press_geometry.py):
    python3 tools/amada_to_meshes.py - protos/meshes/amada --proto protos/PressBrake.proto --from-json

Same method as the Haas converters of the turning cell (XCAF names / colours / placements, rigid groups, one OBJ per
group x colour, JSON description). Source: community model drawn with Autodesk Inventor 9 (2013), no known licence:
keep the meshes private.

Frames
  STEP (mm): x = depth (front of the machine at -x), y = up, z = along the bend line.
  PROTO (m): x = (z_s - MID_Z), y = (x_s - ref_x), z = (y_s - ref_y)  (cyclic permutation: winding preserved).
  Every group is expressed relative to a point of the machine that does not depend on the cell layout:
    static  origin = on the bend line at die-top height      (placed at z = DIE_TOP_Z)
    ram     origin = punch tip                                (slider, position = tip above the die top)
    bgx     origin = finger stop face (y), die-top height     (slider along +y, position = X)
    bgr     origin = finger stop face (y), finger ledge top   (slider along +z on bgx, position = R)

CAD pose adjustments (adjustable parts of the real machine): the two backgauge fingers are slid along their beam to
x = +/- FINGER_X and extended forward (FINGER_EXT), and the AKAS laser heads are slid down their supports to just
below the punch tip.
Dropped: foot pedal (robot cell), fasteners, bearing balls, parts smaller than MIN_DIAG_MM. Not in the CAD and added
procedurally: punch and die (V16, 88 deg).

--check sweeps the three axes and reports any interpenetration (OCC booleans) larger than in the CAD pose.
--ram-top reports how far the CAD ram can rise before it hits the cylinders or their covers.
No mesh decimation: hidden parts are tessellated coarsely (COARSE_RE) and the cable duct is replaced by its box.
"""
import argparse
import hashlib
import json
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))                 # python -I drops the script directory
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "controllers", "press_brake"))
sys.path.insert(0, os.path.join(ROOT, "controllers", "common"))
import press_geometry as G  # noqa: E402
from press_geometry import L  # noqa: E402

import bending  # noqa: E402  (agent B: die shoulder radius of the bending model)

# ----------------------------------------------------------------------------------------------- CAD measurements (mm)
BEND_X = 7.75            # STEP x of the bend line: centre of the punch-holder tongue and of the die slot
MID_Z = 1555.0           # STEP z of the middle of the table and of the ram
HOLDER_TOP = 109.1       # STEP y of the top of the die holder (checked)
PUNCH_SEAT = 313.7       # STEP y of the underside of the punch holder (checked)
STOP_FACE_CAD = 796.7    # STEP x of the frontmost point of the finger stop face, CAD pose (checked, slightly tilted)
# The finger slide (with its head) is adjustable in its slotted body: pulled forward so that the whole BACKGAUGE_RANGE
# fits between the end plates of the X rails (with the CAD pose of the fingers the carriage hits them below X = 90 mm).
FINGER_EXT = 70.0
STOP_FACE = STOP_FACE_CAD - FINGER_EXT
LEDGE_TOP = 146.5        # STEP y of the highest point of the finger support ledge, CAD pose
FLOOR = -937.4           # STEP y of the underside of the feet (checked)
DIE_TOP = HOLDER_TOP + G.DIE_BODY_H * 1000               # STEP y of the top of the (procedural) die
TIP = PUNCH_SEAT - G.PUNCH_H * 1000                      # STEP y of the (procedural) punch tip in the CAD pose
LASER_BEAM_Y, LASER_BELOW_TIP = 264.0, 3.0               # AKAS beams: CAD height, wanted distance under the tip

# CAD pose expressed in axis values
RAM_CAD = (TIP - DIE_TOP) / 1000
X_CAD = (STOP_FACE - BEND_X) / 1000
R_CAD = (LEDGE_TOP - DIE_TOP) / 1000

# group -> (STEP x reference, STEP y reference) of the group frame
GROUP_REF = {"static": (BEND_X, DIE_TOP), "ram": (BEND_X, TIP), "bgx": (STOP_FACE, DIE_TOP),
             "bgr": (STOP_FACE, LEDGE_TOP)}

# ----------------------------------------------------------------------------------------------- selection
DROP_RE = [r"^ped",                                              # foot pedal stand: no operator in the cell
           r"(?i)imbusz|6lap|anya|csavar|M\d+ ?X ?\d+|8X25|/ rug",  # screws, nuts, washers, springs
           r"csap"]                                              # bearing balls and bearing internals
BOX_RE = r"lcsatorna"                                            # cable duct (4500 faces): replaced by its box
RAM_RE = r"^Medve|oldal / tengely$|oldal / medve k"              # ram, its piston rods and centring pieces
BGX_RE = r"^k.zponti tart"                                       # backgauge carriage (X)
BGR_RE = r"^munkatemgely|^munkatengely /"                        # lift posts and finger beam (R)
FINGER_RE = r"^.tk.z. / "                                        # the two fingers (R)
AKAS_RE = r"^Medve / (akas el|akas h|laser)|^Medve / Akas / akas$"
ROD_RE = r"oldal / tengely$"                                     # piston rods
LASER_RE = r"^Medve / laser"
PLEXI_RE = r"^plexi"
MIN_DIAG_MM = 25.0

DEFLECTION_MM, ANGLE_RAD = 3.0, 0.8
FINE_RE = r"^.tk.z. / "                                          # the fingers, seen from close
FINE_MM, FINE_RAD = 1.0, 0.5
COARSE_RE = r"^ors|ors.t|^X motor|matricatart.* / lesz|v..gomb"  # ball screws, motors, drilled clamps, buttons
COARSE_MM, COARSE_RAD = 10.0, 1.3
SHADOW_MAX_TRIANGLES = 21845              # Webots casts no shadow for meshes above this (65535 / 3)
DIGITS = 4                                # vertex precision in the OBJ (m)
PREFIX = "amada_"
JSON_NAME = "amada.json"

# static collision boxes, STEP mm (x0, x1, y0, y1, z0, z1); the C shape of the side frames is split by hand
SIDE_BOXES = [(-30, 280, FLOOR, -670), (80, 420, -910, -120), (420, 1410, FLOOR, 1400), (100, 420, 505, 1400)]
BOUNDS_STEP = ([(x0, x1, y0, y1, z0, z0 + 40) for z0 in (110, 2960) for x0, x1, y0, y1 in SIDE_BOXES] + [
    (-100, 45, FLOOR + 25, 47.6, -20, 3130),            # table
    (-22.5, 37.5, 47.6, 94.4, -150, 3210),              # die holder
    (-7, 0.5, 94.4, 108.4, -150, 3210),                 # die holder clamp (front)
    (14.8, 20.2, 94.4, HOLDER_TOP, -150, 3210),         # die holder lip (back)
    (490, 1294, -563, 1052, -504, -5),                  # electrical cabinet and its door
    (-1021, -552, 298, 919, -728, -259),                # operator console
])


def moving_boxes():
    """Collision boxes of the moving groups, in their own frames (m): {group: [(name, x0, x1, y0, y1, z0, z1)]}.

    Measured on the converted CAD sections; they follow the real shape and never reach into the sheet (faces touching
    the blank are drawn 0.5 mm back, the punch box starts above the flanks of the bent part).
    """
    seat = G.PUNCH_H                       # ram frame: heights above the punch tip, holder starting at the seat
    half = L.BEND_LENGTH / 2
    ram = [("punch", -half, half, -G.PUNCH_HALF_W, G.PUNCH_HALF_W, G.PUNCH_HALF_W + 0.0025, seat)]
    for n, (z0, z1, y0, y1, xh) in enumerate((      # holder and ram, bands above the seat
            (0.000, 0.020, -0.025, 0.007, 1.475), (0.020, 0.040, -0.034, 0.007, 1.475),
            (0.040, 0.080, -0.045, 0.020, 1.475), (0.080, 0.120, -0.033, 0.020, 1.475),
            (0.120, 0.190, -0.048, 0.017, 1.475), (0.190, 1.380, -0.023, 0.017, 1.560))):
        ram.append(("ram band %d" % n, -xh, xh, y0, y1, seat + z0, seat + z1))
    bgx, bgr = [], []
    for side, tag in ((-1, "L"), (1, "R")):
        def span(a, b):
            return (side * a, side * b) if side > 0 else (side * b, side * a)
        ram.append(("ram guide " + tag, *span(1.000, 1.450), 0.017, 0.172, seat, seat + 0.430))
        ram.append(("laser guard " + tag, *span(1.602, 1.843), -0.043, 0.156, -0.102, 0.493))
        bgx.append(("carriage " + tag, *span(1.102, 1.392), 0.082, 0.486, -0.670, -0.355))
        x0, x1 = span(G.FINGER_X - 0.050, G.FINGER_X + 0.050)
        bgr.append(("finger ledge " + tag, x0, x1, -G.FINGER_LEDGE + 0.0005, -0.0005, -G.FINGER_UNDER, -0.0005))
        bgr.append(("finger stop " + tag, x0, x1, 0.0005, 0.026, -0.0097, G.FINGER_STOP_H))
        bgr.append(("finger body " + tag, x0, x1, 0.037, 0.171, -0.0095, 0.0131))
        bgr.append(("finger carriage " + tag, x0, x1, 0.171, 0.395, -0.017, 0.0148))
        bgr.append(("lift post " + tag, *span(1.237, 1.303), 0.251, 0.317, -0.797, -0.177))
    bgr.append(("finger beam", -1.327, 1.327, 0.171, 0.396, -0.177, -0.017))
    return {"ram": ram, "bgx": bgx, "bgr": bgr}


def bounding_group(boxes, indent):
    poses = ["Pose { translation %s children [ Box { size %s } ] }"
             % (fmt(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)), fmt((x1 - x0, y1 - y0, z1 - z0)))
             for _, x0, x1, y0, y1, z0, z1 in boxes]
    return ("boundingObject Group {\n%s  children [\n%s    %s\n%s  ]\n%s}"
            % (indent, indent, ("\n" + indent + "    ").join(poses), indent, indent))


# ----------------------------------------------------------------------------------------------- STEP reading
def read_items(path):
    """[(path, located solid/shell, linear RGB, per-face linear RGB)] in deterministic order."""
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.Quantity import Quantity_Color
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDF import TDF_Label
    try:                                                          # moved between cadquery-ocp releases
        from OCP.TDF import TDF_LabelSequence
    except ImportError:
        from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopAbs import TopAbs_FACE, TopAbs_SHELL, TopAbs_SOLID
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.XCAFDoc import XCAFDoc_ColorType, XCAFDoc_DocumentTool

    doc = TDocStd_Document(TCollection_ExtendedString("doc"))
    reader = STEPCAFControl_Reader()
    reader.SetColorMode(True)
    reader.SetNameMode(True)
    assert reader.ReadFile(path) == IFSelect_RetDone, "cannot read " + path
    reader.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    kinds = (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen)

    def name_of(lab):
        a = TDataStd_Name()
        return a.Get().ToExtString() if lab.FindAttribute(TDataStd_Name.GetID_s(), a) else "part"

    def colour(get, target):
        c = Quantity_Color()
        for t in kinds:
            try:
                if get(target, t, c):
                    return (round(c.Red(), 3), round(c.Green(), 3), round(c.Blue(), 3))
            except (TypeError, AttributeError):
                pass
        return None

    items = []

    def walk(lab, loc, col, names):
        col = colour(ct.GetColor_s, lab) or col
        if st.IsReference_s(lab):
            ref = TDF_Label()
            st.GetReferredShape_s(lab, ref)
            walk(ref, loc.Multiplied(st.GetLocation_s(lab)), col, names)
            return
        name = name_of(lab)
        if st.IsAssembly_s(lab):
            seq = TDF_LabelSequence()
            st.GetComponents_s(lab, seq)
            for i in range(1, seq.Length() + 1):
                walk(seq.Value(i), loc, col, names + [name])
            return
        shape = st.GetShape_s(lab)
        subs = []
        for kind in (TopAbs_SOLID, TopAbs_SHELL):
            e = TopExp_Explorer(shape, kind)
            while e.More():
                subs.append(e.Current())
                e.Next()
            if subs:
                break
        for s in subs:
            faces = []
            f = TopExp_Explorer(s, TopAbs_FACE)
            while f.More():
                faces.append(colour(ct.GetColor, f.Current()))
                f.Next()
            items.append(dict(path=" / ".join(names[1:] + [name]), shape=s.Moved(loc),
                              colour=colour(ct.GetColor, s) or col or (0.5, 0.5, 0.5), faces=faces))

    roots = TDF_LabelSequence()
    st.GetFreeShapes(roots)
    for i in range(1, roots.Length() + 1):
        walk(roots.Value(i), TopLoc_Location(), None, [])
    return items


def bbox(shape):
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    b = Bnd_Box()
    BRepBndLib.Add_s(shape, b, False)
    lo, hi = b.CornerMin(), b.CornerMax()
    return [lo.X(), lo.Y(), lo.Z()], [hi.X(), hi.Y(), hi.Z()]


def moved(shape, dx=0.0, dy=0.0, dz=0.0):
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
    from OCP.gp import gp_Trsf, gp_Vec
    t = gp_Trsf()
    t.SetTranslation(gp_Vec(dx, dy, dz))
    return BRepBuilderAPI_Transform(shape, t, True).Shape()


def faces_of(shape):
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS
    e = TopExp_Explorer(shape, TopAbs_FACE)
    while e.More():
        yield TopoDS.Face(e.Current())
        e.Next()


def unit(v):
    n = math.sqrt(sum(c * c for c in v)) or 1.0
    return tuple(c / n for c in v)


def tessellate(shape, defl, ang):
    """Per face: (face index, [(points mm, normals)] per triangle); normals smoothed inside the face only."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopAbs import TopAbs_REVERSED
    from OCP.TopLoc import TopLoc_Location
    BRepMesh_IncrementalMesh(shape, defl, False, ang, True)
    for k, face in enumerate(faces_of(shape)):
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is None:
            continue
        tr = loc.Transformation()
        pts = []
        for i in range(1, tri.NbNodes() + 1):
            p = tri.Node(i).Transformed(tr)
            pts.append((p.X(), p.Y(), p.Z()))
        rev = face.Orientation() == TopAbs_REVERSED
        index = []
        nrm = [[0.0, 0.0, 0.0] for _ in pts]
        for i in range(1, tri.NbTriangles() + 1):
            a, b, c = tri.Triangle(i).Get()
            ix = (a - 1, c - 1, b - 1) if rev else (a - 1, b - 1, c - 1)
            p0, p1, p2 = (pts[q] for q in ix)
            u = [p1[j] - p0[j] for j in range(3)]
            v = [p2[j] - p0[j] for j in range(3)]
            n = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
            for q in ix:
                for j in range(3):
                    nrm[q][j] += n[j]
            index.append(ix)
        nrm = [unit(n) for n in nrm]
        yield k, [(tuple(pts[q] for q in ix), tuple(nrm[q] for q in ix)) for ix in index]


def srgb(c):
    """OCCT colours are linear RGB; the STEP file and Webots use sRGB."""
    return tuple(round(12.92 * v if v <= 0.0031308 else 1.055 * v ** (1 / 2.4) - 0.055, 2) for v in c)


# ----------------------------------------------------------------------------------------------- grouping
def select(items):
    """Keep, group and pose the CAD items. Returns the kept items with "group" and the final "shape"."""
    kept, dropped = [], 0
    for it in items:
        path = it["path"]
        lo, hi = bbox(it["shape"])
        if any(re.search(r, path) for r in DROP_RE) or math.dist(lo, hi) < MIN_DIAG_MM:
            dropped += 1
            continue
        if re.search(FINGER_RE, path):
            it["group"] = "bgr"
            side = -1 if (lo[2] + hi[2]) / 2 < 1651 else 1          # 1651 = middle of the pair in the CAD pose
            centre = 1086.4 if side < 0 else 2216.1                 # CAD centre of each finger
            ext = FINGER_EXT if re.search(r" fej$| test$", path) else 0.0          # head and slide
            it["shape"] = moved(it["shape"], dx=-ext, dz=MID_Z + side * G.FINGER_X * 1000 - centre)
        elif re.search(RAM_RE, path):
            it["group"] = "ram"
            if re.search(AKAS_RE, path):
                it["shape"] = moved(it["shape"], dy=TIP - LASER_BELOW_TIP - LASER_BEAM_Y)
        elif re.search(BGX_RE, path):
            it["group"] = "bgx"
        elif re.search(BGR_RE, path):
            it["group"] = "bgr"
        else:
            it["group"] = "static"
        kept.append(it)
    return kept, dropped


def check_measurements(items):
    """The CAD constants above must match the file."""
    def ys(pattern, i, pick):
        vals = [bbox(it["shape"])[i][1] for it in items if re.search(pattern, it["path"])]
        assert vals, "no part matches " + pattern
        return pick(vals)

    assert abs(ys(r"^asztal / matricatart.* / tet", 1, max) - HOLDER_TOP) < 0.2, "die holder top"
    assert abs(ys(r"^Medve / .*sze.* / Alkatr", 0, min) - PUNCH_SEAT) < 0.2, "punch seat"
    assert abs(min(bbox(it["shape"])[0][1] for it in items) - FLOOR) < 0.2, "floor"
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_Plane
    found = False
    for it in items:
        if not re.search(r"^.tk.z. / .tk.z. fej", it["path"]):
            continue
        for face in faces_of(it["shape"]):
            s = BRepAdaptor_Surface(face)
            if s.GetType() == GeomAbs_Plane:
                pln = s.Plane()
                if abs(pln.Axis().Direction().X()) > 0.999 and abs(pln.Location().X() - STOP_FACE_CAD) < 0.2:
                    found = True
    assert found, "finger stop face"


# ----------------------------------------------------------------------------------------------- meshes
def write_obj(path, tris):
    verts, norms, faces = {}, {}, []
    lines = []
    for pts, nrm in tris:
        face = []
        for p, n in zip(pts, nrm):
            kp = tuple(round(c, DIGITS) + 0.0 for c in p)
            kn = tuple(round(c, 3) + 0.0 for c in n)
            face.append("%d//%d" % (verts.setdefault(kp, len(verts) + 1), norms.setdefault(kn, len(norms) + 1)))
        if len({f.split("/")[0] for f in face}) == 3:               # skip triangles collapsed by the rounding
            faces.append("f " + " ".join(face))
    lines += ["v %g %g %g" % v for v in verts]
    lines += ["vn %g %g %g" % n for n in norms]
    with open(path, "w") as fh:
        fh.write("\n".join(lines + faces) + "\n")
    return len(faces)


def box_triangles(lo, hi):
    c = [[hi[j] if i >> j & 1 else lo[j] for j in range(3)] for i in range(8)]
    quads = (((0, 4, 6, 2), (-1, 0, 0)), ((1, 3, 7, 5), (1, 0, 0)), ((0, 1, 5, 4), (0, -1, 0)),
             ((2, 6, 7, 3), (0, 1, 0)), ((0, 2, 3, 1), (0, 0, -1)), ((4, 5, 7, 6), (0, 0, 1)))
    out = []
    for q, n in quads:
        # corner bits: 1 = x, 2 = y, 4 = z
        for a, b, d in ((q[0], q[1], q[2]), (q[0], q[2], q[3])):
            out.append(((c[a], c[b], c[d]), (n, n, n)))
    return out


def to_group(p, n, group):
    rx, ry = GROUP_REF[group]
    return (((p[2] - MID_Z) / 1000, (p[0] - rx) / 1000, (p[1] - ry) / 1000), (n[2], n[0], n[1]))


def convert(step, out_dir):
    items = read_items(step)
    check_measurements(items)
    kept, dropped = select(items)
    buckets = {}
    for it in kept:
        path, group = it["path"], it["group"]
        if re.search(BOX_RE, path):
            lo, hi = bbox(it["shape"])
            parts = [(None, box_triangles(lo, hi))]
        else:
            if re.search(FINE_RE, path):
                parts = tessellate(it["shape"], FINE_MM, FINE_RAD)
            elif re.search(COARSE_RE, path):
                parts = tessellate(it["shape"], COARSE_MM, COARSE_RAD)
            else:
                parts = tessellate(it["shape"], DEFLECTION_MM, ANGLE_RAD)
        for k, tris in parts:
            col = it["faces"][k] if k is not None and k < len(it["faces"]) and it["faces"][k] else it["colour"]
            mat = "laser" if re.search(LASER_RE, path) else "plexi" if re.search(PLEXI_RE, path) else \
                "%02x%02x%02x" % tuple(int(round(255 * v)) for v in srgb(col))
            out = buckets.setdefault((group, mat), (srgb(col), []))[1]
            for pts, nrm in tris:
                pn = [to_group(p, n, group) for p, n in zip(pts, nrm)]
                out.append((tuple(a for a, _ in pn), tuple(b for _, b in pn)))

    os.makedirs(out_dir, exist_ok=True)
    for old in os.listdir(out_dir):
        if old.startswith(PREFIX) and old.endswith(".obj"):
            os.remove(os.path.join(out_dir, old))
    files = []
    for (group, mat), (rgb, tris) in sorted(buckets.items()):
        chunks = [tris[i:i + SHADOW_MAX_TRIANGLES] for i in range(0, len(tris), SHADOW_MAX_TRIANGLES)]
        for n, chunk in enumerate(chunks):
            name = "%s%s_%s%s.obj" % (PREFIX, group, mat, "_%d" % n if len(chunks) > 1 else "")
            count = write_obj(os.path.join(out_dir, name), chunk)
            files.append(dict(group=group, material=mat, rgb=list(rgb), file=name, triangles=count))
    digest = hashlib.sha256(open(step, "rb").read()).hexdigest()
    meta = dict(source=os.path.basename(step), source_sha256=digest, solids=len(items), kept=len(kept),
                dropped=dropped, triangles=sum(f["triangles"] for f in files),
                floor_below_die_top=round((DIE_TOP - FLOOR) / 1000, 4), die_body_h=G.DIE_BODY_H, punch_h=G.PUNCH_H,
                finger_x=G.FINGER_X, cad_pose=dict(ram=round(RAM_CAD, 5), x=round(X_CAD, 5), r=round(R_CAD, 5)),
                groups={g: dict(step_ref_xy_mm=list(GROUP_REF[g]), step_mid_z_mm=MID_Z, parent=parent, axis=axis,
                                joint_range=rng)
                        for g, parent, axis, rng in (
                            ("static", None, None, None),
                            ("ram", "static", [0, 0, 1], [round(G.RAM_MIN, 5), G.RAM_MAX]),
                            ("bgx", "static", [0, 1, 0], list(L.BACKGAUGE_RANGE)),
                            ("bgr", "bgx", [0, 0, 1], list(G.BG_R_RANGE)))},
                files=files)
    with open(os.path.join(out_dir, JSON_NAME), "w") as fh:
        json.dump(meta, fh, indent=1)
    print("solids %d, kept %d, dropped %d, %d triangles in %d files" % (len(items), len(kept), dropped,
                                                                     meta["triangles"], len(files)))
    return kept


# ----------------------------------------------------------------------------------------------- interference sweep
def volume(shape):
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, g)
    return abs(g.Mass())


def check(kept):
    """Move the groups through their travels; report interpenetrations that are larger than in the CAD pose."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
    from OCP.gp import gp_Pnt

    def cad_box(name, group, x0, x1, y0, y1, z0, z1):
        shape = BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), gp_Pnt(x1, y1, z1)).Shape()
        return dict(path=name, group=group, shape=shape)

    half = L.BEND_LENGTH * 500
    parts = [it for it in kept if not re.search(BOX_RE + "|" + LASER_RE, it["path"])]
    parts.append(cad_box("procedural die body", "static", BEND_X - G.DIE_W * 500, BEND_X + G.DIE_W * 500,
                         HOLDER_TOP, DIE_TOP - G.DIE_NOSE_H * 1000, MID_Z - half, MID_Z + half))
    parts.append(cad_box("procedural die nose", "static", BEND_X - G.DIE_TOP_HALF * 1000,
                         BEND_X + G.DIE_TOP_HALF * 1000, DIE_TOP - G.DIE_NOSE_H * 1000, DIE_TOP,
                         MID_Z - half, MID_Z + half))
    parts.append(cad_box("procedural punch", "ram", BEND_X - G.PUNCH_HALF_W * 1000, BEND_X + G.PUNCH_HALF_W * 1000,
                         TIP + 12, PUNCH_SEAT, MID_Z - half, MID_Z + half))
    boxes = [bbox(p["shape"]) for p in parts]

    def offset(group, ram, x, r):
        if group == "ram":
            return (0.0, (ram - RAM_CAD) * 1000, 0.0)
        if group == "bgx":
            return ((x - X_CAD) * 1000, 0.0, 0.0)
        if group == "bgr":
            return ((x - X_CAD) * 1000, (r - R_CAD) * 1000, 0.0)
        return (0.0, 0.0, 0.0)

    def common(i, j, oi, oj):
        a, b = boxes[i], boxes[j]
        if any(min(a[1][n] + oi[n], b[1][n] + oj[n]) - max(a[0][n] + oi[n], b[0][n] + oj[n]) <= 0.2
               for n in range(3)):
            return 0.0
        rel = [oi[n] - oj[n] for n in range(3)]
        return volume(BRepAlgoAPI_Common(moved(parts[i]["shape"], *rel), parts[j]["shape"]).Shape())

    # only states the controller allows: below X_CLEAR the ram is open and R_CLEAR <= r <= R_MAX_NEAR
    rams = [G.RAM_MIN, L.RAM_OPEN / 4, L.RAM_OPEN / 2, 3 * L.RAM_OPEN / 4, L.RAM_OPEN]
    xs = (L.BACKGAUGE_RANGE[0], G.X_CLEAR, 0.075, 0.2, 0.35, L.BACKGAUGE_RANGE[1])
    rs = (G.BG_R_RANGE[0], G.R_CLEAR, G.R_MAX_NEAR, G.BG_R_RANGE[1])
    poses = [(ram, 0.2, 0.0) for ram in rams]
    poses += [(ram, x, r) for ram in (G.RAM_MIN, L.RAM_OPEN) for x in xs for r in rs
              if x >= G.X_CLEAR - 1e-9 or (ram == L.RAM_OPEN and G.R_CLEAR <= r <= G.R_MAX_NEAR)]
    pairs = (("ram", "static"), ("ram", "bgx"), ("ram", "bgr"), ("bgx", "static"), ("bgr", "static"))
    baseline, done, worst = {}, set(), {}
    for ram, x, r in poses:
        for ga, gb in pairs:
            oa, ob = offset(ga, ram, x, r), offset(gb, ram, x, r)
            if (ga, gb, oa, ob) in done:
                continue
            done.add((ga, gb, oa, ob))
            ia = [i for i, p in enumerate(parts) if p["group"] == ga]
            ib = [i for i, p in enumerate(parts) if p["group"] == gb]
            for i in ia:
                for j in ib:
                    v = common(i, j, oa, ob)
                    if v <= 500.0:
                        continue
                    if (i, j) not in baseline:
                        baseline[(i, j)] = common(i, j, offset(ga, RAM_CAD, X_CAD, R_CAD),
                                                  offset(gb, RAM_CAD, X_CAD, R_CAD))
                    extra = v - baseline[(i, j)]
                    if extra > 500.0 and extra > worst.get((i, j), (0.0,))[0]:
                        worst[(i, j)] = (extra, ram, x, r)
    unexpected = 0
    for (i, j), (v, ram, x, r) in sorted(worst.items(), key=lambda kv: -kv[1][0]):
        name = lambda k: parts[k]["path"].encode("ascii", "replace").decode()[-48:]   # noqa: E731
        rod = bool(re.search(ROD_RE, parts[i]["path"]))             # solid cylinder without a deep enough bore
        unexpected += not rod
        print("%-12s %9.0f mm3  %-48s / %-48s ram=%.3f x=%.3f r=%.3f"
              % ("rod artefact" if rod else "INTERFERENCE", v, name(i), name(j), ram, x, r))
    print("%d poses, %d pairs beyond the CAD pose, %d of them not a piston rod" % (len(poses), len(worst), unexpected))


def ram_top(kept, step=0.005, fine=0.0005):
    """How far can the CAD ram rise? Ram parts against the cylinders and their covers, upwards from the CAD pose.

    The piston rods are left out (the cylinder solids have no bore deep enough: modelling artefact, inside the cylinder).
    """
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    movers = [p for p in kept if p["group"] == "ram" and not re.search(ROD_RE + r"|^Medve / laser", p["path"])]
    fixed = [p for p in kept if re.search(r"oldal / (alap$|gy.r)|unkahenger burkolat", p["path"])]
    pairs = [(a, b, bbox(a["shape"]), bbox(b["shape"])) for a in movers for b in fixed]
    base = {}

    def common(n, dy):
        a, b, box_a, box_b = pairs[n]
        shift = (0.0, dy, 0.0)
        if any(min(box_a[1][k] + shift[k], box_b[1][k]) - max(box_a[0][k] + shift[k], box_b[0][k]) <= 0.2
               for k in range(3)):
            return 0.0
        return volume(BRepAlgoAPI_Common(moved(a["shape"], dy=dy), b["shape"]).Shape())

    def hits(ram, candidates):
        out = []
        for n in candidates:
            v = common(n, (ram - RAM_CAD) * 1000)
            if v > 500.0:
                if n not in base:
                    base[n] = common(n, 0.0)
                if v - base[n] > 500.0:
                    out.append(n)
        return out

    clean, ram, found = RAM_CAD, RAM_CAD, []
    while not found and ram < RAM_CAD + 0.20:
        clean, ram = ram, ram + step
        found = hits(ram, range(len(pairs)))
    top = ram
    while top - clean > fine:
        mid = (top + clean) / 2
        now = hits(mid, found)
        if now:
            top, found = mid, now
        else:
            clean = mid
    for n in found:
        a, b = pairs[n][0]["path"], pairs[n][1]["path"]
        print("first contact at ram=%.4f  %-44s / %s" % (top, a.encode("ascii", "replace").decode()[-44:],
                                                     b.encode("ascii", "replace").decode()[-50:]))
    need = L.RAM_OPEN + 0.005
    print("RAM_TOP = %.4f m (clean rise above the CAD pose %.4f m); needed RAM_OPEN + 5 mm = %.4f m: %s"
          % (clean, clean - RAM_CAD, need, "OK" if clean >= need - 1e-9 else "TOO LOW"))


# ----------------------------------------------------------------------------------------------- PROTO
def fmt(v):
    return " ".join("%.6g" % c for c in v)


def prism_x(poly, x0, x1, appearance):
    """Convex polygon given in (y, z), counter-clockwise seen from +x, extruded from x0 to x1."""
    n = len(poly)
    pts = [(x0, y, z) for y, z in poly] + [(x1, y, z) for y, z in poly]
    faces = [list(range(n, 2 * n)), list(range(n - 1, -1, -1))]
    for i in range(n):
        j = (i + 1) % n
        faces.append([i, j, j + n, i + n])
    return ("Shape { appearance %s geometry IndexedFaceSet { coord Coordinate { point [ %s ] } coordIndex [ %s ] "
            "creaseAngle 0.5 } }" % (appearance, ", ".join(fmt(p) for p in pts),
                                     " ".join(" ".join(map(str, q)) + " -1" for q in faces)))


def die_profile():
    """Convex pieces (y, z relative to the die top, counter-clockwise) of the V die: narrow nose with the filleted
    shoulders (the backgauge finger passes behind it), wider body below."""
    hv, w2, zb = L.DIE_V / 2, G.DIE_W / 2, -G.DIE_BODY_H
    top, step = G.DIE_TOP_HALF, -G.DIE_NOSE_H
    rs, flank = bending.DIE_SHOULDER_RADIUS, (math.pi - L.DIE_ANGLE) / 2
    yc = hv + rs * math.tan(flank / 2)
    assert yc < top and G.DIE_DEPTH < G.DIE_NOSE_H
    fillet = [(yc - rs * math.sin(i * flank / 5), -rs + rs * math.cos(i * flank / 5)) for i in range(6)]
    nose = [(0, step), (top, step), (top, 0)] + fillet + [(0, -G.DIE_DEPTH)]
    body = [(0, zb), (w2, zb), (w2, step - 0.004), (top, step), (0, step)]
    return [p for half in (nose, body) for p in (half, [(-y, z) for y, z in reversed(half)])]


def punch_profile():
    """(y, z relative to the tip): tip radius, flanks, straight body up to the seat."""
    r, a, hw = L.PUNCH_RADIUS, G.PUNCH_ANGLE / 2, G.PUNCH_HALF_W
    z_flank = r - r * math.sin(a) + (hw - r * math.cos(a)) / math.tan(a)
    arc = []
    for i in range(9):
        t = -(math.pi / 2 - a) + i * (math.pi - 2 * a) / 8
        arc.append((r * math.sin(t), r - r * math.cos(t)))
    return arc + [(hw, z_flank), (hw, G.PUNCH_H), (-hw, G.PUNCH_H), (-hw, z_flank)]


TOOL = "PBRAppearance { baseColor 0.36 0.37 0.4 roughness 0.25 metalness 0.9 }"


def tooling():
    half = L.BEND_LENGTH / 2
    die = [prism_x(p, -half, half, TOOL) for p in die_profile()]
    slot = [((x - BEND_X) / 1000) for x in (0.7, 14.5)]                     # die tang in the slot of the CAD holder
    die.append(prism_x([(slot[0], -G.DIE_BODY_H - 0.010), (slot[1], -G.DIE_BODY_H - 0.010),
                        (slot[1], -G.DIE_BODY_H), (slot[0], -G.DIE_BODY_H)], -half, half, TOOL))
    punch = []
    n = 15                                                                  # segmented punch
    for i in range(n):
        x0, x1 = -half + i * L.BEND_LENGTH / n + 0.0004, -half + (i + 1) * L.BEND_LENGTH / n - 0.0004
        punch.append(prism_x(punch_profile(), x0, x1, TOOL))
        h = G.PUNCH_H                                                       # tang in front of the holder tongue
        punch.append(prism_x([(-0.0198, h - 0.012), (-0.0100, h - 0.012), (-0.0072, h), (-0.0072, h + 0.036),
                              (-0.0198, h + 0.036)], x0, x1, TOOL))
    return die, punch


def appearance(f):
    r, g, b = f["rgb"]
    if f["material"] == "laser":
        return "PBRAppearance { baseColor 1 0.05 0.02 emissiveColor 1 0.05 0.02 roughness 0.5 metalness 0 }"
    if f["material"] == "plexi":
        return "PBRAppearance { baseColor %g %g %g transparency 0.75 roughness 0.1 metalness 0 }" % (r, g, b)
    steel = abs(r - 0.75) < 0.06 and abs(r - g) < 0.03 and abs(r - b) < 0.03
    return "PBRAppearance { baseColor %g %g %g roughness %g metalness %g }" % (
        r, g, b, 0.35 if steel else 0.5, 0.65 if steel else 0.15)


def shapes(meta, group, rel, indent):
    out = []
    for f in meta["files"]:
        if f["group"] == group:
            shadow = " castShadows FALSE" if f["material"] in ("laser", "plexi") else ""
            out.append('Shape { appearance %s geometry Mesh { url "%s/%s" }%s }'
                       % (appearance(f), rel, f["file"], shadow))
    return ("\n" + indent).join(out)


def marker(def_, name, pos=(0, 0, 0)):
    return 'DEF %s Solid { translation %s name "%s" }' % (def_, fmt(pos), name)


def slider(def_, name, axis, position, translation, motor, sensor, lo, hi, vmax, children, indent, boxes):
    text = """SliderJoint {
  jointParameters JointParameters { position %.6g axis %s minStop %.6g maxStop %.6g }
  device [
    LinearMotor { name "%s" maxVelocity %.6g minPosition %.6g maxPosition %.6g maxForce 400000 }
    PositionSensor { name "%s" }
  ]
  endPoint DEF %s Solid {
    translation %s
    name "%s"
    children [
      %s
    ]
    %s
  }
}""" % (position, axis, lo, hi, motor, vmax, lo, hi, sensor, def_, fmt(translation), name, "\n      ".join(children),
        bounding_group(boxes, "    "))
    return text.replace("\n", "\n" + indent)


def bounds():
    out = []
    d = L.DIE_TOP_Z
    boxes = [(((z0 + z1) / 2 - MID_Z, (x0 + x1) / 2 - BEND_X, (y0 + y1) / 2 - DIE_TOP),
              (z1 - z0, x1 - x0, y1 - y0)) for x0, x1, y0, y1, z0, z1 in BOUNDS_STEP]
    hv, w2, top, h, nose = L.DIE_V / 2, G.DIE_W / 2, G.DIE_TOP_HALF, G.DIE_BODY_H, G.DIE_NOSE_H
    length = L.BEND_LENGTH * 1000
    for y0, y1, z0, z1 in ((-top, -hv, -nose, 0.0), (hv, top, -nose, 0.0), (-hv, hv, -nose, -G.DIE_DEPTH),
                           (-w2, w2, -h, -nose)):
        boxes.append(((0.0, (y0 + y1) * 500, (z0 + z1) * 500), (length, (y1 - y0) * 1000, (z1 - z0) * 1000)))
    for c, s in boxes:
        out.append("Pose { translation %s children [ Box { size %s } ] }"
                   % (fmt((c[0] / 1000, c[1] / 1000, d + c[2] / 1000)), fmt(tuple(v / 1000 for v in s))))
    return "\n        ".join(out)


def write_proto(path, mesh_dir, meta):
    rel = os.path.relpath(mesh_dir, os.path.dirname(os.path.abspath(path))).replace(os.sep, "/")
    for key, want in (("die_body_h", G.DIE_BODY_H), ("punch_h", G.PUNCH_H), ("finger_x", G.FINGER_X)):
        assert abs(meta[key] - want) < 1e-9, "%s changed: re-run the full conversion from the STEP" % key
    d = L.DIE_TOP_Z
    die, punch = tooling()
    moving = moving_boxes()
    ram_joint = slider("RAM", "ram", "0 0 1", L.RAM_OPEN, (0, 0, d + L.RAM_OPEN), "ram motor", "ram sensor",
                       G.RAM_MIN, G.RAM_MAX, 0.5, [shapes(meta, "ram", rel, "      ")] + punch
                       + [marker("PUNCH_TIP", "punch tip")], "      ", moving["ram"])
    r_joint = slider("BACKGAUGE_R", "backgauge r", "0 0 1", G.BG_R0, (0, 0, G.BG_R0), "backgauge r motor",
                     "backgauge r sensor", G.BG_R_RANGE[0], G.BG_R_RANGE[1], 0.3,
                     [shapes(meta, "bgr", rel, "      "),
                      marker("FINGER_STOP_L", "finger stop left", (-G.FINGER_X, 0, 0)),
                      marker("FINGER_STOP_R", "finger stop right", (G.FINGER_X, 0, 0))], "      ", moving["bgr"])
    x_joint = slider("BACKGAUGE_X", "backgauge x", "0 1 0", G.BG_X0, (0, G.BG_X0, d), "backgauge x motor",
                     "backgauge x sensor", L.BACKGAUGE_RANGE[0], L.BACKGAUGE_RANGE[1], 1.0,
                     [shapes(meta, "bgx", rel, "      "), r_joint], "      ", moving["bgx"])
    sink = meta["floor_below_die_top"] - d
    text = """#VRML_SIM R2025a utf8
# Amada 100 t / 3 m press brake. Source: community CAD "%s" (Autodesk Inventor 9, 2013), no known
# licence: do not publish this PROTO or its meshes.
# Generated by tools/amada_to_meshes.py, do not edit by hand. Punch and die (V16, 88 deg) are procedural.
# Frame: origin on the floor, middle of the bending length, x along the bend line, +y towards the back (backgauge),
# bend line at y = 0, die top at z = %.6g. Place at (PRESS_X, PRESS_BEND_Y, 0).
# With this die top height the feet of the machine are %.0f mm %s the floor (natural die top: %.4f m).
# Devices: "ram motor"/"ram sensor" (punch tip above the die top), "backgauge x motor"/"backgauge x sensor" (stop face
# behind the bend line), "backgauge r motor"/"backgauge r sensor" (finger ledge above the die top), Emitter "press_tx"
# (channel %d), Emitter "ram_tx" (channel %d), Receiver "press_rx" (channel %d).
# DEFs: BEND_ORIGIN, DIE, RAM, PUNCH_TIP, BACKGAUGE_X, BACKGAUGE_R, FINGER_STOP_L, FINGER_STOP_R.
# No Physics anywhere: the three axes move kinematically. Box boundingObjects on the fixed structure, die, ram and
# punch, and the backgauge (collision detection only).

PROTO PressBrake [
  field SFVec3f    translation 0 0 0
  field SFRotation rotation    0 0 1 0
  field SFString   name        "press brake"
  field SFString   controller  "press_brake"
]
{
  Robot {
    translation IS translation
    rotation IS rotation
    name IS name
    controller IS controller
    model "Amada 100-3 press brake"
    children [
      Pose {
        translation 0 0 %.6g
        children [
          %s
        ]
      }
      DEF DIE Solid {
        translation 0 0 %.6g
        name "die"
        children [
          %s
        ]
      }
      %s
      %s
      %s
      Emitter { name "press_tx" channel %d }
      Emitter { name "ram_tx" channel %d }
      Receiver { name "press_rx" channel %d }
    ]
    boundingObject Group {
      children [
        %s
      ]
    }
  }
}
""" % (meta["source"], d, abs(sink) * 1000, "under" if sink > 0 else "above", meta["floor_below_die_top"],
       G.CH_PRESS_TX, G.CH_RAM_TX, G.CH_PRESS_RX, d, shapes(meta, "static", rel, "          "), d,
       "\n          ".join(die), marker("BEND_ORIGIN", "bend origin", (0, 0, d)), ram_joint, x_joint,
       G.CH_PRESS_TX, G.CH_RAM_TX, G.CH_PRESS_RX, bounds())
    with open(path, "w") as fh:
        fh.write(text)
    print("wrote %s (%d bytes)" % (path, os.path.getsize(path)))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("step", help="STEP file ('-' with --from-json)")
    ap.add_argument("out_dir")
    ap.add_argument("--proto")
    ap.add_argument("--from-json", action="store_true", help="only rewrite the PROTO from the existing meshes")
    ap.add_argument("--check", action="store_true", help="sweep the axes and report interferences")
    ap.add_argument("--ram-top", action="store_true", help="report how far the CAD ram can open")
    args = ap.parse_args()
    if not args.from_json:
        kept = convert(args.step, args.out_dir)
        if args.ram_top:
            ram_top(kept)
        if args.check:
            check(kept)
    if args.proto:
        with open(os.path.join(args.out_dir, JSON_NAME)) as fh:
            meta = json.load(fh)
        write_proto(args.proto, args.out_dir, meta)


if __name__ == "__main__":
    main()
