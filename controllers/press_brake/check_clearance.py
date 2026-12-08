"""Offline check (stdlib, never run by Webots): clearance between the sheet of common/bending.py and the press, from
cross-sections of the generated meshes, during both bends and while the ram goes back up. Exit status 1 if the sheet
crosses a part.

    python3 controllers/press_brake/check_clearance.py

Coordinates: (y, z) relative to the bend line and the die top, in planes x = const along the blank. Only the flat panels
of the sheet are modelled; contact (punch tip, die shoulders, finger) is not a crossing.
"""
import json
import math
import os
import sys

import press_geometry as G
from press_geometry import L

import bending as B

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
import amada_to_meshes as A  # noqa: E402  (profiles of the procedural punch and die; OCC is not imported)

MESHES = os.path.join(ROOT, "protos", "meshes", "amada")
SHRINK = 5e-5                                    # m, sheet faces moved inwards: touching is allowed
X_CUTS = [f * L.SHEET_L / 2 for f in (-0.97, -0.7, -0.35, 0.0, 0.35, 0.7, 0.97)]
FINGER_CUTS = (-G.FINGER_X - 0.01, -G.FINGER_X + 0.012, G.FINGER_X - 0.012, G.FINGER_X + 0.01)


def sections(group, cuts):
    """(y, z) segments of the meshes of one group in the planes x = cut (group frame)."""
    with open(os.path.join(MESHES, A.JSON_NAME)) as fh:
        meta = json.load(fh)
    segs = []
    for f in meta["files"]:
        if f["group"] != group or f["material"] == "laser":
            continue
        verts = []
        with open(os.path.join(MESHES, f["file"])) as fh:
            for line in fh:
                if line.startswith("v "):
                    verts.append(tuple(map(float, line.split()[1:])))
                elif line.startswith("f "):
                    tri = [verts[int(t.split("/")[0]) - 1] for t in line.split()[1:]]
                    lo, hi = min(p[0] for p in tri), max(p[0] for p in tri)
                    for x in cuts:
                        if not lo < x < hi:
                            continue
                        pts = []
                        for a, b in ((0, 1), (1, 2), (2, 0)):
                            p, q = tri[a], tri[b]
                            if (p[0] < x) != (q[0] < x):
                                t = (x - p[0]) / (q[0] - p[0])
                                pts.append((p[1] + t * (q[1] - p[1]), p[2] + t * (q[2] - p[2])))
                        if len(pts) == 2:
                            segs.append(tuple(pts))
    return segs


def outline(poly):
    return [(poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly))]


def box_outlines(group, cuts):
    """(y, z) outlines of the collision boxes of one group that reach one of the planes x = cut (group frame)."""
    return [s for _, x0, x1, y0, y1, z0, z1 in A.moving_boxes()[group] if any(x0 < x < x1 for x in cuts)
            for s in outline([(y0, z0), (y1, z0), (y1, z1), (y0, z1)])]


def shifted(segs, dy=0.0, dz=0.0):
    return [((a[0] + dy, a[1] + dz), (b[0] + dy, b[1] + dz)) for a, b in segs]


def sheet_lines(k, angle, previous):
    """Both faces (shrunk) and the free edges of the flat panels, as (y, z) segments."""
    t, rot, angles = B.sheet_pose_on_press(k, angle, previous=previous)
    edges = B.panel_edges()
    lines = []
    for i in range(3):
        y0 = edges[i] + (B.bend_allowance(angles[i - 1]) / 2 if i > 0 else 0)
        y1 = edges[i + 1] - (B.bend_allowance(angles[i]) / 2 if i < 2 else 0)

        def world(ym, zf):
            p = B.sheet_point(i, 0.0, ym, zf, angles)
            w = [t[a] + sum(rot[a][b] * p[b] for b in range(3)) for a in range(3)]
            return (w[1] - L.PRESS_BEND_Y, w[2] - L.DIE_TOP_Z)

        half = L.SHEET_T / 2 - SHRINK
        ends = [y0 + (SHRINK if i == 0 else 0), y1 - (SHRINK if i == 2 else 0)]
        for zf in (-half, half):
            lines.append((world(ends[0], zf), world(ends[1], zf)))
        for ym in ends:
            lines.append((world(ym, -half), world(ym, half)))
    return lines


def cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def point_seg(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / (ax * ax + ay * ay or 1.0)))
    return math.hypot(p[0] - a[0] - t * ax, p[1] - a[1] - t * ay)


def clearance(sheet, segs, best):
    """min(best, distance between the sheet lines and the segments); -1 as soon as they cross."""
    for a, b in sheet:
        lo = (min(a[0], b[0]) - best, min(a[1], b[1]) - best)
        hi = (max(a[0], b[0]) + best, max(a[1], b[1]) + best)
        for c, d in segs:
            if max(c[0], d[0]) < lo[0] or min(c[0], d[0]) > hi[0] or max(c[1], d[1]) < lo[1] or min(c[1], d[1]) > hi[1]:
                continue
            if cross(a, b, c) * cross(a, b, d) < 0 and cross(c, d, a) * cross(c, d, b) < 0:
                return -1.0
            best = min(best, point_seg(a, c, d), point_seg(b, c, d), point_seg(c, a, b), point_seg(d, a, b))
    return best


def main():
    punch = outline(A.punch_profile())
    h = G.PUNCH_H
    punch += outline([(-0.0198, h - 0.012), (-0.0100, h - 0.012), (-0.0072, h), (-0.0072, h + 0.036),
                      (-0.0198, h + 0.036)])
    die = [s for p in A.die_profile() for s in outline(p) if not (s[0][0] == 0 and s[1][0] == 0)]
    ram_cad = sections("ram", X_CUTS)
    finger = sections("bgr", FINGER_CUTS)
    bad = 0
    for k, previous in ((0, (0.0, 0.0)), (1, (L.BENDS[0]["angle"], 0.0))):
        final = B.interior_from_bend(L.BENDS[k]["angle"])
        bottom = -B.penetration_for_angle(final)
        loaded = B.angle_from_ram(bottom)
        fingers = shifted(finger, dy=L.BENDS[k]["dist"])             # backgauge at the flange length, R = 0
        worst = {}

        def note(name, sheet, segs):
            if worst.get(name, 1.0) >= 0:
                worst[name] = clearance(sheet, segs, worst.get(name, 0.25))

        for n in range(31):                                          # descent, from flat to the loaded angle
            a = math.pi + (loaded - math.pi) * n / 30
            ram = -B.penetration_for_angle(a, springback_factor=1.0)
            sheet = sheet_lines(k, a, previous)
            note("punch", sheet, shifted(punch, dz=ram))
            note("ram (CAD)", sheet, shifted(ram_cad, dz=ram))
            note("die", sheet, die)
            note("backgauge finger", sheet, fingers)
        for n in range(31):                                          # collision boxes of the PROTO, same descent
            a = math.pi + (loaded - math.pi) * n / 30
            sheet = sheet_lines(k, a, previous)
            note("ram boxes", sheet, shifted(box_outlines("ram", X_CUTS), dz=-B.penetration_for_angle(a, springback_factor=1.0)))
            note("finger boxes", sheet, shifted(box_outlines("bgr", FINGER_CUTS), dy=L.BENDS[k]["dist"]))
        sheet = sheet_lines(k, final, previous)                      # part released on the die, ram going back up
        start = bottom + G.DECOMPRESSION
        for n in range(41):
            ram = start + (L.RAM_OPEN - start) * n / 40
            note("punch (return)", sheet, shifted(punch, dz=ram))
            note("ram CAD (return)", sheet, shifted(ram_cad, dz=ram))
            note("ram boxes (return)", sheet, shifted(box_outlines("ram", X_CUTS), dz=ram))
        print("bend %d (flange %.0f mm, ram bottom %.3f mm)" % (k + 1, L.BENDS[k]["dist"] * 1e3, bottom * 1e3))
        for name, d in worst.items():
            bad += d < 0
            print("   %-18s %s" % (name, "CROSSES THE SHEET" if d < 0 else "min clearance %7.2f mm" % (d * 1e3)))
        edge = max(p[0] for s in sheet_lines(k, math.pi, previous) for p in s if p[1] < L.SHEET_T * 1.5)
        print("   flat blank: back edge at y = %.2f mm (backgauge %.2f mm)"
              % ((edge + SHRINK) * 1e3, L.BENDS[k]["dist"] * 1e3))
    print("%d crossing(s)" % bad)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
