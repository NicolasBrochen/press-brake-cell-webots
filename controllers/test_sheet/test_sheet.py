"""Supervisor test of protos/BentSheet.proto against controllers/common/bending.py (world: worlds/test_sheet.wbt).

For each part of layout.PARTS (U: SHEET / SHEET_INIT, Z: SHEET_Z / SHEET_Z_INIT, the sheets carry bendDirs):
1. *_INIT is loaded already bent: its panels and bend radius meshes are checked as loaded.
2. The other sheet plays the two press bends from a simulated ``ram`` signal (down, springback, up), turned between
   them (U: yaw, Z: turned over); at every step the panel poses and free edges are compared with bending.py.
Exits with status 0 (PASS) or 1.
"""
import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "common"))
import bending as B  # noqa: E402
import layout as L  # noqa: E402
from controller import Supervisor  # noqa: E402

TOL = 1e-4                       # m, required accuracy
T, W, LEN = L.SHEET_T, L.SHEET_W, L.SHEET_L

robot = Supervisor()
step = int(robot.getBasicTimeStep())
failures = []
worst = {}


def check(name, error, tol=TOL):
    worst[name] = max(worst.get(name, 0.0), error)
    if error > tol and len(failures) < 20:
        failures.append("%s: %.3g > %.3g" % (name, error, tol))


def dist(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def mat(flat):
    return tuple(tuple(flat[3 * i:3 * i + 3]) for i in range(3))


def world_point(node, p):
    return add(node.getPosition(), B.mat_vec(mat(node.getOrientation()), p))


def check_sheet(sheet, tag):
    """Panel poses, flat zone ends and arcs of the node as it is now, against bending.py."""
    angles = [sheet.getField("bendAngles").getMFFloat(j) for j in range(2)]
    origin = sheet.getPosition()
    rs = mat(sheet.getOrientation())
    edges = B.panel_edges()

    def expected(p):
        return add(origin, B.mat_vec(rs, p))

    panels = [sheet.getFromProtoDef("PANEL_%d" % i) for i in range(3)]
    for i, panel in enumerate(panels):
        pos, r = B.panel_pose(i, angles)
        check(tag + " panel position", dist(panel.getPosition(), expected(pos)))
        rw = B.mat_mul(rs, r)
        got = mat(panel.getOrientation())
        check(tag + " panel orientation", max(abs(rw[a][b] - got[a][b]) for a in range(3) for b in range(3)), 1e-5)
        mid = (edges[i] + edges[i + 1]) / 2
        # the four edges of the nominal panel, on both faces
        for y_m in (edges[i], edges[i + 1]):
            if y_m not in (edges[0], edges[-1]):
                continue
            for x in (-LEN / 2, LEN / 2):
                for z in (-T / 2, T / 2):
                    check(tag + " free edge", dist(world_point(panel, (x, y_m - mid, z)),
                                                   expected(B.sheet_point(i, x, y_m, z, angles))))
        # drawn flat zone (Box) ends where the bend radius starts
        pose = panel.getField("children").getMFNode(0)
        size = pose.getField("children").getMFNode(0).getField("geometry").getSFNode().getField("size").getSFVec3f()
        yc = pose.getField("translation").getSFVec3f()[1]
        y0 = edges[i] + (B.bend_allowance(angles[i - 1]) / 2 if i > 0 else 0)
        y1 = edges[i + 1] - (B.bend_allowance(angles[i]) / 2 if i < 2 else 0)
        check(tag + " flat zone", max(abs(yc - size[1] / 2 - (y0 - mid)), abs(yc + size[1] / 2 - (y1 - mid))), 1e-7)
    return panels, angles


def check_arcs(sheet, angles, tag):
    """Bend radius meshes: radii, junction with the neighbouring flat zones, closed and outward oriented."""
    web = sheet.getFromProtoDef("PANEL_1")
    edges = B.panel_edges()
    ri = B.inside_radius()
    for j, child, sgn in ((0, 0, -1), (1, 2, 1)):
        arc = sheet.getFromProtoDef("ARC_%d" % j)
        if angles[j] < 1e-4:
            check(tag + " no arc when flat", 0.0 if arc is None else 1.0, 0.5)
            continue
        field = arc.getField("coord").getSFNode().getField("point")
        pts = [field.getMFVec3f(i) for i in range(field.getCount())]
        ba = B.bend_allowance(angles[j])
        cy, cz = edges[j + 1] - sgn * ba / 2, B.bend_dirs()[j] * (ri + T / 2)
        for p in pts:
            r = math.hypot(p[1] - cy, p[2] - cz)
            check(tag + " arc radius", min(abs(r - ri), abs(r - ri - T)), 1e-7)
        # last ring = start of the child flat zone (outer and inner faces)
        mid = (edges[child] + edges[child + 1]) / 2
        panel = sheet.getFromProtoDef("PANEL_%d" % child)
        y_start = edges[j + 1] + sgn * ba / 2
        d = B.bend_dirs()[j]                          # the outer face is the bottom one for dir +1, the top for -1
        for k, z in ((-3, -d * T / 2), (-1, d * T / 2)):
            check(tag + " arc to flange gap", dist(world_point(web, pts[k]),
                                                   world_point(panel, (LEN / 2, y_start - mid, z))), 1e-6)
        index = arc.getField("coordIndex")
        volume, face = 0.0, []
        edge_use = {}
        for i in range(index.getCount()):
            v = index.getMFInt32(i)
            if v >= 0:
                face.append(v)
                continue
            for a, b in zip(face, face[1:] + face[:1]):
                edge_use[(a, b)] = edge_use.get((a, b), 0) + 1
            for a in range(1, len(face) - 1):
                p, q, s = pts[face[0]], pts[face[a]], pts[face[a + 1]]
                volume += (p[0] * (q[1] * s[2] - q[2] * s[1]) - p[1] * (q[0] * s[2] - q[2] * s[0])
                           + p[2] * (q[0] * s[1] - q[1] * s[0])) / 6
            face = []
        closed = all(n == 1 and edge_use.get((b, a)) == 1 for (a, b), n in edge_use.items())
        check(tag + " arc mesh closed", 0.0 if closed else 1.0, 0.5)
        n_seg = len(pts) // 4 - 1
        exact = LEN * n_seg * 0.5 * math.sin(angles[j] / n_seg) * ((ri + T) ** 2 - ri ** 2)
        check(tag + " arc signed volume (rel.)", abs(volume / exact - 1), 1e-3)


# ------------------------------------------------------------------ U, then Z
for part, sheet_def, init_def in (("U", "SHEET", "SHEET_INIT"), ("Z", "SHEET_Z", "SHEET_Z_INIT")):
    L.BENDS = L.PARTS[part]                            # bending.py reads the part at call time
    L.SHEET_W = W = L.PART_BLANK_W[part]
    for name in (sheet_def, init_def):
        node = robot.getFromDef(name)
        field = node.getField("bendDirs")
        check("bendDirs of the world", float([field.getMFInt32(i) for i in range(2)] != B.bend_dirs()), 0.5)
        got = [node.getField("width").getSFFloat()] + [node.getField("bends").getMFFloat(i) for i in range(2)]
        check("blank width and bends of the world", max(abs(a - b) for a, b in zip(got, [W] + B.bend_lines())), 1e-9)
    # ------------------------------------------------------------------ 1. loaded already bent
    robot.step(step)
    init = robot.getFromDef(init_def)
    _, angles = check_sheet(init, "initial")
    check_arcs(init, angles, "initial")
    print(init_def, "bendDirs", B.bend_dirs(), "bendAngles", [round(math.degrees(a), 2) for a in angles])

    # ------------------------------------------------------------------ 2. the two press bends
    sheet = robot.getFromDef(sheet_def)              # handles taken once: they must survive the regenerations
    f_angles = sheet.getField("bendAngles")
    f_pos = sheet.getField("translation")
    f_rot = sheet.getField("rotation")
    old_panel = sheet.getFromProtoDef("PANEL_0")
    done = [0.0, 0.0]
    regenerations, regeneration_wall = 0, 0.0

    for k in (0, 1):
        tracker = B.BendTracker()
        bottom = B.ram_for_angle(math.pi - L.BENDS[k]["angle"])
        speed = L.RAM_BEND * step / 1000.0
        rams = [T + 0.001]
        while rams[-1] - speed > bottom:
            rams.append(rams[-1] - speed)
        rams.append(bottom)
        rams += [bottom + speed * i for i in range(1, 80)]
        flange, sgn = (0, -1) if k == 0 else (2, 1)   # panel on the backgauge side
        lines = B.bend_lines()
        peak = 0.0
        for ram in rams:
            a = tracker.update(ram)
            pos, r, theta = B.sheet_pose_on_press(k, a, done)
            peak = max(peak, theta[k])
            f_pos.setSFVec3f(list(pos))
            f_rot.setSFRotation(list(B.axis_angle(r)))
            t0 = time.perf_counter()
            for j in range(2):
                if abs(f_angles.getMFFloat(j) - theta[j]) > 1e-12:
                    f_angles.setMFFloat(j, theta[j])
                    regenerations += 1
            robot.step(step)
            regeneration_wall += time.perf_counter() - t0
            panels, got = check_sheet(sheet, "bend %d" % (k + 1))
            check("bendAngles field", max(abs(x - y) for x, y in zip(got, theta)), 1e-9)
            # independent reference: free edge of the backgauge leg, from the press section model
            flange_len = L.BENDS[k]["dist"]
            edge_y = sgn * W / 2
            mid = sgn * (lines[1] - W / 2 + flange_len / 2)
            up = B.sheet_face_up(k) * T / 2           # face that is up on the press (Z, bend 2: the -z face)
            p = world_point(panels[flange], (0.0, edge_y - mid, up))
            check("bend %d backgauge edge vs press model" % (k + 1), dist(p, B.press_point(a, flange_len, T, side=1)))
            # gripped point of the web, from follow_pose
            s = 0.02                                  # off the sheet origin, so that the tilt matters
            web_y = (-1 if k == 0 else 1) * ((lines[1] - lines[0]) / 2 - s)
            p = world_point(panels[1], (0.0, web_y, up))
            check("bend %d web point vs follow_pose" % (k + 1), dist(p, B.follow_pose(k, a, s)[0]))
            if abs(ram - bottom) < 1e-12:
                check_arcs(sheet, got, "bend %d bottom" % (k + 1))
                print("bend %d bottom: ram %+.3f mm, interior %.2f deg" % (k + 1, ram * 1000, math.degrees(a)))
        done[k] = math.pi - tracker.angle
        print("bend %d released: theta %.4f deg (loaded peak %.2f deg), %d steps"
              % (k + 1, math.degrees(done[k]), math.degrees(peak), len(rams)))
        check("released angle", abs(done[k] - L.BENDS[k]["angle"]), 1e-6)

    # finished part, sheet frame = world: outer dimensions measured on the Webots nodes
    f_pos.setSFVec3f([0.0, 0.0, 0.0])
    f_rot.setSFRotation([0, 0, 1, 0])
    robot.step(step)
    panels, got = check_sheet(sheet, "final")
    fp = B.flat_pattern()
    lines = B.bend_lines()
    tip0 = world_point(panels[0], (0.0, -L.BENDS[0]["dist"] / 2, -B.bend_dirs()[0] * T / 2))
    tip2 = world_point(panels[2], (0.0, L.BENDS[1]["dist"] / 2, -B.bend_dirs()[1] * T / 2))
    web_out, h0, h2 = tip2[1] - tip0[1], tip0[2], tip2[2]
    d0, d1 = B.bend_dirs()
    print("%s outer dimensions: web %.3f mm, flange tips at z %+.3f / %+.3f mm" % (part, web_out * 1000, h0 * 1000, h2 * 1000))
    check(part + " web width", abs(web_out - fp["web_outer"]))
    # tip height above the sheet origin plane (mid web): flange outer height less half the thickness, on its own side
    check(part + " flange height", max(abs(d0 * h0 - (fp["flange_outer"][0] - T / 2)),
                                       abs(d1 * h2 - (fp["flange_outer"][1] - T / 2))))
    check("sheet handle id kept", 0.0 if robot.getFromDef(sheet_def).getId() == sheet.getId() else 1.0, 0.5)

t0 = time.perf_counter()
for _ in range(100):
    robot.step(step)
print("mean wall time of a step without regeneration: %.1f ms" % (10 * (time.perf_counter() - t0)))
stale = old_panel.getPosition()                   # handle taken before the first regeneration
fresh = sheet.getFromProtoDef("PANEL_0").getPosition()
print("PANEL_0 position: stale handle %s, fresh handle %s" % (["%.4f" % v for v in stale], ["%.4f" % v for v in fresh]))
print("regenerations: %d, mean wall time per regenerating step: %.1f ms (including the step)"
      % (regenerations, 1000 * regeneration_wall / max(regenerations, 1)))
for name in sorted(worst):
    print("  %-40s max %.2e" % (name, worst[name]))
for line in failures:
    print("FAIL", line)
print("TEST_SHEET", "FAIL" if failures else "PASS")
sys.stdout.flush()
robot.simulationQuit(1 if failures else 0)
robot.step(step)
