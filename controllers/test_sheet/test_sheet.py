"""Supervisor test of protos/BentSheet.proto against controllers/common/bending.py (world: worlds/test_sheet.wbt).

For each part of layout.PARTS (U: SHEET / SHEET_INIT, Z: SHEET_Z / SHEET_Z_INIT, the sheets carry bendDirs):
1. *_INIT is folded in one write of bending.set_sheet_fold: its panels and the chain of boxes of the bend radius are
   checked, then it is unfolded again (flat sheet).
2. The other sheet plays the two press bends from a simulated ``ram`` signal (down, springback, up), turned between
   them (U: yaw, Z: turned over); at every step the panel poses and free edges are compared with bending.py.
No node is ever regenerated: the handles taken at the start must stay valid (the HTML5 animation recorder needs it).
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


def check_sheet(sheet, angles, tag):
    """Panel poses and free edges of the node as it is now, against bending.py; the read-back fold equals ``angles``."""
    origin = sheet.getPosition()
    rs = mat(sheet.getOrientation())
    edges = B.panel_edges()
    check(tag + " fold read back", max(abs(a - b) for a, b in zip(B.get_sheet_fold(sheet), angles)), 1e-9)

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
    return panels


def check_arcs(sheet, angles, tag):
    """Bend radius: chain of boxes. Pivots at the centre of curvature, boxes at the mid-thickness radius, the first
    one on the tangent point of the parent flat zone, the last one on the tangent point of the child flat zone."""
    edges = B.panel_edges()
    rm = B.inside_radius() + T / 2
    segments = sheet.getField("arcSegments").getSFInt32()
    check(tag + " arcSegments field", abs(segments - B.ARC_SEGMENTS), 0.5)
    for j, (parent, child, sgn) in enumerate(((1, 0, -1), (1, 2, 1))):
        d = B.bend_dirs()[j]
        ba = B.bend_allowance(angles[j])
        origin = sheet.getPosition()
        rs = mat(sheet.getOrientation())
        for k in range(segments + 1):
            ring = sheet.getFromProtoDef("ARC_%d_%d" % (j, k))
            pos, r = B.fold_ring_pose(j, k, angles, segments=segments)
            check(tag + " ring position", dist(ring.getPosition(), add(origin, B.mat_vec(rs, pos))))
            rw, got = B.mat_mul(rs, r), mat(ring.getOrientation())
            check(tag + " ring orientation", max(abs(rw[a][b] - got[a][b]) for a in range(3) for b in range(3)), 1e-5)
            centre = world_point(ring, (0.0, 0.0, -d * rm))      # centre of box k
            # distance to the pivot: rm; angle of box k: k / segments of the bend
            check(tag + " ring radius", abs(dist(centre, ring.getPosition()) - rm), 1e-9)
        first = world_point(sheet.getFromProtoDef("ARC_%d_0" % j), (0.0, 0.0, -d * rm))
        panel = sheet.getFromProtoDef("PANEL_%d" % parent)
        mid = (edges[parent] + edges[parent + 1]) / 2
        check(tag + " arc to parent flat zone", dist(first, world_point(panel, (0.0, edges[j + 1] - sgn * ba / 2 - mid, 0.0))), 1e-9)
        last = world_point(sheet.getFromProtoDef("ARC_%d_%d" % (j, segments)), (0.0, 0.0, -d * rm))
        panel = sheet.getFromProtoDef("PANEL_%d" % child)
        mid = (edges[child] + edges[child + 1]) / 2
        check(tag + " arc to child flat zone", dist(last, world_point(panel, (0.0, edges[j + 1] + sgn * ba / 2 - mid, 0.0))), 1e-9)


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
    init_panels = [init.getFromProtoDef("PANEL_%d" % i) for i in range(3)]   # taken before the fold
    angles = [1.3, 0.6]
    check_sheet(init, [0.0, 0.0], "initial flat")
    check_arcs(init, [0.0, 0.0], "initial flat")
    B.set_sheet_fold(init, angles)
    robot.step(step)
    check_sheet(init, angles, "initial")
    check_arcs(init, angles, "initial")
    for i, node in enumerate(init_panels):           # no regeneration: the old handles give the same poses
        check("initial old handle", dist(node.getPosition(), init.getFromProtoDef("PANEL_%d" % i).getPosition()), 1e-12)
    print(init_def, "bendDirs", B.bend_dirs(), "fold", [round(math.degrees(a), 2) for a in angles],
          "written bends", B.set_sheet_fold(init, [0.0, 0.0]))
    robot.step(step)
    check_sheet(init, [0.0, 0.0], "initial unfolded")
    check_arcs(init, [0.0, 0.0], "initial unfolded")

    # ------------------------------------------------------------------ 2. the two press bends
    sheet = robot.getFromDef(sheet_def)              # handles taken once: they must stay valid (no regeneration)
    f_pos = sheet.getField("translation")
    f_rot = sheet.getField("rotation")
    old_panels = [sheet.getFromProtoDef("PANEL_%d" % i) for i in range(3)]
    done = [0.0, 0.0]
    writes, write_wall = 0, 0.0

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
            writes += len(B.set_sheet_fold(sheet, theta))
            robot.step(step)
            write_wall += time.perf_counter() - t0
            panels = check_sheet(sheet, theta, "bend %d" % (k + 1))
            got = theta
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
    panels = check_sheet(sheet, done, "final")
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
print("mean wall time of a step: %.1f ms" % (10 * (time.perf_counter() - t0)))
for i, node in enumerate(old_panels):             # handles of the first sheet taken before the folds
    check("PANEL_%d handle kept" % i, dist(node.getPosition(), sheet.getFromProtoDef("PANEL_%d" % i).getPosition()), 1e-12)
print("fold writes: %d bend writes, mean wall time per writing step: %.1f ms (including the step)"
      % (writes, 1000 * write_wall / max(writes, 1)))
for name in sorted(worst):
    print("  %-40s max %.2e" % (name, worst[name]))
for line in failures:
    print("FAIL", line)
print("TEST_SHEET", "FAIL" if failures else "PASS")
sys.stdout.flush()
robot.simulationQuit(1 if failures else 0)
robot.step(step)
