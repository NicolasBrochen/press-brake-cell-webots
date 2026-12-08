"""Offline verification of the robot motions of the press-brake cell (owner: agent C).

    uv run --no-project --with numpy --with scipy tools/check_reach.py [--slots all|N]

Plans the very jobs of controllers/robot/cell_poses.py with the very planner of the robot controller and checks, along
every trajectory: reachability, joint limit margins, singularities, joint speeds during the sheet following, the cups of
every used vacuum channel on a flat face of the sheet, and the clearance of the arm, the gripper and the carried sheet
against the press, the station furniture and the arm itself.
Variants: stack height, centring station tilt (10 deg, 8 directions), every pallet slot.

The press is read from protos/PressBrake.proto (agent A, Amada CAD): its boundingObject boxes and the surfaces of its
static and ram meshes. The furniture (tables, centring station, pallet) is PROVISIONAL.
Exit code 0 when everything passes.
"""
import argparse
import math
import os
import re
import sys

import numpy as np
from scipy.spatial import cKDTree

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
for d in ("controllers/robot", "controllers/common", "controllers/press_brake"):
    sys.path.insert(0, os.path.join(ROOT, d))

import cell_poses as C                  # noqa: E402
import planner as P                     # noqa: E402
import press_geometry as G              # noqa: E402  (agent A, read only)
import vacuum_gripper as VG             # noqa: E402
from planner import K, L, bending       # noqa: E402

DT = 0.016
SAMPLE = 0.08                 # s between two collision samples of a trajectory
LIMIT_MARGIN = 0.10           # rad
MIN_SIN = 0.15                # |sin q3|, |sin q5| on Cartesian moves
MIN_SIGMA = 0.05              # smallest singular value of the TCP Jacobian
MIN_CLEAR = 0.003             # m, arm and gripper against obstacles
SHEET_TOL = 0.004             # m, the sheet may touch the supports it rests on (SUPPORTS only)
SUPPORTS = ("stack table", "station pad", "station bracket", "pallet", "placed part", "die")
MESH_SPACING = 0.008          # m, sampling of the press surfaces


# ====================================================================== press model from the PROTO
def parse_vrml(text):
    """Very small VRML reader: nodes as (type, DEF, {field: value}); enough for the generated press PROTO."""
    tok = re.findall(r'"(?:[^"\\]|\\.)*"|[\[\]{}]|[^\s\[\]{},]+', re.sub(r"(?m)^\s*#.*$|\s#[^\"\n]*$", "", text))
    pos = [0]
    number = re.compile(r"^[-+]?(\d|\.\d)")

    def peek(k=0):
        return tok[pos[0] + k] if pos[0] + k < len(tok) else None

    def take():
        pos[0] += 1
        return tok[pos[0] - 1]

    def node():
        name = None
        if peek() == "DEF":
            take()
            name = take()
        if peek() == "USE":
            take()
            return ("USE", take(), {})
        kind = take()
        assert take() == "{", kind
        fields = {}
        while peek() != "}":
            key = take()
            fields[key] = value()
        take()
        return (kind, name, fields)

    def starts_node():
        return peek() in ("DEF", "USE") or peek(1) == "{"

    def value():
        if peek() == "[":
            take()
            out = []
            while peek() != "]":
                out.append(node() if starts_node() else take())
            take()
            return out
        if peek() == "IS":
            take()
            return ("IS", take())
        if starts_node():
            return node()
        out = [take()]
        while peek() is not None and (number.match(peek()) or peek() in ("TRUE", "FALSE")):
            out.append(take())
        return out

    return node


def read_obj(path):
    V, F = [], []
    with open(path) as fh:
        for line in fh:
            if line.startswith("v "):
                V.append([float(x) for x in line.split()[1:4]])
            elif line.startswith("f "):
                idx = [int(s.split("/")[0]) - 1 for s in line.split()[1:]]
                for i in range(1, len(idx) - 1):
                    F.append((idx[0], idx[i], idx[i + 1]))
    return np.array(V)[np.array(F)]


def ifs_triangles(geom):
    pts = np.array([float(v) for v in geom["coord"][2]["point"]]).reshape(-1, 3)
    tris, face = [], []
    for i in (int(v) for v in geom["coordIndex"]):
        if i < 0:
            tris += [(face[0], face[k], face[k + 1]) for k in range(1, len(face) - 1)]
            face = []
        else:
            face.append(i)
    return pts[np.array(tris)]


def sample_triangles(T, spacing):
    rng = np.random.default_rng(1)
    area = np.linalg.norm(np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]), axis=1) / 2
    n = np.ceil(area / (spacing * spacing)).astype(int) * 2
    idx = np.repeat(np.arange(len(T)), n)
    r1, r2 = np.sqrt(rng.random(len(idx))), rng.random(len(idx))
    A, B, Cc = T[idx, 0], T[idx, 1], T[idx, 2]
    pts = (1 - r1)[:, None] * A + (r1 * (1 - r2))[:, None] * B + (r1 * r2)[:, None] * Cc
    return np.vstack([pts, T.reshape(-1, 3)])


def vec(fields, key, default):
    return np.array([float(v) for v in fields[key]]) if key in fields else np.array(default, float)


def rotation_of(fields):
    r = vec(fields, "rotation", (0, 0, 1, 0))
    n = np.linalg.norm(r[:3]) or 1.0
    return np.array(K.rot(tuple(r[:3] / n), r[3]))[:3, :3]


def load_press():
    """(static boxes [(name, centre, R, half)], static surface points, ram surface points relative to the punch tip),
    world frame."""
    path = os.path.join(ROOT, "protos", "PressBrake.proto")
    text = open(path).read()
    start = text.index("{", text.index("]", text.index("PROTO PressBrake")))
    body = text[start + 1:text.rindex("}")]
    reader = parse_vrml(body)
    robot = reader()
    origin = np.array([L.PRESS_X, L.PRESS_BEND_Y, 0.0])
    static, ram, boxes = [], [], []

    def walk(n, R, t, out):
        kind, name, f = n
        if kind == "USE":
            return
        if kind == "SliderJoint":
            end = f["endPoint"]
            if end[1] == "RAM":
                for child in end[2].get("children", []):      # kept relative to the punch tip
                    walk(child, np.eye(3), np.zeros(3), ram)
            return                                              # the backgauge stays behind the bend line
        if kind in ("Pose", "Solid", "Transform", "Group"):
            R2 = R @ rotation_of(f)
            t2 = R @ vec(f, "translation", (0, 0, 0)) + t
            for child in f.get("children", []):
                walk(child, R2, t2, out)
        elif kind == "Shape":
            geom = f.get("geometry")
            if geom is None:
                return
            gk, _, gf = geom
            if gk == "Mesh":
                url = gf["url"][0].strip('"') if isinstance(gf["url"], list) else gf["url"]
                if "laser" in url:
                    return                                      # the light beam is not an obstacle
                T = read_obj(os.path.join(ROOT, "protos", url))
            elif gk == "IndexedFaceSet":
                T = ifs_triangles(gf)
            else:
                return
            out.append(T @ R.T + t)

    for child in robot[2]["children"]:
        walk(child, np.eye(3), np.zeros(3), static)
    for b in robot[2]["boundingObject"][2]["children"]:
        _, _, f = b
        geo = f["children"][0]
        if geo[0] == "Box":
            boxes.append(("press frame", vec(f, "translation", (0, 0, 0)) + origin, np.eye(3),
                          vec(geo[2], "size", (0, 0, 0)) / 2))

    def cloud(tris, shift):
        T = np.concatenate(tris) + shift
        lo, hi = T.min(axis=1), T.max(axis=1)
        keep = ((hi[:, 0] > -1.8) & (lo[:, 0] < 1.8) & (lo[:, 1] < L.PRESS_BEND_Y + 0.35) & (lo[:, 2] < 2.2))
        return sample_triangles(T[keep], MESH_SPACING)

    return boxes, cloud(static, origin), cloud(ram, np.array([L.PRESS_X, L.PRESS_BEND_Y, 0.0]))


PRESS_BOXES, PRESS_PTS, RAM_PTS = load_press()
PRESS_TREE = cKDTree(PRESS_PTS)
RAM_TREE = cKDTree(RAM_PTS)
# the sheet is bent between the die and the punch: those surfaces are ignored for it
SHEET_PRESS_TREE = cKDTree(PRESS_PTS[np.abs(PRESS_PTS[:, 1] - L.PRESS_BEND_Y) > 0.017])
SHEET_RAM_TREE = cKDTree(RAM_PTS[np.abs(RAM_PTS[:, 1] - L.PRESS_BEND_Y) > 0.017])


# ====================================================================== furniture (oriented boxes)
def obox(name, T, size, offset=(0, 0, 0)):
    T = np.array(T, float)
    R = T[:3, :3]
    return (name, T[:3, 3] + R @ np.array(offset, float), R, np.array(size, float) / 2)


def aabb(name, x, y, z):
    return (name, np.array([(x[0] + x[1]) / 2, (y[0] + y[1]) / 2, (z[0] + z[1]) / 2]), np.eye(3),
            np.array([(x[1] - x[0]) / 2, (y[1] - y[0]) / 2, (z[1] - z[0]) / 2]))


def station_boxes(tilt):
    T = C.station_frame(tilt)
    out = []
    sx, sy, sz = C.PAD_SIZE
    for s in (-1, 1):
        for u in (-1, 1):
            out.append(obox("station pad", T, C.PAD_SIZE, (s * C.PAD_X, u * C.PAD_Y, -sz / 2)))
            x = s * (C.PAD_X + sx / 2 + C.POST_OUT)            # thin post outside the pad, with its bracket
            out.append(obox("station bracket", T, (C.POST_OUT, 0.025, 0.02),
                            (s * (C.PAD_X + sx / 2 + C.POST_OUT / 2), u * C.PAD_Y, -sz / 2)))
            post = np.array(C.station_frame((0, 0))) @ np.array([x, u * C.PAD_Y, 0.0, 1.0])
            out.append(aabb("station post", (post[0] - 0.012, post[0] + 0.012), (post[1] - 0.012, post[1] + 0.012),
                            (0.0, post[2] - 0.02)))
    return out


def furniture(tilt=C.CENTERING_TILT):
    sx, sy, sz = L.STACK
    px, py, _ = L.PALLET
    return station_boxes(tilt) + [
        aabb("robot pedestal", (-0.16, 0.16), (-0.16, 0.16), (-0.1, L.ROBOT_BASE[2] - 0.001)),
        aabb("floor", (-4, 4), (-4, 4), (-1.0, 0.0)),
        aabb("stack table", (sx - 0.25, sx + 0.25), (sy - 0.225, sy + 0.225), (0.0, sz)),     # gen_world.py stack()
        aabb("pallet", (px - 0.40, px + 0.40), (py - 0.60, py + 0.60), (0.0, C.PALLET_TOP))]


# ====================================================================== moving bodies
def box_points(x, y, z, step=0.02):
    ax = [np.linspace(a, b, max(2, int(math.ceil((b - a) / step)) + 1)) for a, b in (x, y, z)]
    g = np.stack(np.meshgrid(*ax, indexing="ij"), -1).reshape(-1, 3)
    on = np.any((np.abs(g - g.min(0)) < 1e-9) | (np.abs(g - g.max(0)) < 1e-9), axis=1)
    return g[on]


GRIPPER_PTS = {}
for _name, _x, _y, _z in VG.boxes():
    if _name == "cups":                  # the individual cups, lips 2 mm above the TCP plane excluded from the test
        a = np.linspace(0, 2 * math.pi, 12, endpoint=False)
        ring = np.stack([np.cos(a) * VG.CUP_D / 2, np.sin(a) * VG.CUP_D / 2], 1)
        GRIPPER_PTS[_name] = np.array([(cx + u, cy + v, z) for cups in VG.CHANNELS.values() for cx, cy in cups
                                       for u, v in ring for z in (-0.002, -0.013, -0.025)])
    else:
        GRIPPER_PTS[_name] = box_points(_x, _y, _z)


def sheet_points(bend_angles):
    """Surface points of the sheet (mid surface), sheet frame."""
    edges = bending.panel_edges()
    out = []
    for i in range(len(edges) - 1):
        R, t = bending.panel_transform(i, bend_angles)
        R, t = np.array(R), np.array(t)
        for y in np.linspace(edges[i] + 0.004, edges[i + 1] - 0.004, 6):
            for x in np.linspace(-L.SHEET_L / 2, L.SHEET_L / 2, 17):
                out.append(R @ np.array([x, y, 0.0]) + t)
    return np.array(out)


def transform(T, pts):
    T = np.array(T, float)
    return pts @ T[:3, :3].T + T[:3, 3]


def capsule_points(q, base):
    out = []
    for a, b, r in K.link_points(q):
        a, b = np.array(a), np.array(b)
        n = max(2, int(np.linalg.norm(b - a) / 0.025) + 1)
        pts = a + np.linspace(0, 1, n)[:, None] * (b - a)
        out.append((transform(base, pts), r))
    return out


def sheet_boxes(T, bend_angles):
    """The flat panels of a sheet resting at pose T, as oriented boxes (world)."""
    T = np.array(T, float)
    out = []
    for panel, y_min, y_max in P.flat_zones(bend_angles):
        R, t = bending.panel_transform(panel, bend_angles)
        R, t = np.array(R), np.array(t)
        centre = R @ np.array([0.0, (y_min + y_max) / 2, 0.0]) + t
        out.append(("resting sheet", T[:3, :3] @ centre + T[:3, 3], T[:3, :3] @ R,
                    np.array([L.SHEET_L / 2, (y_max - y_min) / 2, L.SHEET_T / 2])))
    return out


def dense_sheet_points(T, bend_angles, step=0.008):
    out = []
    for panel, y_min, y_max in P.flat_zones(bend_angles):
        R, t = bending.panel_transform(panel, bend_angles)
        x = np.linspace(-L.SHEET_L / 2, L.SHEET_L / 2, int(L.SHEET_L / step) + 1)
        y = np.linspace(y_min, y_max, int((y_max - y_min) / step) + 2)
        g = np.stack(np.meshgrid(x, y, [0.0], indexing="ij"), -1).reshape(-1, 3)
        out.append(g @ np.array(R).T + np.array(t))
    return transform(T, np.vstack(out))


def box_clearance(pts, box):
    _, c, R, h = box
    d = np.abs((pts - c) @ R) - h
    return float((np.linalg.norm(np.maximum(d, 0), axis=1) + np.minimum(d.max(axis=1), 0)).min())


# ====================================================================== checker
class Checker:
    def __init__(self, tilt=C.CENTERING_TILT):
        self.base = P.base_pose()
        self.set_tilt(tilt)
        self.fail = []
        self.clear = {}                       # (body, obstacle) -> (min clearance, where)
        self.m_limit = (9.0, "")
        self.m_s3 = (9.0, "")
        self.m_s5 = (9.0, "")
        self.m_sigma = (9.0, "")
        self.m_reach = (0.0, "")
        self.follow_speed = [0.0] * 6
        self.durations = {}
        self.grips = {}                       # where -> channels sealing

    def set_tilt(self, tilt):
        self.boxes = PRESS_BOXES + furniture(tilt)

    def add_placed_parts(self, count):
        """The finished parts of the pallet slots 0 .. count-1, as obstacles."""
        for i in range(count):
            for _, centre, R, half in sheet_boxes(C.pallet_sheet(i), C.FOLDED):
                self.boxes.append(("placed part", centre, R, half))

    def error(self, msg):
        if msg not in self.fail:
            self.fail.append(msg)

    def note(self, body, name, d, where):
        key = (body, name)
        if key not in self.clear or d < self.clear[key][0]:
            self.clear[key] = (d, where)

    def posture(self, q, where, singular=True):
        m = min(min(q[j] - K.LIMITS[j][0], K.LIMITS[j][1] - q[j]) for j in range(6))
        self.m_limit = min(self.m_limit, (m, where))
        if not singular:                     # a joint move may cross a singularity, a Cartesian one may not
            return
        self.m_s3 = min(self.m_s3, (abs(math.sin(q[2])), where))
        self.m_s5 = min(self.m_s5, (abs(math.sin(q[4])), where))
        sigma = np.linalg.svd(np.array(K.jacobian(q, VG.TCP_MATRIX)), compute_uv=False)[-1]
        self.m_sigma = min(self.m_sigma, (float(sigma), where))
        F = K.dh_frames(q)
        self.m_reach = max(self.m_reach, (math.dist([F[1][i][3] for i in range(3)], [F[5][i][3] for i in range(3)]),
                                          where))

    def against_cell(self, body, pts, radius, ram, where, skip=()):
        lo, hi = pts.min(0) - radius - 0.05, pts.max(0) + radius + 0.05
        for box in self.boxes:
            name, c, R, h = box
            if name in skip:
                continue
            ext = np.abs(R) @ h
            if np.any(c + ext < lo) or np.any(c - ext > hi):
                continue
            self.note(body, name, box_clearance(pts, box) - radius, where)
        sheet = body == "sheet"
        d, _ = (SHEET_PRESS_TREE if sheet else PRESS_TREE).query(pts, distance_upper_bound=0.1 + radius)
        self.note(body, "press mesh", float(d.min()) - radius, where)
        shifted = pts - np.array([0.0, 0.0, L.DIE_TOP_Z + ram])
        d, _ = (SHEET_RAM_TREE if sheet else RAM_TREE).query(shifted, distance_upper_bound=0.1 + radius)
        self.note(body, "ram", float(d.min()) - radius, where)

    def against_resting_sheet(self, T, caps, rest, where):
        """Arm and gripper against a sheet that is lying somewhere (stack, station, pallet)."""
        pose, angles = rest
        boxes = sheet_boxes(pose, angles)
        for pts, r in caps[1:]:
            self.note("arm", "resting sheet", min(box_clearance(pts, b) for b in boxes) - r, where)
        for part, local in GRIPPER_PTS.items():
            body = "cups" if part == "cups" else "gripper"
            pts = transform(T, local)
            self.note(body, "resting sheet", min(box_clearance(pts, b) for b in boxes), where)
        # and the other way round (a thin edge can pass between the surface points of the gripper)
        cloud = (dense_sheet_points(pose, angles) - T[:3, 3]) @ T[:3, :3]               # in the TCP frame
        for name, x, y, z in VG.boxes():
            if name == "cups":
                continue
            box = (name, np.array([sum(x) / 2, sum(y) / 2, sum(z) / 2]), np.eye(3),
                   np.array([(x[1] - x[0]) / 2, (y[1] - y[0]) / 2, (z[1] - z[0]) / 2]))
            self.note("gripper", "resting sheet", box_clearance(cloud, box), where)

    def sheet_against_tooling(self, pose, angles, ram, where):
        """Held sheet against the punch and the die as SOLIDS (the surface clouds only give unsigned distances). Not used
        during a bend, where the sheet is formed between them."""
        pts = dense_sheet_points(pose, angles)
        hl, y, tip = L.BEND_LENGTH / 2, L.PRESS_BEND_Y, L.DIE_TOP_Z + ram
        punch = aabb("punch", (L.PRESS_X - hl, L.PRESS_X + hl), (y - G.PUNCH_HALF_W, y + G.PUNCH_HALF_W),
                     (tip + 0.003, tip + G.PUNCH_H))
        self.note("sheet", "punch", box_clearance(pts, punch), where)
        half = max(G.DIE_TOP_HALF, L.DIE_V / 2 + 0.001)
        for side in (-1, 1):                       # the two shoulders of the die nose, the V groove is open
            lo, hi = sorted((side * L.DIE_V / 2, side * half))
            die = aabb("die", (L.PRESS_X - hl, L.PRESS_X + hl), (y + lo, y + hi), (L.DIE_TOP_Z - 0.03, L.DIE_TOP_Z))
            self.note("sheet", "die", box_clearance(pts, die), where)

    def gripper_against_held_part(self, T, grip, angles, where):
        """Gripper body against the OTHER faces of the part it holds (a flange standing or hanging beside it)."""
        sheet_T = C.sheet_from_tcp(T.tolist(), grip)
        for box in sheet_boxes(sheet_T, angles):
            _, centre, R_, _half = box
            if abs(float(R_[:, 2] @ T[:3, 2])) > 0.99 and abs(float((T[:3, 3] - centre) @ R_[:, 2])) < 0.003:
                continue                                      # the face the cups are on (parallel and touching)
            for part, local in GRIPPER_PTS.items():
                self.note("gripper", "held part", box_clearance(transform(T, local), box), where)

    def collide(self, q, held, ram, where, rest=None):
        """held = None or (grip, bend angles); rest = None or (pose, bend angles) of a sheet lying somewhere."""
        T = np.array(P.tcp_world(q, self.base))
        caps = capsule_points(q, self.base)
        for i, (pts, r) in enumerate(caps):
            if i == 0:
                continue                       # the shoulder sits on the pedestal
            self.against_cell("arm", pts, r, ram, where)
        grip_all = []
        for part, local in GRIPPER_PTS.items():
            pts = transform(T, local)
            grip_all.append(pts)
            resting = ("stack table", "station pad", "pallet") if part == "cups" else ()
            # a press "box" is an envelope: the surfaces (press mesh) decide for the gripper close to the die
            self.against_cell("gripper", pts, 0.0, ram, where, resting)
        grip_all = np.vstack(grip_all)
        if rest:
            self.against_resting_sheet(T, caps, rest, where)
        for i in range(4):
            a, b, r = K.link_points(q)[i]
            a, b = transform(self.base, np.array([a, b]))
            ab = b - a
            t = np.clip((grip_all - a) @ ab / (ab @ ab), 0, 1)
            d = np.linalg.norm(grip_all - a - t[:, None] * ab, axis=1).min() - r
            self.note("gripper", "own arm", float(d), where)
        for i, j in ((0, 4), (1, 4), (1, 5), (0, 5), (0, 3)):     # wrist against the base column and the upper arm
            pa, ra = caps[i]
            pb, rb = caps[j]
            d = np.linalg.norm(pa[:, None, :] - pb[None, :, :], axis=2).min() - ra - rb
            self.note("arm", "own arm", float(d), where)
        if held:
            grip, angles = held
            self.gripper_against_held_part(T, grip, angles, where)
            sheet = transform(C.sheet_from_tcp(T.tolist(), grip), sheet_points(angles))
            self.against_cell("sheet", sheet, 0.0, ram, where)
            if not where.startswith("follow"):
                self.sheet_against_tooling(C.sheet_from_tcp(T.tolist(), grip), angles, ram, where)
            panels = sheet_boxes(C.sheet_from_tcp(T.tolist(), grip), angles)     # exact distance to the panels
            for pts, r in caps[1:]:
                self.note("sheet", "own arm", min(box_clearance(pts, b) for b in panels) - r, where)

    # ------------------------------------------------------------ execution of a job, as robot.py does it
    def vacuum(self, step, q, state, where):
        T = P.tcp_world(q, self.base)
        grip = min(C.ALL_GRIPS, key=lambda g: _pose_dist(C.sheet_from_tcp(T, g), state["sheet"]))
        sealing = P.sealing_channels(T, state["sheet"], state["angles"])
        missing = [c for c in step["channels"] if c not in sealing]
        self.grips[where] = sealing
        if missing:
            self.error("%s: channel(s) %s not sealing (sealing: %s)" % (where, "".join(missing), sealing or "none"))
        state["held"], state["channels"] = grip, step["channels"]

    def run(self, name, steps, q, state, record=True):
        """state: dict(held=None|grip, angles=[..], sheet=pose) updated along the job. Returns the final q."""
        total = 0.0
        for n, st in enumerate(steps):
            where = "%s #%d %s" % (name, n, st["t"])
            t = st["t"]
            try:
                if t in ("joint", "lin", "home"):
                    if t == "home" or "q" in st:
                        mv = P.JointMove(q, C.Q_HOME if t == "home" else st["q"], st.get("speed", 1.0))
                    else:
                        T = K.pose(st["p"], st["a"], st["x"])
                        mv = (P.JointMove(q, P.solve(T, st["seed"], self.base, st.get("conf")), st.get("speed", 1.0))
                              if t == "joint"
                              else P.LinMove(q, T, st["v"], self.base))
                    k = max(2, int(math.ceil(mv.duration / SAMPLE)) + 1)
                    prev = q
                    for i in range(k):
                        qi = mv.q(mv.duration * i / (k - 1), prev)
                        prev = qi
                        self.posture(qi, where, t == "lin" or (t == "joint" and i == k - 1))
                        held = (state["held"], state["angles"]) if state["held"] else None
                        rest = (state["sheet"], state["angles"]) if not held and state["sheet"] else None
                        self.collide(qi, held, L.RAM_OPEN, where, rest)
                    q = prev
                    total += mv.duration
                elif t == "vac_on":
                    self.vacuum(st, q, state, where)
                elif t == "vac_off":
                    state["sheet"] = C.sheet_from_tcp(P.tcp_world(q, self.base), state["held"])
                    state["held"] = None
                elif t == "follow":
                    q, dur = self.follow(st["bend"], q, state)
                    total += dur
            except P.PlanError as e:
                self.error("%s: %s" % (where, e))
                return q
        if record:
            self.durations[name] = total
        return q

    def follow(self, bend_k, q, state):
        """Ram profile of agent A (RAM_BEND, RAM_ACC_BEND) down to the ram target of a 90 deg bend, then release."""
        where = "follow bend %d" % bend_k
        f = P.FollowMotion(bend_k, P.tcp_world(q, self.base))
        r0, r1 = L.SHEET_T, bending.ram_for_angle(math.pi / 2)
        v, acc = L.RAM_BEND, G.RAM_ACC_BEND
        dist = r0 - r1
        peak = min(v, math.sqrt(dist * acc))
        t_acc = peak / acc
        T = 2 * t_acc + (dist - peak * t_acc) / peak

        def travel(t):
            if t < t_acc:
                return 0.5 * acc * t * t
            if t > T - t_acc:
                return dist - 0.5 * acc * max(0.0, T - t) ** 2
            return 0.5 * acc * t_acc ** 2 + peak * (t - t_acc)

        tracker = bending.BendTracker()
        rams = [r0 - travel(min(T, i * DT)) for i in range(int(T / DT) + 2)]
        rams += [r1 + G.DECOMPRESSION * i / 20 for i in range(1, 21)]           # decompression: springback
        prev, n = q, 0
        for ram in rams:
            angle = tracker.update(ram)
            qi = P.solve(f.pose(angle), prev, self.base)
            for j in range(6):
                self.follow_speed[j] = max(self.follow_speed[j], abs(qi[j] - prev[j]) / DT)
            prev = qi
            self.posture(qi, where)
            if n % 4 == 0 or ram == rams[-1]:
                angles = list(state["angles"])
                angles[bend_k] = math.pi - angle
                self.collide(qi, (state["held"], angles), ram, where)
                Ttcp = P.tcp_world(qi, self.base)
                sealing = P.sealing_channels(Ttcp, C.sheet_from_tcp(Ttcp, state["held"]), angles)
                if any(c not in sealing for c in state["channels"]):
                    self.error("%s: a held channel leaves the flat face at %.0f deg" % (where, math.degrees(angle)))
            n += 1
        state["angles"][bend_k] = math.pi - tracker.angle
        if abs(math.degrees(tracker.angle) - 90) > 0.2:
            self.error("%s: final angle %.2f deg" % (where, math.degrees(tracker.angle)))
        # the ram goes back up while the robot holds the part still
        for ram in np.linspace(rams[-1], L.RAM_OPEN, 6):
            self.collide(prev, (state["held"], state["angles"]), float(ram), where)
        return prev, T + 1.5


def _pose_dist(A, B):
    return sum((A[i][j] - B[i][j]) ** 2 for i in range(3) for j in range(4))


def limit_of(body, obstacle):
    """Smallest accepted clearance of a pair."""
    if body == "cups" and obstacle == "resting sheet":
        return -SHEET_TOL                 # the lips touch it to grip and release
    if body != "sheet":
        return MIN_CLEAR
    if obstacle in SUPPORTS:
        return -SHEET_TOL                 # it rests on them
    if obstacle == "own arm":
        return MIN_CLEAR
    return 0.0                            # the sheet must not enter the press


def worst(chk):
    """Smallest margin over all pairs."""
    out = (9.0, None, "")
    for (body, obstacle), (d, where) in chk.clear.items():
        m = d - limit_of(body, obstacle)
        if m < out[0]:
            out = (m, (body, obstacle, round(d * 1000, 1)), where)
    return out


def run_cycle(chk, slot=0, n_under=0, tilt=C.CENTERING_TILT, record=False, upto=None):
    """One part from the home posture; `upto` stops before that job and returns (q, state) there."""
    q = list(C.Q_HOME)
    state = dict(held=None, angles=[0.0, 0.0], sheet=C.stack_sheet(n_under), channels="")
    chk.set_tilt(tilt)
    for name, steps in C.cycle(slot, n_under):
        if name == upto:
            break
        if name == "load":
            # the sheet is re-seated on the centring station between vac_off and vac_on
            steps = C.job_load(n_under, tilt)
            cut = next(i for i, s in enumerate(steps) if s["t"] == "req")
            q = chk.run("loada", steps[:cut], q, state, record)
            state["sheet"] = C.station_sheet(0, tilt)
            q = chk.run("loadb", steps[cut:], q, state, record)
        else:
            q = chk.run(name, steps, q, state, record)
    return q, state


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--slots", default="all")
    args = ap.parse_args()
    chk = Checker()
    print("part %s (bend directions %s)" % (L.PART, bending.bend_dirs()))
    print("press from PressBrake.proto: %d boxes, %d + %d surface points" % (len(PRESS_BOXES), len(PRESS_PTS), len(RAM_PTS)))
    print("base %s yaw %.3f rad, home q = %s" % (L.ROBOT_BASE, L.ROBOT_YAW, C.Q_HOME))
    run_cycle(chk, record=True)
    print("nominal cycle: done (%d problem(s) so far)" % len(chk.fail))
    for w, s in chk.grips.items():
        print("  %-22s channels sealing: %s" % (w, s))
    for n_under in (50, 100):
        run_cycle(chk, n_under=n_under, upto="present0")
    print("stack height up to 100 blanks: done (%d)" % len(chk.fail))
    # tilted towards an edge or a corner for the gravity centring
    t = math.radians(10)
    for tilt in ((a, b) for a in (-t, 0.0, t) for b in (-t, 0.0, t) if a or b):
        run_cycle(chk, tilt=tilt, upto="present0")
    chk.set_tilt(C.CENTERING_TILT)
    print("centring station tilted 10 deg in 8 directions (before bend 0): done (%d)" % len(chk.fail))
    n_slots = len(C.PALLET_COLS) * len(C.PALLET_ROWS) * C.PALLET_LAYERS
    slots = range(n_slots) if args.slots == "all" else range(int(args.slots))
    start, before = run_cycle(Checker(), upto="deposit")     # where the deposit starts from, and what is held there
    for i in slots:
        chk.set_tilt(C.CENTERING_TILT)
        chk.add_placed_parts(i)                            # the parts already in the previous slots
        state = dict(before, angles=list(before["angles"]))
        chk.run("deposit slot %d" % i, C.job_deposit(i), start, state, False)
    chk.set_tilt(C.CENTERING_TILT)
    print("pallet slots %d, previous parts in place: done (%d)" % (len(slots), len(chk.fail)))

    print("\nposture margins along all trajectories:")
    print("  joint limit margin  %.2f rad   (%s)" % chk.m_limit)
    print("  min |sin q3|        %.3f       (%s)" % chk.m_s3)
    print("  min |sin q5|        %.3f       (%s)" % chk.m_s5)
    print("  min singular value  %.3f       (%s)" % chk.m_sigma)
    print("  max shoulder->wrist %.3f m of %.3f m (%s)" % (chk.m_reach[0], -K.A2 - K.A3, chk.m_reach[1]))
    for value, limit, label in ((chk.m_limit[0], LIMIT_MARGIN, "joint limit margin"), (chk.m_s3[0], MIN_SIN, "sin q3"),
                                (chk.m_s5[0], MIN_SIN, "sin q5"), (chk.m_sigma[0], MIN_SIGMA, "singular value")):
        if value < limit:
            chk.error("%s too small: %.3f < %.3f" % (label, value, limit))
    ratio = [v / m for v, m in zip(chk.follow_speed, K.VMAX)]
    print("  follow, peak joint speeds (rad/s): %s -> %.0f %% of the limit"
          % ([round(v, 2) for v in chk.follow_speed], 100 * max(ratio)))
    if max(ratio) > 0.9:
        chk.error("follow: joint speed over 90 %% of the limit")

    print("\nsmallest clearances (mm), 14 tightest pairs:")
    items = sorted(chk.clear.items(), key=lambda kv: kv[1][0])
    for (body, obst), (d, where) in items[:14]:
        print("  %-8s %-16s %7.1f   %s" % (body, obst, d * 1000, where))
    for (body, obst), (d, where) in items:
        if d < limit_of(body, obst):
            chk.error("clearance %s / %s = %.1f mm (%s)" % (body, obst, d * 1000, where))
    print("\nmotion time of the nominal cycle (s): %s -> total %.1f s (press cycles included for the follow)"
          % ({k: round(v, 1) for k, v in chk.durations.items()}, sum(chk.durations.values())))

    if chk.fail:
        print("\n%d PROBLEM(S):" % len(chk.fail))
        for m in chk.fail:
            print("  -", m)
        sys.exit(1)
    print("\nALL CHECKS PASSED")


if __name__ == "__main__":
    main()
