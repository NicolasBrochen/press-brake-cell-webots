"""Kinematics of the Universal Robots UR20 (protos/UR20Cad.proto): exact FK and closed-form IK, stdlib only.

DH parameters (standard DH, T_i = Rz(theta) Tz(d) Tx(a) Rx(alpha)): official UR values, as published in
Universal_Robots_ROS2_Description, config/ur20/default_kinematics.yaml
(https://github.com/UniversalRobots/Universal_Robots_ROS2_Description), identical to the header of UR20Cad.proto:
    d1 = 0.2363, a2 = -0.8620, a3 = -0.7287, d4 = 0.2010, d5 = 0.1593, d6 = 0.1543 m,
    alpha = (pi/2, 0, 0, pi/2, -pi/2, 0).

Frames:
    base      the UR20Cad robot frame (= UR "Base" frame: z up, arm stretched along +x at q = 0). It is the DH base
              frame turned by pi about z.
    toolSlot  the frame of the PROTO toolSlot children: origin on the tool flange, +y out of the flange. In the DH flange
              frame its axes are x = x6, y = z6, z = -y6.
So  T_base_toolslot(q) = Rz(pi) * T06_dh(q) * FLANGE_TO_SLOT.

Poses are 4x4 nested lists. Joint order: shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3.
Run this file directly for the self test (DH chain vs the HingeJoint chain read from the PROTO, IK round trips).
"""
import math

JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint",
          "wrist_3_joint"]
D1, A2, A3, D4, D5, D6 = 0.2363, -0.862, -0.7287, 0.201, 0.1593, 0.1543
ALPHA = (math.pi / 2, 0.0, 0.0, math.pi / 2, -math.pi / 2, 0.0)
_DH = ((D1, 0.0), (0.0, A2), (0.0, A3), (D4, 0.0), (D5, 0.0), (D6, 0.0))          # (d, a) per joint

VMAX = (2.094395, 2.094395, 2.617994, 3.665191, 3.665191, 3.665191)               # rad/s (PROTO / UR datasheet)
# Software limits, inside the +-2 pi motor range of the PROTO. The elbow is kept within +-pi: beyond it the forearm
# folds through the upper arm.
LIMITS = [(-6.2, 6.2), (-6.2, 6.2), (-3.0, 3.0), (-6.2, 6.2), (-6.2, 6.2), (-6.2, 6.2)]


# ---------------------------------------------------------------- 4x4 matrices
def mat_mul(a, b):
    return [[a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j] + a[i][3] * b[3][j] for j in range(4)]
            for i in range(4)]


def chain(*ms):
    T = ms[0]
    for m in ms[1:]:
        T = mat_mul(T, m)
    return T


def tr(x, y, z):
    return [[1, 0, 0, x], [0, 1, 0, y], [0, 0, 1, z], [0, 0, 0, 1]]


def rot(axis, a):
    x, y, z = axis
    c, s, C = math.cos(a), math.sin(a), 1 - math.cos(a)
    return [[c + x * x * C, x * y * C - z * s, x * z * C + y * s, 0],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s, 0],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C, 0],
            [0, 0, 0, 1]]


def inv(T):
    R = [[T[j][i] for j in range(3)] for i in range(3)]
    p = [-(R[i][0] * T[0][3] + R[i][1] * T[1][3] + R[i][2] * T[2][3]) for i in range(3)]
    return [R[0] + [p[0]], R[1] + [p[1]], R[2] + [p[2]], [0, 0, 0, 1]]


def pose(p, z_axis, x_axis):
    """Pose from a position, the z axis (tool approach) and an approximate x axis (orthonormalised)."""
    zn = math.sqrt(sum(c * c for c in z_axis))
    z = [c / zn for c in z_axis]
    d = sum(a * b for a, b in zip(x_axis, z))
    x = [a - d * b for a, b in zip(x_axis, z)]
    xn = math.sqrt(sum(c * c for c in x))
    if xn < 1e-9:
        raise ValueError("x axis parallel to z axis")
    x = [c / xn for c in x]
    y = [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]]
    return [[x[0], y[0], z[0], p[0]], [x[1], y[1], z[1], p[1]], [x[2], y[2], z[2], p[2]], [0, 0, 0, 1]]


BASE_FROM_DH = [[-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]           # Rz(pi)
FLANGE_TO_SLOT = [[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]]


def _dh(i, theta):
    d, a = _DH[i]
    c, s = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(ALPHA[i]), math.sin(ALPHA[i])
    return [[c, -s * ca, s * sa, a * c], [s, c * ca, -c * sa, a * s], [0, sa, ca, d], [0, 0, 0, 1]]


# ---------------------------------------------------------------- forward kinematics
def fk(q, tcp=None):
    """Pose of the toolSlot (or of the TCP when `tcp` = pose of the TCP in the toolSlot) in the base frame."""
    T = BASE_FROM_DH
    for i in range(6):
        T = mat_mul(T, _dh(i, q[i]))
    T = mat_mul(T, FLANGE_TO_SLOT)
    return mat_mul(T, tcp) if tcp is not None else T


def dh_frames(q):
    """DH frames 0..6 expressed in the base frame (frame i is carried by link i)."""
    out = [BASE_FROM_DH]
    for i in range(6):
        out.append(mat_mul(out[-1], _dh(i, q[i])))
    return out


def link_points(q):
    """Centre line of the arm in the base frame, with the lateral housing offsets of the UR20, for clearance checks:
    list of (point_a, point_b, radius) capsules (shoulder, upper arm, forearm, wrist 1, wrist 2, wrist 3).
    Offsets and radii taken from the bounding cylinders of UR20Cad.proto."""
    F = dh_frames(q)

    def o(i):
        return [F[i][k][3] for k in range(3)]

    def shift(p, i, off):                    # along the z axis of DH frame i (the joint i+1 axis)
        return [p[k] + F[i][k][2] * off for k in range(3)]

    sh, el, w1 = o(1), o(2), o(3)
    off_u, off_f = 0.255, 0.050              # lateral offset of the upper arm / forearm tubes from the DH line
    return [((0.0, 0.0, 0.05), tuple(sh), 0.12),
            (tuple(shift(sh, 1, off_u)), tuple(shift(el, 1, off_u)), 0.09),
            (tuple(shift(el, 2, off_f)), tuple(shift(w1, 2, off_f)), 0.075),
            (tuple(shift(w1, 3, 0.06)), tuple(shift(w1, 3, D4)), 0.06),
            (tuple(o(4)), tuple(o(5)), 0.06),
            (tuple(o(5)), tuple(o(6)), 0.055)]


# ---------------------------------------------------------------- inverse kinematics (closed form)
def _wrap_pi(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def ik_all(G, tcp=None, q6_free=0.0):
    """All analytic solutions placing the toolSlot (or the TCP) on the pose G (base frame), angles in [-pi, pi).
    Returns a list of (q, (shoulder, elbow, wrist)) with the configuration signs in {-1, +1}; up to 8 solutions.
    `q6_free` is the value given to wrist 3 in the wrist singularity (sin q5 = 0)."""
    T = mat_mul(G, inv(tcp)) if tcp is not None else G
    T06 = chain(inv(BASE_FROM_DH), T, inv(FLANGE_TO_SLOT))
    R = [row[:3] for row in T06[:3]]
    p6 = [T06[i][3] for i in range(3)]
    p5 = [p6[i] - D6 * R[i][2] for i in range(3)]
    r = math.hypot(p5[0], p5[1])
    if r < abs(D4) - 1e-9:
        return []                                       # wrist centre inside the inner cylinder: out of reach
    out = []
    phi = math.atan2(p5[1], p5[0])
    gamma = math.acos(max(-1.0, min(1.0, D4 / r)))
    for shoulder in (1, -1):
        q1 = phi + shoulder * gamma + math.pi / 2
        s1, c1 = math.sin(q1), math.cos(q1)
        c5 = (p6[0] * s1 - p6[1] * c1 - D4) / D6
        if abs(c5) > 1 + 1e-7:
            continue
        for wrist in (1, -1):
            q5 = wrist * math.acos(max(-1.0, min(1.0, c5)))
            s5 = math.sin(q5)
            if abs(s5) < 1e-6:
                q6 = q6_free
            else:
                q6 = math.atan2((-R[0][1] * s1 + R[1][1] * c1) / s5, (R[0][0] * s1 - R[1][0] * c1) / s5)
            T14 = chain(inv(_dh(0, q1)), T06, inv(_dh(5, q6)), inv(_dh(4, q5)))
            px, py = T14[0][3], T14[1][3]
            c3 = (px * px + py * py - A2 * A2 - A3 * A3) / (2 * A2 * A3)
            if abs(c3) > 1 + 1e-9:
                continue                                # elbow out of reach for this branch
            q234 = math.atan2(T14[1][0], T14[0][0])
            for elbow in (1, -1):
                q3 = elbow * math.acos(max(-1.0, min(1.0, c3)))
                q2 = math.atan2(py, px) - math.atan2(A3 * math.sin(q3), A2 + A3 * math.cos(q3))
                q4 = q234 - q2 - q3
                q = [_wrap_pi(a) for a in (q1, q2, q3, q4, q5, q6)]
                out.append((q, (shoulder, elbow, wrist)))
    return out


def config(q):
    """(shoulder, elbow, wrist) signs of a joint vector, same convention as ik_all."""
    F = dh_frames(q)
    inv0 = inv(BASE_FROM_DH)
    P = chain(inv0, F[6])
    p5 = [P[i][3] - D6 * P[i][2] for i in range(3)]
    g = _wrap_pi(q[0] - math.pi / 2 - math.atan2(p5[1], p5[0]))
    return (1 if g >= 0 else -1, 1 if math.sin(q[2]) >= 0 else -1, 1 if math.sin(q[4]) >= 0 else -1)


def wrap_near(q, seed, limits=LIMITS):
    """2 pi equivalent of each joint closest to the seed and inside `limits`; None if a joint has no equivalent."""
    out = []
    for qi, si, (lo, hi) in zip(q, seed, limits):
        cands = [c for c in (qi + 2 * math.pi * k for k in range(-2, 3)) if lo <= c <= hi]
        if not cands:
            return None
        out.append(min(cands, key=lambda c: (round(abs(c - si), 6), abs(c))))
    return out


def ik(G, seed, tcp=None, conf=None, weights=(3.0, 3.0, 2.0, 1.0, 1.0, 0.5)):
    """Solution of the pose G closest to `seed` (weighted joint distance), unwrapped around the seed and within
    LIMITS. `conf` = (shoulder, elbow, wrist) restricts the branch (None entries are free). None if unreachable."""
    best = None
    for q, c in ik_all(G, tcp, q6_free=seed[5]):
        if conf is not None and any(w is not None and w != v for w, v in zip(conf, c)):
            continue
        q = wrap_near(q, seed)
        if q is None:
            continue
        d = sum(w * abs(a - b) for w, a, b in zip(weights, q, seed))
        if best is None or d < best[0]:
            best = (d, q)
    return None if best is None else best[1]


def jacobian(q, tcp=None):
    """Geometric Jacobian (6 rows x 6 columns, base frame) of the toolSlot / TCP."""
    F = dh_frames(q)
    T = fk(q, tcp)
    p = [T[i][3] for i in range(3)]
    cols = []
    for i in range(6):
        z = [F[i][k][2] for k in range(3)]
        d = [p[k] - F[i][k][3] for k in range(3)]
        lin = [z[1] * d[2] - z[2] * d[1], z[2] * d[0] - z[0] * d[2], z[0] * d[1] - z[1] * d[0]]
        cols.append(lin + z)
    return [[cols[j][i] for j in range(6)] for i in range(6)]


# ---------------------------------------------------------------- self test
def _proto_chain(path):
    """(translation, joint axis, fixed rotation) of each HingeJoint of UR20Cad.proto, plus the toolSlot offset."""
    import re
    text = open(path, encoding="utf-8").read()
    num = r"(-?[\d.]+(?:e-?\d+)?)"
    vec = r"\s+".join([num] * 3)
    parts = text.split("HingeJoint {")[1:]
    links = []
    for part in parts:
        axis = tuple(float(v) for v in re.search(r"axis\s+" + vec, part).groups())
        anchor = tuple(float(v) for v in re.search(r"anchor\s+" + vec, part).groups())
        head = part.split("endPoint Solid {")[1].split("children")[0]
        t = tuple(float(v) for v in re.search(r"translation\s+" + vec, head).groups())
        m = re.search(r"rotation\s+" + vec + r"\s+" + num, head)
        fixed = (tuple(float(v) for v in m.groups()[:3]), float(m.group(4))) if m else None
        assert anchor == t, "anchor %s != endPoint translation %s" % (anchor, t)
        links.append((t, axis, fixed))
    slot = re.search(r"Pose\s*\{\s*translation\s+" + vec + r"\s*children IS toolSlot", text)
    return links, tuple(float(v) for v in slot.groups())


def _fk_proto(links, slot, q):
    T = tr(0, 0, 0)
    for (t, ax, fixed), qi in zip(links, q):
        T = chain(T, tr(*t), rot(ax, qi))
        if fixed:
            T = mat_mul(T, rot(*fixed))
    return mat_mul(T, tr(*slot))


def _diff(A, B):
    return max(abs(A[i][j] - B[i][j]) for i in range(3) for j in range(4))


def self_test():
    import os
    import random
    here = os.path.dirname(os.path.abspath(__file__))
    links, slot = _proto_chain(os.path.join(here, "..", "..", "protos", "UR20Cad.proto"))
    assert len(links) == 6
    random.seed(1)
    worst_fk = 0.0
    for _ in range(2000):
        q = [random.uniform(-6.2, 6.2) for _ in range(6)]
        worst_fk = max(worst_fk, _diff(fk(q), _fk_proto(links, slot, q)))
    # the PROTO writes its fixed rotations as 1.570796 (not exactly pi/2): about 1e-6 m is the expected residual
    print("FK DH vs PROTO HingeJoint chain, 2000 random q: max error %.2e" % worst_fk)
    assert worst_fk < 5e-6
    n, found, worst_ik, bad_conf, count = 2000, 0, 0.0, 0, 0
    tcp = mat_mul(tr(0.01, 0.15, -0.07), rot((1, 0, 0), 2.0))
    for _ in range(n):
        q = [random.uniform(-math.pi, math.pi) for _ in range(6)]
        G = fk(q, tcp)
        sols = ik_all(G, tcp, q6_free=q[5])
        count += len(sols)
        for s, c in sols:
            worst_ik = max(worst_ik, _diff(fk(s, tcp), G))
            if abs(math.sin(s[4])) > 1e-3 and abs(math.sin(s[2])) > 1e-3 and config(s) != c:
                bad_conf += 1
        if any(max(abs(_wrap_pi(a - b)) for a, b in zip(s, q)) < 1e-6 for s, _ in sols):
            found += 1
    print("IK round trip: original q found %d/%d, %d solutions, worst pose error %.2e, config mismatches %d"
          % (found, n, count, worst_ik, bad_conf))
    assert found == n and worst_ik < 1e-6 and bad_conf == 0
    for q5 in (0.0, math.pi):
        q = [0.4, -1.2, 1.3, -0.7, q5, 0.9]
        s = ik(fk(q), q)
        err = None if s is None else _diff(fk(s), fk(q))
        print("IK wrist singularity q5 = %.2f: pose error %s" % (q5, err))
        assert err is not None and err < 1e-6
    h = 1e-6
    q = [0.3, -1.4, 1.7, -1.9, -1.5, 0.2]
    J, T0, worst_j = jacobian(q, tcp), fk(q, tcp), 0.0
    for j in range(6):
        d = list(q)
        d[j] += h
        T1 = fk(d, tcp)
        for i in range(3):
            worst_j = max(worst_j, abs((T1[i][3] - T0[i][3]) / h - J[i][j]))
    print("Jacobian (linear part) vs finite differences: %.2e" % worst_j)
    assert worst_j < 1e-5
    print("FK zero pose, flange position:", [round(fk([0] * 6)[i][3], 4) for i in range(3)])


if __name__ == "__main__":
    self_test()
