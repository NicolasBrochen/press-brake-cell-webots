"""Air-bending geometry of the press-brake cell (pure functions, stdlib only). Owner: agent B.

INTERFACE CONVENTIONS (read this before using any function)
-----------------------------------------------------------
* ``ram`` (channel 5, press sensor): height of the punch tip above the die top. Flat sheet is pinched at
  ``ram = +SHEET_T``; bending happens for ``ram < SHEET_T``.
* ``p`` (penetration): depth of the punch tip BELOW the die top, ``p = -ram``. Flat sheet: ``p = -SHEET_T``.
  The punch travel after first contact is therefore ``p + SHEET_T``.
* ``angle`` / ``a``: INTERIOR angle of the part in radians, ``pi`` = flat, ``pi/2`` = square bend. This is what
  ``angle_from_penetration``, ``penetration_for_angle`` and ``follow_pose`` take.
* ``theta`` / ``bend_angles`` (what ``set_sheet_fold`` takes): BEND angle (deflection) ``theta = pi - angle``, 0 = flat.
  The two conventions give the same number at 90 deg only, so convert with ``bend_from_interior``.
  Always >= 0: the side a flange folds to is NOT the sign of theta, it is the bend direction below.
* ``dir`` (``layout.BENDS[k]["dir"]``, BentSheet field ``bendDirs``): +1 the flange folds towards the sheet +z,
  -1 towards -z. The punch always comes from above and both legs always rise, so for a dir -1 bend the sheet lies
  UPSIDE DOWN on the die (sheet -z up). The press section, the penetration functions, ``BendTracker`` and
  ``follow_pose`` are the same for both directions; only the pose and shape of the sheet change.
* The part is ``layout.BENDS`` and its blank width ``layout.SHEET_W``, both read at call time (U or Z).
* ``bend_k``: 0-based index into ``layout.BENDS`` and into the sheet's ``bends`` / bend angles.
* The press command ``{"cmd": "bend", "angle": a}`` is the interior angle wanted AFTER springback.

FRAMES
------
* World: see ``layout.py`` (x along the bend line, +y towards the press, z up).
* Press section frame: origin (PRESS_X, PRESS_BEND_Y, DIE_TOP_Z), axes parallel to world. The robot holds the
  sheet on the -y side, the backgauge side is +y.
* Material coordinates: ``s`` is the distance from the bend line measured on the flat blank (neutral fibre).
* Sheet frame (= BentSheet origin): centre of the central panel (web), at mid-thickness; x along the bend lines,
  y across them. A dir +1 flange folds towards +z (the U has both: z points inside the U).

MODEL
-----
Air bending in a V die: the two legs are straight lines, tangent to the die shoulders underneath and joined by a
circular arc of inside radius ``Ri`` (the air-formed radius, ~16 % of V, set by the die, not by the punch tip).
BOTH legs rise: each one tilts by ``theta / 2`` while the apex goes down. The held leg therefore rests on the die
shoulder; it does not pivot about the point (PRESS_BEND_Y, DIE_TOP_Z).
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import layout as L  # noqa: E402

# Process parameters not (yet) in layout.py; every function lets you override them.
K_FACTOR = 0.33               # neutral fibre position (fraction of thickness from the inside face)
AIR_RADIUS_RATIO = 0.16       # air-formed inside radius / die opening (mild steel, "20 % rule": 15..17 %)
DIE_SHOULDER_RADIUS = 0.0016  # die shoulder fillet; DIE_V is measured between the theoretical sharp corners
SPRINGBACK_FACTOR = 0.99      # Ks = released bend angle / loaded bend angle (1.0 = no springback)

_EPS = 1e-9


# ------------------------------------------------------------------ small rotation helpers (3x3 as row tuples)
def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def mat_mul(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def mat_vec(m, v):
    return tuple(sum(m[i][k] * v[k] for k in range(3)) for i in range(3))


def axis_angle(m):
    """Rotation matrix -> Webots SFRotation (x, y, z, angle). Stable near 0 and pi (goes through a quaternion)."""
    tr = m[0][0] + m[1][1] + m[2][2]
    q = [0.0, 0.0, 0.0, 0.0]  # w, x, y, z
    if tr > 0:
        s = 2 * math.sqrt(tr + 1)
        q = [s / 4, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s]
    else:
        i = max(range(3), key=lambda n: m[n][n])
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2 * math.sqrt(1 + m[i][i] - m[j][j] - m[k][k])
        q[0] = (m[k][j] - m[j][k]) / s
        q[1 + i] = s / 4
        q[1 + j] = (m[j][i] + m[i][j]) / s
        q[1 + k] = (m[k][i] + m[i][k]) / s
    if q[0] < 0:
        q = [-v for v in q]
    n = math.sqrt(q[1] ** 2 + q[2] ** 2 + q[3] ** 2)
    if n < 1e-12:
        return (0.0, 0.0, 1.0, 0.0)
    return (q[1] / n, q[2] / n, q[3] / n, 2 * math.atan2(n, q[0]))


# ------------------------------------------------------------------ angles, radius, allowance
def bend_from_interior(angle):
    """Interior angle (pi = flat) -> bend angle theta (0 = flat)."""
    return math.pi - angle


def interior_from_bend(theta):
    """Bend angle theta (0 = flat) -> interior angle (pi = flat)."""
    return math.pi - theta


def inside_radius(die_v=L.DIE_V, punch_radius=L.PUNCH_RADIUS, ratio=AIR_RADIUS_RATIO):
    """Inside radius formed by air bending (never smaller than the punch tip radius)."""
    return max(punch_radius, ratio * die_v)


def bend_allowance(theta, radius=None, thickness=L.SHEET_T, k_factor=K_FACTOR):
    """Developed length of the neutral fibre inside a bend of angle theta."""
    radius = inside_radius() if radius is None else radius
    return theta * (radius + k_factor * thickness)


# ------------------------------------------------------------------ penetration <-> angle
def _die_geometry(die_v, shoulder_radius, die_angle, thickness, radius):
    """(xc, A): half spacing of the shoulder fillet centres, and outside bend radius + shoulder radius."""
    radius = inside_radius(die_v) if radius is None else radius
    flank = (math.pi - die_angle) / 2  # slope of the die V flanks from horizontal
    return die_v / 2 + shoulder_radius * math.tan(flank / 2), radius + thickness + shoulder_radius


def _travel(beta, xc, a):
    """Punch travel after first contact for a leg slope beta (= theta / 2)."""
    return xc * math.tan(beta) - a * (1 / math.cos(beta) - 1)


def angle_from_penetration(p, *, die_v=L.DIE_V, thickness=L.SHEET_T, radius=None,
                           shoulder_radius=DIE_SHOULDER_RADIUS, die_angle=L.DIE_ANGLE):
    """Interior angle of the part WHILE LOADED, punch tip ``p`` below the die top (``p = -ram``).

    Clamped: pi as long as the punch has not touched (p <= -thickness), ``die_angle`` once the legs lie on the
    die flanks (air bending cannot go further).
    """
    xc, a = _die_geometry(die_v, shoulder_radius, die_angle, thickness, radius)
    h = p + thickness
    if h <= 0:
        return math.pi
    beta_max = (math.pi - die_angle) / 2
    if h >= _travel(beta_max, xc, a):
        return die_angle
    # xc sin(beta) - (h - a) cos(beta) = a
    return math.pi - 2 * (math.atan2(h - a, xc) + math.asin(a / math.hypot(xc, h - a)))


def released_angle(loaded_angle, springback_factor=SPRINGBACK_FACTOR):
    """Interior angle once the punch is released (the bend opens by the springback)."""
    return math.pi - springback_factor * (math.pi - loaded_angle)


def penetration_for_angle(angle, *, springback_factor=SPRINGBACK_FACTOR, die_v=L.DIE_V, thickness=L.SHEET_T,
                          radius=None, shoulder_radius=DIE_SHOULDER_RADIUS, die_angle=L.DIE_ANGLE):
    """Penetration ``p`` (= -ram) to command so that the part has interior ``angle`` after springback.

    With ``springback_factor=1`` this is the exact inverse of ``angle_from_penetration``.
    Raises ValueError if the angle is not reachable by air bending in this die.
    """
    loaded = math.pi - (math.pi - angle) / springback_factor
    if not die_angle - _EPS <= loaded <= math.pi + _EPS:
        raise ValueError("interior angle %.2f deg needs %.2f deg under load, outside [%.1f, 180] deg"
                         % (math.degrees(angle), math.degrees(loaded), math.degrees(die_angle)))
    xc, a = _die_geometry(die_v, shoulder_radius, die_angle, thickness, radius)
    return _travel((math.pi - loaded) / 2, xc, a) - thickness


def angle_from_ram(ram, **kw):
    """Loaded interior angle from the channel-5 value ``ram`` (punch tip above the die top)."""
    return angle_from_penetration(-ram, **kw)


def ram_for_angle(angle, **kw):
    """Punch tip height above the die top (ram target) giving interior ``angle`` after springback."""
    return -penetration_for_angle(angle, **kw)


class BendTracker:
    """Shape of the part during one bend, fed with the ``ram`` broadcasts (sheet supervisor and robot).

    The raw ``angle_from_ram`` would unbend the part when the punch goes back up; this tracker follows the punch
    on the way down, lets the part open by the springback on the way up, then keeps that plastic angle.
    Use one instance per bend (``k``).
    """

    def __init__(self, springback_factor=SPRINGBACK_FACTOR):
        self.springback_factor = springback_factor
        self.min_loaded = math.pi
        self.angle = math.pi

    def update(self, ram):
        """Return the current interior angle."""
        loaded = angle_from_ram(ram)
        self.min_loaded = min(self.min_loaded, loaded)
        self.angle = min(loaded, released_angle(self.min_loaded, self.springback_factor))
        return self.angle


# ------------------------------------------------------------------ flat blank
def bend_lines():
    """Bend line positions on the flat blank, measured from its -y long edge (sheet frame at yaw 0)."""
    return [L.BENDS[0]["dist"], L.SHEET_W - L.BENDS[1]["dist"]]


def bend_dirs():
    """Fold direction of each bend of the current part: +1 towards the sheet +z, -1 towards -z."""
    return [-1 if b.get("dir", 1) < 0 else 1 for b in L.BENDS]


def developed_length(outer_lengths, angles=None, thickness=L.SHEET_T, radius=None, k_factor=K_FACTOR):
    """Blank width of a part given its OUTER leg dimensions and bend angles theta (K-factor method)."""
    radius = inside_radius() if radius is None else radius
    angles = [b["angle"] for b in L.BENDS] if angles is None else angles
    deduction = sum(2 * math.tan(t / 2) * (radius + thickness) - bend_allowance(t, radius, thickness, k_factor)
                    for t in angles)
    return sum(outer_lengths) - deduction


def flat_pattern(k_factor=K_FACTOR, radius=None):
    """Blank dimensions, bend lines, bend allowance and the outer dimensions of the finished part (U or Z).

    ``web_outer``: across the section, between the outer faces of the two flanges. ``height_outer``: overall height
    of the section (U: the higher flange; Z: both flanges, which share the web thickness).
    """
    radius = inside_radius() if radius is None else radius
    theta = [b["angle"] for b in L.BENDS]
    ba = [bend_allowance(t, radius, L.SHEET_T, k_factor) for t in theta]
    ossb = [math.tan(t / 2) * (radius + L.SHEET_T) for t in theta]  # outside setback
    lines = bend_lines()
    dirs = bend_dirs()
    flanges = [L.BENDS[i]["dist"] - ba[i] / 2 + ossb[i] for i in range(2)]
    return dict(
        dirs=dirs, height_outer=max(flanges) if dirs[0] == dirs[1] else sum(flanges) - L.SHEET_T,
        length=L.SHEET_L, width=L.SHEET_W, thickness=L.SHEET_T,
        mass=L.SHEET_L * L.SHEET_W * L.SHEET_T * L.SHEET_DENSITY,
        bend_lines=lines, inside_radius=radius, k_factor=k_factor,
        bend_allowance=ba, setback=ossb, bend_deduction=[2 * o - b for o, b in zip(ossb, ba)],
        flange_outer=flanges,
        web_outer=(lines[1] - lines[0]) - (ba[0] + ba[1]) / 2 + ossb[0] + ossb[1],
        backgauge=[b["dist"] for b in L.BENDS],  # flat edge of the +y leg against the stop, per bend
    )


# ------------------------------------------------------------------ press section and sheet following
def _arc_centre_z(angle, radius, thickness):
    """Height above the die top of the bend arc centre (it lies on y = 0) for a loaded interior angle."""
    xc, a = _die_geometry(L.DIE_V, DIE_SHOULDER_RADIUS, L.DIE_ANGLE, thickness, radius)
    return radius + thickness - _travel((math.pi - angle) / 2, xc, a)


def press_point(angle, s, w, side=-1, *, radius=None, thickness=L.SHEET_T, k_factor=K_FACTOR):
    """World (x, y, z) at x = PRESS_X of a material point of a leg during bending.

    ``s``: flat distance from the bend line; ``w``: height above the face lying on the die (0 = outer face,
    thickness = inner/top face); ``side``: -1 robot side, +1 backgauge side.
    """
    radius = inside_radius() if radius is None else radius
    beta = (math.pi - angle) / 2
    run = s - bend_allowance(2 * beta, radius, thickness, k_factor) / 2  # straight length past the tangent point
    r = radius + thickness - w
    y = side * (r * math.sin(beta) + run * math.cos(beta))
    z = _arc_centre_z(angle, radius, thickness) - r * math.cos(beta) + run * math.sin(beta)
    return (L.PRESS_X, L.PRESS_BEND_Y + y, L.DIE_TOP_Z + z)


def held_flat_range(bend_k, angle):
    """(s_min, s_max) of the flat zone of the held leg that can be gripped, at loaded interior ``angle``.

    Bend 0: the whole rest of the blank is flat. Bend 1: only the web, up to the first (finished) bend.
    """
    lines = bend_lines()
    s_min = bend_allowance(math.pi - angle) / 2
    if bend_k == 0:
        return s_min, L.SHEET_W - L.BENDS[0]["dist"]
    if bend_k == 1:
        return s_min, (lines[1] - lines[0]) - bend_allowance(L.BENDS[0]["angle"]) / 2
    raise ValueError("bend_k must be 0 or 1, got %r" % (bend_k,))


def follow_pose(bend_k, angle, grip_offset):
    """World pose of the gripping point on the TOP face of the held leg at loaded interior ``angle``.

    "Top" is the face that is up on the press: the sheet +z face for a dir +1 bend, the -z face for a dir -1 bend
    (see ``sheet_face_up``). The motion is the same for both directions, and a gripper holding the leg from below
    uses the same rigid motion.

    ``grip_offset``: ``s`` or ``(s, dx)``: flat distance from bend line ``bend_k`` towards the robot (> 0) and
    offset along the bend line from PRESS_X.
    Returns ``(position, R)``; R is a 3x3 row-major matrix whose columns are the leg axes in world: x along the
    bend line, y in the sheet towards the bend line, z the top face normal. Flat sheet: R = identity.
    The robot keeps its TCP rigidly on this frame: ``T_tcp(angle) = F(angle) F(pi)^-1 T_tcp(pi)``.
    The held leg moves as one rigid body, so any grip point of the same leg is consistent.
    """
    s, dx = grip_offset if isinstance(grip_offset, (tuple, list)) else (grip_offset, 0.0)
    s_min, s_max = held_flat_range(bend_k, angle)
    if not s_min - _EPS <= s <= s_max + _EPS:
        raise ValueError("grip s = %.4f m is outside the flat zone [%.4f, %.4f] of bend %d" % (s, s_min, s_max, bend_k))
    x, y, z = press_point(angle, s, L.SHEET_T)
    return (x + dx, y, z), rot_x(-(math.pi - angle) / 2)


def bend_line_point(angle):
    """World point where the two TOP faces (extended) meet, at loaded interior ``angle``."""
    z = _arc_centre_z(angle, inside_radius(), L.SHEET_T) - inside_radius() / math.cos((math.pi - angle) / 2)
    return (L.PRESS_X, L.PRESS_BEND_Y, L.DIE_TOP_Z + z)


def press_sheet_yaw(bend_k):
    """Yaw of the sheet frame in the press: pi for bend 0, 0 for bend 1 (the 180 deg turn between the bends)."""
    return (math.pi, 0.0)[bend_k]


def sheet_face_up(bend_k, dirs=None):
    """Sheet face that is up on the press at bend ``bend_k``: +1 = the +z face, -1 = the -z face."""
    return (bend_dirs() if dirs is None else dirs)[bend_k]


def press_sheet_rotation(bend_k, dirs=None):
    """Rotation of the sheet frame lying flat on the die before bend ``bend_k``.

    The line to bend has its flange on the +y (backgauge) side. dir +1: yaw ``press_sheet_yaw``. dir -1: the sheet
    is also turned over about its own y axis (-z up), which keeps that flange on the +y side. For the Z, going from
    bend 0 to bend 1 is therefore a half turn about the bend-line direction (world x), not the yaw turn of the U.
    """
    yaw = rot_z(press_sheet_yaw(bend_k))
    return yaw if sheet_face_up(bend_k, dirs) > 0 else mat_mul(yaw, rot_y(math.pi))


def sheet_pose_on_press(bend_k, angle, previous=(0.0, 0.0), dx=0.0, dirs=None):
    """Pose of the BentSheet node during bend ``bend_k`` at loaded interior ``angle``.

    ``previous``: bend angles theta (>= 0) already in the sheet. Returns ``(translation, R, bend angles)``;
    feed ``axis_angle(R)`` to the rotation field.
    """
    lines = bend_lines()
    x, y, z = press_point(angle, (lines[1] - lines[0]) / 2, L.SHEET_T / 2)
    angles = list(previous)
    angles[bend_k] = math.pi - angle
    return (x + dx, y, z), mat_mul(rot_x(-(math.pi - angle) / 2), press_sheet_rotation(bend_k, dirs)), angles


# ------------------------------------------------------------------ folded sheet geometry (BentSheet kinematics)
def panel_edges(width=None, lines=None):
    """Material y of the panel boundaries (blank centred on y = 0): -W/2, bend lines, +W/2."""
    width = L.SHEET_W if width is None else width
    lines = bend_lines() if lines is None else lines
    return [-width / 2] + [b - width / 2 for b in lines] + [width / 2]


def panel_transform(i, bend_angles, *, width=None, thickness=L.SHEET_T, lines=None, radius=None,
                    k_factor=K_FACTOR, dirs=None):
    """Rigid transform (R, t) of panel ``i``: material point (x, y_m, z) -> sheet frame ``R p + t``.

    ``z`` is measured from the mid-thickness. Panel indices go towards +y; the central one (len(bends) // 2)
    is fixed in the sheet frame. ``bend_angles`` are magnitudes; ``dirs`` defaults to those of the current part.
    """
    edges = panel_edges(width, lines)
    radius = inside_radius() if radius is None else radius
    root = (len(edges) - 2) // 2
    dirs = bend_dirs() if dirs is None else dirs
    rm = radius + thickness / 2  # arc radius at mid-thickness
    r = rot_x(0.0)
    t = (0.0, -(edges[root] + edges[root + 1]) / 2, 0.0)
    step = 1 if i > root else -1
    for child in range(root + step, i + step, step):
        j = child - 1 if step > 0 else child        # bend between the child and its parent
        theta = bend_angles[j]
        ba = bend_allowance(theta, radius, thickness, k_factor)
        d = -1 if dirs[j] < 0 else 1
        centre = (0.0, edges[j + 1] - step * ba / 2, d * rm)
        q = rot_x(step * d * theta)
        origin = (0.0, edges[j + 1] + step * ba / 2, d * rm)  # flat position mapped onto the arc centre
        local_t = tuple(c - v for c, v in zip(centre, mat_vec(q, origin)))
        t = tuple(a + b for a, b in zip(mat_vec(r, local_t), t))
        r = mat_mul(r, q)
    return r, t


def sheet_point(i, x, y_m, z, bend_angles, **kw):
    """Sheet-frame position of the material point (x, y_m, z) of panel ``i``."""
    r, t = panel_transform(i, bend_angles, **kw)
    return tuple(a + b for a, b in zip(mat_vec(r, (x, y_m, z)), t))


def panel_pose(i, bend_angles, **kw):
    """Pose (position, R) in the sheet frame of the PANEL_i node: material centre of the nominal panel."""
    edges = panel_edges(kw.get("width"), kw.get("lines"))
    r, _ = panel_transform(i, bend_angles, **kw)
    return sheet_point(i, 0.0, (edges[i] + edges[i + 1]) / 2, 0.0, bend_angles, **kw), r


# ------------------------------------------------------------------ driving the BentSheet fold (no regeneration)
# BentSheet.proto draws the bend radius of line j as a chain of ARC_SEGMENTS + 1 boxes and slides the chain and the
# child panel as the bend allowance grows. A supervisor drives it through two exposed fields per bend, ``foldShift<j>``
# and ``foldStep<j>`` (PROTO internal fields are read-only), which only move existing nodes: the node is never
# regenerated, so the HTML5 animation recorder keeps following it and no handle goes stale.
ARC_SEGMENTS = 6               # default of the arcSegments field (the helpers read the field of the node anyway)
MAX_BEND_ANGLE = 3.1           # the helper clamps the angles to [0, MAX_BEND_ANGLE]
_FOLD_EPS = 1e-9               # smaller changes of an angle are not written


def _bend_side(j, n_bends):
    """(parent panel, step) of bend ``j``: the panels grow from the central one, the child is ``parent + step``."""
    root = n_bends // 2
    return (root, -1) if j < root else (j, 1)


def fold_values(bend_angles, *, segments=ARC_SEGMENTS, thickness=L.SHEET_T, radius=None, k_factor=K_FACTOR,
                dirs=None):
    """Values of the exposed fields of the BentSheet for the bend angles ``bend_angles`` (theta >= 0, rad).

    Returns, per bend, ``(shift, rotation)``: ``foldShift<j>`` (x, y, z) and ``foldStep<j>`` (axis x, angle).
    """
    radius = inside_radius() if radius is None else radius
    dirs = bend_dirs() if dirs is None else dirs
    n = len(bend_angles)
    values = []
    for j, theta in enumerate(bend_angles):
        theta = min(max(theta, 0.0), MAX_BEND_ANGLE)
        _, step = _bend_side(j, n)
        d = -1 if dirs[j] < 0 else 1
        ba = bend_allowance(theta, radius, thickness, k_factor)
        values.append(((0.0, -step * ba / 2, 0.0), (1.0, 0.0, 0.0, step * d * theta / segments)))
    return values


def fold_pose(i, bend_angles, *, width=None, lines=None, segments=ARC_SEGMENTS, thickness=L.SHEET_T, radius=None,
              k_factor=K_FACTOR, dirs=None):
    """Pose (position, R) of PANEL_i in the sheet frame, composed like the nodes of BentSheet.proto from
    ``fold_values``. Must equal ``panel_pose`` (the closed form): that is what the unit tests and test_sheet check.
    """
    edges = panel_edges(width, lines)
    n = len(edges) - 2
    radius = inside_radius() if radius is None else radius
    dirs = bend_dirs() if dirs is None else dirs
    values = fold_values(bend_angles, segments=segments, thickness=thickness, radius=radius, k_factor=k_factor,
                         dirs=dirs)
    rm = radius + thickness / 2
    root = n // 2
    pos, r = (0.0, 0.0, 0.0), rot_x(0.0)
    path = list(range(root + 1, i + 1)) if i > root else list(range(root - 1, i - 1, -1))
    for child in path:
        j = child - 1 if child > root else child
        _, step = _bend_side(j, n)
        parent = child - step                      # the previous panel of the path
        shift_y = values[j][0][1]
        d = -1 if dirs[j] < 0 else 1
        # pivot at the centre of curvature, then the child hangs at the end of the rotated chain
        centre = (0.0, edges[j + 1] - (edges[parent] + edges[parent + 1]) / 2 + shift_y, d * rm)
        q = rot_x(values[j][1][3] * segments)
        offset = (0.0, (edges[child] + edges[child + 1]) / 2 - edges[j + 1] + shift_y, -d * rm)
        local = tuple(a + b for a, b in zip(centre, mat_vec(q, offset)))
        pos = tuple(a + b for a, b in zip(pos, mat_vec(r, local)))
        r = mat_mul(r, q)
    return pos, r


def fold_ring_pose(j, k, bend_angles, *, width=None, lines=None, segments=ARC_SEGMENTS, thickness=L.SHEET_T,
                   radius=None, k_factor=K_FACTOR, dirs=None):
    """Pose (position, R) of the pivot ARC_<j>_<k> in the sheet frame (``0 <= k <= segments``). The pivot is the
    centre of curvature; the box ``k`` of the radius is centred at ``-dir * (radius + thickness / 2)`` from it, along
    the pivot's z axis."""
    edges = panel_edges(width, lines)
    n = len(edges) - 2
    radius = inside_radius() if radius is None else radius
    dirs = bend_dirs() if dirs is None else dirs
    parent, step = _bend_side(j, n)
    values = fold_values(bend_angles, segments=segments, thickness=thickness, radius=radius, k_factor=k_factor,
                         dirs=dirs)
    d = -1 if dirs[j] < 0 else 1
    ppos, pr = fold_pose(parent, bend_angles, width=width, lines=lines, segments=segments, thickness=thickness,
                         radius=radius, k_factor=k_factor, dirs=dirs)
    mid = (edges[parent] + edges[parent + 1]) / 2
    local = (0.0, edges[j + 1] - mid + values[j][0][1], d * (radius + thickness / 2))
    pos = tuple(a + b for a, b in zip(ppos, mat_vec(pr, local)))
    return pos, mat_mul(pr, rot_x(k * values[j][1][3]))


_FOLD_HANDLES = {}             # sheet node id -> (fields, parameters, last values), see set_sheet_fold


def _fold_state(sheet):
    key = sheet.getId()
    if key not in _FOLD_HANDLES:
        n = sheet.getField("bends").getCount()
        params = {
            "segments": sheet.getField("arcSegments").getSFInt32(),
            "thickness": sheet.getField("thickness").getSFFloat(),
            "radius": sheet.getField("insideRadius").getSFFloat(),
            "k_factor": sheet.getField("kFactor").getSFFloat(),
            "dirs": [sheet.getField("bendDirs").getMFInt32(j) for j in range(n)],
        }
        fields = [(sheet.getField("foldShift%d" % j), sheet.getField("foldStep%d" % j)) for j in range(n)]
        _FOLD_HANDLES[key] = [fields, params, [None] * n]
    return _FOLD_HANDLES[key]


def set_sheet_fold(sheet, bend_angles):
    """Fold the BentSheet node ``sheet`` (supervisor node, DEF SHEET) to ``bend_angles`` (theta >= 0 per bend, rad).

    Only poses of existing nodes change (the exposed fields foldShift<j> / foldStep<j>): no node regeneration, the
    HTML5 animation recorder keeps following the sheet, PANEL_i handles stay valid. A bend whose angle has not
    changed is not written again. Returns the list of bends written.
    """
    fields, params, last = _fold_state(sheet)
    if len(bend_angles) != len(fields):
        raise ValueError("%d bend angles for a sheet with %d bends" % (len(bend_angles), len(fields)))
    values = fold_values(bend_angles, **params)
    written = []
    for j, ((shift, rotation), (f_shift, f_step)) in enumerate(zip(values, fields)):
        if last[j] is not None and abs(last[j] - rotation[3]) < _FOLD_EPS:
            continue
        f_shift.setSFVec3f(list(shift))
        f_step.setSFRotation(list(rotation))
        last[j] = rotation[3]
        written.append(j)
    return written


def get_sheet_fold(sheet):
    """Bend angles (theta, rad) currently folded into the BentSheet node ``sheet``, read back from its fields."""
    fields, params, _ = _fold_state(sheet)
    return [abs(f_step.getSFRotation()[3]) * params["segments"] for _, f_step in fields]
