"""Tests of controllers/common/bending.py.

Run: uv run --no-project --with pytest pytest tests/test_bending.py -q
"""
import math
import os
import re
import subprocess
import sys

import pytest

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.join(ROOT, "controllers", "common"))
import bending as B  # noqa: E402
import layout as L  # noqa: E402

PI, T = math.pi, L.SHEET_T
W, D0, D1 = L.SHEET_W, L.BENDS[0]["dist"], L.BENDS[1]["dist"]
WEB = W - D0 - D1                   # flat distance between the two bend lines
D = math.radians
ANGLES = [180, 175, 150, 135, 120, 100, 90]  # interior, final


@pytest.fixture(autouse=True, params=["U", "Z"])
def part(request, monkeypatch):
    """Every test runs for both parts of the catalogue (bending.py reads the part at call time)."""
    monkeypatch.setattr(L, "BENDS", L.PARTS[request.param])
    monkeypatch.setattr(L, "SHEET_W", L.PART_BLANK_W[request.param])
    monkeypatch.setitem(globals(), "W", L.SHEET_W)      # blank width and web of this part, for the expected values
    monkeypatch.setitem(globals(), "WEB", L.SHEET_W - D0 - D1)
    return request.param


def close(a, b, tol=1e-9):
    assert a == pytest.approx(b, abs=tol)


def dist(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


# ------------------------------------------------------------------ penetration <-> angle
def test_flat_and_before_contact():
    for p in (-0.2, -T - 1e-3, -T):
        assert B.angle_from_penetration(p) == PI
    close(B.penetration_for_angle(PI), -T)
    close(B.ram_for_angle(PI), T)                       # pinch point of the press
    assert B.angle_from_ram(L.RAM_OPEN) == PI


def test_just_after_contact_is_continuous():
    close(B.angle_from_penetration(-T + 1e-9), PI, 1e-5)


@pytest.mark.parametrize("deg", ANGLES)
def test_exact_inverse_without_springback(deg):
    p = B.penetration_for_angle(D(deg), springback_factor=1.0)
    close(B.angle_from_penetration(p), D(deg))
    close(B.penetration_for_angle(B.angle_from_penetration(p), springback_factor=1.0), p, 1e-12)


@pytest.mark.parametrize("deg", ANGLES)
def test_springback_compensation(deg):
    p = B.penetration_for_angle(D(deg))
    loaded = B.angle_from_penetration(p)
    close(B.released_angle(loaded), D(deg))
    if deg < 180:
        assert loaded < D(deg)                          # overbent under load
        assert p > B.penetration_for_angle(D(deg), springback_factor=1.0)


def test_monotonic():
    ps = [-T + i * 1e-4 for i in range(61)]
    a = [B.angle_from_penetration(p) for p in ps]
    assert all(x > y for x, y in zip(a, a[1:]))


def test_die_limit():
    p_max = B.penetration_for_angle(L.DIE_ANGLE, springback_factor=1.0)
    assert B.angle_from_penetration(p_max + 0.005) == L.DIE_ANGLE
    close(B.angle_from_penetration(p_max - 1e-9), L.DIE_ANGLE, 1e-5)
    with pytest.raises(ValueError):
        B.penetration_for_angle(L.DIE_ANGLE - D(0.5), springback_factor=1.0)
    with pytest.raises(ValueError):
        B.penetration_for_angle(D(181))


def test_air_bending_reference_90_deg_v16_t2():
    """Punch travel for 90 deg, V16, 2 mm. Sharp-V geometry gives 8 mm; the formed radius lifts the apex by
    (Ri + T)(sqrt(2) - 1) = 1.89 mm.
    The "about 5.7 mm" of the brief is NOT confirmed by any source (see docs/report_B.md)."""
    p = B.penetration_for_angle(D(90), springback_factor=1.0)
    travel = p + T
    close(travel, 0.00611, 2e-5)
    close(p, 0.00411, 2e-5)
    close(B.penetration_for_angle(D(90), springback_factor=1.0, shoulder_radius=0.0, radius=0.0,
                                  thickness=0.0), L.DIE_V / 2)  # h = V / (2 tan(A / 2))


def test_ram_helpers():
    close(B.ram_for_angle(D(120)), -B.penetration_for_angle(D(120)))
    close(B.angle_from_ram(-0.003), B.angle_from_penetration(0.003))


@pytest.mark.parametrize("deg", [90, 120])
def test_tracker_latches_and_springs_back(deg):
    tr = B.BendTracker()
    bottom = B.ram_for_angle(D(deg))
    down = [0.2, T] + [T + (bottom - T) * i / 20 for i in range(1, 21)]
    seen = [tr.update(z) for z in down]
    for z, a in zip(down, seen):
        close(a, B.angle_from_ram(z))
    up = [tr.update(bottom + 1e-4 * i) for i in range(1, 100)] + [tr.update(0.2)]
    assert all(y >= x - 1e-12 for x, y in zip(up, up[1:]))
    close(up[-1], D(deg))                               # released angle = commanded angle


# ------------------------------------------------------------------ flat pattern
def test_flat_pattern():
    f = B.flat_pattern()
    assert (f["length"], f["width"], f["thickness"]) == (L.SHEET_L, L.SHEET_W, T)
    assert f["bend_lines"] == pytest.approx([D0, W - D1])
    ri = 0.16 * L.DIE_V
    close(f["inside_radius"], ri)
    ba = PI / 2 * (ri + 0.33 * T)
    close(f["bend_allowance"][0], ba)
    close(f["bend_deduction"][1], 2 * (ri + T) - ba)
    # outer dimensions develop back to the blank width
    outer = [f["flange_outer"][0], f["web_outer"], f["flange_outer"][1]]
    close(B.developed_length(outer), L.SHEET_W)
    assert f["backgauge"] == [b["dist"] for b in L.BENDS]
    assert all(L.BACKGAUGE_RANGE[0] <= x <= L.BACKGAUGE_RANGE[1] for x in f["backgauge"])


# ------------------------------------------------------------------ press section / following
@pytest.mark.parametrize("deg", [180, 150, 120, 90])
def test_legs_tangent_to_die_shoulders_and_punch(deg):
    """The outer face of each leg touches the die shoulder fillet; the apex of the inner face touches the punch."""
    a = D(deg)
    beta = (PI - a) / 2
    r = B.DIE_SHOULDER_RADIUS
    xc = L.DIE_V / 2 + r * math.tan((PI - L.DIE_ANGLE) / 4)
    for side in (-1, 1):
        p0 = B.press_point(a, 0.02, 0.0, side)
        p1 = B.press_point(a, 0.06, 0.0, side)
        d = (p1[1] - p0[1], p1[2] - p0[2])
        n = math.hypot(*d)
        c = (L.PRESS_BEND_Y + side * xc - p0[1], L.DIE_TOP_Z - r - p0[2])
        close(abs(d[0] * c[1] - d[1] * c[0]) / n, r, 1e-9)
    # inner arc lowest point = punch tip height
    zc = B._arc_centre_z(a, B.inside_radius(), T)
    ram = -B.penetration_for_angle(a, springback_factor=1.0)
    close(zc - B.inside_radius(), ram)


def test_follow_flat_pose():
    pos, r = B.follow_pose(0, PI, (0.05, 0.1))
    assert pos == pytest.approx((L.PRESS_X + 0.1, L.PRESS_BEND_Y - 0.05, L.DIE_TOP_Z + T))
    for i in range(3):
        assert r[i] == pytest.approx([float(i == j) for j in range(3)])


@pytest.mark.parametrize("deg", [90, 120])
def test_follow_held_leg_tilts_by_half_the_bend(deg):
    _, r = B.follow_pose(0, D(deg), 0.05)
    beta = (PI - D(deg)) / 2
    normal = (r[0][2], r[1][2], r[2][2])
    assert normal == pytest.approx((0.0, math.sin(beta), math.cos(beta)))
    p = B.follow_pose(0, D(deg), 0.05)[0]
    assert p[1] < L.PRESS_BEND_Y and p[2] > L.DIE_TOP_Z + T      # robot side, lifted


@pytest.mark.parametrize("k", [0, 1])
def test_follow_continuity(k):
    angles = [PI - i * D(90) / 900 for i in range(901)]
    poses = [B.follow_pose(k, a, 0.05) for a in angles]
    for (p0, r0), (p1, r1) in zip(poses, poses[1:]):
        assert dist(p0, p1) < 2e-4                      # 0.1 deg steps: < s * 0.05 deg + apex motion
        assert max(abs(r0[i][j] - r1[i][j]) for i in range(3) for j in range(3)) < 2e-3


@pytest.mark.parametrize("deg", [180, 130, 90])
def test_follow_is_one_rigid_motion(deg):
    """Two grip points of the held leg move with the same rigid transform: F(a) F(pi)^-1."""
    for s, dx in ((0.03, 0.0), (0.09, -0.12)):
        p, r = B.follow_pose(0, D(deg), (s, dx))
        p_ref, _ = B.follow_pose(0, D(deg), 0.05)
        expected = add(p_ref, B.mat_vec(r, (dx, 0.05 - s, 0.0)))
        assert p == pytest.approx(expected)


def test_follow_rejects_bad_grip():
    for k, s in ((0, -0.05), (0, W - D0 + 0.005), (1, WEB + 0.005), (0, 0.001)):
        with pytest.raises(ValueError):
            B.follow_pose(k, D(90), s)
    with pytest.raises(ValueError):
        B.follow_pose(2, D(90), 0.05)
    B.follow_pose(0, D(90), WEB + D1 / 2)               # beyond bend line 2 but still flat during bend 1


@pytest.mark.parametrize("deg", [180, 120, 90])
def test_bend_line_point(deg):
    p, r = B.follow_pose(0, D(deg), 0.05)
    y_axis = (r[0][1], r[1][1], r[2][1])
    q = B.bend_line_point(D(deg))
    lam = (q[1] - p[1]) / y_axis[1]
    close(p[2] + lam * y_axis[2], q[2])


# ------------------------------------------------------------------ folded sheet
def test_flat_sheet_panels():
    c = (D0 - D1) / 2                                   # material y of the web centre (sheet origin)
    for i, y in enumerate((-W / 2 + D0 / 2 - c, 0.0, W / 2 - D1 / 2 - c)):
        pos, r = B.panel_pose(i, [0, 0])
        assert pos == pytest.approx((0.0, y, 0.0))
    assert B.sheet_point(2, L.SHEET_L / 2, W / 2, T / 2, [0, 0]) == pytest.approx((L.SHEET_L / 2, W / 2 - c, T / 2))


@pytest.mark.parametrize("th", [30, 90])
def test_sheet_symmetry(part, th):
    """U: mirror (x, -y, z). Z: half turn about x, (x, -y, -z). Flange 0 always towards +z, flange 2 by its dir."""
    a = [D(th), D(th)]
    p0 = B.sheet_point(0, 0.1, -L.SHEET_W / 2, 0.0, a)
    p2 = B.sheet_point(2, 0.1, L.SHEET_W / 2, 0.0, a)
    side = {"U": 1, "Z": -1}[part]
    assert p0 == pytest.approx((p2[0], -p2[1], side * p2[2]))
    assert p0[2] > 0.0 and side * p2[2] > 0.0


def test_outer_dimensions(part):
    f = B.flat_pattern()
    a = [D(90), D(90)]
    d0, d1 = f["dirs"]
    assert f["dirs"] == {"U": [1, 1], "Z": [1, -1]}[part]
    tip0 = B.sheet_point(0, 0.0, -L.SHEET_W / 2, -d0 * T / 2, a)     # outer face, free edge
    tip2 = B.sheet_point(2, 0.0, L.SHEET_W / 2, -d1 * T / 2, a)
    close(tip2[1] - tip0[1], f["web_outer"])
    close(d1 * tip2[2] + T / 2, f["flange_outer"][1])
    # overall height of the section, from every face of every panel
    edges = B.panel_edges()
    zs = [B.sheet_point(i, 0.0, y, z, a)[2] for i, ys in ((0, edges[0:2]), (1, (-0.05, 0.05)), (2, edges[2:4]))
          for y in ys for z in (-T / 2, T / 2) if i == 1 or y in (edges[0], edges[3])]
    close(max(zs) - min(zs), f["height_outer"])
    close(f["height_outer"], f["flange_outer"][0] if part == "U" else sum(f["flange_outer"]) - T)


@pytest.mark.parametrize("k", [0, 1])
@pytest.mark.parametrize("deg", [180, 140, 100, 90])
def test_sheet_pose_on_press_matches_press_section(k, deg):
    """Both legs of the posed BentSheet lie where the press model puts them (PROTO kinematics = follow model)."""
    a = D(deg)
    prev = (0.0, 0.0) if k == 0 else (D(90), 0.0)
    pos, r, angles = B.sheet_pose_on_press(k, a, prev)
    lines = B.bend_lines()
    half = L.SHEET_W / 2
    web = (lines[1] - lines[0]) / 2

    def world(i, y_m, z):
        x_press = 0.0
        return add(pos, B.mat_vec(r, B.sheet_point(i, x_press, y_m, z, angles)))

    up = B.sheet_face_up(k) * T / 2

    flange = 0 if k == 0 else 2            # panel on the backgauge side
    sign = -1 if k == 0 else 1             # material y direction of that panel
    s = 0.8 * (D0 if k == 0 else D1)
    got = world(flange, sign * (lines[1] - half) + sign * s, up)
    assert got == pytest.approx(B.press_point(a, s, T, side=1), abs=1e-9)
    s = 0.03
    got = world(1, sign * (web - s), up)
    assert got == pytest.approx(B.follow_pose(k, a, s)[0], abs=1e-9)


def test_axis_angle_roundtrip():
    for r in (B.rot_x(0), B.rot_z(PI), B.mat_mul(B.rot_x(-D(45)), B.rot_z(PI)), B.rot_x(D(100))):
        x, y, z, a = B.axis_angle(r)
        c, s = math.cos(a), math.sin(a)
        n = (x, y, z)
        for v in ((1, 0, 0), (0, 1, 0), (0, 0, 1)):
            cross = (n[1] * v[2] - n[2] * v[1], n[2] * v[0] - n[0] * v[2], n[0] * v[1] - n[1] * v[0])
            dot = sum(i * j for i, j in zip(n, v))
            rv = tuple(c * v[i] + s * cross[i] + (1 - c) * dot * n[i] for i in range(3))
            assert rv == pytest.approx(B.mat_vec(r, v), abs=1e-9)


def test_proto_defaults_match_layout_and_bending(monkeypatch):
    """The PROTO cannot import Python: check that its default values (those of the U) did not drift."""
    monkeypatch.setattr(L, "BENDS", L.PARTS["U"])
    monkeypatch.setattr(L, "SHEET_W", L.PART_BLANK_W["U"])
    text = open(os.path.join(ROOT, "protos", "BentSheet.proto"), encoding="utf-8").read()

    def default(name):
        m = re.search(r"field\s+\w+\s+%s\s+(\[[^\]]*\]|[-\d.]+)" % name, text)
        return [float(v) for v in re.findall(r"-?\d+(?:\.\d+)?", m.group(1))]

    assert default("length") == [L.SHEET_L]
    assert default("width") == [L.SHEET_W]
    assert default("thickness") == [L.SHEET_T]
    assert default("bends") == pytest.approx(B.bend_lines())
    assert not re.search(r"field\s+\w+\s+bendAngles", text)   # the fold is driven by foldShift / foldStep
    assert default("arcSegments") == [B.ARC_SEGMENTS]
    for j in (0, 1):
        assert re.search(r"field\s+SFVec3f\s+foldShift%d\s+0 0 0\s" % j, text)
        assert re.search(r"field\s+SFRotation\s+foldStep%d\s+1 0 0 0" % j, text)
    assert default("bendDirs") == [1.0, 1.0]
    assert default("insideRadius") == pytest.approx([B.inside_radius()])
    assert default("kFactor") == [B.K_FACTOR]


# ------------------------------------------------------------------ bend direction
def test_press_sheet_rotation(part):
    yaw0 = B.rot_z(PI)
    flip = ((-1, 0, 0), (0, 1, 0), (0, 0, -1))           # turned over about the sheet y axis
    want = [yaw0, B.rot_z(0.0) if part == "U" else flip]
    for k in (0, 1):
        got = B.press_sheet_rotation(k)
        assert all(got[i] == pytest.approx(want[k][i], abs=1e-12) for i in range(3))
        assert B.sheet_face_up(k) == (1 if part == "U" or k == 0 else -1)
        assert got[2][2] == pytest.approx(B.sheet_face_up(k))
        # the flange being bent is on the backgauge side (+y world)
        tip = B.sheet_point(0 if k == 0 else 2, 0.0, (-1 if k == 0 else 1) * W / 2, 0.0, [0, 0])
        assert B.mat_vec(got, tip)[1] > 0


@pytest.mark.parametrize("deg", [180, 135, 90])
def test_first_flange_during_bend_2(part, deg):
    """U: flange 0 stands up on the held leg. Z: turned over, it hangs under the web, below the die when flat."""
    pos, r, angles = B.sheet_pose_on_press(1, D(deg), (D(90), 0.0))
    tip = add(pos, B.mat_vec(r, B.sheet_point(0, 0.0, -W / 2, 0.0, angles)))
    flat_web = add(pos, B.mat_vec(r, (0.0, 0.0, 0.0)))
    normal = (r[0][2] * B.sheet_face_up(1), r[1][2] * B.sheet_face_up(1), r[2][2] * B.sheet_face_up(1))
    height = sum((t - c) * n for t, c, n in zip(tip, flat_web, normal))     # above the web, along the upward normal
    close(height, (1 if part == "U" else -1) * (B.flat_pattern()["flange_outer"][0] - T / 2))
    assert tip[1] < L.PRESS_BEND_Y                                              # robot side
    if deg == 180 and part == "Z":
        assert tip[2] < L.DIE_TOP_Z - 0.05
        close(L.PRESS_BEND_Y - tip[1], WEB - B.bend_allowance(D(90)) / 2 + B.inside_radius() + T / 2)


def test_explicit_dirs_override_the_part():
    a = [D(90), D(90)]
    assert B.sheet_point(2, 0.0, W / 2, 0.0, a, dirs=[1, 1])[2] > 0 > B.sheet_point(2, 0.0, W / 2, 0.0, a, dirs=[1, -1])[2]


def test_part_selected_by_environment(part):
    code = ("import sys; sys.path.insert(0, sys.argv[1]); import bending; "
            "print(bending.bend_dirs(), bending.flat_pattern()['width'], bending.panel_edges()[-1])")
    out = subprocess.run([sys.executable, "-B", "-c", code, os.path.join(ROOT, "controllers", "common")],
                         env=dict(os.environ, BENDING_PART=part), capture_output=True, text=True, check=True)
    width = L.PART_BLANK_W[part]
    assert out.stdout.strip() == "%s %s %s" % ({"U": [1, 1], "Z": [1, -1]}[part], width, width / 2)


def test_part_switch_keeps_edges_and_lines_consistent(part):
    """The panel boundaries follow the current blank width (no value frozen at import)."""
    edges = B.panel_edges()
    close(edges[0], -L.PART_BLANK_W[part] / 2)
    close(edges[-1], L.PART_BLANK_W[part] / 2)
    close(edges[1] - edges[0], D0)
    close(edges[3] - edges[2], D1)
    close(edges[2] - edges[1], L.PART_BLANK_W[part] - D0 - D1)
    close(B.flat_pattern()["web_outer"], edges[2] - edges[1] - B.flat_pattern()["bend_allowance"][0]
          + 2 * B.flat_pattern()["setback"][0])



# ------------------------------------------------------------------ driving the fold (no node regeneration)
FOLDS = [(0, 0), (0.3, 0.1), (D(90), D(90)), (D(90.9), D(75)), (1.75, 1.75), (3.0, 0.01)]


@pytest.mark.parametrize("theta", FOLDS)
def test_fold_pose_equals_closed_form(theta):
    """The chain of nodes of BentSheet.proto, composed from fold_values, gives the panel_transform poses."""
    for i in range(3):
        (p1, r1), (p2, r2) = B.fold_pose(i, theta), B.panel_pose(i, theta)
        assert p1 == pytest.approx(p2, abs=1e-12)
        for a, b in zip(r1, r2):
            assert a == pytest.approx(b, abs=1e-12)


def test_fold_values_flat_is_identity():
    for shift, rotation in B.fold_values([0.0, 0.0]):
        assert shift == (0.0, 0.0, 0.0)
        assert rotation == (1.0, 0.0, 0.0, 0.0)


@pytest.mark.parametrize("theta", FOLDS)
def test_fold_values_signs_and_clamp(theta):
    n = len(theta)
    dirs = B.bend_dirs()
    for j, (shift, rotation) in enumerate(B.fold_values(theta)):
        step = -1 if j == 0 else 1                           # panel 0 is towards -y of the web, panel 2 towards +y
        assert rotation[3] == pytest.approx(step * dirs[j] * theta[j] / B.ARC_SEGMENTS)
        assert shift[1] == pytest.approx(-step * B.bend_allowance(theta[j]) / 2)
        assert shift[0] == shift[2] == 0.0
    big = B.fold_values([4.0] * n)[0][1][3] * B.ARC_SEGMENTS
    assert abs(big) == pytest.approx(B.MAX_BEND_ANGLE)
    assert abs(B.fold_values([-1.0] * n)[0][1][3]) == 0.0    # no negative bend


@pytest.mark.parametrize("theta", FOLDS)
def test_arc_boxes_join_the_flat_zones(theta):
    """First box of the radius at the tangent point of the parent flat zone, last one at that of the child; all the
    boxes at the mid-thickness radius from their pivot, the chain being a regular polygon of that circle."""
    edges = B.panel_edges()
    rm = B.inside_radius() + T / 2
    dirs = B.bend_dirs()
    for j, (parent, child, sgn) in enumerate(((1, 0, -1), (1, 2, 1))):
        ba = B.bend_allowance(theta[j])
        d = dirs[j]
        centres = []
        for k in range(B.ARC_SEGMENTS + 1):
            pos, r = B.fold_ring_pose(j, k, theta)
            centres.append(tuple(a + b for a, b in zip(pos, B.mat_vec(r, (0.0, 0.0, -d * rm)))))
            assert dist(centres[-1], pos) == pytest.approx(rm, abs=1e-12)
        for k, (panel, y) in ((0, (parent, edges[j + 1] - sgn * ba / 2)), (B.ARC_SEGMENTS, (child, edges[j + 1] + sgn * ba / 2))):
            assert centres[k] == pytest.approx(B.sheet_point(panel, 0.0, y, 0.0, theta), abs=1e-12)
        chords = [dist(a, b) for a, b in zip(centres, centres[1:])]
        assert max(chords) - min(chords) < 1e-12
        assert max(chords) == pytest.approx(2 * rm * math.sin(theta[j] / (2 * B.ARC_SEGMENTS)), abs=1e-12)


def test_proto_boxes_cover_every_angle():
    """BentSheet.proto sizes: flat zone boxes for the largest bend allowance, sliding boxes of half that length."""
    text = open(os.path.join(ROOT, "protos", "BentSheet.proto"), encoding="utf-8").read()
    theta_max = float(re.search(r"maxBendAngle\s+([\d.]+)", text).group(1))
    ri, k = B.inside_radius(), B.K_FACTOR
    ba_max = theta_max * (ri + k * T)
    ext = ba_max / 2 + 0.0005
    rm = ri + T / 2
    chord = 2 * rm * math.sin(theta_max / (2 * B.ARC_SEGMENTS)) * 1.05 + 0.0002
    for deg in range(0, 101, 5):
        theta = D(deg)
        assert (ba_max - B.bend_allowance(theta)) / 2 <= ext                  # no gap between box and sliding box
        assert 2 * rm * math.sin(theta / (2 * B.ARC_SEGMENTS)) <= chord      # no gap between two boxes of the chain
    assert theta_max >= D(95)                 # covers the loaded angle of a 90 deg bend (peak ~91 deg) and the tests


@pytest.mark.parametrize("deg", [0, 1, 5, 20, 45, 70, 90, 91, 100])
def test_drawn_boxes_cover_the_whole_sheet(deg):
    """Union of the boxes of BentSheet.proto (flat zones, sliding boxes, chain of the radius) against points of both
    faces and of the neutral fibre along the true bent profile, flat zone to flat zone: nothing is left uncovered
    (0.05 mm: the chain is a polygon of the circle, whose sagitta at 100 deg is 0.03 mm)."""
    ri, k = B.inside_radius(), B.K_FACTOR
    rm = ri + T / 2
    theta_max = 1.75                      # field maxBendAngle (default), checked against the PROTO below
    assert re.search(r"maxBendAngle\s+%s\s" % theta_max, open(os.path.join(ROOT, "protos", "BentSheet.proto")).read())
    ba_max = theta_max * (ri + k * T)
    ext = ba_max / 2 + 0.0005
    chord = 2 * rm * math.sin(theta_max / (2 * B.ARC_SEGMENTS)) * 1.05 + 0.0002
    edges, dirs = B.panel_edges(), B.bend_dirs()
    theta = [D(deg)] * 2
    half_x = L.SHEET_L / 2
    boxes = []                                    # (position, R, centre in the node frame, half sizes)
    for i in range(3):
        y0 = edges[i] + (ba_max / 2 if i > 0 else 0)
        y1 = edges[i + 1] - (ba_max / 2 if i < 2 else 0)
        pos, r = B.panel_pose(i, theta)
        boxes.append((pos, r, (0, (y0 + y1) / 2 - (edges[i] + edges[i + 1]) / 2, 0), (half_x, (y1 - y0) / 2, T / 2)))
    for j, step in ((0, -1), (1, 1)):
        d = dirs[j]
        for n in range(B.ARC_SEGMENTS + 1):
            pos, r = B.fold_ring_pose(j, n, theta)
            boxes.append((pos, r, (0, 0, -d * rm), (half_x, chord / 2, T / 2)))
        pos, r = B.fold_ring_pose(j, 0, theta)
        boxes.append((pos, r, (0, -step * ext / 2, -d * rm), (half_x, ext / 2, T / 2)))
        pos, r = B.fold_ring_pose(j, B.ARC_SEGMENTS, theta)
        boxes.append((pos, r, (0, step * ext / 2, -d * rm), (half_x, ext / 2, T / 2)))

    def covered(pt):
        for pos, r, centre, half in boxes:
            loc = B.mat_vec([[r[b][a] for b in range(3)] for a in range(3)], tuple(p - q for p, q in zip(pt, pos)))
            if all(abs(v - c) <= h + 5e-5 for v, c, h in zip(loc, centre, half)):
                return True
        return False

    for j, (parent, child, step) in enumerate(((1, 0, -1), (1, 2, 1))):
        d, ba = dirs[j], B.bend_allowance(theta[j])
        pos0, r0 = B.fold_ring_pose(j, 0, theta)
        for off in (-T / 2 * 0.999, 0.0, T / 2 * 0.999):
            for s in range(51):
                for panel, y in ((parent, edges[j + 1] - step * (ba / 2 + 0.01 * (1 - s / 50))),
                                 (child, edges[j + 1] + step * (ba / 2 + 0.01 * s / 50))):
                    assert covered(B.sheet_point(panel, 0.0, y, off, theta)), (deg, j, panel, s, off)
            for s in range(101):
                a, radius = theta[j] * s / 100, rm - d * off
                loc = (0.0, step * radius * math.sin(a), -d * radius * math.cos(a))
                pt = tuple(p + q for p, q in zip(pos0, B.mat_vec(r0, loc)))
                assert covered(pt), (deg, j, "arc", s, off)


class FakeField:
    def __init__(self, value):
        self.value, self.writes = value, 0

    def getSFInt32(self):
        return self.value

    getSFFloat = getSFInt32
    getSFRotation = getSFInt32
    getSFVec3f = getSFInt32

    def getCount(self):
        return len(self.value)

    def getMFInt32(self, i):
        return self.value[i]

    def setSFRotation(self, v):
        self.value, self.writes = list(v), self.writes + 1

    setSFVec3f = setSFRotation


class FakeSheet:
    ids = iter(range(1000, 2000))

    def __init__(self):
        self.id = next(self.ids)
        self.fields = {"bends": FakeField([0.06, 0.24]), "arcSegments": FakeField(B.ARC_SEGMENTS),
                       "thickness": FakeField(T), "insideRadius": FakeField(B.inside_radius()),
                       "kFactor": FakeField(B.K_FACTOR), "bendDirs": FakeField(B.bend_dirs())}
        for j in (0, 1):
            self.fields["foldShift%d" % j] = FakeField([0.0, 0.0, 0.0])
            self.fields["foldStep%d" % j] = FakeField([1.0, 0.0, 0.0, 0.0])

    def getId(self):
        return self.id

    def getField(self, name):
        return self.fields[name]


def test_set_sheet_fold_writes_only_what_changes():
    sheet = FakeSheet()
    assert B.set_sheet_fold(sheet, [D(30), 0.0]) == [0, 1]       # first call writes everything
    assert B.set_sheet_fold(sheet, [D(30), 0.0]) == []
    assert B.set_sheet_fold(sheet, [D(30), D(10)]) == [1]
    assert sheet.fields["foldStep0"].writes == 1 and sheet.fields["foldStep1"].writes == 2
    got = B.get_sheet_fold(sheet)
    assert got == pytest.approx([D(30), D(10)], abs=1e-12)
    for j, theta in enumerate((D(30), D(10))):
        shift, rotation = B.fold_values([D(30), D(10)])[j]
        assert sheet.fields["foldShift%d" % j].value == list(shift)
        assert sheet.fields["foldStep%d" % j].value == list(rotation)


def test_set_sheet_fold_rejects_a_wrong_number_of_angles():
    with pytest.raises(ValueError):
        B.set_sheet_fold(FakeSheet(), [0.1])
