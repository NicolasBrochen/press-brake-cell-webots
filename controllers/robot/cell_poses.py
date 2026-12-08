"""Grip points, station poses and robot job steps of the press-brake cell (pure functions, stdlib only).

The PLC can import this module to build its jobs; tools/check_reach.py verifies exactly these jobs. Every `p`/`a`/`x`
is a world pose of the gripper TCP (p position, a = suction direction, x = long side of the cup field).
Sheet poses follow bending.py: sheet frame at the centre of the web, mid-thickness, z towards the inside of the U.

Grips (docs/report_C.md explains why the sheet is held from below at the press):
    GRIP_TOP  top face, middle of the blank, long side along the bend lines, 4 channels      stack -> centring station
    GRIP_B0   from below, long side across the bend, 181 mm from bend line 0, channels BCD   bend 0
    GRIP_B1   from below, the same at bend line 1, 2 channels on the web                     bend 1 and pallet (U)
    GRIP_Z1   long side along the bend, 139 mm from bend line 1, 4 channels                  bend 1 and pallet (Z)

The centring station must be OPEN IN THE MIDDLE: four pads under the ends of the blank, the gripper passes between them.
Values marked PROVISIONAL are not in layout.py (requested in docs/requests_C.md).
"""
import math

import planner as P
from planner import K, L, bending

Z_PART = L.BENDS[1].get("dir", 1) < 0     # second bend the other way: the part is turned over between the bends

# ---------------------------------------------------------------- PROVISIONAL station data
CENTERING_TILT = (0.0, 0.0)            # PROVISIONAL (rx, ry) of the centring station; checked up to 10 deg
PAD_X, PAD_Y = 0.165, 0.065            # PROVISIONAL four support pads at (+-PAD_X, +-PAD_Y) of the station centre
PAD_SIZE = (0.05, 0.04, 0.02)          # PROVISIONAL pad size; each pad is carried from its outer side
POST_OUT = 0.045                       # PROVISIONAL post axis beyond the outer edge of its pad
PALLET_TOP = 0.144                     # Euro pallet height (EPAL 1)
PALLET_COLS = (0.22, 0.0, -0.22)       # PROVISIONAL part x offsets from PALLET
PALLET_ROWS = (0.21, -0.21)            # PROVISIONAL part y offsets from PALLET (part long side along y)
PALLET_LAYERS = 3

LIFT_OFF = 0.16                        # lift from the station: the gripper under the sheet must clear the pads
R_GRIP = 0.181                         # middle of the cup field -> held bend line, grips from below

FP = bending.flat_pattern()
FOLDED = (math.pi / 2, math.pi / 2)
PART_HEIGHT = bending.sheet_point(0, 0.0, bending.panel_edges()[0], 0.0, FOLDED)[2] + L.SHEET_T / 2    # outer height
LINE0, LINE1 = bending.panel_edges()[1], bending.panel_edges()[2]                 # sheet y of the two bend lines

# ---------------------------------------------------------------- grips (pose of the TCP in the sheet frame)
GRIP_TOP = K.pose((0.0, 0.0, L.SHEET_T / 2), (0, 0, -1), (1, 0, 0))
GRIP_B0 = K.pose((0.0, LINE0 + R_GRIP, -L.SHEET_T / 2), (0, 0, 1), (0, -1, 0))
GRIP_B1 = K.pose((0.0, LINE1 - R_GRIP, -L.SHEET_T / 2), (0, 0, 1), (0, 1, 0))

# ---- Z profile only. At bend 1 the part lies upside down and the first flange hangs below the web, on the robot side. The
# gripper holds the web FROM BELOW with its long side ALONG the bend line, all 16 cups on the web; the same grip is taken
# from above on the centring station, where that flange still stands up. Room needed: the in-line wrist hangs right under
# the grip, so the cup field must be at least 171 mm from the bend line (wrist 2 against the press table, which comes
# 108 mm forward), and its 184 mm short side must still stop before the flange: the web has to be at least about 267 mm.
Z_FLANGE_GAP = 0.006                   # between the gripper and the hanging flange
R_GRIP_Z = min(LINE1 - LINE0 - 0.092 - Z_FLANGE_GAP, 0.181)                # middle of the cup field -> bend line 1
GRIP_Z1 = K.pose((0.0, LINE1 - R_GRIP_Z, L.SHEET_T / 2), (0, 0, -1), (-1, 0, 0))

if Z_PART:
    PALLET_LAYERS = 3                                         # two columns, set from the part width below
    GRIPS = (GRIP_B0, GRIP_Z1)                                # grip used at bend 0 / bend 1
    FINAL_GRIP = GRIP_Z1
    ALL_GRIPS = (GRIP_TOP, GRIP_B0, GRIP_Z1)
    CHANNELS_AT = {"top": "ABCD", 0: "BCD", 1: "ABCD"}
else:
    GRIPS = (GRIP_B0, GRIP_B1)
    FINAL_GRIP = GRIP_B1
    ALL_GRIPS = (GRIP_TOP, GRIP_B0, GRIP_B1)
    CHANNELS_AT = {"top": "ABCD", 0: "BCD", 1: "CD"}          # channels sealing with each grip (checked offline)


def tcp_on(sheet_T, grip):
    return K.mat_mul(sheet_T, grip)


def sheet_from_tcp(tcp_T, grip):
    return K.mat_mul(tcp_T, K.inv(grip))


def _T(p, yaw=0.0, tilt=(0.0, 0.0)):
    return K.chain(K.tr(*p), K.rot((1, 0, 0), tilt[0]), K.rot((0, 1, 0), tilt[1]), K.rot((0, 0, 1), yaw))


# ---------------------------------------------------------------- sheet poses at the stations
STACK_YAW = math.pi
STATION = (L.CENTERING[0], L.CENTERING[1], L.CENTERING[2], math.pi / 2)   # x, y, top of the pads, yaw
# sheet yaw on the station (in the station frame): before bend 0, before bend 1 (the wide Z blank grazes the forearm at 0)
STATION_FLIP = (math.pi, math.pi) if Z_PART else (math.pi, 0.0)


def stack_sheet(n=0):
    """Blank lying on the stack with `n` blanks under it."""
    return _T((L.STACK[0], L.STACK[1], L.STACK[2] + (n + 0.5) * L.SHEET_T), STACK_YAW)


def station_frame(tilt=CENTERING_TILT):
    """Frame of the centring station: pads in its xy plane, the sheet x axis along its x (STATION_FLIP apart)."""
    x, y, z, yaw = STATION
    return K.mat_mul(_T((x, y, z), yaw), K.mat_mul(K.rot((1, 0, 0), tilt[0]), K.rot((0, 1, 0), tilt[1])))


def station_sheet(k=0, tilt=CENTERING_TILT):
    """Sheet resting on the pads of the centring station, before bend k."""
    return K.chain(station_frame(tilt), K.tr(0, 0, L.SHEET_T / 2), K.rot((0, 0, 1), STATION_FLIP[k]))


def press_sheet(bend_k, angle=math.pi):
    previous = (0.0, 0.0) if bend_k == 0 else (math.pi / 2, 0.0)
    t, R, _ = bending.sheet_pose_on_press(bend_k, angle, previous)
    return [list(R[i]) + [t[i]] for i in range(3)] + [[0, 0, 0, 1]]


def pallet_slot(i):
    """(column, row, layer) of the i-th finished part: whole layers first."""
    per_layer = len(PALLET_COLS) * len(PALLET_ROWS)
    layer, rest = divmod(i % (per_layer * PALLET_LAYERS), per_layer)
    col, row = divmod(rest, len(PALLET_ROWS))
    return col, row, layer


def _z_rest():
    """(rotation about world y, depth of the contacts below the sheet origin) of a Z put down with flange 0 up: it stands
    on the free edge of flange 1 (hanging) and on the corner of flange 0 (web slightly tilted)."""
    edge = bending.sheet_point(2, 0.0, bending.panel_edges()[-1], 0.0, FOLDED)        # free edge of flange 1
    corner = (0.0, LINE0, -L.SHEET_T / 2)
    tilt = -math.atan2(corner[2] - edge[2], edge[1] - corner[1])
    depth = edge[1] * math.sin(tilt) - edge[2] * math.cos(tilt)                       # the same for both contacts
    return tilt, depth


def pallet_sheet(i=0):
    """Finished part on the pallet, sheet x = along y. The U stands on its flanges (sheet z down, web on top). The Z keeps
    flange 0 up and stands on the free edge of flange 1 and the corner of flange 0; each Z of an upper layer is nested in
    the one below (one thickness above the web and one along it, flanges side by side)."""
    col, row, layer = pallet_slot(i)
    x, y = L.PALLET[0] + PALLET_COLS[col], L.PALLET[1] + PALLET_ROWS[row]
    if not Z_PART:
        z = PALLET_TOP + (layer + 1) * PART_HEIGHT - L.SHEET_T / 2
        return K.mat_mul(K.tr(x, y, z), [[0, 1, 0, 0], [1, 0, 0, 0], [0, 0, -1, 0], [0, 0, 0, 1]])
    tilt, depth = _z_rest()
    nest = layer * (L.SHEET_T + 0.0002)
    flat = [[0, 1, 0, 0], [-1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]                  # sheet x = -Y, y = +X, z = up
    return K.chain(K.tr(x, y, PALLET_TOP + depth + L.SHEET_T / 2), K.rot((0, 1, 0), tilt), flat, K.tr(0, nest, nest))


def _z_columns():
    """Two pallet columns side by side, from the width of the Z lying on its rest (10 mm between the parts)."""
    tilt = _z_rest()[0]
    edges = bending.panel_edges()
    points = [bending.sheet_point(0, 0.0, edges[0], 0.0, FOLDED), bending.sheet_point(2, 0.0, edges[-1], 0.0, FOLDED),
              (0.0, LINE0, 0.0), (0.0, LINE1, 0.0)]
    xs = [p[1] * math.cos(tilt) + p[2] * math.sin(tilt) for p in points]
    half, middle = (max(xs) - min(xs)) / 2 + 0.005, (max(xs) + min(xs)) / 2
    return (round(half - middle, 3), round(-half - middle, 3))


if Z_PART:
    PALLET_COLS = _z_columns()


def follow_end_tcp(bend_k):
    """TCP pose at the end of the follow step (part released at its final 90 deg)."""
    return K.mat_mul(P.leg_motion(bend_k, math.pi / 2), tcp_on(press_sheet(bend_k), GRIPS[bend_k]))


# ---------------------------------------------------------------- reference postures (select the IK branch)
# (shoulder, elbow, wrist) configuration and reference joint values (q2..q6) used to pick the 2 pi turn of each joint.
# Chosen with the clearance checks of tools/check_reach.py.
POSTURES = {
    "top": ((1, 1, 1), (-0.8, 1.45, 1.0, 1.57, 0.5)),            # gripper above: stack, set-down on the station
    "under": ((1, 1, 1), (-0.8, 2.2, -3.05, 1.57, -0.6)),        # gripper below the sheet: station and press
    "pallet": ((1, 1, 1), (-0.3, 1.3, 0.55, 1.57, 1.0)),         # part turned over, gripper above
}


def _pan(T):
    """Rough shoulder pan angle facing the point, unwrapped with the cut behind the robot (-y): the arm then travels
    between the stations through the front, never across the +-pi seam."""
    p = P.to_base(T)
    a = math.atan2(p[1][3], p[0][3])
    return a + 2 * math.pi if a < -math.pi / 2 else a


# ---------------------------------------------------------------- steps
def _step(kind, T, **kw):
    st = {"t": kind, "p": [round(T[i][3], 5) for i in range(3)], "a": [round(T[i][2], 6) for i in range(3)],
          "x": [round(T[i][0], 6) for i in range(3)]}
    st.update(kw)
    return st


def joint(T, posture="top", **kw):
    conf, ref = POSTURES[posture]
    pan = _pan(T) - (math.pi if conf[0] < 0 else 0.0)          # shoulder -1: the arm reaches backwards over itself
    return _step("joint", T, conf=list(conf), seed=[round(pan, 4)] + list(ref), **kw)


def lin(T, v=0.25):
    return _step("lin", T, v=v)


def up(T, dz=0.0, dx=0.0, dy=0.0):
    out = [row[:] for row in T]
    out[0][3] += dx
    out[1][3] += dy
    out[2][3] += dz
    return out


def along_suction(T, d):
    """Pose moved by d along the suction direction (negative = back off from the sheet)."""
    return K.mat_mul(T, K.tr(0, 0, d))


def vac_on(key, sheet="SHEET"):
    """`sheet` is the DEF of the BentSheet node to attach."""
    return {"t": "vac_on", "sheet": sheet, "channels": CHANNELS_AT[key]}


HOME_TCP = K.pose((0.0, 0.62, 1.25), (0, 0, -1), (-1, 0, 0))
HOME_SEED = [1.2, -1.5, 1.8, 1.3, 1.57, -0.4]
Q_HOME = [round(v, 4) for v in P.solve(HOME_TCP, HOME_SEED)]


def home():
    return {"t": "home"}


# waypoints (TCP poses: p, suction, long side, posture) found with the clearance checks
VIAS = {"z_press0": [((-0.65, 0.25, 1.35), (0, 0, 1), (-1, 0, 0), "under")],     # Z: station -> press, bend 0
        "z_turn": [((-0.60, 0.25, 1.40), (0, 0, 1), (-1, 0, 0), "pallet")],    # Z: from the station to the press
        "to_station": [((-0.65, 0.60, 1.35), (0, 0, 1), (0, 1, 0), "under")],       # from the press, high
        "to_pallet": [((0.30, 0.55, 1.35), (0, 1, 0), (1, 0, 0), "pallet")]}        # half way through the turn over
TURN_Q4 = -2.4          # wrist 1 unfolded: the long gripper then clears the arm for any wrist 3 angle
UNDER_Q4 = -2.1         # same idea on the way under the parked blank
UNDER_DEPTH = 0.07 if Z_PART else 0.10      # end of that way, below the grip (the wide Z blank asks for less)


def _vias(name, **kw):
    return [joint(K.pose(p, a, x), posture, **kw) for p, a, x, posture in VIAS[name]]


# ---------------------------------------------------------------- jobs (one part, in order)
def _under_path(u, c):
    """Waypoints between "above" and "under" a part lying on the station, u = grip from below, c = grip from above at the
    middle of the part: aside towards the robot, wrist turned over there, then under the part with wrist 1 unfolded (the
    long gripper clears both the arm and the part)."""
    ref = joint(along_suction(u, -UNDER_DEPTH), "under")
    q = P.solve(up(u, -0.18, dx=0.20, dy=-0.12), ref["seed"], conf=ref["conf"])
    below = {"t": "joint", "q": [round(v, 4) for v in q[:3] + [UNDER_Q4] + q[4:]]}
    return [joint(up(c, 0.18, dx=0.45, dy=0.15)), below, ref]


def job_load(n_under=0, tilt=CENTERING_TILT, sheet="SHEET"):
    """Stack -> centring station (release, let the part settle against the stops), then take it from below."""
    s, c = tcp_on(stack_sheet(n_under), GRIP_TOP), tcp_on(station_sheet(0, tilt), GRIP_TOP)
    u = tcp_on(station_sheet(0, tilt), GRIP_B0)
    return ([joint(up(s, 0.15)), lin(s, 0.15), vac_on("top", sheet), lin(up(s, 0.20), 0.3),
             joint(up(c, 0.15)), lin(c, 0.15), {"t": "vac_off"}, lin(up(c, 0.12), 0.1),
             {"t": "req", "what": "centred"}]
            + _under_path(u, c)
            + [lin(along_suction(u, -0.02), 0.15), lin(u, 0.05),
               vac_on(0, sheet), lin(up(u, LIFT_OFF), 0.15)])


def job_present(bend_k):
    """Bring the part against the backgauge; ends with evt "at_press" and the follow step (waits for the ram)."""
    T = tcp_on(press_sheet(bend_k), GRIPS[bend_k])
    # Z: the wide blank needs a waypoint to bend 0; for bend 1 it was taken from above and is turned over on the way
    via = ("z_press0", "z_turn")[bend_k] if Z_PART else None
    return ((_vias(via) if via else [])
            + [joint(up(T, 0.06, dy=-0.18), "under"), lin(up(T, 0.03, dy=-0.03), 0.2), lin(up(T, 0.012), 0.05),
               lin(T, 0.03), {"t": "evt", "name": "at_press", "bend": bend_k}, {"t": "follow", "bend": bend_k}])


def job_retract(bend_k):
    """After the ram is up: lift the bend out of the die, level the part, slide it out LOW and only then lift: the ram
    only opens by RAM_OPEN and the flange just bent stands behind the punch."""
    T, flat = follow_end_tcp(bend_k), tcp_on(press_sheet(bend_k), GRIPS[bend_k])
    back = -0.18 if bend_k == 0 else -0.24             # after bend 1 the finished U must clear the press to turn over
    return [lin(up(T, 0.012), 0.05), lin(up(flat, 0.022, dy=-0.07), 0.12), lin(up(flat, 0.09, dy=back), 0.2)]


def job_regrip(sheet="SHEET"):
    """After bend 0: set the part on the station, move the gripper under it to the grip of bend 1."""
    parked = station_sheet(1)
    a, b = tcp_on(parked, GRIP_B0), tcp_on(parked, GRIP_B1)
    # the gripper turns half a turn well below the pads, in joint space with wrist 1 unfolded
    ref = joint(up(b, -0.09), "under")
    turn = []
    for T in (a, b):
        q = P.solve(up(T, -0.09), ref["seed"], conf=ref["conf"])
        turn.append({"t": "joint", "q": [round(v, 4) for v in q[:3] + [TURN_Q4] + q[4:]]})
    return (_vias("to_station")
            + [joint(up(a, 0.30), "under"), lin(a, 0.1), {"t": "vac_off"}, lin(up(a, -0.09), 0.1)]
            + turn
            + [ref, lin(along_suction(b, -0.02), 0.15), lin(b, 0.05), vac_on(1, sheet), lin(up(b, LIFT_OFF), 0.15)])


def job_regrip_z(sheet="SHEET"):
    """Z, after bend 0: set the part on the station (flange standing up), come out from under it and take the web from
    above."""
    parked = station_sheet(1)
    a, w = tcp_on(parked, GRIP_B0), tcp_on(parked, GRIP_Z1)
    # out from under the part by the way job_load goes in (the part lies the same way round), backwards
    out = _under_path(a, tcp_on(parked, GRIP_TOP))[::-1]
    return (_vias("to_station")
            + [joint(up(a, 0.30), "under"), lin(a, 0.1), {"t": "vac_off"}, lin(along_suction(a, -UNDER_DEPTH), 0.1)]
            + out[1:]
            + [joint(up(w, 0.15), "top"), lin(w, 0.08), vac_on(1, sheet), lin(up(w, 0.20), 0.2)])


def job_deposit(i=0):
    """Put the finished part on the pallet: the U is turned upside down on the way (gripper above)."""
    T = tcp_on(pallet_sheet(i), FINAL_GRIP)
    return (_vias("to_pallet")
            + [joint(up(T, 0.25), "pallet"), lin(up(T, 0.04), 0.25), lin(T, 0.05), {"t": "vac_off"},
               lin(up(T, 0.20), 0.2), home()])


def cycle(i=0, n_under=0, sheet="SHEET"):
    """All jobs of one part, as (name, steps): pallet slot `i`, `n_under` blanks under it on the stack, `sheet` = its
    DEF. Between "present k" and "retract k" the press does the bend."""
    return ([("load", job_load(n_under, sheet=sheet)),
             ("present0", job_present(0)), ("retract0", job_retract(0)),
             ("regrip", (job_regrip_z if Z_PART else job_regrip)(sheet)),
             ("present1", job_present(1)), ("retract1", job_retract(1))]
            + [("deposit", job_deposit(i))])
