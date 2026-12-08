"""Trajectory planning of the cell robot (pure functions, stdlib only): used by controllers/robot/robot.py in Webots and
by tools/check_reach.py offline, so that what is checked is what runs.

World poses are 4x4 nested lists of the vacuum-gripper TCP (see vacuum_gripper.py). Moves:
    JointMove   quintic in joint space, duration from the joint speed and acceleration limits
    LinMove     straight TCP line (quintic along the path), pre-sampled with the analytic IK; the duration is stretched
                when a joint would exceed its speed limit; a configuration jump is a planning error
    FollowMotion  rigid motion of the held leg of the sheet during a bend (bending.follow_pose)
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "common"))

import bending                                           # noqa: E402  (agent B)
import layout as L                                       # noqa: E402
import ur20_kin as K                                     # noqa: E402
from vacuum_gripper import CHANNELS, CUP_D, TCP_MATRIX   # noqa: E402

SPEED_MARGIN = 0.9           # fraction of the joint speed limits used by the planner
JOINT_ACC = 4.0              # rad/s2, peak joint acceleration of a joint move
LIN_ROT_SPEED = 1.5          # rad/s, peak TCP rotation speed of a linear move
LIN_SAMPLES = 60
JUMP_LIMIT = 0.5             # rad between two samples of a linear move = configuration change
QUINTIC_PEAK_V, QUINTIC_PEAK_A = 1.875, 5.7735


class PlanError(Exception):
    pass


def quintic(s):
    s = max(0.0, min(1.0, s))
    return s * s * s * (10 - 15 * s + 6 * s * s)


def quintic_d(s):
    s = max(0.0, min(1.0, s))
    return 30 * s * s * (1 - s) * (1 - s)


# ---------------------------------------------------------------- frames
def base_pose(position=L.ROBOT_BASE, yaw=L.ROBOT_YAW):
    return K.mat_mul(K.tr(*position), K.rot((0, 0, 1), yaw))


def to_base(Tw, base=None):
    return K.mat_mul(K.inv(base or base_pose()), Tw)


def tcp_world(q, base=None):
    return K.mat_mul(base or base_pose(), K.fk(q, TCP_MATRIX))


def solve(Tw, seed, base=None, conf=None):
    """Joint vector reaching the world TCP pose, closest to `seed`; PlanError when unreachable."""
    q = K.ik(to_base(Tw, base), seed, TCP_MATRIX, conf=conf)
    if q is None:
        raise PlanError("unreachable pose p=%s" % [round(Tw[i][3], 3) for i in range(3)])
    return q


def pose_of(node):
    """World pose (4x4) of a Webots node (supervisor API)."""
    p, o = node.getPosition(), node.getOrientation()
    return [[o[0], o[1], o[2], p[0]], [o[3], o[4], o[5], p[1]], [o[6], o[7], o[8], p[2]], [0, 0, 0, 1]]


# ---------------------------------------------------------------- rotation interpolation
def axis_angle(T):
    """(axis, angle) of the rotation part of a pose or 3x3 matrix."""
    x, y, z, a = bending.axis_angle([row[:3] for row in T[:3]])
    return (x, y, z), a


def interpolate(T0, T1, s):
    """Position on the straight line, orientation by rotation about the fixed relative axis."""
    Rrel = [[sum(T1[i][k] * T0[j][k] for k in range(3)) for j in range(3)] for i in range(3)]
    axis, ang = axis_angle(Rrel)
    R = K.rot(axis, ang * s)
    out = [[sum(R[i][k] * T0[k][j] for k in range(3)) for j in range(3)]
           + [T0[i][3] + (T1[i][3] - T0[i][3]) * s] for i in range(3)]
    return out + [[0, 0, 0, 1]]


# ---------------------------------------------------------------- moves
class JointMove:
    def __init__(self, q0, q1, speed=1.0):
        self.q0, self.q1 = list(q0), list(q1)
        T = 0.3
        for j in range(6):
            d = abs(q1[j] - q0[j])
            T = max(T, QUINTIC_PEAK_V * d / (SPEED_MARGIN * K.VMAX[j] * speed),
                    math.sqrt(QUINTIC_PEAK_A * d / (JOINT_ACC * speed)))
        self.duration = T

    def q(self, t, previous=None):
        s = quintic(t / self.duration)
        return [a + (b - a) * s for a, b in zip(self.q0, self.q1)]


class LinMove:
    def __init__(self, q0, T1, v=0.25, base=None):
        self.base = base or base_pose()
        self.T0, self.T1 = tcp_world(q0, self.base), T1
        self.samples = [list(q0)]
        for i in range(1, LIN_SAMPLES + 1):
            q = solve(interpolate(self.T0, T1, i / LIN_SAMPLES), self.samples[-1], self.base)
            jump = max(abs(a - b) for a, b in zip(q, self.samples[-1]))
            if jump > JUMP_LIMIT:
                raise PlanError("configuration jump of %.2f rad at %d %% of a linear move" % (jump, 100 * i / LIN_SAMPLES))
            self.samples.append(q)
        dist = math.dist([self.T0[i][3] for i in range(3)], [T1[i][3] for i in range(3)])
        Rrel = [[sum(T1[i][k] * self.T0[j][k] for k in range(3)) for j in range(3)] for i in range(3)]
        ang = axis_angle(Rrel)[1]
        T = max(0.3, QUINTIC_PEAK_V * dist / v, QUINTIC_PEAK_V * ang / LIN_ROT_SPEED)
        for n in range(1, 200):                          # stretch for the joint speed limits
            tau = n / 200
            i = min(LIN_SAMPLES - 1, int(quintic(tau) * LIN_SAMPLES))
            for j in range(6):
                dq_ds = abs(self.samples[i + 1][j] - self.samples[i][j]) * LIN_SAMPLES
                T = max(T, dq_ds * quintic_d(tau) / (SPEED_MARGIN * K.VMAX[j]))
        self.duration = T

    def pose(self, t):
        return interpolate(self.T0, self.T1, quintic(t / self.duration))

    def q(self, t, previous=None):
        s = quintic(t / self.duration) * LIN_SAMPLES
        i = min(LIN_SAMPLES - 1, int(s))
        seed = previous or [a + (b - a) * (s - i) for a, b in zip(self.samples[i], self.samples[i + 1])]
        return solve(self.pose(t), seed, self.base)


# ---------------------------------------------------------------- sheet following
FOLLOW_REF_S = 0.05          # any flat grip distance valid for both bends: the held leg is one rigid body


def leg_motion(bend_k, angle):
    """4x4 world transform taking the held leg from flat (pi) to the interior angle `angle`."""
    def frame(a):
        p, R = bending.follow_pose(bend_k, a, FOLLOW_REF_S)
        return [list(R[i]) + [p[i]] for i in range(3)] + [[0, 0, 0, 1]]
    return K.mat_mul(frame(angle), K.inv(frame(math.pi)))


class FollowMotion:
    """TCP poses during bend `bend_k`, from the TCP pose `T0` held while the sheet lies flat on the die."""

    def __init__(self, bend_k, T0):
        if T0[1][3] > L.PRESS_BEND_Y - 0.02:
            raise PlanError("follow: the grip is not on the robot side of the bend line")
        self.k, self.T0 = bend_k, T0

    def pose(self, angle):
        return K.mat_mul(leg_motion(self.k, angle), self.T0)


# ---------------------------------------------------------------- suction check
def flat_zones(bend_angles):
    """Groups of adjacent panels lying in one plane (their bend is still flat): [(first panel, y_min, y_max)]."""
    edges = bending.panel_edges()
    zones = [[0, edges[0], edges[1]]]
    for i in range(1, len(edges) - 1):
        if bend_angles[i - 1] < 1e-3:
            zones[-1][2] = edges[i + 1]
        else:
            zones.append([i, edges[i], edges[i + 1]])
    # a bent line takes half its bend allowance out of the flat face on both sides
    for a, b in zip(zones, zones[1:]):
        half = bending.bend_allowance(bend_angles[b[0] - 1]) / 2
        a[2] -= half
        b[1] += half
    return zones


def sealed_cups(Ttcp, Tsheet, bend_angles, channel, gap=0.004, tilt=math.radians(4)):
    """Number of cups of `channel` whose whole lip lies on a flat face of the sheet (|gap| tolerance, face normal
    opposite to the suction direction within `tilt`). Ttcp / Tsheet: world poses."""
    Ts = K.mat_mul(K.inv(Tsheet), Ttcp)                  # TCP in the sheet frame
    radius = CUP_D / 2
    zones = flat_zones(bend_angles)
    count = 0
    for cx, cy in CHANNELS[channel]:
        p = [Ts[i][3] + Ts[i][0] * cx + Ts[i][1] * cy for i in range(3)]
        z_tcp = [Ts[i][2] for i in range(3)]
        for panel, y_min, y_max in zones:
            R, t = bending.panel_transform(panel, bend_angles)
            m = [sum(R[k][r] * (p[k] - t[k]) for k in range(3)) for r in range(3)]       # panel material coords
            n = [sum(R[k][r] * z_tcp[k] for k in range(3)) for r in range(3)]
            if (abs(abs(m[2]) - L.SHEET_T / 2) <= gap and -n[2] * math.copysign(1, m[2]) >= math.cos(tilt)
                    and abs(m[0]) + radius <= L.SHEET_L / 2 + 1e-4
                    and y_min - 1e-4 <= m[1] - radius and m[1] + radius <= y_max + 1e-4):
                count += 1
                break
    return count


def sealing_channels(Ttcp, Tsheet, bend_angles):
    """Channels ("ABCD" subset, as a string) whose four cups all seal on the sheet."""
    return "".join(c for c in sorted(CHANNELS)
                   if sealed_cups(Ttcp, Tsheet, bend_angles, c) == len(CHANNELS[c]))
