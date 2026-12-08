"""Rest-to-rest 1-D motion profiles with half-cosine velocity ramps (continuous velocity and acceleration).

The controller samples a profile every step and feeds the motor position setpoint. No Webots import.
"""
import math


class Move:
    """Move from p0 to p1, starting and ending at rest, peak speed <= vmax and peak acceleration <= acc.

    Ramp: v(t) = vp * (1 - cos(pi t / Ta)) / 2, then cruise at vp, then the mirrored ramp. Short moves never reach
    vmax (triangular-like profile).
    """

    def __init__(self, p0, p1, vmax, acc):
        self.p0, self.p1 = p0, p1
        d = abs(p1 - p0)
        self.sign = 1.0 if p1 >= p0 else -1.0
        vp = min(vmax, math.sqrt(2.0 * acc * d / math.pi))      # both ramps cover vp * Ta = pi vp^2 / (2 acc)
        self.vp = vp
        self.ta = math.pi * vp / (2.0 * acc)
        self.tc = (d - vp * self.ta) / vp if vp > 0 else 0.0
        self.duration = 2.0 * self.ta + self.tc

    def _ramp(self, t):
        """Distance covered t seconds after the start of the acceleration ramp."""
        return 0.5 * self.vp * (t - self.ta / math.pi * math.sin(math.pi * t / self.ta))

    def pos(self, t):
        if t >= self.duration:
            return self.p1
        if t <= 0:
            return self.p0
        if t < self.ta:
            s = self._ramp(t)
        elif t <= self.ta + self.tc:
            s = 0.5 * self.vp * self.ta + self.vp * (t - self.ta)
        else:
            s = abs(self.p1 - self.p0) - self._ramp(self.duration - t)
        return self.p0 + self.sign * s

    def vel(self, t):
        if t <= 0 or t >= self.duration:
            return 0.0
        if t < self.ta:
            v = 0.5 * self.vp * (1.0 - math.cos(math.pi * t / self.ta))
        elif t <= self.ta + self.tc:
            v = self.vp
        else:
            v = 0.5 * self.vp * (1.0 - math.cos(math.pi * (self.duration - t) / self.ta))
        return self.sign * v
