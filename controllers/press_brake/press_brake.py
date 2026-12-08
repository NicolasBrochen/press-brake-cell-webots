"""Press-brake controller: backgauge positioning and one air-bending cycle per command.

PLC -> press (channel 3):  {"cmd": "backgauge", "x": m[, "r": m]}
                           {"cmd": "bend", "k": n, "angle": rad}      angle = INTERIOR angle of the part wanted after
                           springback, pi = flat, pi/2 = square bend (convention of common/bending.py)
press -> PLC (channel 4):  {"evt": "ready"}, {"evt": "backgauge_at", "x", "r"}, {"evt": "pinched"|"bent"|"open", "k"},
                           {"evt": "error", "cmd", "msg"}
press -> all (channel 5):  every step of a bend: {"ram": punch tip above die top (m), "k": n, "phase": p, "v": m/s}
                           phase: approach, pinch, bend, hold, release, return, open (last message).
                           The ram goes back up in release/return but the part keeps its angle: listeners must use
                           bending.BendTracker (one per bend) or latch the lowest "ram" seen for that "k".

Cycle: fast approach to SHEET_T above the die -> "pinched" -> dwell -> bend at RAM_BEND -> "bent" -> dwell ->
decompression -> fast return -> "open". Every move is rest-to-rest with continuous velocity (motion.Move).
Backgauge: the finger ledge reaches over the die when x < X_CLEAR, so such a target needs r >= R_CLEAR, and a move into
(out of) that zone raises the fingers first (lowers them last). Fingers in that zone are also in the path of the punch:
r <= R_MAX_NEAR (under the open punch), no bend with x < X_CLEAR, and no move into the zone while the ram is not open.
"""
import json
import math

from controller import Robot

import press_geometry as G
from motion import Move
from press_geometry import L

import bending                          # agent B, controllers/common (path set by press_geometry)

TOL = 5e-5      # m, an axis has arrived when its sensor is within this of the target


class Axis:
    """Linear motor + sensor driven by sampling a Move at every step."""

    def __init__(self, robot, name, dt_ms):
        self.motor = robot.getDevice(name + " motor")
        self.sensor = robot.getDevice(name + " sensor")
        self.sensor.enable(dt_ms)
        self.motor.setVelocity(self.motor.getMaxVelocity())      # the profile, not the motor, limits the speed
        self.dt = dt_ms / 1000.0
        self.move, self.t, self.setpoint, self.v = None, 0.0, 0.0, 0.0

    def start(self, target, vmax, acc):
        self.move, self.t = Move(self.setpoint, target, vmax, acc), 0.0

    def advance(self):
        """Send the setpoint of the next step."""
        if self.move is None:
            self.v = 0.0
            return
        self.t += self.dt
        self.setpoint = self.move.pos(self.t)
        self.v = self.move.vel(self.t)
        self.motor.setPosition(self.setpoint)

    @property
    def value(self):
        return self.sensor.getValue()

    @property
    def done(self):
        """True when the current move (if any) is finished and measured at its target."""
        if self.move is None:
            return True
        return self.t >= self.move.duration and abs(self.value - self.move.p1) < TOL


class PressBrake:
    def __init__(self):
        self.robot = Robot()
        self.dt_ms = int(self.robot.getBasicTimeStep())
        self.ram = Axis(self.robot, "ram", self.dt_ms)
        self.bgx = Axis(self.robot, "backgauge x", self.dt_ms)
        self.bgr = Axis(self.robot, "backgauge r", self.dt_ms)
        self.tx = self.robot.getDevice("press_tx")
        self.ram_tx = self.robot.getDevice("ram_tx")
        self.rx = self.robot.getDevice("press_rx")
        self.rx.enable(self.dt_ms)
        self.phase = None           # None = ram idle, open
        self.k = 0
        self.angle = 0.0
        self.target = 0.0
        self.wait = 0.0
        self.bg_moving = False
        self.bg_stages = []         # moves still to start: list of [(axis, target, vmax, acc), ...]

    # ------------------------------------------------------------ messages
    def emit(self, evt, **data):
        msg = dict(evt=evt, **data)
        self.tx.send(json.dumps(msg))
        print("[press] %7.3f s %s" % (self.robot.getTime(), json.dumps(msg)), flush=True)

    def broadcast(self, phase):
        self.ram_tx.send(json.dumps(dict(ram=round(self.ram.value, 7), k=self.k, phase=phase,
                                         v=round(self.ram.v, 6))))

    def handle(self, text):
        try:
            msg = json.loads(text)
            cmd = msg["cmd"]
            if cmd == "backgauge":
                self.cmd_backgauge(float(msg["x"]), float(msg.get("r", self.bgr.setpoint)))
            elif cmd == "bend":
                self.cmd_bend(msg["k"], float(msg["angle"]))
            else:
                self.emit("error", cmd=cmd, msg="unknown command")
        except (ValueError, KeyError, TypeError) as exc:
            self.emit("error", cmd=None, msg="bad message %r: %r" % (text, exc))

    def cmd_backgauge(self, x, r):
        lo, hi = L.BACKGAUGE_RANGE
        if self.phase in ("approach", "pinch", "bend", "hold"):
            return self.emit("error", cmd="backgauge", msg="ram is closing")
        if self.bg_moving:
            return self.emit("error", cmd="backgauge", msg="backgauge already moving")
        if not (lo - 1e-9 <= x <= hi + 1e-9):
            return self.emit("error", cmd="backgauge", msg="x=%.4f outside [%.3f, %.3f]" % (x, lo, hi))
        if not (G.BG_R_RANGE[0] - 1e-9 <= r <= G.BG_R_RANGE[1] + 1e-9):
            return self.emit("error", cmd="backgauge", msg="r=%.4f outside [%.3f, %.3f]" % ((r,) + G.BG_R_RANGE))
        if x < G.X_CLEAR - 1e-9 and self.phase is not None:
            return self.emit("error", cmd="backgauge", msg="x < %.3f only with the ram open" % G.X_CLEAR)
        if x < G.X_CLEAR - 1e-9 and r < G.R_CLEAR - 1e-9:
            return self.emit("error", cmd="backgauge", msg="finger over the die: x < %.3f needs r >= %.3f"
                             % (G.X_CLEAR, G.R_CLEAR))
        if x < G.X_CLEAR - 1e-9 and r > G.R_MAX_NEAR + 1e-9:
            return self.emit("error", cmd="backgauge", msg="finger would hit the open punch: x < %.3f needs r <= %.4f"
                             % (G.X_CLEAR, G.R_MAX_NEAR))
        move_x = (self.bgx, x, G.BG_VMAX_X, G.BG_ACC_X)
        move_r = (self.bgr, r, G.BG_VMAX_R, G.BG_ACC_R)
        near_now, near_then = self.bgx.setpoint < G.X_CLEAR - 1e-9, x < G.X_CLEAR - 1e-9
        if near_now == near_then:
            self.bg_stages = [[move_x, move_r]]
        else:
            self.bg_stages = [[move_r], [move_x]] if near_then else [[move_x], [move_r]]
        self.start_backgauge_stage()
        self.bg_moving = True

    def start_backgauge_stage(self):
        for axis, target, vmax, acc in self.bg_stages.pop(0):
            axis.start(target, vmax, acc)

    def cmd_bend(self, k, angle):
        if self.phase is not None:
            return self.emit("error", cmd="bend", k=k, msg="bend already running")
        if self.bg_moving:
            return self.emit("error", cmd="bend", k=k, msg="backgauge moving")
        if self.bgx.setpoint < G.X_CLEAR - 1e-9:
            return self.emit("error", cmd="bend", k=k, msg="backgauge fingers in the punch path (x < %.3f)" % G.X_CLEAR)
        if not 0.0 < angle < math.pi:
            return self.emit("error", cmd="bend", k=k, msg="angle %.4f rad outside ]0, pi[" % angle)
        try:
            target = -bending.penetration_for_angle(angle)      # ram = punch tip above the die top = -penetration
        except (ValueError, ArithmeticError) as exc:
            return self.emit("error", cmd="bend", k=k, msg="no penetration for this angle: %s" % exc)
        if not G.RAM_MIN <= target < L.SHEET_T:
            return self.emit("error", cmd="bend", k=k,
                             msg="ram target %.2f mm outside [%.2f, %.2f[ mm" % (target * 1e3, G.RAM_MIN * 1e3,
                                                                              L.SHEET_T * 1e3))
        self.k, self.angle, self.target = k, angle, target
        self.phase = "approach"
        self.ram.start(L.SHEET_T, L.RAM_FAST, G.RAM_ACC_FAST)

    # ------------------------------------------------------------ cycle
    def update_ram(self):
        """Phase transitions of the bend cycle, from the measured state of this step."""
        if self.phase is None:
            return
        if self.phase in ("pinch", "hold"):
            self.wait -= self.ram.dt
            if self.wait > 1e-9:
                return
            if self.phase == "pinch":
                self.phase = "bend"
                self.ram.start(self.target, L.RAM_BEND, G.RAM_ACC_BEND)
            else:
                self.phase = "release"
                self.ram.start(self.target + G.DECOMPRESSION, L.RAM_BEND, G.RAM_ACC_BEND)
            return
        if not self.ram.done:
            return
        if self.phase == "approach":
            self.phase, self.wait = "pinch", G.PINCH_DWELL
            self.emit("pinched", k=self.k, ram=round(self.ram.value, 6))
        elif self.phase == "bend":
            self.phase, self.wait = "hold", G.BOTTOM_DWELL
            self.emit("bent", k=self.k, ram=round(self.ram.value, 6), angle=self.angle)
        elif self.phase == "release":
            self.phase = "return"
            self.ram.start(L.RAM_OPEN, L.RAM_RETURN, G.RAM_ACC_FAST)
        elif self.phase == "return":
            self.broadcast("open")
            self.phase = None
            self.emit("open", k=self.k)

    def run(self):
        if self.robot.step(self.dt_ms) == -1:
            return
        for axis in (self.ram, self.bgx, self.bgr):
            axis.setpoint = axis.value
        self.emit("ready")
        while self.robot.step(self.dt_ms) != -1:
            while self.rx.getQueueLength() > 0:
                text = self.rx.getString()
                self.rx.nextPacket()
                self.handle(text)
            self.update_ram()
            if self.bg_moving and self.bgx.done and self.bgr.done:
                if self.bg_stages:
                    self.start_backgauge_stage()
                else:
                    self.bg_moving = False
                    self.emit("backgauge_at", x=round(self.bgx.value, 6), r=round(self.bgr.value, 6))
            if self.phase is not None:
                self.broadcast(self.phase)
            for axis in (self.ram, self.bgx, self.bgr):
                axis.advance()


if __name__ == "__main__":
    PressBrake().run()
