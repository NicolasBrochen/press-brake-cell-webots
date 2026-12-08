"""Production PLC of the press-brake cell (controller of DEF PLC in worlds/bending_cell.wbt).

Bends every blank of the stack into a U channel, one after the other: takes the highest blank of the stack, drives the
robot (jobs of controllers/robot/cell_poses.py, channels 1 / 2) and the press brake (channels 3 / 4), puts the part in
the next pallet slot, logs the cycle times and drives the signal tower.

World interface: DEF ROBOT (UR20 of controllers/robot), DEF TOWER (greenLight / orangeLight / redLight), blanks
DEF SHEET_0 .. SHEET_n (any subset, stacked), and in this Robot an Emitter on channels 1 and 3 and a Receiver on
channels 2 and 4 (found by type and channel, their names do not matter).

The part comes from layout.PARTS: `--part=Z` in controllerArgs (as written by tools/gen_world.py), otherwise the
environment variable BENDING_PART or "U". The blanks of the world (bends, bendDirs) must match it.

Signal tower: green = producing, orange = waiting (start-up, stack empty, pallet full, fault acknowledged), red = fault.
The sheet belongs to the robot while it holds it; the PLC only moves it by supervisor when it is free (re-seating against
the stops of the centring station, part taken away by the operator after a fault).

FAULTS: error event of the robot or of the press, no answer in time, a blank missing from the stack or not where
expected, contact of the arm or gripper with the cell. On a fault the robot is held, the tower turns red, nothing else is
started and the message is shown in the console and in the 3D view. The press has no stop command: a stroke already
started finishes.

OPERATOR (3D view focused): fix the cause, press A to acknowledge the fault, then R to restart. R is refused before A.
The restart waits for the press to be open, takes the blank in process out of the cell (unless it is still untouched on
the stack or already finished in its pallet slot), sends the robot back home along the path it came by, and carries on
with the next blank. The same keys can be given through the customData field of DEF PLC (remote operator panel, tests).

Batch use: with the environment variable CELL_PLC_QUIT=1 (or the argument --quit), Webots quits at the end of the
production or at the first fault, exit status 0 without fault, 1 otherwise. Without it the cell stays idle.
"""
import json
import math
import os
import sys

# the part (layout.PARTS) must be chosen BEFORE layout is imported: the world gives it as --part=X
for _arg in sys.argv[1:]:
    if _arg.startswith("--part="):
        os.environ["BENDING_PART"] = _arg[len("--part="):]

HERE = os.path.dirname(os.path.abspath(__file__))
for _d in ("robot", "common", "press_brake"):
    sys.path.insert(0, os.path.join(HERE, "..", _d))

from controller import Node, Supervisor          # noqa: E402

import bending                                   # noqa: E402
import cell_poses as C                           # noqa: E402
import layout as L                               # noqa: E402
import press_geometry as G                       # noqa: E402
from planner import pose_of                      # noqa: E402

JOB_TIMEOUT = 120.0                  # s of simulation without any event from the robot during a job
PRESS_TIMEOUT = 30.0
START_TIMEOUT = 20.0
RESET_TIMEOUT = 180.0                # robot back home after a restart (it retraces up to a whole cycle)
CONTACT_GRACE = 2.0                  # s after the start of a reset: the arm may still touch what stopped it
STACK_TOL = (0.005, math.radians(2.0))           # blank on the stack against cell_poses.stack_sheet
REJECT = (L.STACK[0] - 2.3, L.STACK[1])          # floor outside the guard: blanks taken out by the operator
LAMPS = {"green": ((0, 1, 0), (0, 0, 0), (0, 0, 0)), "orange": ((0, 0, 0), (1, 0.55, 0), (0, 0, 0)),
         "red": ((0, 0, 0), (0, 0, 0), (1, 0, 0))}


class CellFault(Exception):
    pass


def pose_error(node, wanted):
    """(position error in m, rotation error in rad) of a node against a 4x4 world pose."""
    actual = pose_of(node)
    pos = math.dist([actual[i][3] for i in range(3)], [wanted[i][3] for i in range(3)])
    rel = [[sum(actual[i][n] * wanted[j][n] for n in range(3)) for j in range(3)] for i in range(3)]
    return pos, bending.axis_angle(rel)[3]


class CellPLC:
    def __init__(self):
        self.sup = Supervisor()
        self.dt_ms = int(self.sup.getBasicTimeStep())
        self.radio = self._radios()
        for channel in (2, 4):
            self.radio[channel].enable(self.dt_ms)
        self.keyboard = self.sup.getKeyboard()
        self.keyboard.enable(self.dt_ms)
        self.robot = self.sup.getFromDef("ROBOT")
        if self.robot is None:
            raise RuntimeError("no DEF ROBOT in the world")
        tower = self.sup.getFromDef("TOWER")
        self.lamps = None if tower is None else [tower.getField(n) for n in ("greenLight", "orangeLight", "redLight")]
        self.sheets = {}
        for i in range(64):
            node = self.sup.getFromDef("SHEET_%d" % i)
            if node is not None:
                self.sheets["SHEET_%d" % i] = node
        self.state = None
        self.events, self.press_events = [], []
        self.ready = {"robot": False, "press": False}
        self.job_id = 0
        self.contacts = 0
        self.contact_off_until = 0.0
        self.bending = False             # a bend command was sent and the ram has not reported "open" yet
        self.activity = "start-up"
        self.current = None              # (sheet DEF, blanks under it, pallet slot) of the part in process
        self.parts = []                  # (sheet DEF, pallet slot, cycle time, {job: time}, bend angles)
        self.rejected = set()
        self.faults = []

    def _radios(self):
        found = {}
        for i in range(self.sup.getNumberOfDevices()):
            dev = self.sup.getDeviceByIndex(i)
            if dev.getNodeType() in (Node.EMITTER, Node.RECEIVER):
                channel = dev.getChannel()
                wanted = Node.EMITTER if channel in (1, 3) else Node.RECEIVER
                if channel in (1, 2, 3, 4) and dev.getNodeType() == wanted:
                    found[channel] = dev
        missing = [c for c in (1, 2, 3, 4) if c not in found]
        if missing:
            raise RuntimeError("PLC robot: no Emitter / Receiver on channel(s) %s" % missing)
        return found

    # ------------------------------------------------------------ basics
    def log(self, text):
        print("[plc] %8.2f s  %s" % (self.sup.getTime(), text), flush=True)

    def label(self, text="", colour=0xFF3030):
        for i, line in enumerate((text.split("\n") + ["", ""])[:2]):
            self.sup.setLabel(i, line, 0.01, 0.01 + 0.04 * i, 0.07, colour, 0.0, "Arial")

    def tower(self, state):
        if state == self.state:
            return
        self.state = state
        self.log("tower %s" % state.upper())
        if self.lamps:
            for field, colour in zip(self.lamps, LAMPS[state]):
                field.setSFColor(list(colour))

    def send(self, channel, **message):
        self.radio[channel].send(json.dumps(message))

    def step(self, monitor=True):
        """One simulation step: read the radios; with `monitor`, any error event or contact is a fault at once."""
        if self.sup.step(self.dt_ms) == -1:
            sys.exit(0)
        errors = []
        for channel, store, source in ((2, self.events, "robot"), (4, self.press_events, "press")):
            receiver = self.radio[channel]
            while receiver.getQueueLength() > 0:
                message = json.loads(receiver.getString())
                receiver.nextPacket()
                evt = message.get("evt")
                if evt == "ready":
                    self.ready[source] = True
                if source == "press" and evt == "open":
                    self.bending = False
                if evt == "error":
                    errors.append((source, message))
                else:
                    store.append(message)
        if not monitor:
            return
        for source, m in errors:
            if source == "robot":
                raise CellFault("robot error during %s%s: %s"
                                % (self.activity, "" if m.get("step") is None else ", step %s" % m["step"], m.get("msg")))
            raise CellFault("press brake refused '%s' during %s: %s" % (m.get("cmd"), self.activity, m.get("msg")))
        if self.sup.getTime() >= self.contact_off_until:
            bx, by, bz = L.ROBOT_BASE
            for c in self.robot.getContactPoints(True):
                p = c.point
                if math.hypot(p[0] - bx, p[1] - by) < 0.2 and p[2] < bz + 0.02:
                    continue                                   # the base on its pedestal
                self.contacts += 1
                raise CellFault("contact of the arm / gripper with the cell at (%.3f, %.3f, %.3f) during %s"
                                % (p[0], p[1], p[2], self.activity))

    def wait_until(self, condition, what, timeout):
        t0 = self.sup.getTime()
        while not condition():
            if self.sup.getTime() - t0 > timeout:
                raise CellFault("no answer: timeout (%.0f s) waiting for %s" % (timeout, what))
            self.step()

    def wait_event(self, store, predicate, what, timeout):
        found = []

        def look():
            for message in store:
                if predicate(message):
                    store.remove(message)
                    found.append(message)
                    return True
            return False

        self.wait_until(look, what, timeout)
        return found[0]

    # ------------------------------------------------------------ robot and press
    def run_job(self, name, steps, on_req=None, on_following=None):
        """Send one job to the robot and serve it until job_done. Returns its duration (s)."""
        self.activity = name
        self.job_id += 1
        self.events.clear()
        t0 = self.sup.getTime()
        self.send(1, cmd="job", id=self.job_id, steps=steps)
        while True:
            m = self.wait_event(self.events, lambda m: True, "the robot in job '%s'" % name, JOB_TIMEOUT)
            evt = m.get("evt")
            if evt == "req" and on_req:
                on_req(m)
                self.send(1, cmd="ack")
            elif evt == "following" and on_following:
                on_following(m["bend"])
            elif evt == "gripped":
                self.log("robot holds %s, channels %s" % (m["sheet"], m["channels"]))
            elif evt == "followed":
                self.log("bend %d followed, %.2f deg inside" % (m["bend"], m["angle_deg"]))
            elif evt == "job_done" and m.get("id") == self.job_id:
                return self.sup.getTime() - t0

    def backgauge(self, k):
        self.activity = "backgauge for bend %d" % k
        x = bending.flat_pattern()["backgauge"][k]
        r = 0.0 if x >= getattr(G, "X_CLEAR", 0.0) - 1e-9 else G.R_CLEAR
        self.press_events.clear()
        self.send(3, cmd="backgauge", x=x, r=r)
        self.wait_event(self.press_events, lambda m: m.get("evt") == "backgauge_at", "the backgauge", PRESS_TIMEOUT)

    def start_bend(self, k):
        self.press_events.clear()
        self.bending = True
        self.send(3, cmd="bend", k=k, angle=math.pi - L.BENDS[k]["angle"])        # INTERIOR angle wanted

    def ram_idle(self, seconds=3.0):
        """Wait condition for the restart: the stroke reported "open", or the punch has stayed up for `seconds` (a bend
        that the press refused never reports anything)."""
        up_since = [None]

        def idle():
            if not self.bending:
                return True
            press = self.sup.getFromDef("PRESS")
            tip = None if press is None else press.getFromProtoDef("PUNCH_TIP")
            if tip is None or tip.getPosition()[2] - L.DIE_TOP_Z < L.RAM_OPEN - 0.002:
                up_since[0] = None
                return False
            if up_since[0] is None:
                up_since[0] = self.sup.getTime()
            return self.sup.getTime() - up_since[0] >= seconds

        return idle

    # ------------------------------------------------------------ the blanks
    def next_blank(self):
        """(DEF, blanks under it) of the highest blank on the stack, None when the stack is empty. Every blank that was
        neither produced nor taken out must be on the stack."""
        self.activity = "choice of the next blank"
        done = {p[0] for p in self.parts} | self.rejected
        left = {name: node.getPosition() for name, node in self.sheets.items() if name not in done}
        if not left:
            return None
        for name, p in sorted(left.items()):
            if math.hypot(p[0] - L.STACK[0], p[1] - L.STACK[1]) > 0.15 or p[2] < L.STACK[2] - 0.01:
                raise CellFault("%s is not on the stack (found at %.3f, %.3f, %.3f): put it back" % ((name,) + tuple(p)))
        name = max(left, key=lambda n: left[n][2])
        n_under = len(left) - 1
        pos, ang = pose_error(self.sheets[name], C.stack_sheet(n_under))
        if pos > STACK_TOL[0] or ang > STACK_TOL[1]:
            raise CellFault("%s is badly placed on the stack: %.1f mm / %.1f deg from position %d (tolerance %.0f mm / "
                            "%.0f deg)" % (name, pos * 1e3, math.degrees(ang), n_under, STACK_TOL[0] * 1e3,
                                           math.degrees(STACK_TOL[1])))
        return name, n_under

    def set_pose(self, node, T):
        node.getField("translation").setSFVec3f([T[0][3], T[1][3], T[2][3]])
        node.getField("rotation").setSFRotation(list(bending.axis_angle([row[:3] for row in T[:3]])))

    def bend_angles(self, name):
        field = self.sheets[name].getField("bendAngles")
        return [math.degrees(field.getMFFloat(i)) for i in range(field.getCount())]

    def finished_in_slot(self, name, slot):
        bent = all(abs(a - math.degrees(b["angle"])) <= 0.5 for a, b in zip(self.bend_angles(name), L.BENDS))
        pos, ang = pose_error(self.sheets[name], C.pallet_sheet(slot))
        return bent, pos, ang

    def check_part(self):
        """The blanks of the world are those of the part this controller was started for."""
        self.activity = "part check"
        wanted = (bending.bend_lines(), bending.bend_dirs())
        for name, node in sorted(self.sheets.items()):
            bends = node.getField("bends")
            lines = [bends.getMFFloat(i) for i in range(bends.getCount())]
            field = node.getField("bendDirs")
            dirs = [1, 1] if field is None else [-1 if field.getMFInt32(i) < 0 else 1 for i in range(field.getCount())]
            if dirs != wanted[1] or len(lines) != 2 or any(abs(a - b) > 1e-4 for a, b in zip(lines, wanted[0])):
                raise CellFault("wrong part: %s has bends %s, directions %s, but this PLC runs part %s (directions %s): "
                                "check controllerArgs --part / BENDING_PART" % (name, [round(v, 4) for v in lines], dirs,
                                                                                L.PART, wanted[1]))

    # ------------------------------------------------------------ production
    def produce(self, name, n_under, slot):
        self.log("part %d: %s (%d blank(s) under it) -> pallet slot %d (column %d, row %d, layer %d)"
                 % ((slot + 1, name, n_under, slot) + C.pallet_slot(slot)))
        sheet = self.sheets[name]
        self.current = (name, n_under, slot)
        times = {}
        t0 = self.sup.getTime()
        for job, steps in C.cycle(slot, n_under, name):
            if job == "load":
                times[job] = self.run_job(job, steps, on_req=lambda m: self.set_pose(sheet, C.station_sheet(0)))
            elif job.startswith("present"):
                k = int(job[-1])
                self.backgauge(k)
                times[job] = self.run_job(job, steps, on_following=self.start_bend)
                self.activity = "opening of the ram after bend %d" % k
                self.wait_until(lambda: not self.bending, "the ram to open", PRESS_TIMEOUT)
            else:
                times[job] = self.run_job(job, steps)
        cycle = self.sup.getTime() - t0
        bent, pos, ang = self.finished_in_slot(name, slot)
        angles = self.bend_angles(name)
        if not bent:
            raise CellFault("%s: wrong bend angles %s deg" % (name, [round(a, 2) for a in angles]))
        if pos > 0.005 or ang > math.radians(1.0):
            raise CellFault("%s is %.1f mm / %.1f deg away from pallet slot %d" % (name, pos * 1e3, math.degrees(ang), slot))
        self.parts.append((name, slot, cycle, times, angles))
        self.current = None
        self.log("part %d done in %.1f s, bends %.2f / %.2f deg  (%s)"
                 % (slot + 1, cycle, angles[0], angles[1], ", ".join("%s %.1f" % kv for kv in times.items())))

    def production(self):
        self.activity = "start-up"
        self.tower("orange")
        self.wait_until(lambda: self.ready["robot"], "'ready' from the robot", START_TIMEOUT)
        self.wait_until(lambda: self.ready["press"], "'ready' from the press brake", START_TIMEOUT)
        self.check_part()
        capacity = len(C.PALLET_COLS) * len(C.PALLET_ROWS) * C.PALLET_LAYERS
        while len(self.parts) < capacity:
            blank = self.next_blank()
            if blank is None:
                self.log("stack empty")
                break
            self.tower("green")
            self.produce(blank[0], blank[1], len(self.parts))
        else:
            self.log("pallet full")
        self.tower("orange")

    # ------------------------------------------------------------ fault, operator, restart
    def fault(self, text):
        self.faults.append(text)
        self.send(1, cmd="hold")
        self.tower("red")
        self.log("FAULT: %s" % text)
        self.log("robot held, production stopped. Fix the cause, press A to acknowledge, then R to restart")
        self.label("FAULT: %s\nFix the cause, press A (acknowledge) then R (restart)" % text)

    def keys(self):
        out = []
        key = self.keyboard.getKey()
        while key != -1:
            if 0 < (key & 0xFFFF) < 128:
                out.append(chr(key & 0xFFFF).upper())
            key = self.keyboard.getKey()
        remote = self.sup.getCustomData()
        if remote:
            out += list(remote.upper())
            self.sup.setCustomData("")
        return out

    def wait_operator(self):
        """Returns once the fault has been acknowledged (A) and a restart asked for (R)."""
        acknowledged = False
        self.keys()                                     # keys typed before the fault do not count
        while True:
            self.step(monitor=False)
            for key in self.keys():
                if key == "A" and not acknowledged:
                    acknowledged = True
                    self.tower("orange")
                    self.log("fault acknowledged, press R to restart")
                    self.label("Fault acknowledged: press R to restart", 0xFFB000)
                elif key == "R":
                    if acknowledged:
                        self.label()
                        return
                    self.log("restart refused: acknowledge the fault first (key A)")

    def recover(self):
        """Bring the cell back to its starting state after a fault."""
        self.log("restart: clearing the cell")
        self.events.clear()
        self.press_events.clear()
        self.activity = "restart (ram opening)"
        self.contact_off_until = float("inf")           # the arm is still where it was stopped
        self.wait_until(self.ram_idle(), "the ram to open", PRESS_TIMEOUT)
        self.bending = False
        take_out = None
        if self.current is not None:
            name, n_under, slot = self.current
            on_stack = pose_error(self.sheets[name], C.stack_sheet(n_under))
            bent, pos, ang = self.finished_in_slot(name, slot)
            if on_stack[0] <= STACK_TOL[0] and on_stack[1] <= STACK_TOL[1]:
                self.log("%s is still untouched on the stack: kept" % name)
            elif bent and pos <= 0.005 and ang <= math.radians(1.0):
                self.parts.append((name, slot, float("nan"), {}, self.bend_angles(name)))
                self.log("%s is finished in pallet slot %d: counted" % (name, slot))
            else:
                take_out = name
        self.activity = "restart (robot back home)"
        self.send(1, cmd="reset")                        # drops the job and the vacuum first
        for _ in range(3):
            self.step()
        if take_out:
            n = len(self.rejected)
            node = self.sheets[take_out]
            node.getField("translation").setSFVec3f([REJECT[0], REJECT[1] + 0.45 * n, L.SHEET_T / 2])
            node.getField("rotation").setSFRotation([0, 0, 1, 0])
            self.rejected.add(take_out)
            self.log("%s (in process) taken out of the cell by the operator" % take_out)
        self.current = None
        self.contact_off_until = self.sup.getTime() + CONTACT_GRACE
        self.wait_event(self.events, lambda m: m.get("evt") == "reset_done", "the robot to return home", RESET_TIMEOUT)
        self.contact_off_until = 0.0
        self.log("restart: robot at home, production resumes")

    # ------------------------------------------------------------ main
    def summary(self):
        cycles = [p[2] for p in self.parts if not math.isnan(p[2])]
        if cycles:
            mean = sum(cycles) / len(cycles)
            self.log("production: %d part(s), cycle min %.1f / mean %.1f / max %.1f s, %.0f parts/h, total %.1f s"
                     % (len(self.parts), min(cycles), mean, max(cycles), 3600.0 / mean, sum(cycles)))
        else:
            self.log("production: %d part(s)" % len(self.parts))
        self.log("faults: %s ; arm contacts: %d ; blanks taken out: %s"
                 % (" | ".join(self.faults) or "none", self.contacts, ", ".join(sorted(self.rejected)) or "none"))

    def run(self, quit_when_done):
        self.log("PLC started: part %s, %d blank(s) %s, time step %d ms, quit when done: %s"
                 % (L.PART, len(self.sheets), sorted(self.sheets), self.dt_ms, "yes" if quit_when_done else "no"))
        failed, restart = False, False
        while True:
            try:
                if restart:
                    self.recover()
                    restart = False
                self.production()
                break
            except CellFault as exc:
                self.fault(str(exc))
                if quit_when_done:
                    failed = True
                    break
                self.summary()
                self.wait_operator()
                restart = True
        self.summary()
        if quit_when_done:
            self.sup.simulationQuit(1 if failed else 0)
            self.sup.step(self.dt_ms)
            return
        while self.sup.step(self.dt_ms) != -1:
            for channel in (2, 4):
                while self.radio[channel].getQueueLength() > 0:
                    self.radio[channel].nextPacket()


if __name__ == "__main__":
    CellPLC().run(os.environ.get("CELL_PLC_QUIT") == "1" or "--quit" in sys.argv)
