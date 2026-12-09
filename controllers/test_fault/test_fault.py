"""Provokes every fault path of controllers/cell_plc in the production cell and checks the reaction (agent C).

    python3 controllers/test_fault/test_fault.py --write-worlds      writes worlds/test_fault_<case>.wbt
    webots --batch --mode=fast --no-rendering --stdout --stderr worlds/test_fault_<case>.wbt

The worlds are the cell of tools/gen_world.py plus a supervisor running this file, which plays the saboteur (the PLC
itself is not touched) and then the operator:
    robot_error    the blank is lifted off the centring station before the robot takes it from below
    press_error    a second `bend` is sent while the press is bending
    job_timeout    the robot is frozen by a stray `hold` during a job
    start_timeout  the press brake has no controller
    misplaced      the top blank is 20 mm off on the stack
    missing        the top blank lies beside the stack
    contact        an obstacle appears on the path of the gripper
    late_bend      the second `bend` of press_error, but in the middle of the second stroke (arm following the sheet)
    late_contact   an obstacle above the pallet: the arm retraces the whole cycle to get home
    counted        an obstacle appears once the first part is released: it is finished, the restart must count it
    wrong_part     a blank of the other part (bend directions) lies in the stack of the running part
Checked for each: `hold` sent and the arm still, tower red, no further job, R refused before A, tower orange after A,
and after R one complete part produced from the right blank without any contact. Exit status 0 / 1.
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
for _d in ("controllers/robot", "controllers/common", "tools"):
    sys.path.insert(0, os.path.join(ROOT, _d))

import cell_poses as C                          # noqa: E402
import layout as L                              # noqa: E402
import bending                                  # noqa: E402

CASES = {          # case: (blank used by the production after the restart, blank taken out of the cell, its pallet slot)
    "robot_error": ("SHEET_4", "SHEET_5", 0),
    "press_error": ("SHEET_4", "SHEET_5", 0),
    "job_timeout": ("SHEET_4", "SHEET_5", 0),
    "start_timeout": ("SHEET_5", None, 0),
    "misplaced": ("SHEET_5", None, 0),
    "missing": ("SHEET_5", None, 0),
    "contact": ("SHEET_5", None, 0),
    "late_bend": ("SHEET_4", "SHEET_5", 0),
    "late_contact": ("SHEET_4", "SHEET_5", 0),
    "counted": ("SHEET_4", None, 1),         # SHEET_5 is already in slot 0 when the fault comes
    "wrong_part": ("SHEET_5", None, 0),
}
JOBS_PER_PART = 7
OBSTACLE_AT = {                  # contact: where the gripper comes to take the top blank / to put down the first part
    "contact": (L.STACK[0], L.STACK[1], L.STACK[2] + 0.22),
    "late_contact": tuple(C.tcp_on(C.pallet_sheet(0), C.GRIP_B1)[i][3] + (0.0, 0.0, 0.33)[i] for i in range(3)),
    # above the wrist at the release (it must not appear inside the arm): met while lifting off
    "counted": tuple(C.tcp_on(C.pallet_sheet(0), C.GRIP_B1)[i][3] + (0.0, 0.0, 0.42)[i] for i in range(3)),
}


# ====================================================================== worlds
def write_worlds():
    import gen_world                            # agent B, used read-only
    base = gen_world.build("cell_plc")
    for case in CASES:
        text = base
        if case == "start_timeout":
            old = 'controller "press_brake"'
            assert text.count(old) == 1
            text = text.replace(old, 'controller "<none>"')
        if case in ("misplaced", "missing"):
            T = C.stack_sheet(5)
            head = "DEF SHEET_5 BentSheet {\n  translation "
            i = text.index(head) + len(head)
            j = text.index("\n", i)
            dx = 0.02 if case == "misplaced" else 0.40
            text = text[:i] + "%.7g %.7g %.7g" % (T[0][3] + dx, T[1][3], T[2][3]) + text[j:]
        if case == "wrong_part":
            head = "DEF SHEET_3 BentSheet {\n"
            assert text.count(head) == 1
            text = text.replace(head, head + "  bendDirs [ 1, -1 ]\n")
        if case in OBSTACLE_AT:
            text += ('DEF OBSTACLE Solid { translation 0 0 -3 name "obstacle" children [ Shape { appearance '
                     'PBRAppearance { baseColor 0.9 0.2 0.1 } geometry Box { size 0.1 0.1 0.1 } } ] '
                     'boundingObject Box { size 0.1 0.1 0.1 } }\n')
        text += ('Robot { name "fault tester" controller "test_fault" controllerArgs [ "%s" ] supervisor TRUE children [\n'
                 '  Receiver { name "rx1" channel 1 } Receiver { name "rx2" channel 2 }\n'
                 '  Receiver { name "rx3" channel 3 } Receiver { name "rx4" channel 4 }\n'
                 '  Emitter { name "tx1" channel 1 } Emitter { name "tx3" channel 3 } ] }\n' % case)
        first, rest = text.split("\n", 1)
        note = ("# FAULT TEST '%s' (agent C): python3 controllers/test_fault/test_fault.py --write-worlds\n" % case)
        with open(os.path.join(ROOT, "worlds", "test_fault_%s.wbt" % case), "w") as fh:
            fh.write(first + "\n" + note + rest)
        print("wrote worlds/test_fault_%s.wbt" % case)


# ====================================================================== tester
class Failed(Exception):
    pass


class Tester:
    def __init__(self, case):
        from controller import Supervisor
        self.sup = Supervisor()
        self.case = case
        self.dt_ms = int(self.sup.getBasicTimeStep())
        self.rx = {c: self.sup.getDevice("rx%d" % c) for c in (1, 2, 3, 4)}
        for r in self.rx.values():
            r.enable(self.dt_ms)
        self.tx = {c: self.sup.getDevice("tx%d" % c) for c in (1, 3)}
        self.robot = self.sup.getFromDef("ROBOT")
        self.tower = self.sup.getFromDef("TOWER")
        self.panel = self.sup.getFromDef("PLC").getField("customData")
        self.messages = []                       # (time, channel, message)
        self.checks, self.failures = 0, []
        self.watch_contacts, self.contacts = False, 0
        self.hooks = []                          # callables run after every step

    def log(self, text):
        print("[test %s] %7.2f s  %s" % (self.case, self.sup.getTime(), text), flush=True)

    def check(self, ok, text):
        self.checks += 1
        self.log("%s %s" % ("PASS" if ok else "FAIL", text))
        if not ok:
            self.failures.append(text)

    def step(self):
        if self.sup.step(self.dt_ms) == -1:
            sys.exit(1)
        for channel, r in self.rx.items():
            while r.getQueueLength() > 0:
                self.messages.append((self.sup.getTime(), channel, json.loads(r.getString())))
                r.nextPacket()
        if self.watch_contacts:
            bx, by, bz = L.ROBOT_BASE
            for c in self.robot.getContactPoints(True):
                p = c.point
                if not (math.hypot(p[0] - bx, p[1] - by) < 0.2 and p[2] < bz + 0.02):
                    self.contacts += 1
        for hook in list(self.hooks):
            hook()

    def wait(self, condition, timeout, what):
        t0 = self.sup.getTime()
        while not condition():
            if self.sup.getTime() - t0 > timeout:
                self.check(False, "waited %.0f s for %s" % (timeout, what))
                raise Failed()
            self.step()

    def run_for(self, seconds):
        t0 = self.sup.getTime()
        while self.sup.getTime() - t0 < seconds:
            self.step()

    # ------------------------------------------------------------ observations
    def sent(self, channel, since=0.0, **match):
        """Messages seen on a channel from time `since` whose fields equal `match`."""
        return [m for t, c, m in self.messages
                if c == channel and t >= since and all(m.get(k) == v for k, v in match.items())]

    def lamp(self):
        on = [n for n, f in (("green", "greenLight"), ("orange", "orangeLight"), ("red", "redLight"))
              if any(self.tower.getField(f).getSFColor())]
        return "+".join(on) or "off"

    def tcp(self):
        slot = self.robot.getField("toolSlot")
        return slot.getMFNode(0).getFromProtoDef("TCP").getPosition()

    def key(self, letter):
        self.panel.setSFString(letter)
        self.run_for(0.5)

    def sheet(self, name):
        return self.sup.getFromDef(name)

    # ------------------------------------------------------------ saboteurs
    def once(self, trigger, action, delay=0.0):
        """Run `action` once, `delay` s after `trigger` first becomes true."""
        state = {"t": None}

        def hook():
            if state["t"] is None:
                if trigger():
                    state["t"] = self.sup.getTime()
            elif self.sup.getTime() - state["t"] >= delay:
                self.hooks.remove(hook)
                action()

        self.hooks.append(hook)

    def sabotage(self):
        if self.case == "robot_error":
            def lift():
                field = self.sheet("SHEET_5").getField("translation")
                p = field.getSFVec3f()
                field.setSFVec3f([p[0], p[1], p[2] + 0.03])
                self.log("saboteur: blank lifted 30 mm off the centring station")
            self.once(lambda: self.sent(2, evt="req"), lift, delay=1.0)
        elif self.case == "press_error":
            def double():
                m = self.sent(3, cmd="bend")[0]
                self.tx[3].send(json.dumps(m))
                self.log("saboteur: second bend command to the press")
            self.once(lambda: self.sent(3, cmd="bend"), double, delay=1.5)
        elif self.case == "job_timeout":
            def freeze():
                self.tx[1].send(json.dumps({"cmd": "hold"}))
                self.log("saboteur: stray hold sent to the robot")
            self.once(lambda: self.sent(1, cmd="job", id=2), freeze, delay=1.0)
        elif self.case in OBSTACLE_AT:
            def drop():
                self.sup.getFromDef("OBSTACLE").getField("translation").setSFVec3f(list(OBSTACLE_AT[self.case]))
                self.log("saboteur: obstacle on the path of the gripper")
            job = 1 if self.case == "contact" else JOBS_PER_PART         # load / deposit of the first part

            def trigger():
                started = [t for t, c, m in self.messages if c == 1 and m.get("cmd") == "job" and m.get("id") == job]
                if not started:
                    return False
                return self.case != "counted" or bool(self.sent(2, since=started[0], evt="released"))

            self.once(trigger, drop)
        elif self.case == "late_bend":
            def double():
                self.tx[3].send(json.dumps(self.sent(3, cmd="bend", k=1)[0]))
                self.log("saboteur: second bend command to the press during stroke 2")
            self.once(lambda: self.sent(3, cmd="bend", k=1), double, delay=2.0)

    def repair(self):
        """What the operator does before acknowledging."""
        if self.case in ("misplaced", "missing"):
            T = C.stack_sheet(5)
            self.sheet("SHEET_5").getField("translation").setSFVec3f([T[0][3], T[1][3], T[2][3]])
            self.log("operator: top blank put back on the stack")
        elif self.case in OBSTACLE_AT:
            self.sup.getFromDef("OBSTACLE").getField("translation").setSFVec3f([0, 0, -3])
            self.log("operator: obstacle removed")
        elif self.case == "wrong_part":
            self.sheet("SHEET_3").getField("bendDirs").setMFInt32(1, 1)
            self.log("operator: foreign blank replaced")
        elif self.case == "start_timeout":
            self.sup.getFromDef("PRESS").getField("controller").setSFString("press_brake")
            self.log("operator: press brake control restarted")
        self.run_for(1.0)

    # ------------------------------------------------------------ scenario
    def run(self):
        good, removed, slot_index = CASES[self.case]
        self.sabotage()
        self.wait(lambda: self.lamp() == "red", 200.0, "the red lamp")
        t_fault = self.sup.getTime()
        self.run_for(1.0)
        self.check(bool(self.sent(1, since=t_fault - 1.0, cmd="hold")), "PLC sent hold to the robot")
        before = self.tcp()
        self.run_for(5.0)
        moved = math.dist(before, self.tcp())
        self.check(moved < 0.001, "arm still while in fault (TCP moved %.2f mm in 5 s)" % (moved * 1e3))
        self.check(self.lamp() == "red", "tower red (lamps on: %s)" % self.lamp())
        self.check(not self.sent(1, since=t_fault, cmd="job"), "no new robot job after the fault")

        self.key("R")
        self.check(self.lamp() == "red" and not self.sent(1, since=t_fault, cmd="reset"),
                   "restart refused before the acknowledgement")
        self.repair()
        self.key("A")
        self.check(self.lamp() == "orange", "tower orange after A (lamps on: %s)" % self.lamp())
        self.check(not self.sent(1, since=t_fault, cmd="reset"), "nothing moves on A alone")

        t_restart = self.sup.getTime()
        at_home = []                         # TCP the moment the robot reports it: the next job starts right after
        self.once(lambda: self.sent(2, since=t_restart, evt="reset_done"), lambda: at_home.append(self.tcp()))
        self.watch_contacts = True           # the whole way home is checked too
        self.key("R")
        self.wait(lambda: self.sent(2, since=t_restart, evt="reset_done"), 200.0, "the robot back home")
        self.run_for(0.02)
        home = [C.HOME_TCP[i][3] for i in range(3)]
        self.check(bool(at_home) and math.dist(at_home[0], home) < 0.003, "robot back at home (%.1f mm off)"
                   % (math.dist(at_home[0], home) * 1e3 if at_home else -1))
        if removed:
            p = self.sheet(removed).getPosition()
            self.check(p[0] < L.STACK[0] - 1.5 and p[2] < 0.01, "%s taken out of the cell (at %.2f, %.2f)"
                       % (removed, p[0], p[1]))
        self.log("robot home after %.1f s" % (self.sup.getTime() - t_restart))
        self.wait(lambda: len(self.sent(2, since=t_restart, evt="job_done")) >= JOBS_PER_PART
                  or self.lamp() == "red", 200.0, "a complete part after the restart")
        self.run_for(1.0)
        self.check(self.lamp() != "red", "no new fault after the restart (lamps on: %s)" % self.lamp())
        node = self.sheet(good)
        angles = [math.degrees(a) for a in bending.get_sheet_fold(node)]
        slot = C.pallet_sheet(slot_index)
        off = math.dist(node.getPosition(), [slot[i][3] for i in range(3)])
        self.check(all(abs(a - 90) < 0.5 for a in angles) and off < 0.005,
                   "part made from %s in pallet slot %d (bends %.2f / %.2f deg, %.1f mm)"
                   % (good, slot_index, angles[0], angles[1], off * 1e3))
        if self.case == "counted":
            first, slot0 = self.sheet("SHEET_5").getPosition(), C.pallet_sheet(0)
            kept = math.dist(first, [slot0[i][3] for i in range(3)])
            self.check(kept < 0.005, "SHEET_5, finished before the fault, still in slot 0 (%.1f mm)" % (kept * 1e3))
        self.check(self.contacts == 0, "no contact on the way home nor in the following production (%d)" % self.contacts)


def main(case):
    tester = Tester(case)
    try:
        tester.run()
    except Failed:
        pass
    except Exception:
        import traceback
        traceback.print_exc()
        tester.failures.append("exception")
    print("[test %s] %d checks, %d failures" % (case, tester.checks, len(tester.failures)), flush=True)
    tester.sup.simulationQuit(1 if tester.failures else 0)
    tester.sup.step(tester.dt_ms)


if __name__ == "__main__":
    if "--write-worlds" in sys.argv:
        write_worlds()
    else:
        main(sys.argv[1])
