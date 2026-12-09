"""UR20 controller of the press-brake cell: job executor, vacuum gripper (supervisor attach), sheet following.

Devices on the arm (children of toolSlot, next to the SheetVacuumGripper): Receiver "plc_rx" (channel 1), Emitter
"robot_tx" (channel 2), Receiver "ram_rx" (channel 5). The robot needs `supervisor TRUE`.

PLC -> robot:  {"cmd": "job", "id": n, "steps": [...]}, {"cmd": "ack"} (answer to a req step), {"cmd": "hold"},
               {"cmd": "release_hold"}, {"cmd": "speed", "value": 0..1},
               {"cmd": "reset"}  operator restart after a fault: drops the job and the vacuum (the PLC takes the part
                                 away), then drives back home along the very path it came by -> {"evt": "reset_done"}
Steps (p/a/x = world pose of the gripper TCP: position, suction direction, long side of the cup field; cell_poses.py):
    {"t": "joint", "p", "a", "x", "seed": [6], "conf": [shoulder, elbow, wrist]}  or  {"t": "joint", "q": [6]}
                                                          optional "speed": 0..1, gentler move (fragile grip)
    {"t": "lin", "p", "a", "x", "v": m/s}                 straight line; planned (and refused) before it starts
    {"t": "home"}
    {"t": "vac_on", "sheet": "SHEET_3", "channels": "BCD"}
                                                          "sheet" = DEF of the BentSheet to hold (default "SHEET");
                                                          attached if all 4 cups of every listed vacuum channel lie on
                                                          a flat face of it; without "channels", all the sealing
                                                          channels are used (at least 2). From then on the robot alone
                                                          writes its pose and its fold, until vac_off
    {"t": "vac_off"}
    {"t": "follow", "bend": k, "sheet": true}             rides the sheet during bend k (0-based) from the channel-5
                                                          ram values, until the press reports the ram open; also drives
                                                          the fold of the sheet (bending.set_sheet_fold) unless "sheet" is false
    {"t": "req", "what": ...}  waits for {"cmd": "ack"}        {"t": "evt", "name": ...}  sends an event
Robot -> PLC:  {"evt": "ready"}, "gripped" {sheet, channels}, "released" {sheet, p, R}, "following", "followed",
               "req", <evt names>,
               {"evt": "job_done", "id", "q", "tcp_err_mm": [x, y, z]}, {"evt": "error", "id", "step", "msg"}
An error aborts the job: the arm stops where it is (still holding the part) and waits for a new job.

`--part=Z` (controllerArgs) selects the part of layout.PARTS, otherwise the environment variable BENDING_PART or "U".
`robot --test-plc` runs the test driver of worlds/test_robot.wbt instead (test_plc.py).
"""
import json
import math
import os
import sys

# the part (layout.PARTS) must be chosen BEFORE layout is imported: the world gives it as --part=X
for _arg in sys.argv[1:]:
    if _arg.startswith("--part="):
        os.environ["BENDING_PART"] = _arg[len("--part="):]

if "--test-plc" in sys.argv:
    import test_plc
    test_plc.main()
    sys.exit(0)

from controller import Supervisor

import cell_poses as C
import planner as P
from planner import K, L, bending, pose_of

MIN_CHANNELS = 2               # when vac_on does not name the channels
FOLLOW_LEAD_STEPS = 2          # channel 5 latency + motor latency, compensated with the ram velocity (measured)
FOLLOW_MAX_STEP = 0.3          # rad per step: more means a configuration jump
FOLLOW_ARM_TIMEOUT = 60.0      # s without any channel-5 packet after the start of the follow step
FOLLOW_LOST_TIMEOUT = 2.0      # s without packet once the press is moving
PRESENT_TOL = (0.005, math.radians(1.5))     # sheet position (y, z) and orientation before a follow


class StepError(Exception):
    pass


class CellRobot(Supervisor):
    def __init__(self):
        super().__init__()
        self.dt_ms = int(self.getBasicTimeStep())
        self.dt = self.dt_ms / 1000.0
        self.motors = [self.getDevice(n) for n in K.JOINTS]
        self.sensors = [self.getDevice(n + "_sensor") for n in K.JOINTS]
        for s in self.sensors:
            s.enable(self.dt_ms)
        for m in self.motors:
            m.setVelocity(m.getMaxVelocity())
            m.setControlPID(1.0 / self.dt, 0, 0)         # reach the setpoint within one step: no tracking lag
        self.tx = self.getDevice("robot_tx")
        self.rx = self.getDevice("plc_rx")
        self.ram_rx = self.getDevice("ram_rx")
        self.rx.enable(self.dt_ms)
        self.ram_rx.enable(self.dt_ms)
        self.led = self.getDevice("vacuum led")
        self.channel_leds = {c: self.getDevice("vacuum led " + c) for c in "ABCD"}
        self.base = pose_of(self.getSelf())
        self.tcp_node()                  # fail at start-up if the gripper is missing
        self.held = None               # (sheet node, pose of the sheet in the TCP frame, DEF name)
        self.job = None
        self.steps = []
        self.cur = None
        self.index = -1
        self.hold = False
        self.speed = 1.0
        self.wait_ack = False
        self.ram_packets = []
        self.q_cmd = list(C.Q_HOME)
        self.history = []              # commanded configurations since the arm last left home, for "reset"
        self.rewind = False

    def tcp_node(self):
        """DEF TCP of the gripper, looked up at every use (a handle of a PROTO-internal node goes stale if that PROTO is
        ever regenerated; the sheet fold no longer regenerates anything)."""
        slot = self.getSelf().getField("toolSlot")
        for i in range(slot.getCount()):
            node = slot.getMFNode(i).getFromProtoDef("TCP")
            if node is not None:
                return node
        raise RuntimeError("no SheetVacuumGripper (DEF TCP) in toolSlot")

    # ------------------------------------------------------------------ helpers
    def send(self, evt, **m):
        self.tx.send(json.dumps(dict(evt=evt, **m)))

    def measured_q(self):
        return [s.getValue() for s in self.sensors]

    def tcp_cmd(self):
        return P.tcp_world(self.q_cmd, self.base)

    def target(self, st):
        return K.pose(st["p"], st["a"], st["x"])

    # ------------------------------------------------------------------ vacuum
    def set_channels(self, channels):
        self.led.set(1 if channels else 0)
        for name, led in self.channel_leds.items():
            led.set(1 if name in channels else 0)

    def attach(self, name, wanted):
        if self.held is not None:
            raise StepError("vacuum: already holding %s" % self.held[2])
        node = self.getFromDef(name)
        if node is None:
            raise StepError("no node DEF %s" % name)
        Ttcp, Tsheet = self.tcp_cmd(), pose_of(node)
        angles = bending.get_sheet_fold(node)
        sealing = P.sealing_channels(Ttcp, Tsheet, angles)
        channels = sealing if wanted is None else str(wanted)
        missing = [c for c in channels if c not in sealing]
        if missing or len(channels) < (MIN_CHANNELS if wanted is None else 1):
            raise StepError("vacuum on %s: channel(s) %s not sealing (sealing: %s)"
                            % (name, "".join(missing) or "-", sealing or "none"))
        self.held = (node, K.mat_mul(K.inv(Ttcp), Tsheet), name)
        self.set_channels(channels)
        self.send("gripped", sheet=name, channels=channels)

    def release(self):
        self.set_channels("")
        if self.held is None:
            self.send("released", sheet=None)
            return
        node, _, name = self.held
        self.carry()
        T = pose_of(node)
        self.held = None
        self.send("released", sheet=name, p=[T[i][3] for i in range(3)], R=[T[i][j] for i in range(3) for j in range(3)])

    def carry(self):
        """Move the held sheet with the commanded TCP (field changes and motor commands apply at the same step)."""
        if self.held is None:
            return
        node, rel, _ = self.held
        T = K.mat_mul(self.tcp_cmd(), rel)
        node.getField("translation").setSFVec3f([T[0][3], T[1][3], T[2][3]])
        node.getField("rotation").setSFRotation(list(bending.axis_angle([row[:3] for row in T[:3]])))

    # ------------------------------------------------------------------ follow
    def start_follow(self, st):
        k = int(st["bend"])
        T0 = self.tcp_cmd()
        motion = P.FollowMotion(k, T0)
        if self.held is not None:
            node, rel, _ = self.held
            actual, wanted = K.mat_mul(T0, rel), C.press_sheet(k)
            dy, dz = actual[1][3] - wanted[1][3], actual[2][3] - wanted[2][3]
            Rrel = [[sum(actual[i][n] * wanted[j][n] for n in range(3)) for j in range(3)] for i in range(3)]
            ang = bending.axis_angle(Rrel)[3]
            if math.hypot(dy, dz) > PRESENT_TOL[0] or ang > PRESENT_TOL[1]:
                raise StepError("follow: sheet not flat on the die (dy %.1f mm, dz %.1f mm, %.1f deg)"
                                % (dy * 1e3, dz * 1e3, math.degrees(ang)))
        st.update(_k=k, _motion=motion, _tracker=bending.BendTracker(), _seen=False, _idle=0.0, _bent=False,
                  _fold=None if self.held is None else bending.get_sheet_fold(self.held[0]))
        self.ram_packets = []                           # packets of an earlier cycle
        self.send("following", bend=k)

    def step_follow(self, st):
        k, tracker = st["_k"], st["_tracker"]
        packets, self.ram_packets = [m for m in self.ram_packets if m.get("k") == k], []
        if not packets:
            st["_idle"] += self.dt
            if st["_idle"] > (FOLLOW_LOST_TIMEOUT if st["_seen"] else FOLLOW_ARM_TIMEOUT):
                raise StepError("follow: no ram packet on channel 5")
            return False
        st["_seen"], st["_idle"] = True, 0.0
        for m in packets:
            tracker.update(float(m["ram"]))
        last = packets[-1]
        ram, v = float(last["ram"]), float(last.get("v", 0.0))
        angle = tracker.angle
        if v < 0:                                       # punch going down: lead the latency
            angle = min(angle, bending.angle_from_ram(ram + v * FOLLOW_LEAD_STEPS * self.dt))
        q = P.solve(st["_motion"].pose(angle), self.q_cmd, self.base)
        if max(abs(a - b) for a, b in zip(q, self.q_cmd)) > FOLLOW_MAX_STEP:
            raise StepError("follow: configuration jump")
        self.q_cmd = q
        if self.held is not None and st.get("sheet", True):
            theta = bending.bend_from_interior(tracker.angle)
            if abs(st["_fold"][k] - theta) > 1e-4:          # poses of existing nodes only: no regeneration
                st["_fold"][k] = theta
                bending.set_sheet_fold(self.held[0], st["_fold"])
        st["_bent"] = st["_bent"] or tracker.min_loaded < math.radians(175)
        done = last.get("phase") == "open" if "phase" in last else st["_bent"] and ram > 0.05
        if done:
            if not st["_bent"]:
                raise StepError("follow: the press opened without bending")
            self.send("followed", bend=k, angle_deg=round(math.degrees(tracker.angle), 3))
        return done

    # ------------------------------------------------------------------ step execution
    def start_step(self, st):
        t = st["t"]
        st["_t"] = 0.0
        if t == "joint":
            if "q" in st:
                q1 = [float(v) for v in st["q"]]
                if len(q1) != 6 or not all(lo <= v <= hi for v, (lo, hi) in zip(q1, K.LIMITS)):
                    raise StepError("joint: q outside the limits")
            else:
                q1 = P.solve(self.target(st), st.get("seed", self.q_cmd), self.base, st.get("conf"))
            st["_move"] = P.JointMove(self.q_cmd, q1, max(0.05, min(1.0, float(st.get("speed", 1.0)))))
        elif t == "home":
            st["_move"] = P.JointMove(self.q_cmd, C.Q_HOME)
        elif t == "lin":
            st["_move"] = P.LinMove(self.q_cmd, self.target(st), st.get("v", 0.25), self.base)
        elif t == "vac_on":
            st["_T"] = 0.4                              # vacuum build-up
        elif t == "vac_off":
            self.release()
            st["_T"] = 0.3                              # blow-off
        elif t == "follow":
            self.start_follow(st)
        elif t == "req":
            self.wait_ack = True
            self.send("req", **{k: v for k, v in st.items() if k != "t" and not k.startswith("_")})
        elif t == "evt":
            self.send(st["name"], **{k: v for k, v in st.items() if k not in ("t", "name") and not k.startswith("_")})
        else:
            raise StepError("unknown step %r" % t)

    def step_job(self, st):
        t = st["t"]
        if t in ("joint", "home", "lin"):
            st["_t"] += self.dt * self.speed
            move = st["_move"]
            self.q_cmd = move.q(min(st["_t"], move.duration), self.q_cmd)
            return st["_t"] >= move.duration
        if t in ("vac_on", "vac_off"):
            st["_t"] += self.dt
            if st["_t"] < st["_T"]:
                return False
            if t == "vac_on":
                self.attach(st.get("sheet", "SHEET"), st.get("channels"))
            return True
        if t == "follow":
            return self.step_follow(st)
        if t == "req":
            return not self.wait_ack
        return True

    def poll(self):
        while self.ram_rx.getQueueLength() > 0:
            text = self.ram_rx.getString()
            self.ram_rx.nextPacket()
            self.ram_packets.append(json.loads(text))
        self.ram_packets = self.ram_packets[-200:]
        while self.rx.getQueueLength() > 0:
            text = self.rx.getString()
            self.rx.nextPacket()
            try:
                m = json.loads(text)
                c = m.get("cmd")
                if c == "job":
                    if self.job is not None or self.rewind:
                        self.send("error", id=m.get("id"),
                                  msg="busy with %s" % ("the reset" if self.rewind else "job %s" % self.job))
                    else:
                        self.job, self.steps, self.cur, self.index = m["id"], [dict(s) for s in m["steps"]], None, -1
                elif c == "ack":
                    self.wait_ack = False
                elif c == "hold":
                    self.hold = True
                elif c == "release_hold":
                    self.hold = False
                elif c == "speed":
                    self.speed = max(0.05, min(1.0, float(m["value"])))
                elif c == "reset":
                    self.start_reset()
            except (ValueError, KeyError, TypeError) as exc:
                self.send("error", msg="bad message: %s" % exc)

    # ------------------------------------------------------------------ reset after a fault
    def start_reset(self):
        self.job, self.steps, self.cur = None, [], None
        self.wait_ack, self.hold, self.speed = False, False, 1.0
        self.held = None
        self.set_channels("")
        self.rewind = True

    def step_reset(self):
        """Replay the commanded path backwards: it was collision free on the way out."""
        if self.history:
            self.q_cmd = self.history.pop()
        else:
            self.q_cmd = list(C.Q_HOME)
            self.rewind = False
            self.send("reset_done")

    def record(self):
        if max(abs(a - b) for a, b in zip(self.q_cmd, C.Q_HOME)) < 1e-3:
            self.history = []                            # at home: nothing to retrace
        elif not self.history or self.history[-1] != self.q_cmd:
            self.history.append(list(self.q_cmd))

    def finish_job(self):
        q = self.measured_q()
        T = K.mat_mul(self.base, K.fk(q, P.TCP_MATRIX))
        node = self.tcp_node().getPosition()
        err = [round(1000 * (node[i] - T[i][3]), 3) for i in range(3)]   # TCP node - kinematics (gravity sag in z)
        self.send("job_done", id=self.job, q=[round(v, 4) for v in q], tcp_err_mm=err)
        self.job = None

    def run_job(self):
        """Advance the current job by one step of the simulation; instantaneous steps chain within the same step."""
        try:
            while True:
                if self.cur is None:
                    if not self.steps:
                        self.finish_job()
                        return
                    self.index += 1
                    self.cur = self.steps.pop(0)
                    self.start_step(self.cur)
                if not self.step_job(self.cur):
                    return
                kind, self.cur = self.cur["t"], None
                if kind not in ("evt",):
                    if not self.steps:
                        self.finish_job()
                    return
        except (StepError, P.PlanError, KeyError, ValueError, TypeError) as exc:
            msg = "%s: %s" % (type(exc).__name__, exc)
            print("[robot] job %s step %d aborted: %s" % (self.job, self.index, msg), flush=True)
            self.send("error", id=self.job, step=self.index, msg=msg)
            self.job, self.steps, self.cur = None, [], None

    def run(self):
        # start in the home posture: joints placed before the first step (never sweeps through the cell)
        for m, q in zip(self.motors, C.Q_HOME):
            self.getFromDevice(m._tag).getParentNode().setJointPosition(q)
            m.setPosition(q)
        self.set_channels("")
        ready = False
        while self.step(self.dt_ms) != -1:
            self.poll()
            if not ready:
                self.send("ready")
                ready = True
            elif not self.hold:
                if self.rewind:
                    self.step_reset()
                elif self.job is not None:
                    self.run_job()
                    self.record()
            for m, q in zip(self.motors, self.q_cmd):
                m.setPosition(q)
            self.carry()


if __name__ == "__main__":
    CellRobot().run()
