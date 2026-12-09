"""Test driver of worlds/test_robot.wbt (owner: agent C), run as `robot --test-plc`.

Plays the PLC for one complete part (cell_poses.cycle) with the press brake of agent A: stack -> centring station ->
bend 0 -> regrip -> bend 1 -> pallet, plus a few commands that the robot must refuse, hold / speed / busy.
Measures along the way: sheet position at the backgauge, TCP / sheet error during the following (against
bending.sheet_pose_on_press at the true punch position), final pose on the pallet, TCP node vs kinematics, physical
contacts of the arm and gripper. Quits Webots with status 0 (all checks passed) or 1.

    python3 controllers/robot/test_plc.py --write-world       regenerates the world from layout.py / cell_poses.py
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "press_brake"))

import cell_poses as C                                   # noqa: E402
import planner as P                                      # noqa: E402
import press_geometry as G                               # noqa: E402  (agent A, read only)
from planner import K, L, bending, pose_of               # noqa: E402

STACK_ERROR = (0.006, -0.004, math.radians(1.5))         # deliberate misplacement of the blank on the stack


# ====================================================================== world file
def _box(name, size, pos, color, rot=0.0, collide=True, def_=None):
    d = "DEF %s " % def_ if def_ else ""
    s = " ".join("%.5g" % v for v in size)
    b = " boundingObject Box { size %s }" % s if collide else ""
    return ('%sSolid { translation %.5g %.5g %.5g rotation 0 0 1 %.6g name "%s"\n  children [ Shape { appearance '
            'PBRAppearance { baseColor %s roughness 0.7 metalness 0.2 } geometry Box { size %s } } ]%s }\n'
            % (d, pos[0], pos[1], pos[2], rot, name, color, s, b))


def world_text():
    sheet = K.mat_mul(C.stack_sheet(0), K.mat_mul(K.tr(STACK_ERROR[0], STACK_ERROR[1], 0),
                                                  K.rot((0, 0, 1), STACK_ERROR[2])))
    sr = bending.axis_angle([r[:3] for r in sheet[:3]])
    steel, dark, wood = "0.5 0.52 0.55", "0.2 0.22 0.25", "0.6 0.45 0.25"
    out = ["#VRML_SIM R2025a utf8",
           "# Robot test world (agent C). Generated: python3 controllers/robot/test_plc.py --write-world",
           "# Run: webots --batch --mode=fast --no-rendering --stdout --stderr worlds/test_robot.wbt",
           "",
           'EXTERNPROTO "../protos/UR20Cad.proto"',
           'EXTERNPROTO "../protos/SheetVacuumGripper.proto"',
           'EXTERNPROTO "../protos/BentSheet.proto"',
           'EXTERNPROTO "../protos/PressBrake.proto"',
           "", "WorldInfo {\n  basicTimeStep 16\n}",
           "Viewpoint {\n  orientation -0.1652 0.0829 0.9828 2.225\n  position 2.3 -2.0 2.4\n}",
           "Background {\n  skyColor [ 0.72 0.76 0.8 ]\n}",
           "DirectionalLight {\n  direction 0.3 0.6 -0.75\n  intensity 2.2\n  ambientIntensity 0.9\n}",
           'Solid { name "floor" children [ Shape { appearance PBRAppearance { baseColor 0.45 0.45 0.46 roughness 0.9 '
           'metalness 0 } geometry Plane { size 9 9 } } ] }']
    bx, by, bz = L.ROBOT_BASE
    body = _box("pedestal", (0.30, 0.30, bz - 0.005), (bx, by, (bz - 0.005) / 2), dark, collide=False)
    sx, sy, sz = L.STACK
    body += _box("stack table", (0.50, 0.45, 0.03), (sx, sy, sz - 0.015), steel)
    body += _box("stack table leg", (0.08, 0.08, sz - 0.03), (sx, sy, (sz - 0.03) / 2), dark)
    # centring station: four pads, each carried from outside by a bracket and a thin post (open in the middle)
    frame, yaw = C.station_frame(), C.STATION[3]
    wx, wy, wz = C.PAD_SIZE

    def at(u, v, w):
        return tuple(sum(frame[i][k] * (u, v, w)[k] for k in range(3)) + frame[i][3] for i in range(3))

    n = 0
    for s_ in (-1, 1):
        for u in (-1, 1):
            n += 1
            body += _box("station pad %d" % n, C.PAD_SIZE, at(s_ * C.PAD_X, u * C.PAD_Y, -wz / 2), steel, yaw)
            body += _box("station bracket %d" % n, (C.POST_OUT, 0.025, 0.02),
                         at(s_ * (C.PAD_X + wx / 2 + C.POST_OUT / 2), u * C.PAD_Y, -wz / 2), dark, yaw)
            p = at(s_ * (C.PAD_X + wx / 2 + C.POST_OUT), u * C.PAD_Y, 0.0)
            body += _box("station post %d" % n, (0.024, 0.024, p[2] - 0.02), (p[0], p[1], (p[2] - 0.02) / 2), dark)
    px, py, _ = L.PALLET
    body += _box("pallet", (0.80, 1.20, C.PALLET_TOP), (px, py, C.PALLET_TOP / 2), wood)
    out.append(body.rstrip())
    out.append("DEF PRESS PressBrake {\n  translation %g %g 0\n}" % (L.PRESS_X, L.PRESS_BEND_Y))
    out.append("DEF SHEET BentSheet {\n  translation %.6g %.6g %.6g\n  rotation %.6g %.6g %.6g %.8g\n"
               "  length %g\n  width %g\n  thickness %g\n  bends [ %s ]\n  bendDirs [ %s ]\n  collision TRUE\n}"
               % ((sheet[0][3], sheet[1][3], sheet[2][3]) + tuple(sr)
                  + (L.SHEET_L, L.SHEET_W, L.SHEET_T, ", ".join("%g" % v for v in bending.bend_lines()),
                     ", ".join("%d" % d for d in bending.bend_dirs()))))
    out.append("""DEF ARM UR20Cad {
  translation %g %g %g
  rotation 0 0 1 %g
  name "ur20"
  controller "robot"
  controllerArgs [ "--part=%s" ]
  supervisor TRUE
  toolSlot [
    SheetVacuumGripper { }
    Receiver { name "plc_rx" channel 1 }
    Emitter { name "robot_tx" channel 2 }
    Receiver { name "ram_rx" channel 5 }
  ]
}""" % (bx, by, bz, L.ROBOT_YAW, L.PART))
    out.append("""Robot {
  name "test plc"
  controller "robot"
  controllerArgs [ "--test-plc" "--part=%s" ]
  supervisor TRUE
  children [
    Emitter { name "robot_cmd" channel 1 }
    Receiver { name "robot_evt" channel 2 }
    Emitter { name "press_cmd" channel 3 }
    Receiver { name "press_evt" channel 4 }
  ]
}""" % L.PART)
    return "\n".join(out) + "\n"


def write_world():
    path = os.path.join(ROOT, "worlds", "test_robot%s.wbt" % ("" if L.PART == "U" else "_" + L.PART))
    with open(path, "w") as fh:
        fh.write(world_text())
    print("wrote", path)


# ====================================================================== test driver
class Failed(Exception):
    pass


class TestPLC:
    def __init__(self):
        from controller import Supervisor
        self.sup = Supervisor()
        self.dt_ms = int(self.sup.getBasicTimeStep())
        dev = self.sup.getDevice
        self.cmd, self.evt = dev("robot_cmd"), dev("robot_evt")
        self.press_cmd, self.press_evt = dev("press_cmd"), dev("press_evt")
        for r in (self.evt, self.press_evt):
            r.enable(self.dt_ms)
        self.sheet = self.sup.getFromDef("SHEET")
        self.arm = self.sup.getFromDef("ARM")
        self.events, self.press_events = [], []
        self.checks, self.failures = 0, []
        self.monitor = None                  # (k, tracker, [max pos err, max ang err, max tcp err, samples])
        self.contacts = {}
        self.max_tcp_node_err = [0.0, 0.0]               # horizontal, vertical (mm)
        self.job_id = 0

    def check_panels(self, panels, text):
        """World poses of the PANEL_i handles (taken before the first bend) against bending.panel_pose of the fold read
        back from the node: the fold moves existing nodes, so the old handles must stay valid and exact."""
        thetas = bending.get_sheet_fold(self.sheet)
        T = pose_of(self.sheet)
        worst_mm, worst_rot = 0.0, 0.0
        for i, node in enumerate(panels):
            pos, R = bending.panel_pose(i, thetas)
            want = [T[r][3] + sum(T[r][c] * pos[c] for c in range(3)) for r in range(3)]
            worst_mm = max(worst_mm, math.dist(node.getPosition(), want) * 1e3)
            Rw = bending.mat_mul([row[:3] for row in T[:3]], R)
            o = node.getOrientation()
            worst_rot = max(worst_rot, max(abs(Rw[a][b] - o[3 * a + b]) for a in range(3) for b in range(3)))
        self.check(worst_mm < 0.05 and worst_rot < 1e-4,
                   "%s: PANEL_i old handles vs bending.panel_pose: max %.4f mm, %.1e rotation" % (text, worst_mm, worst_rot))

    def check(self, ok, text):
        self.checks += 1
        print("[test] %s %s" % ("PASS" if ok else "FAIL", text), flush=True)
        if not ok:
            self.failures.append(text)

    def tcp_position(self):
        """Looked up at every use: PROTO regeneration of the sheet invalidates the handles of PROTO-internal nodes."""
        return self.arm.getField("toolSlot").getMFNode(0).getFromProtoDef("TCP").getPosition()

    # ------------------------------------------------------------ stepping
    def ram_now(self):
        return self.sup.getFromDef("PRESS").getFromProtoDef("PUNCH_TIP").getPosition()[2] - L.DIE_TOP_Z

    def step(self, label=""):
        if self.sup.step(self.dt_ms) == -1:
            sys.exit(1)
        for r, store in ((self.evt, self.events), (self.press_evt, self.press_events)):
            while r.getQueueLength() > 0:
                store.append(json.loads(r.getString()))
                r.nextPacket()
        if self.monitor:
            self.measure_follow()
        for c in self.arm.getContactPoints(True):
            p = c.point
            if not (math.hypot(p[0] - L.ROBOT_BASE[0], p[1] - L.ROBOT_BASE[1]) < 0.2 and p[2] < L.ROBOT_BASE[2] + 0.02):
                key = (label, tuple(round(v, 1) for v in p))
                self.contacts[key] = self.contacts.get(key, 0) + 1
        if self.sup.getTime() > 400.0:
            self.check(False, "time limit reached")
            raise Failed()

    def measure_follow(self):
        k, tracker, stats = self.monitor
        angle = tracker.update(self.ram_now())
        wanted = C.press_sheet(k, angle)                 # agent B's own sheet pose at that angle
        grip = C.GRIPS[k]
        flat = K.mat_mul(K.inv(C.press_sheet(k)), C.tcp_on(C.press_sheet(k), grip))
        actual = pose_of(self.sheet)
        pos = math.dist([actual[i][3] for i in range(3)], [wanted[i][3] for i in range(3)])
        R = [[sum(actual[i][n] * wanted[j][n] for n in range(3)) for j in range(3)] for i in range(3)]
        ang = bending.axis_angle(R)[3]
        want_tcp = K.mat_mul(wanted, flat)
        tcp = math.dist(self.tcp_position(), [want_tcp[i][3] for i in range(3)])
        pos, ang, tcp = (v if math.isfinite(v) else math.inf for v in (pos, ang, tcp))     # invalid handle = failure
        stats[0], stats[1], stats[2] = max(stats[0], pos), max(stats[1], ang), max(stats[2], tcp)
        stats[3] += 1

    # ------------------------------------------------------------ jobs
    def wait(self, predicate, label, timeout=90.0, store=None):
        store = self.events if store is None else store
        t0 = self.sup.getTime()
        while True:
            for m in store:
                if predicate(m):
                    store.remove(m)
                    return m
            if self.sup.getTime() - t0 > timeout:
                self.check(False, "timeout waiting for %s" % label)
                raise Failed()
            self.step(label)

    def run_job(self, name, steps, expect_error=None, on_req=None, on_following=None):
        self.job_id += 1
        self.events.clear()
        self.cmd.send(json.dumps(dict(cmd="job", id=self.job_id, steps=steps)))
        t0 = self.sup.getTime()
        seen = []
        while True:
            m = self.wait(lambda m: True, name)
            seen.append(m)
            e = m["evt"]
            if e == "gripped":
                print("[test]      %s: gripped with channels %s" % (name, m["channels"]), flush=True)
            if e == "req" and on_req:
                on_req(m)
                self.cmd.send(json.dumps(dict(cmd="ack")))
            elif e == "following" and on_following:
                on_following(m["bend"])
            elif e == "followed":
                k, _, stats = self.monitor
                self.monitor = None
                self.check(abs(m["angle_deg"] - 90) < 0.2, "bend %d followed to %.3f deg" % (m["bend"], m["angle_deg"]))
                self.check(stats[0] < 0.004 and stats[2] < 0.004 and stats[1] < math.radians(2.0),
                           "follow bend %d: max error sheet %.2f mm / %.2f deg, TCP %.2f mm over %d steps"
                           % (k, stats[0] * 1e3, math.degrees(stats[1]), stats[2] * 1e3, stats[3]))
            elif e == "error":
                self.monitor = None
                if expect_error is not None:
                    self.check(expect_error in m["msg"], "refused as expected (%s): %s" % (name, m["msg"]))
                    return seen
                self.check(False, "%s: robot error at step %s: %s" % (name, m.get("step"), m["msg"]))
                raise Failed()
            elif e == "job_done":
                e = [v if math.isfinite(v) else math.inf for v in m["tcp_err_mm"]]
                err = (math.hypot(e[0], e[1]), abs(e[2]))
                self.max_tcp_node_err = [max(a, b) for a, b in zip(self.max_tcp_node_err, err)]
                self.check(expect_error is None, "%s done in %.1f s" % (name, self.sup.getTime() - t0))
                return seen

    def sheet_error(self, wanted):
        actual = pose_of(self.sheet)
        pos = math.dist([actual[i][3] for i in range(3)], [wanted[i][3] for i in range(3)])
        R = [[sum(actual[i][n] * wanted[j][n] for n in range(3)) for j in range(3)] for i in range(3)]
        return pos * 1e3, math.degrees(bending.axis_angle(R)[3])

    def set_sheet(self, T):
        self.sheet.getField("translation").setSFVec3f([T[0][3], T[1][3], T[2][3]])
        self.sheet.getField("rotation").setSFRotation(list(bending.axis_angle([r[:3] for r in T[:3]])))

    def bend_with_press(self, k):
        """Called when the robot is armed on the follow step: start the bend and the measurement."""
        mm, deg = self.sheet_error(C.press_sheet(k))
        self.check(mm < 1.0 and deg < 0.3, "bend %d: sheet at the backgauge within %.2f mm / %.2f deg" % (k, mm, deg))
        self.monitor = (k, bending.BendTracker(), [0.0, 0.0, 0.0, 0])
        angle = bending.interior_from_bend(L.BENDS[k]["angle"])
        self.press_cmd.send(json.dumps(dict(cmd="bend", k=k, angle=angle)))

    def backgauge(self, k):
        x = bending.flat_pattern()["backgauge"][k]
        r = 0.0 if x >= G.X_CLEAR - 1e-9 else G.R_CLEAR
        self.press_cmd.send(json.dumps(dict(cmd="backgauge", x=x, r=r)))
        m = self.wait(lambda m: m.get("evt") in ("backgauge_at", "error"), "backgauge", store=self.press_events)
        self.check(m["evt"] == "backgauge_at", "backgauge at %.0f mm: %s" % (x * 1e3, m.get("msg", "ok")))

    def pause_speed_busy(self):
        """hold / release_hold, speed override, busy refusal and joint steps given as q."""
        q = [C.Q_HOME[0] + 0.5] + C.Q_HOME[1:]
        start = self.tcp_position()
        self.events.clear()
        for m in (dict(cmd="hold"), dict(cmd="speed", value=0.5), dict(cmd="job", id=900, steps=[{"t": "joint", "q": q}]),
                  dict(cmd="job", id=901, steps=[{"t": "home"}])):
            self.cmd.send(json.dumps(m))
        m = self.wait(lambda m: m["evt"] == "error", "busy refusal", timeout=2.0)
        self.check(m["id"] == 901 and "busy" in m["msg"], "second job refused while busy: %s" % m["msg"])
        for _ in range(60):
            self.step("hold")
        self.check(math.dist(start, self.tcp_position()) < 1e-3, "no motion while held")
        t0 = self.sup.getTime()
        self.cmd.send(json.dumps(dict(cmd="release_hold")))
        m = self.wait(lambda m: m["evt"] == "job_done", "joint q")
        full = P.JointMove(C.Q_HOME, q).duration
        self.check(max(abs(a - b) for a, b in zip(m["q"], q)) < 0.002 and self.sup.getTime() - t0 > 1.9 * full,
                   "joint step with q reached, at half speed (%.2f s for a %.2f s move)" % (self.sup.getTime() - t0, full))
        self.cmd.send(json.dumps(dict(cmd="speed", value=1.0)))
        self.run_job("back home", [{"t": "home"}])

    # ------------------------------------------------------------ scenario
    def run(self):
        self.wait(lambda m: m["evt"] == "ready", "robot ready")
        self.wait(lambda m: m.get("evt") == "ready", "press ready", store=self.press_events)
        T = self.tcp_position()
        self.check(math.dist(T, [C.HOME_TCP[i][3] for i in range(3)]) < 0.002,
                   "robot starts at home, TCP at %s" % [round(v, 3) for v in T])
        # refusals
        self.run_job("vac_on in the air", [C.vac_on("top")], expect_error="not sealing")
        self.run_job("unreachable lin", [C.lin(K.pose((2.5, 2.0, 1.0), (0, 0, -1), (1, 0, 0)))], expect_error="PlanError")
        self.run_job("unknown step", [{"t": "dance"}], expect_error="unknown step")
        self.pause_speed_busy()
        # load: the PLC re-seats the blank against the corner stops while the robot waits
        load = C.job_load(0)
        picked = []
        self.run_job("load", load, on_req=lambda m: (picked.append(self.sheet_error(C.station_sheet(0))),
                                                     self.set_sheet(C.station_sheet(0))))
        self.check(bool(picked) and 3 < picked[0][0] < 12,
                   "blank set down on the centring station with the stack error (%.1f mm, %.2f deg), then re-seated"
                   % (picked[0] if picked else (0, 0)))
        self.run_job("follow away from the die", [{"t": "follow", "bend": 0}], expect_error="follow")
        panels = [self.sheet.getFromProtoDef("PANEL_%d" % i) for i in range(3)]      # before any bend
        self.check_panels(panels, "flat blank")
        for name, steps in C.cycle()[1:]:                     # load is done above
            if name.startswith("present"):
                k = int(name[-1])
                self.backgauge(k)
                self.run_job(name, steps, on_following=self.bend_with_press)
                got = [round(math.degrees(a), 2) for a in bending.get_sheet_fold(self.sheet)]
                self.check(abs(got[k] - 90) < 0.2, "sheet fold after bend %d: %s deg" % (k, got))
                self.check_panels(panels, "after bend %d" % k)
                self.wait(lambda m: m.get("evt") == "open", "press open", store=self.press_events)
            else:
                self.run_job(name, steps)
        self.check_panels(panels, "on the pallet")
        mm, deg = self.sheet_error(C.pallet_sheet(0))
        self.check(mm < 3.0 and deg < 0.5, "part on the pallet slot 0 within %.2f mm / %.2f deg" % (mm, deg))
        self.check(self.max_tcp_node_err[0] < 0.2 and self.max_tcp_node_err[1] < 2.0,
                   "DEF TCP node vs kinematics of the measured joints: max %.3f mm horizontal, %.3f mm vertical "
                   "(gravity sag of the physical joints)" % tuple(self.max_tcp_node_err))
        for (label, p), n in sorted(self.contacts.items())[:20]:
            print("[test] contact during %s near %s (%d steps)" % (label, p, n), flush=True)
        self.check(not self.contacts, "no physical contact of the arm or gripper with the cell (%d places)"
                   % len(self.contacts))
        print("[test] simulated time %.1f s" % self.sup.getTime(), flush=True)


def main():
    plc = TestPLC()
    try:
        plc.run()
    except Failed:
        pass
    except Exception:
        import traceback
        traceback.print_exc()
        plc.failures.append("exception")
    print("[test] %d checks, %d failures" % (plc.checks, len(plc.failures)), flush=True)
    plc.sup.simulationQuit(1 if plc.failures else 0)
    plc.sup.step(plc.dt_ms)


if __name__ == "__main__":
    if "--write-world" in sys.argv:
        write_world()
    else:
        main()
