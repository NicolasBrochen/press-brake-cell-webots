"""Test supervisor of worlds/test_press.wbt (owner: agent A).

Plays the PLC: checks the PROTO geometry against layout.py, moves the backgauge, runs two bends (interior angle
90 deg, then 135 deg so that a bend angle / interior angle mix-up cannot go unnoticed), provokes the refusals, and
checks the events, the phase durations, the channel-5 ram trace and the part angle a listener gets from it.
Quits Webots with status 0 (all checks passed) or 1.
"""
import json
import math
import os
import sys

from controller import Supervisor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "press_brake"))
import press_geometry as G  # noqa: E402
from motion import Move  # noqa: E402
from press_geometry import L  # noqa: E402

import bending  # noqa: E402

sup = Supervisor()
DT_MS = int(sup.getBasicTimeStep())
DT = DT_MS / 1000.0
tx = sup.getDevice("tx")
rx = sup.getDevice("rx")
ram_rx = sup.getDevice("ram_rx")
rx.enable(DT_MS)
ram_rx.enable(DT_MS)

events = []          # (time, message) from channel 4
trace = []           # (time, message) from channel 5
failures = []
n_checks = 0


def check(ok, text):
    global n_checks
    n_checks += 1
    print("[test] %s %s" % ("PASS" if ok else "FAIL", text), flush=True)
    if not ok:
        failures.append(text)


def finish():
    print("[test] %d checks, %d failures" % (n_checks, len(failures)), flush=True)
    sup.simulationQuit(1 if failures else 0)
    sup.step(DT_MS)
    sys.exit(0)


def step():
    if sup.step(DT_MS) == -1:
        sys.exit(1)
    for receiver, store in ((rx, events), (ram_rx, trace)):
        while receiver.getQueueLength() > 0:
            store.append((sup.getTime(), json.loads(receiver.getString())))
            receiver.nextPacket()
    if sup.getTime() > 60.0:
        check(False, "watchdog: simulation time > 60 s")
        finish()


def send(**msg):
    tx.send(json.dumps(msg))


def wait_event(name, start, timeout=15.0):
    """First event `name` at index >= start of the event list; returns (index, time, message)."""
    t0, i = sup.getTime(), start
    while True:
        while i < len(events):
            if events[i][1]["evt"] == name:
                return i, events[i][0], events[i][1]
            i += 1
        if sup.getTime() - t0 > timeout:
            check(False, "timeout waiting for event %r (got %s)" % (name, [e[1] for e in events[start:]]))
            finish()
        step()


def expect_refusal(label, **msg):
    n = len(events)
    send(**msg)
    _, _, evt = wait_event("error", n, 2.0)
    check(True, "%s refused: %s" % (label, evt["msg"]))


def position(def_):
    return press.getFromProtoDef(def_).getPosition()


def touches(point):
    """Contacts of the small probe body placed at `point`: is there a collision box of the press there?"""
    probe = sup.getFromDef("PROBE")
    probe.getField("translation").setSFVec3f(list(point))
    probe.resetPhysics()
    step()
    n = len(probe.getContactPoints())
    probe.getField("translation").setSFVec3f([0.0, -2.0, 3.0])
    probe.resetPhysics()
    return n > 0


def check_boxes():
    """The collision boxes exist, are detected, and follow their axis (punch tip and finger stop used as references)."""
    tip, stop = position("PUNCH_TIP"), position("FINGER_STOP_R")

    def at(ref, dx, dy, dz):
        return (ref[0] + dx, ref[1] + dy, ref[2] + dz)

    for label, point, want in (
            ("punch", at(tip, 0.3, 0.0, 0.06), True),
            ("punch holder", at(tip, 0.3, -0.040, G.PUNCH_H + 0.06), True),
            ("upper beam", at(tip, 0.3, 0.0, G.PUNCH_H + 0.5), True),
            ("free space in front of the punch", at(tip, 0.3, -0.030, 0.06), False),
            ("free space just under the punch tip", at(tip, 0.3, 0.0, -0.010), False),
            ("finger stop block", at(stop, 0.0, 0.013, 0.004), True),
            ("finger ledge", at(stop, 0.0, -0.025, -0.005), True),
            ("finger beam", at(stop, 0.5, 0.28, -0.10), True),
            ("free space above the finger ledge", at(stop, 0.0, -0.025, 0.012), False),
            ("X carriage", (L.PRESS_X + 1.25, stop[1] + 0.28, L.DIE_TOP_Z - 0.5), True)):
        got = touches(point)
        check(got == want, "collision box %s: %s" % (label, "contact" if got else "no contact"))


def check_position(def_, want, tol=1e-4):
    got = position(def_)
    err = max(abs(a - b) for a, b in zip(got, want))
    check(err < tol, "%s at (%.4f, %.4f, %.4f), expected (%.4f, %.4f, %.4f)" % ((def_,) + tuple(got) + tuple(want)))


def check_duration(label, got, want, steps=3):
    check(abs(got - want) <= steps * DT + 1e-6,
          "%s: %.3f s (profile %.3f s, tolerance %.3f s)" % (label, got, want, steps * DT))


def backgauge(x, r=None):
    """Move the backgauge and check arrival, duration and the finger positions."""
    x0 = position("FINGER_STOP_L")[1] - L.PRESS_BEND_Y
    r0 = position("FINGER_STOP_L")[2] - L.DIE_TOP_Z
    n, t0 = len(events), sup.getTime()
    msg = dict(cmd="backgauge", x=x)
    if r is not None:
        msg["r"] = r
    send(**msg)
    r1 = r0 if r is None else r
    unsafe = 0
    while not any(e[1]["evt"] == "backgauge_at" for e in events[n:]):
        step()
        p = position("FINGER_STOP_L")
        unsafe += p[1] - L.PRESS_BEND_Y < G.X_CLEAR - 1e-4 and p[2] - L.DIE_TOP_Z < G.R_CLEAR - 1e-4
        if sup.getTime() - t0 > 10.0:
            break
    check(unsafe == 0, "finger ledge never over the die while lowered (%d steps)" % unsafe)
    _, t1, evt = wait_event("backgauge_at", n)
    tx_, tr_ = Move(x0, x, G.BG_VMAX_X, G.BG_ACC_X).duration, Move(r0, r1, G.BG_VMAX_R, G.BG_ACC_R).duration
    staged = (x0 < G.X_CLEAR - 1e-6) != (x < G.X_CLEAR - 1e-6)
    check_duration("backgauge to x=%.3f r=%.3f%s" % (x, r1, " (staged)" if staged else ""), t1 - t0,
                   tx_ + tr_ if staged else max(tx_, tr_), steps=4 if staged else 3)    # one more step per stage
    check(abs(evt["x"] - x) < 1e-4 and abs(evt["r"] - r1) < 1e-4, "backgauge_at reports %s" % evt)
    for def_, s in (("FINGER_STOP_L", -1), ("FINGER_STOP_R", 1)):
        check_position(def_, (L.PRESS_X + s * G.FINGER_X, L.PRESS_BEND_Y + x, L.DIE_TOP_Z + r1))


def bend(k, angle, interlocks=False):
    """One bend cycle with all its checks. `angle` = interior angle wanted after springback."""
    target = -bending.penetration_for_angle(angle)
    n, n_trace, t0 = len(events), len(trace), sup.getTime()
    send(cmd="bend", k=k, angle=angle)
    i1, t1, pinched = wait_event("pinched", n)
    check(pinched["k"] == k and abs(pinched["ram"] - L.SHEET_T) < 5e-5,
          "pinched k=%d with ram %.3f mm (sheet thickness %.3f mm)" % (pinched["k"], pinched["ram"] * 1e3,
                                                                      L.SHEET_T * 1e3))
    if interlocks:
        expect_refusal("second bend during a cycle", cmd="bend", k=9, angle=angle)
        expect_refusal("backgauge while the ram closes", cmd="backgauge", x=0.1)
    i2, t2, bent = wait_event("bent", i1 + 1)
    tip = position("PUNCH_TIP")
    check(bent["k"] == k and abs(bent["ram"] - target) < 5e-5,
          "bent k=%d, angle %.1f deg: ram %.3f mm (target %.3f mm)" % (k, math.degrees(angle), bent["ram"] * 1e3,
                                                                      target * 1e3))
    check(abs(tip[2] - L.DIE_TOP_Z - target) < 5e-5, "punch tip at the bottom: z = %.5f m" % tip[2])
    if interlocks:                                   # free space when the ram is open, inside the punch box down here
        check(touches((tip[0] + 0.3, tip[1], tip[2] + 0.018)), "punch collision box follows the ram down")
    if interlocks:
        while not trace or trace[-1][1]["phase"] != "return":
            step()
        expect_refusal("backgauge into the punch path while the ram goes up", cmd="backgauge",
                       x=L.BACKGAUGE_RANGE[0], r=G.R_CLEAR)
    i3, t3, opened = wait_event("open", i2 + 1)
    check(opened["k"] == k, "open k=%d" % opened["k"])
    names = [e[1]["evt"] for e in events[n:i3 + 1] if e[1]["evt"] != "error"]
    check(names == ["pinched", "bent", "open"], "event order %s" % names)
    check_position("PUNCH_TIP", (L.PRESS_X, L.PRESS_BEND_Y, L.DIE_TOP_Z + L.RAM_OPEN))

    check_duration("command -> pinched", t1 - t0, Move(L.RAM_OPEN, L.SHEET_T, L.RAM_FAST, G.RAM_ACC_FAST).duration)
    check_duration("pinched -> bent", t2 - t1,
                   G.PINCH_DWELL + Move(L.SHEET_T, target, L.RAM_BEND, G.RAM_ACC_BEND).duration)
    up = target + G.DECOMPRESSION
    check_duration("bent -> open", t3 - t2,
                   G.BOTTOM_DWELL + Move(target, up, L.RAM_BEND, G.RAM_ACC_BEND).duration
                   + Move(up, L.RAM_OPEN, L.RAM_RETURN, G.RAM_ACC_FAST).duration)
    print("[test] cycle k=%d total %.3f s" % (k, t3 - t0), flush=True)

    for _ in range(3):
        step()
    samples = trace[n_trace:]
    check_trace(samples, k, target)
    tracker = bending.BendTracker()
    for _, m in samples:
        tracker.update(m["ram"])
    check(abs(tracker.angle - angle) < math.radians(0.05),
          "listener (BendTracker) ends at %.3f deg interior, commanded %.3f deg"
          % (math.degrees(tracker.angle), math.degrees(angle)))


def check_trace(samples, k, target):
    msgs = [m for _, m in samples]
    times = [t for t, _ in samples]
    gaps = [b - a for a, b in zip(times, times[1:])]
    check(bool(gaps) and max(gaps) < 1.5 * DT and min(gaps) > 0.5 * DT,
          "channel 5: %d messages, one per step" % len(msgs))
    check(all(m["k"] == k for m in msgs), "channel 5: k=%d everywhere" % k)
    phases = [p for i, p in enumerate(m["phase"] for m in msgs) if i == 0 or p != msgs[i - 1]["phase"]]
    check(phases == ["approach", "pinch", "bend", "hold", "release", "return", "open"], "phases %s" % phases)
    z = [m["ram"] for m in msgs]
    check(abs(z[0] - L.RAM_OPEN) < 1e-4 and abs(z[-1] - L.RAM_OPEN) < 1e-4, "trace starts and ends open")
    check(abs(min(z) - target) < 5e-5, "trace lowest point %.3f mm" % (min(z) * 1e3))
    v = [(b - a) / DT for a, b in zip(z, z[1:])]
    slow = ("pinch", "bend", "hold", "release")
    worst = {"slow": [0.0, 0.0], "fast": [0.0, 0.0]}                 # [speed, speed change per step]
    for i in range(1, len(v)):
        # v[i] - v[i-1] spans samples i-1..i+1. A sample that changes phase is the END point of the previous move, so
        # the span is slow only if both samples i-1 and i already belong to a slow phase.
        group = "slow" if msgs[i - 1]["phase"] in slow and msgs[i]["phase"] in slow else "fast"
        worst[group][0] = max(worst[group][0], abs(v[i]))
        worst[group][1] = max(worst[group][1], abs(v[i] - v[i - 1]))
    for group, vmax, acc in (("fast", max(L.RAM_FAST, L.RAM_RETURN), G.RAM_ACC_FAST),
                             ("slow", L.RAM_BEND, G.RAM_ACC_BEND)):
        speed, dv = worst[group]
        check(speed <= vmax * 1.001 and dv <= acc * DT * 1.02 + 2e-5,
              "%s phases: max speed %.4f m/s (limit %.3f), max speed change %.5f m/s per step (limit %.5f)"
              % (group, speed, vmax, dv, acc * DT))


# ---------------------------------------------------------------- scenario
press = sup.getFromDef("PRESS")
step()
check_position("BEND_ORIGIN", (L.PRESS_X, L.PRESS_BEND_Y, L.DIE_TOP_Z))
check_position("PUNCH_TIP", (L.PRESS_X, L.PRESS_BEND_Y, L.DIE_TOP_Z + L.RAM_OPEN))
check_position("FINGER_STOP_L", (L.PRESS_X - G.FINGER_X, L.PRESS_BEND_Y + G.BG_X0, L.DIE_TOP_Z + G.BG_R0))
with open(os.path.join(HERE, "..", "..", "protos", "meshes", "amada", "amada.json")) as fh:
    feet = L.DIE_TOP_Z - json.load(fh)["floor_below_die_top"]
check(abs(feet) < 1e-3, "feet of the machine on the floor (%.1f mm)" % (feet * 1e3))
wait_event("ready", 0, 5.0)
check(True, "press ready")
check_boxes()

expect_refusal("backgauge x beyond range", cmd="backgauge", x=L.BACKGAUGE_RANGE[1] + 0.05)
expect_refusal("backgauge r beyond range", cmd="backgauge", x=0.1, r=0.5)
expect_refusal("angle too sharp for air bending in this die", cmd="bend", k=0, angle=math.radians(60))
expect_refusal("flat angle (nothing to bend)", cmd="bend", k=0, angle=math.pi)
expect_refusal("unknown command", cmd="jump")
backgauge(L.BACKGAUGE_RANGE[1])
expect_refusal("lowered finger over the die", cmd="backgauge", x=L.BACKGAUGE_RANGE[0])
backgauge(L.BACKGAUGE_RANGE[0], r=G.R_CLEAR)                       # into the die zone: lifts first
expect_refusal("bend with the fingers under the punch", cmd="bend", k=0, angle=math.pi / 2)
expect_refusal("raised finger against the open punch", cmd="backgauge", x=L.BACKGAUGE_RANGE[0], r=G.BG_R_RANGE[1])
backgauge(L.BACKGAUGE_RANGE[0], r=G.R_MAX_NEAR)                    # highest finger allowed under the punch
backgauge(L.BACKGAUGE_RANGE[1], r=0.0)                             # out of it: lowers last
backgauge(L.BENDS[0]["dist"], r=0.03)
backgauge(L.BENDS[0]["dist"], r=0.0)
check_boxes()                                       # again, the backgauge having moved
bend(0, bending.interior_from_bend(L.BENDS[0]["angle"]), interlocks=True)
backgauge(L.BENDS[1]["dist"])
bend(1, math.radians(135))
finish()
