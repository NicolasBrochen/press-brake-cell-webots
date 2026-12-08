"""Video supervisor of the press-brake cell (owner: agent A). Added by tools/record_video.sh to a COPY of the world.

    controllerArgs: <movie file> <acceleration> <part letter>

Records the production of the first part (1920 x 1080; WorldInfo.FPS gives 25 frames/s), then quits Webots. The camera
shot and the caption follow the cell: the supervisor only listens to the radio channels (PLC -> robot jobs 1, robot
events 2, press events 4, ram broadcast 5), it never commands anything. Each job of cell_poses.cycle() has a shot.
`acceleration` > 1 makes a time-lapse, used to check the framing.
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
for _d in ("robot", "common", "press_brake"):
    sys.path.insert(0, os.path.join(HERE, "..", _d))

from controller import Supervisor               # noqa: E402

import bending                                  # noqa: E402
import cell_poses as C                          # noqa: E402

WIDTH, HEIGHT, QUALITY = 1920, 1080, 90
END_HOLD = 4.0                  # s of final shot after the part is on the pallet
WATCHDOG = 300.0

# Four shots: overview (start and end), stations (stack and centring station), press (one angle per bend, the punch and
# the gripper hiding each other from a single one) and pallet.
# name: (position, target, field of view) at the start and at the end of the move, move duration (s)
SHOTS = {
    "overview": (((3.6, -3.9, 3.4), (-0.20, 0.55, 1.15), 1.00), ((3.0, -3.7, 3.1), (-0.35, 0.50, 1.10), 0.95), 6.0),
    "stations": (((-2.15, -1.65, 2.40), (-0.85, 0.15, 0.82), 0.84), ((-2.05, -1.35, 2.18), (-0.90, 0.25, 0.84), 0.80), 14.0),
    "bend_a":   (((0.95, 0.15, 2.20), (-0.05, 0.92, 1.06), 0.65), ((0.55, 0.52, 1.95), (0.00, 0.99, 1.11), 0.55), 5.5),
    "bend_b":   (((1.30, 0.05, 1.55), (0.00, 0.92, 1.05), 0.65), ((0.98, 0.45, 1.30), (0.00, 0.99, 1.09), 0.62), 5.5),
    "pallet":   (((2.25, -1.85, 2.15), (0.75, -0.25, 0.45), 0.85), ((1.95, -1.55, 1.70), (0.95, -0.40, 0.30), 0.75), 10.0),
    "end":      (((2.00, -1.80, 1.90), (0.80, -0.30, 0.35), 0.80), ((3.20, -3.50, 3.10), (-0.10, 0.40, 0.90), 0.95), END_HOLD),
}


def job_look(name, part):
    """(shot, caption) of a job of cell_poses.cycle(). The Z profile turns the part over between its two bends."""
    z = part == "Z"
    if name == "load":
        return "stations", "Picking the blank from the stack and squaring it on the centring station"
    if name.startswith("present"):
        k = int(name[-1])
        if z and k == 1:
            return "bend_b", "Bend 2 (opposite way): part turned over, bent with sheet following"
        return ("bend_a" if k == 0 else "bend_b"), "Bend %d: against the backgauge, bending with sheet following" % (k + 1)
    if name.startswith("retract"):
        k = int(name[-1])
        return ("bend_a" if k == 0 else "bend_b"), "Bend %d done: backing out of the press" % (k + 1)
    if name == "regrip":
        return "stations", ("Centring station: regripping the web from above, flange up" if z
                            else "Back to the centring station and regrip")
    if name == "deposit":
        return "pallet", "Placing the part on the pallet"
    return "stations", name                      # unknown job: show its name rather than a wrong sentence


def look_rotation(pos, tgt):
    """Axis-angle of an ENU Viewpoint (looks along +x, up +z) aimed at `tgt`."""
    d = [tgt[i] - pos[i] for i in range(3)]
    yaw = math.atan2(d[1], d[0])
    pitch = math.atan2(-d[2], math.hypot(d[0], d[1]))
    cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    w, x, y, z = cy * cp, -sy * sp, cy * sp, sy * cp            # quaternion of Rz(yaw) Ry(pitch)
    n = math.sqrt(x * x + y * y + z * z)
    return [0.0, 0.0, 1.0, 0.0] if n < 1e-9 else [x / n, y / n, z / n, 2.0 * math.atan2(n, w)]


def mix(a, b, u):
    return [x + (y - x) * u for x, y in zip(a, b)]


def main():
    movie, acceleration, part = sys.argv[1], int(sys.argv[2]), sys.argv[3]
    sup = Supervisor()
    dt = int(sup.getBasicTimeStep())
    names = [n for n, _ in C.cycle(0, 5, "SHEET_5")]
    radios = {}
    for channel in (1, 2, 4, 5):
        radios[channel] = sup.getDevice("rx%d" % channel)
        radios[channel].enable(dt)
    view = sup.getFromDef("VIEWPOINT")
    position, orientation = view.getField("position"), view.getField("orientation")
    fov = view.getField("fieldOfView")

    shot, shot_t0, caption = "overview", 0.0, "Robotic press-brake cell: UR20 and press brake, %s" % (
        "Z profile" if part == "Z" else "U channel")
    job, intro, finished_at, angle_text, tracker = None, 5.0, None, "", None
    shown = None

    def frame(t):
        start, end, duration = SHOTS[shot]
        u = min(1.0, max(0.0, (t - shot_t0) / duration))
        u = u * u * (3.0 - 2.0 * u)
        p, target = mix(start[0], end[0], u), mix(start[1], end[1], u)
        widen = 1.0
        if part == "Z" and shot.startswith("bend"):             # wider blank: aim and open towards the robot side
            target[1] -= 0.05
            widen = 1.15
        position.setSFVec3f(p)
        orientation.setSFRotation(look_rotation(p, target))
        fov.setSFFloat((start[2] + (end[2] - start[2]) * u) * widen)

    def label(text):
        nonlocal shown
        if text == shown:
            return
        shown = text
        sup.setLabel(11, text, 0.0215, 0.9025, 0.085, 0x000000, 0.0, "Arial")      # shadow
        sup.setLabel(12, text, 0.02, 0.90, 0.085, 0xFFFFFF, 0.0, "Arial")

    def switch(new_shot, t):
        nonlocal shot, shot_t0
        if new_shot != shot:
            shot, shot_t0 = new_shot, t

    frame(0.0)
    label(caption)
    sup.step(dt)
    sup.movieStartRecording(movie, WIDTH, HEIGHT, 0, QUALITY, acceleration, False)
    while sup.step(dt) != -1:
        t = sup.getTime()
        for channel, receiver in radios.items():
            while receiver.getQueueLength() > 0:
                m = json.loads(receiver.getString())
                receiver.nextPacket()
                if finished_at is not None:
                    continue                                    # the PLC already starts the next part
                if channel == 1 and m.get("cmd") == "job":
                    job = names[(m["id"] - 1) % len(names)]
                    angle_text = ""
                    print("[video] %7.2f s job %s" % (t, job), flush=True)
                elif channel == 5:
                    if m.get("phase") == "approach" and (tracker is None or tracker[0] != m["k"]):
                        tracker = (m["k"], bending.BendTracker())
                    if tracker:
                        a = math.degrees(tracker[1].update(m["ram"]))
                        angle_text = "" if a > 179.5 else "  -  angle %.0f°" % a
                elif channel == 2 and m.get("evt") == "job_done" and m.get("id") == len(names):
                    finished_at = t
                    switch("end", t)
                    caption, angle_text = "Part done: two %s90° bends, cycle time %.0f s" % (
                        "opposite " if part == "Z" else "", t), ""
                    print("[video] %7.2f s part finished" % t, flush=True)
        if finished_at is None and job is not None and t >= intro:
            new_shot, caption = job_look(job, part)
            switch(new_shot, t)
        frame(t)
        label(caption + angle_text)
        if (finished_at is not None and t >= finished_at + END_HOLD) or t > WATCHDOG:
            break
    sup.movieStopRecording()
    while not sup.movieIsReady():
        if sup.step(dt) == -1:
            break
    failed = sup.movieFailed() or finished_at is None
    print("[video] movie %s after %.1f s of simulation" % ("FAILED" if failed else "ready", sup.getTime()), flush=True)
    for _ in range(50):                 # let Webots forward the line above before it quits (the script checks it)
        sup.step(dt)
    sup.simulationQuit(1 if failed else 0)
    sup.step(dt)


if __name__ == "__main__":
    main()
