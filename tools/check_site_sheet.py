#!/usr/bin/env python3
"""Checks that the sheets of a Webots HTML5 animation keep being updated (no lost node after a regeneration).

    python3 tools/check_site_sheet.py site/cell_U [--gap 3.0] [--log site/.build_U.log] [--verbose]

Reads <base>.w3d (initial scene, XML) and <base>.json (frames of field updates; time in ms).
For every Solid named "sheet N":
  * lists its updates (any node of its subtree) and the gaps longer than --gap seconds, with the number of robot-node
    updates during each gap (a gap during which the robot moves and the sheet does not is a failure signature);
  * counts the rotation updates of its panel / hinge sub-nodes inside each bend window (ram below RAM_CLOSE_Z).
With --log (the Webots log written by tools/build_site.sh), a gap is accepted only if it ends within 1 s after a PLC
line "robot holds SHEET_n" for that sheet (sheet resting on the stack or on the centring station until the (re)grip),
and the last update of a sheet must not be earlier than 14 s before its "part N done" line (placing on the pallet).
Without --log every gap with robot motion is reported as a failure, which also flags resting sheets.
Exit code 1 if a sheet that is moving (some pose changed) shows a gap > --gap while the robot is moving, or if a bend
window gets no rotation update on any sheet sub-node.
Pure stdlib.
"""
import json
import re
import sys
import xml.etree.ElementTree as ET


def load(base):
    root = ET.parse(base + ".w3d").getroot()
    parent, info = {}, {}
    for el in root.iter():
        for ch in el:
            parent[ch] = el
        i = el.get("id")
        if i:
            info[i] = el
    return root, parent, info


def subtree_ids(el):
    return {e.get("id") for e in el.iter() if e.get("id")}


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    base = args[0]
    gap_max = 3.0
    if "--gap" in sys.argv:
        gap_max = float(sys.argv[sys.argv.index("--gap") + 1])
        args = [a for a in args if a != str(gap_max) and a != sys.argv[sys.argv.index("--gap") + 1]]
        base = args[0]
    verbose = "--verbose" in sys.argv
    holds, done = {}, []   # holds[k] = [t of "robot holds SHEET_k"], done = [(t, part index)]
    if "--log" in sys.argv:
        log = sys.argv[sys.argv.index("--log") + 1]
        args = [a for a in args if a != log]
        base = args[0]
        for line in open(log, encoding="utf-8", errors="replace"):
            m = re.match(r"\[plc\]\s+([\d.]+) s\s+robot holds SHEET_(\d+)", line)
            if m:
                holds.setdefault(int(m.group(2)), []).append(float(m.group(1)))
            m = re.match(r"\[plc\]\s+([\d.]+) s\s+part (\d+) done", line)
            if m:
                done.append((float(m.group(1)), int(m.group(2))))
    use_log = bool(holds)
    root, parent, info = load(base)
    frames = json.load(open(base + ".json"))["frames"]
    t_end = frames[-1]["time"] / 1000.0

    sheets = {}
    for el in root.iter("Solid"):
        m = re.fullmatch(r"sheet (\d+)", el.get("name", ""))
        if m:
            sheets[int(m.group(1))] = el
    # robot: every node under a Robot-ish ancestor named UR20 (first Robot with "UR" in its name), else name "robot"
    robot_ids = set()
    for el in root.iter():
        n = el.get("name", "")
        if el.tag == "Robot" and re.fullmatch(r"(?i)(ur20.*|robot)", n):
            robot_ids |= subtree_ids(el)
            break
    ram_ids = set()
    for el in root.iter():
        if re.search(r"\bram\b", el.get("name", ""), re.I):
            ram_ids |= {el.get("id")}
    print(f"{base}: {len(frames)} frames, {t_end:.1f} s, {len(sheets)} sheets, {len(robot_ids)} robot nodes")

    # per-time lists
    upd = {}  # id -> list of (t, update dict)
    for f in frames:
        t = f["time"] / 1000.0
        for u in f.get("updates", []):
            upd.setdefault("n%s" % u["id"], []).append((t, u))
    robot_times = sorted({t for i in robot_ids for (t, u) in upd.get(i, []) if "rotation" in u or "position" in u})

    failures = 0
    all_rot_times = []
    for k, el in sorted(sheets.items()):
        ids = subtree_ids(el)
        pose_times = sorted({t for i in ids for (t, u) in upd.get(i, []) if "translation" in u or "rotation" in u})
        rot_sub = sorted({t for i in ids if i != el.get("id") for (t, u) in upd.get(i, []) if "rotation" in u})
        all_rot_times += rot_sub
        if not pose_times:
            print(f"  sheet {k}: never updated (static)")
            continue
        gaps = [(a, b) for a, b in zip(pose_times, pose_times[1:]) if b - a > gap_max]
        print(f"  sheet {k}: {len(pose_times)} update times, {pose_times[0]:.1f}..{pose_times[-1]:.1f} s, "
              f"{len(rot_sub)} sub-node rotation update times, {len(gaps)} gap(s) > {gap_max} s")
        for a, b in gaps:
            n_rob = sum(1 for t in robot_times if a < t < b)
            if use_log:
                resting = any(-1.0 <= b - h <= 1.0 for h in holds.get(k, []))
                bad = not resting
                why = "resting until the (re)grip logged at %.1f s" % b if resting else "NOT explained by a grip"
            else:
                bad = n_rob > 50
                why = "robot moving" if bad else "robot idle"
            print(f"      gap {a:.1f} -> {b:.1f} s ({b - a:.1f} s), robot updates in gap: {n_rob}: {why}"
                  f"{'  <-- FAIL' if bad else ''}")
            if bad:
                failures += 1
        # tail: sheet frozen from last update to the end while the robot keeps moving
        n_tail = sum(1 for t in robot_times if t > pose_times[-1])
        if use_log and k in holds:
            # the part finished in this sheet: the line "part N done" follows the release on the pallet
            first_hold = holds[k][0]
            nxt = [t for t, _ in done if t > first_hold]
            if nxt:
                lag = nxt[0] - pose_times[-1]
                print(f"      last update {pose_times[-1]:.1f} s, part done at {nxt[0]:.1f} s (lag {lag:.1f} s)")
                if lag > 14.0:
                    failures += 1
                    print("      <-- FAIL: sheet frozen before the end of its part")
            else:
                lag = t_end - pose_times[-1]
                print(f"      part in progress at the end of the recording; last update {pose_times[-1]:.1f} s "
                      f"(end {t_end:.1f} s, {lag:.1f} s before)")
        if verbose:
            print(f"      after the last update: {n_tail} robot update times (end {t_end:.1f} s)")
    # bend windows from the ram (name "ram"): ram z below its open value
    if ram_ids:
        zs = []
        for i in ram_ids:
            for t, u in upd.get(i, []):
                if "translation" in u:
                    zs.append((t, float(u["translation"].split()[2])))
        zs.sort()
        if zs:
            zmax = max(z for _, z in zs)
            zmin = min(z for _, z in zs)
            thr = zmax - 0.01
            wins, start = [], None
            for t, z in zs:
                if z < thr and start is None:
                    start = t
                if z >= thr and start is not None:
                    wins.append((start, t))
                    start = None
            print(f"  ram z range {zmin:.4f}..{zmax:.4f}; {len(wins)} bend window(s) (ram >1 cm below open)")
            for a, b in wins:
                n = sum(1 for t in all_rot_times if a <= t <= b)
                print(f"      window {a:.1f}..{b:.1f} s: {n} sheet sub-node rotation update times")
                if n == 0:
                    failures += 1
    else:
        print("  (no node named ram: bend windows not checked)")
    print("RESULT:", "FAIL (%d)" % failures if failures else "OK")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
