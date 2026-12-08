# Report, agent C, round 5 — Z with a wider web, grip from below

## Conclusion
**Update: confirmed on the project (see "Round 5 bis" at the end of the report). The Z is produced on the official
world, 6 parts, 0 faults, 0 contacts; agent A can make the Z video.** The text below dates from before this change.

**A 235 mm web is not enough: on the official Z world, no part is produced.** At bend 2, wrist 2 hits the press table
(contact in Webots at the presentation, `present1`).

**With a 275 mm web (395 mm blank) everything passes, but this result is validated on a COPY of the project, not on the
project**: 6 parts, 0 faults, 0 contacts, 85.3 s per part, and the holding safety factor at bend 2 goes from 1.16 to
**at least 6.5**.

**To be done by the master**: `PART_BLANK_W = {"U": 0.300, "Z": 0.395}` in `layout.py`, then regenerate
`bending_cell_Z.wbt` (request 21). No code to change.

**Then a confirmation run on the project**, which I can launch on request (otherwise the master):
```
BENDING_PART=Z uv run --no-project --with numpy --with scipy tools/check_reach.py
BENDING_PART=Z python3 controllers/robot/test_plc.py --write-world
webots --batch --mode=fast --no-rendering --stdout --stderr worlds/test_robot_Z.wbt
CELL_PLC_QUIT=1 webots --batch --mode=fast --no-rendering --stdout --stderr worlds/bending_cell_Z.wbt
```
**Agent A must wait for this run to pass before the Z video.**

## Why 235 mm is not enough
The short side of the VGP20 (184 mm) does fit between the die holder and the hanging flange. But the gripper is
straight: the wrist hangs **right under the grip**, and the table sticks out to 108 mm in front of the bend line.

| Centre of the field to the bend line | Margin of wrist 2 | Web needed |
|---|---|---|
| 139 mm (web 235) | **-29 mm** | 235 mm |
| 165 mm | -3 mm | 261 mm |
| 170 mm | +2 mm | 266 mm |
| 177 mm (web 275, chosen) | about +9 mm | 275 mm |

Minimum about 267 mm; I propose 275 mm to keep about 9 mm on the press side and 6 mm on the flange side. Same result in
both orientations of the gripper. Agent B's estimate (grip possible from 235 mm) concerned the gripper alone.

## Verified facts
**Official world (web 235)** — `CELL_PLC_QUIT=1 webots --batch --mode=fast --no-rendering --stdout --stderr
worlds/bending_cell_Z.wbt`: `FAULT: contact of the arm / gripper with the cell at (-0.075, 0.942, 0.853) during
present1`, 0 parts. `check_reach.py`: arm / press -30.7 mm.

**Web 275** — on a temporary working copy (it may disappear; the project is not modified). To make it again: copy
`controllers/`, `protos/` and `tools/` into an empty folder with a `worlds/` subfolder, replace `"Z": 0.355` with
`"Z": 0.395` there in `controllers/common/layout.py`, run `BENDING_PART=Z python3 tools/gen_world.py`, then the four
commands above in that folder. Results:
- `check_reach.py`: `ALL CHECKS PASSED`; channels ABCD at bend 2.
- `test_robot_Z.wbt`: 30 checks, 0 failures; following 1.02 mm / 0.45°.
- Production: 6 parts, 84.9 / 85.3 / 85.7 s, `faults: none ; arm contacts: 0`.
- Holding at bend 2 (method of `report_C4` extended to the 16 cups: 60 % vacuum, 450 mm² per cup, accelerations of the
  actual paths; offline calculation): demand / capacity 0.15 at worst, slip 0.12.

**U (non-regression)**: job list identical to the previous one; `check_reach.py` passes; production 6 parts, 78.5 s,
`faults: none ; arm contacts: 0`.

Code: `cell_poses.py` `03a63e2f`, `robot.py` `75feb511`, `cell_plc.py` `24bdc0a0`, `check_reach.py` `80154668`;
official `layout.py` `18b70883`, press `e7bfb016`, worlds U `7ac89c65`, Z `0e27bdd5`.

## Z sequence (same job list as the U)
Bend 1 as the U → set down on the centring station, flange up → get out from underneath → grip of the web **from above**
(4 channels, long side along the bend) → turn over on the way to the press: the same grip ends up **underneath** →
bend 2 with following → turn over again and place on the pallet.

**Z pallet**: 2 columns (computed from the width of the part) x 2 rows x 3 layers = 12 parts. Web slightly tilted,
flange 1 on top; the layers nest. Parts 5 and 6 of the run are on layer 2.

## Modified files
- `controllers/robot/cell_poses.py`: Z branch rewritten (the grip on the flange and the `unload` job are removed).
- `tools/check_reach.py`: new check of the gripper against the **other faces of the held part** (the flange is 6 mm
  away).

## Limits
- As long as `layout.py` is not changed, the Z world of the project stays in fault.
- The stack table (400 mm) leaves only 2.5 mm on each side with the 395 mm blank (no effect in simulation).
- I deleted `worlds/test_robot_Z.wbt` (round 4, out of date: 300 mm blank and grip on the flange); the command above
  regenerates it.
- Tight margins at bend 2: 6 mm to the flange, about 9 mm to the table, computed on envelopes.
- Faults and restart never tried on the Z; not replayed on the U (PLC and robot unchanged).
- No rendering looked at.

## Round 5 bis: done
`layout.py` at `"Z": 0.395` and stack table at 0.45 m (request 22, applied by agent B, worlds regenerated). Table
dimension carried over into `check_reach.py` and into the robot bench (`test_plc.py`). No other code change.

| On the project | U (non-regression) | Z |
|---|---|---|
| `check_reach.py` | `ALL CHECKS PASSED` | `ALL CHECKS PASSED` |
| Production, 6 parts | 78.2 / 78.5 / 78.9 s | 84.9 / 85.3 / 85.7 s |
| Bends | 89.99° | 89.99° |
| Faults / contacts | none / 0 | none / 0 |
| Robot bench | not replayed (state of round 4) | 30 checks, 0 failures; following 1.02 mm / 0.45° |

Commands: `BENDING_PART=U|Z uv run --no-project --with numpy --with scipy tools/check_reach.py`;
`CELL_PLC_QUIT=1 webots --batch --mode=fast --no-rendering --stdout --stderr worlds/bending_cell.wbt` (and
`bending_cell_Z.wbt`); `worlds/test_robot_Z.wbt`.

Versions: `cell_poses.py` `03a63e2f`, `robot.py` `75feb511`, `cell_plc.py` `24bdc0a0`, `check_reach.py` `8e64d413`,
`layout.py` `1a827359`, press `e7bfb016`, worlds U `4f8495cf`, Z `d4abf345`.

Still true: the holding at bend 2 is an offline calculation; faults and restart have never been tried on the Z; no
rendering looked at.
