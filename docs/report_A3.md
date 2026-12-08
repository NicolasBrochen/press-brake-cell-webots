# Agent A report, round 3 — collision boxes and sweeps

*French original: [report_A3.fr.md](report_A3.fr.md).*

The press now has collision boxes on the ram, the punch and the backgauge. The production of the six parts passes with
these boxes: **0 fault, 0 contact**.

## Verified facts
- Production: `CELL_PLC_QUIT=1 webots --batch --mode=fast --no-rendering --stdout --stderr --port=1265
  worlds/bending_cell.wbt`: exit status 0, 6 parts, cycle 78.2 / 78.5 / 78.9 s (min / mean / max), bends at 89.99°,
  `faults: none ; arm contacts: 0 ; blanks taken out: none`.
  - `cell_plc.py` having been modified during a first run (also successful), the figures above are those of a second run:
    `PressBrake.proto` (`e7bfb016…`), `cell_plc.py` (`5011c900…`), controllers and world unchanged from start to end
    (hashes checked again).
- `webots --batch --mode=fast --no-rendering --stdout --stderr worlds/test_press.wbt`: 106 checks, 0 failures at 8, 16
  and 32 ms, no warning.
  - **The boxes really are detected**: a probe ball with physics, placed inside the punch, the punch holder, the upper
    beam, the fingers, the finger beam and the carriage, produces a contact; placed in the neighbouring empty spaces,
    none. Checked again after moving the backgauge, and with the ram down.
- `python3 controllers/press_brake/check_clearance.py`: 0 crossing. Closest to the sheet: ram boxes 2.5 mm while
  bending and 3.9 mm on the return stroke, finger boxes 0.5 mm.
- `--ram-top`: largest clean opening **111.1 mm**, for 110 required (`RAM_OPEN` + 5 mm): clear.
- `--check`: 47 poses, **0 real collision** (only the 2 cylinder rods inside their body, a known artefact). Details in
  `report_A2.md`.

## Boxes added (`moving_boxes()` in `tools/amada_to_meshes.py`)
| Body | Boxes |
|---|---|
| Ram | punch, 6 slices for the punch holder and upper beam, guides and laser guard at both ends |
| X carriage | the 2 carriages |
| R beam | per finger: ledge, stop, body, slide; 2 columns; beam |

The interfaces do not change.

## Modified files
`tools/amada_to_meshes.py`, `protos/PressBrake.proto` (regenerated, meshes unchanged),
`controllers/press_brake/check_clearance.py` (clearance of the boxes to the sheet), `controllers/test_press/test_press.py`
and `worlds/test_press.wbt` (probe ball `PROBE`).

## Assumptions and limits
- The boxes were measured by hand on the CAD sections. Around the working zone they exceed the real shape by a few
  millimetres at most; some local protrusions high up on the upper beam exceed them by about 10 mm.
- The punch box starts 12.5 mm above the tip, so as not to bite into the bent sheet: a contact with the very tip is not
  detected.
- Detection boxes only (no physics on the press): they stop nothing.
- The monitoring of `cell_plc.py` covers the arm and the gripper. A contact between the sheet and the press is reported
  by nobody during production.
- I still have not checked the appearance in the Webots renderer.

## Open point
- `check_reach.py` reads `PressBrake.proto`, regenerated with `boundingObject`s on the moving bodies: run it again.
