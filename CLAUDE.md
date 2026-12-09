# Robotised bending cell (Webots R2025a)

*French original: [CLAUDE.fr.md](CLAUDE.fr.md)*

A UR20 robot (official CAD, `protos/UR20Cad.proto`) with a vacuum gripper takes sheet blanks (400 x 300 x 2 mm,
steel) from a stack, re-centres them on a centring table, presents them to a press brake against the backgauge,
accompanies the sheet during bending (sheet following), bends a U channel (two 90 deg bends, 180 deg turn between
them) and puts the part on a pallet.

## Organisation (read before working)
- Master session (Opus, herdr pane wD:p1): coordinates, owns `controllers/common/layout.py`, `tools/gen_world.py`,
  `controllers/cell_plc/`, `worlds/`, integration and validation. Only it runs Webots with the MCP or Webots for
  Windows. Agents may run Linux Webots in batch mode without rendering (`webots --batch --mode=fast
  --no-rendering --stdout --stderr <world>`) on their own test worlds in `worlds/test_*.wbt`.
- Agent A (wD:p5): press brake — `protos/PressBrake.proto`, `controllers/press_brake/`, `worlds/test_press.wbt`.
- Agent B (wD:p6): sheet and bending geometry — `protos/BentSheet.proto`, `controllers/common/bending.py`,
  `tests/test_bending.py`, `worlds/test_sheet.wbt`.
- Agent C (wD:p7): robot — `controllers/robot/` (UR20 kinematics, job execution, vacuum),
  `protos/SheetVacuumGripper.proto`, `tools/check_reach.py`, `worlds/test_robot.wbt`.
- Only modify your own files. For a dimension of `layout.py` to change or an interface to adjust: ask the master (file
  `docs/requests_<agent>.md`, one request per paragraph). No git commit (the master commits).
- Each agent ends with a report `docs/report_<A|B|C>.md`: verified facts (commands run, figures) separated from
  assumptions, files created, interfaces exposed, open points.

## Conventions
- World frame, units, dimensions: `controllers/common/layout.py` (single source, never a dimension copied by hand).
- Python 3, no dependency outside the stdlib in controllers (numpy allowed in `tools/` and `tests/` via
  `uv run --no-project --with numpy`). Docstrings and comments in English in the code.
- The procedural PROTOs (press, vacuum gripper) must be replaceable later by the manufacturer CAD without changing the
  interfaces (device, field and DEF names below).

## Interfaces
JSON messages over Emitter / Receiver (one JSON string per packet).
- PLC -> robot, channel 1; robot -> PLC, channel 2. Same format as the turning cell:
  `{"cmd": "job", "id": n, "steps": [...]}`; steps `joint` (target as world pose p/a/x or `q`), `lin` (v in m/s),
  `vac_on`, `vac_off`, `follow` (sheet following: `{"t": "follow", "bend": k}`), `req`/`evt`; events
  `{"evt": "job_done"|"gripped"|"released"|"error"|"ready", ...}`.
- PLC -> press, channel 3; press -> PLC, channel 4:
  `{"cmd": "backgauge", "x": m}` -> `{"evt": "backgauge_at"}`; `{"cmd": "bend", "k": n, "angle": rad}` ->
  `{"evt": "pinched"}` (sheet clamped), `{"evt": "bent"}` (end of the downstroke), `{"evt": "open"}` (ram back up).
- Press -> robot and sheet, channel 5 (broadcast at every step during a bend): `{"ram": z_tip_above_die, "k": n}`.
  The robot derives the bend angle and the following pose from it with `bending.py`; the sheet (supervisor) too.
- Sheet `BentSheet`: DEF `SHEET`; folded with `bending.set_sheet_fold(sheet, angles)` (rad, one per bend, 0 = flat;
  writes the exposed `foldShift<j>` / `foldStep<j>` fields, no node regeneration, so the HTML5 animation records it),
  read back with `bending.get_sheet_fold(sheet)`; `getFromProtoDef("PANEL_<i>")` for the panels (handles stay valid). The vacuum gripper "sticks" the sheet through the supervisor (no real
  vacuum).
- `bending.py` (pure functions, tested): `angle_from_penetration(p)`, `penetration_for_angle(a)`,
  `follow_pose(bend_k, angle, grip_offset)` -> world pose of the gripping point, `flat_pattern()` -> blank dimensions.

## Master decisions (2026-12-07) — authoritative
- Angles: `angle_from_penetration`, `penetration_for_angle`, `follow_pose` and the `bend` command take the INTERIOR
  angle (π = flat); the PLC sends `math.pi - BENDS[k]["angle"]`. fold angle = π - interior angle.
  `k` starts at 0 everywhere (`bend` command, channel 5, `follow` step). `p = -ram`. Every listener of channel 5 goes
  through `bending.BendTracker` (one per bend).
- Sheet: no physics. While the robot holds it, only the robot writes its pose and its fold; otherwise the PLC
  (stack, centring, pallet) places it by supervisor.
- Gripper: PROTO `SheetVacuumGripper` (OnRobot VGP20), `vac_on` with `channels` ("ABCD", "BCD", "CD").
  Sheet held FROM BELOW at the press; sequence: stack -> open centring station -> regrip from below -> bend 1 ->
  station -> bend 2 -> part turned over onto the pallet (3 columns x 2 rows x 3 layers, U web up).
- `follow` ends on the packet `phase = "open"`; events `following` then `followed`. The PLC only sends `bend` to the
  press after `following`, and waits for `open` before the retract. Error: job abandoned, robot stopped.
- Press: channel 4 `ready`, `error {cmd,msg}`, `k` repeated; channel 3 `backgauge` with optional `r`; channel 5 fields
  `phase` and `v`. Minimum backgauge to bend: x >= 0.060. `RAM_OPEN = 0.105` (shortened punch), `DIE_TOP_Z = 1.0925`.
- Amada and OnRobot meshes: licences not verified; tracked in git and published at the user's request (2026-12-09).
