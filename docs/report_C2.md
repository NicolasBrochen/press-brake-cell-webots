# Report, agent C, mission C2 — production PLC and revalidation

The PLC produces the 6 parts of the stack with no fault and no contact, and the robot is revalidated with the new press.

## Verified facts
**Revalidation with the press of `report_A2` (110 mm punch, `DIE_TOP_Z` 1.0925, `RAM_OPEN` 0.105)**
- `uv run --no-project --with numpy --with scipy tools/check_reach.py`: `ALL CHECKS PASSED` (`PressBrake.proto`
  sha256 `26b1a291…`, `layout.py` `69a25124…`). Cycle, stack, 8 tilts of the centring station, 18 slots with the
  previous parts in place. Motion: 71.4 s per part.
- `webots --batch --mode=fast --no-rendering --stdout --stderr worlds/test_robot.wbt`: 30 checks, 0 failures;
  following 0.64 mm / 0.45°.

**Production** — `CELL_PLC_QUIT=1 webots --batch --mode=fast --no-rendering --stdout --stderr
worlds/test_production.wbt`: exit code 0
- 6 parts (`SHEET_5` → `SHEET_0`), pallet slots 0 to 5, bends at 89.99° / 89.99°.
- Cycle min 78.2 / mean 78.5 / max 78.9 s, that is 46 parts/h; total 471.3 s simulated.
- Faults: none. Arm or gripper contacts: 0. Tower light: orange, green, orange (stack empty).

## Changes
- **Retraction after a bend**: the press only opens by 105 mm; the part now comes out flat and low before going up
  (flange 37 mm below the punch, against 4.4 mm with the old path).
- **Hole fixed in `check_reach.py`**: the held sheet was never in fault against the press surfaces (unsigned
  distance). Punch and die are now solid volumes outside the bend; check tried on a bad path (-9.1 mm detected).
- `STATION_X` removed (`CENTERING` of `layout.py`); `vac_on` with a `sheet` field.

## Files
- `controllers/cell_plc/cell_plc.py` (created; master's folder, written at the request of brief C2).
- `controllers/robot/robot.py`, `cell_poses.py`, `tools/check_reach.py` (modified).
- `worlds/test_production.wbt`: copy of B's world with `controller "cell_plc"`.

## Interfaces
- `DEF ROBOT`, `DEF TOWER`, `DEF SHEET_n`; in `DEF PLC`, emitters on channels 1 and 3, receivers on 2 and 4 (found by
  type and channel).
- Fault (robot or press error, timeout exceeded, blank badly placed on the stack, contact): `hold` to the robot, red
  tower light, production stopped.

## Assumptions and limits
- Run made on `bending_cell.wbt` as generated at 22:14 (before B's report); to be redone if it changes.
- The fault paths of the PLC (red tower light) have never been triggered.
- Poses at the stack and on the pallet exact by construction (sheet without physics).
- No run with rendering: tower light and motion never seen on screen. Ram, punch and backgauge without
  `boundingObject`: only `check_reach.py` covers them.

## Open points
- `bending_cell.wbt` still has `controller "<none>"` on the PLC (request 12 of `requests_C.md`).
- `report_C.md` keeps the dimensions of the old press; this report replaces them.
