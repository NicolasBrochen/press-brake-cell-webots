# Report, agent C, round 3 — fault paths and operator restart

Every fault of the PLC was triggered: robot held, red tower light, production stopped, clear message. After **A** then
**R**, the cell produces a complete part again with no contact. Normal production is still 6 parts with no fault.

## Verified facts
**Faults** — `python3 controllers/test_fault/test_fault.py --write-worlds`, then
`webots --batch --mode=fast --no-rendering --stdout --stderr worlds/test_fault_<case>.wbt`: 10 cases, 116 checks,
0 failures.

| Case | Trigger | PLC message |
|---|---|---|
| `robot_error` | blank lifted off the centring station before the regrip | `robot error during load, step 14: … channel(s) BCD not sealing` |
| `press_error` | second `bend` during bend 1 | `press brake refused 'bend' during present0: bend already running` |
| `late_bend` | same during bend 2, arm following | `press brake refused 'bend' during present1: …` |
| `job_timeout` | stray `hold` sent to the robot | `timeout (120 s) waiting for the robot in job 'present0'` |
| `start_timeout` | press without a controller | `timeout (20 s) waiting for 'ready' from the press brake` |
| `misplaced` | top blank offset by 20 mm | `SHEET_5 is badly placed on the stack: 20.0 mm …` |
| `missing` | top blank beside the stack | `SHEET_5 is not on the stack … put it back` |
| `contact` | obstacle on the grip at the stack | `contact of the arm / gripper … during load` |
| `late_contact` | obstacle above the pallet | `contact of the arm / gripper … during deposit` |
| `counted` | obstacle once the part is released | `contact of the arm / gripper … during deposit` |

Verified in each case: `hold` sent, TCP motionless for 5 s, red tower light, no new job, **R refused before A**, orange
tower light after A, robot back home after R, next part bent and placed in the right slot (slot 1 for `counted`, where
the finished part is counted and left in place; slot 0 otherwise), no contact during the return or the production. In
`late_bend`, `late_contact` and `counted` the robot retraces almost the whole cycle (53 to 66 s).

One failure along the way came from the bench: in `counted`, the obstacle appeared inside the wrist and the physics
pushed the arm away (2.8 mm). Obstacle raised, case replayed. The other 9 cases ran with the bench `ba8042d9`,
`counted` with `fe588bc6` (only difference: the height of that obstacle).

**Non-regression** (press `e7bfb016`, `cell_plc.py` `5011c900`, `robot.py` `4699c930`, world `7ac89c65`)
- `CELL_PLC_QUIT=1 webots --batch --mode=fast --no-rendering --stdout --stderr worlds/bending_cell.wbt`: 6 parts,
  mean cycle 78.5 s, bends 89.99°, `faults: none ; arm contacts: 0`.
- `worlds/test_robot.wbt`: 30 checks, 0 failures. `tools/check_reach.py`: `ALL CHECKS PASSED`.

## What changed
- **Operator restart**: A (acknowledge) then R, with the 3D view active; the same letters are accepted in `customData`
  of `DEF PLC` (used by the tests). The blank in process is removed from the cell, unless it is untouched on the stack
  or finished in its place on the pallet.
- **Robot**: `reset` command → it replays backwards the path travelled since home, then `reset_done`.
- **Two weaknesses found on re-reading, fixed before the tests**: a press error received during a robot job was raised
  late; a blank more than 15 cm from the stack was ignored and the robot took the next one.

## Files
`controllers/cell_plc/cell_plc.py` (master's folder, modified at the request of the brief), `controllers/robot/robot.py`,
`controllers/test_fault/test_fault.py` (new), `worlds/test_fault_*.wbt` (generated).

## Assumptions and limits
- **The A and R keys on the keyboard have not been tried** (no 3D view in batch): only the commands through
  `customData` have. To be tried in the window.
- Branches not triggered: `bend` refused with no stroke running, second fault during the return of the robot.
- **The backwards return goes through the tooling again**: after a late fault, the empty arm goes back into the press
  (positions of bend 2 then bend 1, ram open), under the centring station then to the stack before going home. It stays
  within the volume already swept, but this is unusual for an operator and takes up to about 70 s.
- The backwards return assumes that nothing was added on the path. Otherwise the contact is reported (after 2 s of
  grace) as a new fault.
- The press has no stop command: a stroke that has started finishes (request 16 of `requests_C.md`).
- Contact monitoring covers the arm and the gripper, not the sheet.
- No check with rendering: on-screen message and tower light never seen.
