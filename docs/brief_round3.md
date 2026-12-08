# Round 3 (master) — finishing. Production validated by the master on the final worlds/bending_cell.wbt:
# 6 parts, mean cycle 78.5 s, bends 89.99°, no fault, 0 contact.

*French original: [brief_round3.fr.md](brief_round3.fr.md)*

## Agent A
The markers SWEEP_RAM_TOP and SWEEP_CHECK of docs/report_A2.md are still not filled in. Run both sweeps, replace the
markers with the figures (maximum clean opening of the ram in mm, colliding pairs) and add a line "Round 3: done". Then
add simple boundingObjects (boxes) to the ram, the punch and the backgauge in the converter (regenerate, run
test_press.wbt and the production
`CELL_PLC_QUIT=1 webots --batch --mode=fast --no-rendering --stdout --stderr worlds/bending_cell.wbt` again,
requirement: 0 contact, 0 fault). Report: docs/report_A3.md.

## Agent B
1. `tools/run_windows.sh`: copies the project (controllers, protos, worlds/bending_cell.wbt, cad links resolved) into
   %LOCALAPPDATA%\Temp\plieuse-build and runs Webots for Windows in real time (same principle as
   tournage-webots/tools/webots_env.sh, without modifying it: write your own); option `--batch` for a run without
   rendering. Do NOT open the rendered window yourself: the master does that.
2. Project `README.md` (French): presentation, cycle, files, commands, credits and licences (Amada community model with
   no known licence, OnRobot manufacturer, UR, SICK, Werma, Rittal: nothing publishable without agreement).
Report: docs/report_B3.md.

## Agent C
Trigger every fault path of cell_plc.py in test worlds (robot error, press error, timeout, misplaced blank, contact) and
check: robot hold, red tower, production stopped, clear message. Fix what does not work. Also add an operator restart
(key R in the 3D view, like the turning cell) after acknowledgement. Report: docs/report_C3.md.
