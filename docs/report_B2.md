# Report B2: generator of the complete cell

*French original: [report_B2.fr.md](report_B2.fr.md)*

## Files
- `tools/gen_world.py` (stdlib + `wbtgen.py`): writes `worlds/bending_cell.wbt`. Option `--no-plc`.
- `worlds/bending_cell.wbt`: generated with `controller "cell_plc"` (C's `cell_plc.py` is present).

## Verified facts
World built by `gen_world.build("<extern>")` in a temporary `worlds/test_cell_B.wbt` (deleted afterwards), Webots batch
without rendering, a throw-away external controller in place of the PLC:
- **PASS**, status 0, **no WARNING nor ERROR** in the console.
- DEFs `PRESS`, `ROBOT`, `PLC`, `TOWER`, `SHEET_0..5` present; PLC channels 1, 2, 3, 4; 8 ms step.
- Blanks at the poses `cell_poses.stack_sheet(n)` (max deviation 3.5e-7), fields matching `layout.py`, `collision TRUE`.
- One complete part (jobs `cell_poses.cycle(0, 5, "SHEET_5")`, real press) in 79.0 simulated s: bent to 89.99° at both
  bends, on pallet slot 0 (matching by construction, the sheet follows the TCP), **no physical contact of the robot**,
  the other 5 blanks unchanged.
- Computed envelope of the arm, the gripper and the sheet (6 stack levels, 18 slots): x -1.34 to 1.50, y -0.90 to 1.11,
  z up to 1.79 m. The guards (x = ±2.45, y = -2.10) leave about 1 m of margin.

## Contents and choices
- DEFs: `PRESS`, `ROBOT` (C's block), `PLC` (`robot_cmd`, `robot_evt`, `press_cmd`, `press_evt`), `TOWER`, `SCANNER`,
  `CABINET`, `SHEET_0..5` (`SHEET_5` on top of the stack).
- Operator access in the left guard (x = -2.45, y from -0.95 to 0.25) in front of the stack, with scanner and floor
  marking; signal tower and cabinet on the left, outside the guards; guards closed onto the press flanks at y = 1.40.
- Process dimensions come from `layout.py`, `cell_poses.py` and `bending.py`; workshop ones (building, guards,
  500 x 400 table, pallet boards) are constants of the generator.

## Not verified / open points
- **The final file with `cell_plc` was not loaded**: the full production with C's PLC remains to be done.
- **No rendering looked at**: viewpoint, lighting, textures, placement of the guards against the press CAD.
- The scanner is decorative (no sensor on the PLC side).
- `tools/webots_env.sh` only copies `worlds/tournage.wbt` into the Windows folder: to be adapted for
  `bending_cell.wbt` (master's file).
- The Amada and OnRobot meshes are excluded from git: the world only loads on a machine that has them.
