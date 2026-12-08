# Brief C2 (master) — production PLC + revalidation

*French original: [brief_C2.fr.md](brief_C2.fr.md)*

Decisions: section "Master decisions" of CLAUDE.md; `layout.py` up to date (`CENTERING` x = -1.00: remove your
`STATION_X` override, `DIE_TOP_Z = 1.0925`, `RAM_OPEN = 0.105`; agent A is shortening the punch and regenerating
`PressBrake.proto` in parallel — wait for `docs/report_A2.md` before revalidating).
1. `controllers/cell_plc/cell_plc.py` from `test_plc.py`: production loop over 6 blanks DEF `SHEET_0..SHEET_5` (stack),
   deposit on the pallet (`pallet_slot(i)`), statistics (cycle time per part), Werma tower DEF TOWER (SFColor fields
   greenLight / orangeLight / redLight: green = producing, orange = stack empty or waiting, red = error), console log.
   The robot must know which sheet it holds: extend `vac_on` with a `sheet` (DEF) field in `robot.py` and document it.
2. The complete world `worlds/bending_cell.wbt` is written by agent B (`tools/gen_world.py`): coordinate through the
   DEF names above; once both are available, run the full production in batch without rendering.
3. After report_A2: run `check_reach.py` and `test_robot.wbt` again with the new press.
Report `docs/report_C2.md`.
