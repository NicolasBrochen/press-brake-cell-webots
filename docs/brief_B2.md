# Brief B2 (master) — generator of the complete cell

*French original: [brief_B2.fr.md](brief_B2.fr.md)*

Write `tools/gen_world.py` (stdlib, reuses `tools/wbtgen.py`) that generates `worlds/bending_cell.wbt`, the complete
production world, all dimensions read from `layout.py`, `controllers/robot/cell_poses.py` (centring station, stack,
pallet) and `bending.py`. First read CLAUDE.md (section "Master decisions"), `worlds/test_robot.wbt` (C's robot block,
to be reused as is: UR20Cad + SheetVacuumGripper + Receiver/Emitter in toolSlot) and
`tournage-webots/tools/gen_mixed_cell.py` (workshop style: concrete floor, building, lighting, GuardBay guards, SICK
scanner, Werma tower DEF TOWER, Rittal cabinet) — the PROTOs are already copied into `protos/`. Contents:
- workshop (floor, walls, lighting, `WorldInfo basicTimeStep 8`), Viewpoint inside the building looking at the press
  and the robot (Webots ENU convention: camera forward axis = local +x, up = local +z), fieldOfView ~1.1;
- `PressBrake { translation PRESS_X PRESS_BEND_Y 0 controller "press_brake" }` (DEF PRESS);
- robot pedestal (height `ROBOT_BASE` z), robot DEF ROBOT with `controller "robot"`;
- stack table (500 x 400) with 6 `BentSheet` blanks DEF `SHEET_0..SHEET_5` stacked (poses of
  `cell_poses.stack_sheet(n)`), `length/width/thickness/bends` from layout/bending, `collision TRUE`;
- open centring station (4 pads + arms + posts, request 5 of C); procedural Euro pallet 1200 x 800 x 144;
- supervisor robot `cell_plc` (DEF PLC, `controller "cell_plc"`, Emitter channels 1 and 3, Receiver channels 2 and 4);
- GuardBay guards around the cell with operator access on the stack side, SICK scanner, Werma tower DEF TOWER on a
  mast, Rittal cabinet outside the guards.
- Check: the world loads without error or warning in batch mode without rendering (controller `<none>` for cell_plc
  until C delivers it: option `--no-plc`).
Report `docs/report_B2.md`.
