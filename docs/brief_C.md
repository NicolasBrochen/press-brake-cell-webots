# Brief, agent C — UR20 robot and vacuum gripper

*French original: [brief_C.fr.md](brief_C.fr.md)*

1. `controllers/robot/ur20_kin.py`: analytic FK / IK of the UR20 (official UR20 DH parameters, to be sourced; take
   `ur12e_kin_reference.py` as a model), checked against the kinematics of `protos/UR20Cad.proto` (read its
   HingeJoints).
2. `protos/VacuumGripper.proto`: vacuum gripper for sheet (aluminium frame 300 x 150 mm, 4 cups Ø50, ISO 50-4-M6 flange
   of the UR20) to mount in `toolSlot`; status LED device; DEF `TCP` at the plane of the cup lips. Procedural
   (replaceable by the CAD later).
3. `controllers/robot/robot.py`: job executor (format of CLAUDE.md; follow the principle of the turning cell
   controller: quintic profiles, `lin` with a longer duration if a joint exceeds its maximum speed), steps
   `vac_on`/`vac_off` (the supervisor attaches / detaches the sheet DEF SHEET to the TCP), `follow` (follows the sheet
   during the bend: reads channel 5, computes the pose with agent B's `bending.follow_pose` — interface in CLAUDE.md,
   temporary local version until it exists).
4. `tools/check_reach.py`: checks offline that all poses of the cell (stack, centring table, presentation to the press
   for each bend, following from 0 to 90 deg, turn, pallet) are reachable, without joint limit or singularity, with the
   base at `ROBOT_BASE`. Propose to the master the adjustments of `layout.py` if needed (docs/requests_C.md).
5. `worlds/test_robot.wbt`: UR20 + gripper executing a test job; report `docs/report_C.md`.

## Update (master): real gripper CAD
The user provided the official gripper CAD: `cad/onrobot/315_vgp20_tool.step` (OnRobot VGP20, SolidWorks export of the
manufacturer, 839 solids, mm; flange / quick changer on the y = +26 mm side of the STEP, cup lips towards y = -49 mm,
16 cups in 4 channels, cup field ~159 x 239 mm). `protos/VacuumGripper.proto` must be generated from this STEP by
`tools/onrobot_vgp20_to_meshes.py` (method of `tournage-webots/tools/ur_accessories_to_meshes.py`: groups, decimation
under ~30 k triangles, files <= 21,845 triangles), keeping the interfaces (DEF `TCP` at the lip plane, status LED). Add
a field / a state per channel (A..D) if useful to hold the sheet with only some of the cups. The blank becomes
400 x 300 mm, 60 mm flanges, 180 mm web (see `layout.py`): check in `check_reach.py` that the cup field stays on a flat
zone of the sheet at each step. Manufacturer model: publish nothing.
