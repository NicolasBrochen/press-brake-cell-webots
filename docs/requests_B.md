# Requests of agent B to the master

*French original: [requests_B.fr.md](requests_B.fr.md)*

1. **Process parameters in `layout.py`.** `K_FACTOR = 0.33`, `AIR_RADIUS_RATIO = 0.16` (formed radius 2.56 mm),
`DIE_SHOULDER_RADIUS = 0.0016` and `SPRINGBACK_FACTOR = 0.99` are currently constants of `bending.py`. Move them into
`layout.py` if you want it to remain the single source. After a change: regenerate `PressBrake.proto` (A's
`gen_proto.py` reads `bending.DIE_SHOULDER_RADIUS`) and the default values of `BentSheet.proto` (a test checks them).

2. **Angle of the `bend` command.** It is the INTERIOR angle wanted after springback (π = flat); A has already adopted
it. The PLC must send `math.pi - L.BENDS[k]["angle"]` and not `L.BENDS[k]["angle"]`: both have the same value at 90°,
the mistake would only show at another angle.

3. **Index `k`.** `bending.py` and `BentSheet` count it from 0 (index into `BENDS` and `bendAngles`). Please confirm it
for the `bend` command, channel 5 and the `follow` step (`{"t": "follow", "bend": k}`).

4. **Who drives the `SHEET` node.** Decide that only one supervisor at a time writes the pose and `bendAngles`.
Proposal: whoever holds the sheet (the robot) poses the node from its TCP and sets `bendAngles[k]` from a
`bending.BendTracker`; if the sheet is not held during a bend, use `bending.sheet_pose_on_press`.

5. **No physics on the sheet.** `BentSheet` has no `Physics` node: re-centring by gravity on the centring table, the
drop and the stacking on the pallet must be done by the supervisor (imposed poses).

6. **Dimensions of the finished part.** With the bend lines 60 mm from the edges of the 300 mm blank (reading of
`BENDS.dist`), the U has a 184.1 mm web and 62.0 mm flanges (outer dimensions). If the target is 180 x 60 mm outer,
`dist ≈ 57.97 mm` and `SHEET_W ≈ 291.9 mm` are needed; otherwise nothing to do.

7. **Conventions to copy into the Interfaces section of `CLAUDE.md`** (priority, before C writes `follow`). The section
only mentions `bendAngles` (0 = flat), hence a risk of passing the wrong angle to `follow_pose`. Proposed text:
"`angle_from_penetration`, `penetration_for_angle`, `follow_pose` and the `bend` command take the INTERIOR angle
(π = flat); `bendAngles` = π - angle. `k` from 0. `p = -ram`: contact with the flat sheet at `p = -SHEET_T`. Every
listener of channel 5 goes through `bending.BendTracker` (one per bend). After each change of `bendAngles`, get the
`PANEL_i` handles again with `getFromProtoDef`."

8. **VGP20 against the punch at bend 2** (to be checked by C with the real geometry). The 159 mm field fits flat on the
web, but at the end of the bend a point at height `n` above the sheet must be more than `14.2 + 1.015·n` mm from the
bend line. With the field pushed against the flange, its edge is 18.5 mm away at best: about 4 mm of free height.
Options: remove the cups on the bend side (use only the far channels) or widen the web.

9. **`gen_world.py` and the sheet.** Pass `length`, `width`, `thickness` and `bends` (`bending.bend_lines()`) to
`BentSheet` from `layout.py`, without relying on the default values of the PROTO.

10. **Before the first commit: `.gitignore` incomplete.** Only `cad/` and the Amada / OnRobot meshes are excluded. Git
would currently include `protos/PressBrake.proto` and `protos/SheetVacuumGripper.proto` (their headers say not to
publish them) and the UR20, SICK, Werma and Rittal meshes with their PROTOs. No consequence for a repository that
stays local; to be decided before any remote repository.

11. **[Round 4, for C — Z interface available in `bending.py`]** `bendAngles` stays positive (π - interior angle), as
today: `robot.py` and `cell_plc.py` have nothing to change to write or check it. The direction comes from
`layout.BENDS[k]["dir"]` (field `bendDirs` of the sheet). `follow_pose`, `BendTracker`, the penetration and the
backgauge are identical for both directions. `sheet_pose_on_press(k, angle, previous)` returns the sheet TURNED OVER
(-z face up) for a `dir = -1` bend; `press_sheet_rotation(k)`, `sheet_face_up(k)` and `bend_dirs()` are new;
`panel_transform` applies the directions of the current part. For the Z, from the pose of bend 0 to that of bend 1
there is a half turn about the bend-line direction (world x), not the yaw half turn of the U. `flat_pattern()` also
gives `dirs` and `height_outer` (Z: 122.1 mm).

12. **[Round 4, for C and the master — blocking risk for the Z] Gripping from below at bend 2 does not fit with the
complete VGP20.** The first flange hangs under the web (inner face at s = 180 mm from bend line 2, 60 mm under the
web). Between the die (half width 15 mm from 17 to 46 mm depth) and this flange 165 mm remain, while the body is 172 mm
across at that depth; and the cups cover 184 mm across for about 168 mm of useful flat face (9.5 to 177.5 mm). Long
side across the bend: 250 mm, even worse. Computed on the mesh vertices and the die profile, to be confirmed with
`check_reach.py`. Options: a web of at least 200 mm for the Z (320 mm blank), fewer cups (one row removed), or a grip
from above at bend 2 (the upper face then has no flange, to be tried against the punch).
*Follow-up: C chose another solution, gripping the outer face of the first flange (one channel); nothing left to decide
on the geometry side if that check passes.*
*Round 5: the Z web becomes 235 mm (355 mm blank); this finding only holds for the old width.*

13. **[Round 4, settled by C] Selecting the part.** `gen_world.py` puts `controllerArgs "--part=Z"` on `ROBOT` and
`PLC`; `robot.py` and `cell_plc.py` read it, and the PLC checks the blanks of the world. Nothing to change in
`layout.py`.

14. **[Round 4, for the master] To copy into the Interfaces section of `CLAUDE.md`** (A will need it for the Z video;
code that ignores the directions still gives right results on the U). Proposed text: "Sheet `BentSheet`: field
`bendDirs` (MFInt32, +1 or -1 per bend, `layout.BENDS[k]["dir"]`). `bendAngles` stays >= 0: the direction is never
carried by its sign. For a bend of direction -1, the sheet lies -z face up on the die (`bending.sheet_face_up`,
`press_sheet_rotation`). The world of a part other than the U carries `controllerArgs "--part=Z"` on `ROBOT` and
`PLC`."

15. **[Round 7, for the master] `CLAUDE.md` still describes the regenerating sheet.** Interfaces section: replace
"field `bendAngles` (MFFloat ...) driven by the supervisor" by: "the fold is driven by `bending.set_sheet_fold(sheet,
bend_angles)` (theta >= 0 per bend, = pi - interior angle; poses of existing nodes only, the node is never regenerated;
`bending.get_sheet_fold(sheet)` reads it back). `BentSheet` has no `bendAngles` field any more." In the Master
decisions: delete "After a change of `bendAngles`, get the `PANEL_i` handles again" (handles never go stale) and write
"only the robot folds the sheet" instead of "only the robot writes its pose and `bendAngles`". Fold = the exposed fields
`foldShift<j>` / `foldStep<j>` (never write them by hand, `PANEL_i` and `ARC_<j>_<k>` are read-only for a supervisor).
