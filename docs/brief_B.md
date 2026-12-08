# Brief, agent B — sheet and bending geometry

*French original: [brief_B.fr.md](brief_B.fr.md)*

1. `controllers/common/bending.py` (stdlib only): geometry of air bending in a V die (`DIE_V`, `PUNCH_RADIUS`,
   `SHEET_T`): `angle_from_penetration(p)` (interior angle of the part as a function of the penetration of the punch
   below the die top; 180 deg = flat), `penetration_for_angle(a)` (inverse, with a simple adjustable springback),
   `flat_pattern()` (developed length with K factor ~0.33, positions of the bend lines on the blank, from `BENDS`), and
   the kinematics of sheet following: during a bend the part held by the robot turns about the bend line (robot side,
   -y); `follow_pose(bend_k, angle, grip_offset)` returns the world pose (position + 3x3 matrix) of the gripping point
   for a given angle, the sheet resting on the die at (PRESS_X, PRESS_BEND_Y, DIE_TOP_Z). Document the frames.
2. `tests/test_bending.py` (pytest via `uv run --no-project --with pytest`): limit cases, exact inverse, symmetry,
   continuity of `follow_pose`, known reference values of air bending (penetration for 90 deg in V16 for 2 mm ~5.7 mm,
   to be checked and sourced in the report).
3. `protos/BentSheet.proto`: sheet articulated in panels (one panel per flat zone, linked by HingeJoints at the bend
   lines), fields `length`, `width`, `thickness`, `bends` (MFFloat: line positions from one edge), `bendAngles`
   (MFFloat, 0 = flat), translation, rotation, name. The supervisor (PLC or robot) drives `bendAngles`; internal DEFs
   `PANEL_0..n`. Galvanised / raw steel colour. Origin: corner or centre of the central panel, to be documented.
4. `worlds/test_sheet.wbt` + test supervisor that animates a bend from 0 to 90 deg and checks the geometry (edge
   positions compared with `bending.py`).
5. Report `docs/report_B.md`.

## Update (master)
The blank becomes 400 x 300 x 2 mm, 60 mm flanges (180 mm web): `SHEET_W` and `BENDS` changed in `layout.py`.
Always read these values from `layout.py`, do not copy them.
