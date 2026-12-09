# Report B, round 7 — the sheet folds without regenerating its node

Brief: `docs/brief_round7.md` (bending visible in the HTML5 animation). No git commit, nothing outside my own files
(`protos/BentSheet.proto`, `controllers/common/bending.py`, `tests/test_bending.py`, `controllers/test_sheet/`,
`worlds/test_sheet.wbt`, `docs/requests_B*.md`, this report).

## What changed

**`protos/BentSheet.proto`** (breaking: the `bendAngles` field and the `HINGE_j` / `ARC_j` DEFs are gone).
- The template depends on the geometry only: `bends`, `bendDirs`, dimensions, `insideRadius`, `kFactor`, new
  `maxBendAngle` (1.75 rad) and `arcSegments` (6). It never depends on the angles, so nothing is regenerated.
- The fold is driven through four exposed fields: `foldShift0/1` (SFVec3f) and `foldStep0/1` (SFRotation); all are
  the identity when the sheet is flat, for any geometry (a new sheet is always flat). They only move existing nodes.
- Bend radius: a chain of `arcSegments + 1` thin boxes (7 per bend) hanging from a pivot at the centre of curvature,
  each pivot rotated by `foldStep` from the previous one; the child panel hangs at the end of the chain, so panels
  follow without any pose of their own being written. Two extra boxes per bend, attached to the tangent points, slide
  with `foldShift` and cover the part of the flat zone that is longer at small angles (the drawn flat zones are sized
  for `maxBendAngle`). Per sheet: 3 panel boxes + 2 x 9 = 21 boxes. At most 2 bends (U, Z): the template throws
  beyond that, because every bend needs its own exposed fields.

**`controllers/common/bending.py`** (stdlib only):
- `set_sheet_fold(sheet, bend_angles)`: writes `foldShift<j>` / `foldStep<j>` of the supervisor node `sheet` (DEF
  `SHEET`), theta >= 0 per bend (= pi - interior angle), clamped to [0, 3.1]; skips a bend whose angle did not change
  (the animation file stays small); returns the list of bends written. The **signature has no supervisor argument**
  (it is not needed to write fields). Handles are cached per node id; the geometry parameters are read from the
  node's fields.
- `get_sheet_fold(sheet)`: the angles read back from the fields.
- Pure maths used by the tests: `fold_values`, `fold_pose` (pose of `PANEL_i` composed like the nodes, compared with
  `panel_pose` / `panel_transform`), `fold_ring_pose` (pivot of box k of bend j).
- Constants `ARC_SEGMENTS = 6`, `MAX_BEND_ANGLE = 3.1`.

C already uses these names (`robot.py`, `cell_plc.py`, `test_plc.py`, `test_fault.py` call `get_sheet_fold` /
`set_sheet_fold`); I also sent the signature to pane `wD:p7`.

## Verified facts

- A supervisor **cannot write PROTO internal fields**: `wb_supervisor_field_set_sf_float() called on a read-only PROTO
  internal field` (probe in the scratchpad, `HINGE_0.jointParameters.position`, then `PANEL_0` translation/rotation).
  The suggestion of the brief (writing `HINGE_j` or `PANEL_i`) is therefore impossible without exposing fields, which
  is what the design does. I dropped the HingeJoints: the bend allowance changes the offset of the child with the
  angle, so a joint position alone could not represent it.
- `worlds/test_sheet.wbt` in batch (`webots --batch --mode=fast --no-rendering`): `TEST_SHEET PASS`, U and Z. Each
  sheet is folded and read back from Webots: the `PANEL_i` world poses equal `panel_pose` (max error 5e-14 m / rad),
  free edges 4e-15 m, all 7 pivots of both bends equal `fold_ring_pose` (2e-16 m) and sit at the mid-thickness radius
  from their box, first box on the tangent point of the parent flat zone and last one on that of the child (2e-16 m).
  Press cycle (125 steps per bend, springback, turn between the bends) as before: backgauge edge and `follow_pose`
  point within 1e-15 m, released angle 90.0000 deg, outer dimensions U 184.062 / Z 279.062 mm unchanged. Fold then
  unfold of a sheet in one write: flat again (1e-16). The handles of `PANEL_i` taken before the folds are still valid
  (`getPosition` equal to a fresh handle, no NaN), `getId` of the sheet unchanged. 82 bend writes in the run, 0.2 ms
  per writing step.
- `uv run --no-project --with pytest pytest tests/test_bending.py -q`: **182 passed** (120 before; 62 new for U and Z:
  composed chain = closed form for 6 fold sets, identity when flat, signs and clamping, first/last box on the tangent
  points, regular polygon of the circle, PROTO defaults and sizes, helper with a fake node: only changed bends are
  written, read-back, wrong number of angles).
- Visual quality, computed: for 0, 1, 5, 20, 45, 70, 90, 91 and 100 deg, points of both faces and of the neutral
  fibre along the true profile (flat zone, radius, flat zone) are all inside the union of the boxes within 0.05 mm
  (the chain is a polygon of the circle: sagitta 0.03 mm at 100 deg); test `test_drawn_boxes_cover_the_whole_sheet`.
- The animation recorder records the new writes. Copies of the project in the scratchpad (nothing of the master's
  files changed), `animation_recorder` added as `tools/build_site.sh` does, Linux Webots headless, 16 ms step,
  110 s, with C's current code, U and Z (`BENDING_PART=Z`, `bending_cell_Z.wbt`, which loads and runs with the new
  PROTO: bends 1 and 2 followed at 90.01 deg). Whole cycle of the first part: picked at 4.4 s, bend 1, station, bend 2,
  pallet at 75.5 s (U) / 82.2 s (Z) = last update of that sheet; the second part starts after. Before, the brief
  measured the sheet lost at 27.26 s.
  - `python3 tools/check_site_sheet.py <base> --verbose` on both: bend windows U 26.4-30.2 / 59.3-63.1 / 104.8-108.7 s
    (part 2, bend 1) get 29 / 27 / 29 rotation updates of sheet sub-nodes, Z 27.0-30.8 / 64.6-68.5 s get 27 / 27.
    Z part 2 bends fall after the 110 s of the recording (not covered).
  - The checker nevertheless prints `RESULT: FAIL (5)` (U and Z): its "gap while the robot moves" rule also flags the
    sheet **resting** on the stack, on the centring station (waiting for the regrip) and on the pallet. Checked by hand
    on sheet 5 (U): the only gaps > 3 s are 0-4.4 s (stack), 9.3-18.5 s (on the station; the PLC logs `robot holds
    SHEET_5, channels BCD` at 18.30 s) and 43.8-52.2 s (station again; `channels CD` at 51.80 s); then it stays on the
    pallet. From picking to release it is updated without a gap > 3 s, which is the criterion of the brief. Z sheet 5:
    same pattern (4.4, 9.3-18.1, 43.3-54.9 s). The rule needs to know when the robot holds the sheet (the PLC log
    lines, or the sheet z) to be usable: that is A's tool.
  - Recorded values of the fold: the chain pivots of bend 1 rotate 30 times, smoothly to -0.2618 rad (= 90 deg / 6)
    at 28.9 s, the two `foldShift` poses are recorded only 3 times (0.5, 1.6, 2.5 mm at 27.87, 28.13, 28.42 s;
    ideal final value 2.53 mm). Against the ideal `ba(theta(t)) / 2` computed from the recorded rotations: at most
    **0.49 mm** of transient error of the child flange and of the sliding boxes if the player interpolates linearly
    (0.97 mm if it holds the last value), final error 0.03 mm (recorded with 4 decimals). Cause assumed (not
    verified): the recorder only records a translation when it changed by more than a threshold.

## Things agent A must know

- In the animation the `PANEL_i` Solids get **no update of their own**: they hang at the end of the chain of pivots.
  What is updated: the pivots (6 per bend rotate, the first one never does) and the two `foldShift` poses (8 nodes
  per bend). `check_site_sheet.py` counts "rotation updates of any sheet sub-node", which is right for this design.
- These nodes are anonymous `Pose` in the w3d (no DEF, `name` absent): find them by tree position, as descendants of
  the `Solid` named `sheet N`, never by their DEF name `ARC_<j>_<k>`.

## Not verified / assumptions

- No rendered image: the brief forbids me from launching Webots with rendering, and the Linux batch has no
  rendering. The look of the radius in the browser is checked by computation only (above). The w3d of a folding
  sheet was not opened in a browser by me (A's part).
- I did not run the full production runs (C does, and reports the figures: 78-79 s / 85-86 s, six parts, 0 fault,
  0 contact), nor `build_site.sh`; my recordings stop at 110 s.
- Any code still writing `bendAngles` now fails at once (field unknown). Remaining mentions in `CLAUDE.md` /
  `CLAUDE.fr.md` (master's file) are in request 15 of `docs/requests_B.md`. `README.md` does not mention the field.
- Not exact above `maxBendAngle` (1.75 rad = 100 deg): the flat-zone boxes end slightly before the tangent point
  (gaps of a few tenths of a millimetre at 3.1 rad). The cell never goes beyond 91 deg loaded.
- `collision TRUE` (static `boundingObject`) uses the drawn flat zones, which are shorter than the true ones by up to
  2.5 mm at each bend at small angles; not used by the cell.
