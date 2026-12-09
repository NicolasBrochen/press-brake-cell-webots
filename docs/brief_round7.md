# Round 7 (master) — bending visible in the HTML5 animation (GitHub Pages)

The master added `tools/build_site.sh` + `controllers/animation_recorder/` (not committed yet: do not touch them). They
record `worlds/bending_cell*.wbt` as a Webots HTML5 animation (`site/cell_U.{html,json,w3d}`) for GitHub Pages.

**Problem.** The HTML5 animation only records field updates of nodes that exist when the recording starts. Writing
`SHEET.bendAngles` regenerates the `BentSheet` node: from the first bend on, the recorder loses the sheet. Measured
on `site/cell_U.json` (U, 100 s): sheet 5 (`n1185`) is updated from 4.4 s to 27.26 s (first `pinched`) and never
after; the bent shape never appears and the sheet stays frozen at the press while the robot goes on.

**Goal.** During the whole cycle (pick, bends, regrip, pallet), the sheet must move and fold in the animation, with
NO node regeneration while the cell runs. Production must stay identical (U 78-79 s, Z 85-86 s, 6 parts, 0 fault,
0 contact; 120 tests).

## Agent B (owner of the design; start first)
1. `BentSheet.proto`: make the fold drivable without regeneration. Suggested: the template depends on `bends`,
   `bendDirs`, dimensions only; the fold is driven by supervisor writes that only change poses of existing nodes,
   e.g. `HINGE_j` `jointParameters.position` (check empirically that a supervisor write moves the `endPoint` of a
   physics-less Solid, in Webots R2025a, and that the animation recorder records it) or the `PANEL_i`
   translation/rotation directly. The bend radius (`ARC_j`) must not need regeneration either: e.g. a fixed set of
   thin segments per arc whose poses are written, or a short rigid fillet; your choice, keep it visually correct.
   `bendAngles` may stay as the initial value at creation.
2. `controllers/common/bending.py`: one pure-stdlib helper used by every writer, e.g.
   `set_sheet_fold(supervisor, sheet_node, angles)` (pose writes only), plus unit tests for its pose maths (reuse
   `panel_transform`).
3. Prove it on `worlds/test_sheet.wbt` in batch mode: fold/unfold, then read back the `PANEL_i` world poses.
Tell agent C (via `docs/requests_C.md` or herdr) the helper name and signature as soon as it is fixed.

## Agent C
Replace every write of `bendAngles` while the cell runs (robot.py: held sheet; cell_plc.py: stack / centring /
pallet placement if any) by B's helper. Re-run production U and Z (`BENDING_PART=Z`) with your usual checks and report
the figures. No change of layout or timing.

## Agent A
When B and C are done: run `tools/build_site.sh` (the master's script, do not edit it; `PARTS="U Z"`, default END
180 s) and check with a script that every `sheet` Solid seen in `site/cell_*.w3d` keeps getting updates through the
bends (no gap > 3 s while the robot holds it), and that the `PANEL_i` nodes get rotation updates during each bend.
Then look at a few frames if you can (e.g. headless browser screenshot of `site/cell_U.html` served by
`python3 -m http.server`); say plainly what you could and could not check.

Reports (English): `docs/report_A7.md`, `docs/report_B7.md`, `docs/report_C7.md`, verified facts separated from
assumptions. No git commit.
