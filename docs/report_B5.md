# Report B5: Z with a wider web (355 mm blank)

*French original: [report_B5.fr.md](report_B5.fr.md)*

**`worlds/bending_cell_Z.wbt` is regenerated and ready for C.** The U is unchanged.

## Verified facts
- `worlds/bending_cell.wbt` regenerated: **identical to the committed version** (md5 `05d7b8dc…`).
- `worlds/bending_cell_Z.wbt` (md5 `0a2e3c7e…`): 6 blanks `width 0.355`, `bends [0.06, 0.295]`, `bendDirs [1, -1]`.
  Loaded in a temporary copy (external PLC): no WARNING nor ERROR, sheets and flanges matching.
- `pytest tests/test_bending.py`: **120 passed**, every test on U and Z with the width of the part, with and without
  `BENDING_PART=Z`.
- `webots --batch ... worlds/test_sheet.wbt`: **TEST_SHEET PASS**, the Z part on a 355 mm blank. Deviations < 0.3 µm.
  The only WARNING is the deliberate probe of a stale handle.
- `check_clearance.py` (A's tool, only read): 0 crossing, U and Z.
- Hanging flange at bend 2 (235 mm from the bend line): no static surface of the press in its volume, flat or on the
  approach path (mesh sampling, |x| ≤ 0.2 m).
- `BentSheet.proto` defaults: those of the U (300 mm), checked by a test.

## Fixed
`panel_edges` and `panel_transform` of `bending.py` froze the blank width at import, while `bend_lines()` reads it at
call time. No effect on the controllers, which choose their part before the import; but changing part during execution
(tests, test supervisor) would have mixed the edges of the U with the bends of the Z. The width is now read at call
time.

## Z dimensions
| | |
|---|---|
| Blank | 400 x 355 x 2 mm, 2.23 kg |
| Bend lines (from the -y edge) | 60 and 295 mm |
| Outer section | web 239.06 mm, height 122.06 mm, flanges 62.03 mm |
| Flat zone of the web at bend 2 | `s` from 2.5 to 232.5 mm from the bend line |
| Hanging flange at bend 2 | inner face at `s` = 235 mm, 60 mm under the web |

For C, estimate on the envelopes (to be confirmed by `check_reach.py`): grip from below with the long side **along the
bend**, centre of the field between `s` ≈ 101 and 140 mm. Long side across: still too long.

## Other changes
- `tests/test_bending.py`, `controllers/test_sheet/`, `worlds/test_sheet.wbt`: follow the width per part.
- `README.md`: blank and section of each part. `docs/requests_B.md`: request 12 dated.

## Not done
- No production run (neither U nor Z): that is C's part.
- No rendering looked at.

## To the master
- The Z world is ready, C can start.
- The stack table is 400 mm deep for a 355 mm blank: 22 mm on each side.
- `CLAUDE.md` still announces a 400 x 300 mm blank (true for the U only), and the comment of `SHEET_W` in `layout.py`
  dates from the 180 mm web.
- Request 14 (`bendDirs` and turning over in `CLAUDE.md`) remains open.

**Round 5 bis: done** (`PART_BLANK_W["Z"] = 0.395`, 275 mm web; replaces the Z dimensions above).
`bending_cell_Z.wbt` regenerated (md5 `91b8f417…`, 6 blanks of 395 mm, bends at 60 and 335 mm), loaded without WARNING
nor ERROR; `bending_cell.wbt` identical to the committed version (`05d7b8dc…`); pytest 120 passed with and without
`BENDING_PART=Z`; `test_sheet.wbt` PASS (Z: outer web 279.06 mm); `check_clearance.py` 0 crossing, U and Z. Adjusted
for the new width: two hard-coded values in my tests (now read from `layout.py`), `test_sheet.wbt`, `README.md`. No
production run. **Not applied: request 22 of C** (stack table `td` from 0.40 to 0.45 m, only 2.5 mm remain on each
side): not asked here, and it would also change the U world and `check_reach.py`; your decision.

**Round 5 ter: done** (request 22 of C accepted: stack table `td` = 0.45 m, in `tools/gen_world.py`).
`bending_cell.wbt` (md5 `8d063c74…`) and `bending_cell_Z.wbt` (md5 `f674156d…`) regenerated; each loaded in a temporary
copy (external PLC), without WARNING nor ERROR. The U world is therefore **no longer identical** to the committed
version: one line changes, the stack table node. No production nor `check_reach.py` run: C must carry `td` = 0.45 into
`check_reach.py` and run both productions again with these worlds.
