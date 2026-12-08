# Round 5 (master) — Z with a wider web (option 1 of report_C4, chosen by the user)

*French original: [brief_round5.fr.md](brief_round5.fr.md)*

`layout.py`: the blank width now depends on the part, `PART_BLANK_W = {"U": 0.300, "Z": 0.355}` and
`SHEET_W = PART_BLANK_W[PART]` (Z web: 235 mm). The U does not change.

## Agent B
Check that `bending.py`, `BentSheet` (default values: those of the U) and the tests follow; regenerate
`worlds/bending_cell_Z.wbt` (355 mm blanks) and check that `bending_cell.wbt` (U) is identical. Report:
docs/report_B5.md. Then warn the master (end of the report); C is waiting for your Z world.

## Agent C
Redo the Z sequence with the web held FROM BELOW at bend 2 (several channels, as for the U); `check_reach.py` on U and
Z; holding factor at bend 2 (same method as report_C4); pallet with the wider part; full production of both worlds (6
parts, 0 fault, 0 contact) with the final code. If the 235 mm web is not enough, say by how much to widen it. Report:
docs/report_C5.md.

## Agent A
Wait for report_C5 (Z production validated), then make `docs/cycle_Z.mp4` like `cycle_U.mp4`. Report:
docs/report_A5.md.
