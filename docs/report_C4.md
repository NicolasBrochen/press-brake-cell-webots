# Report, agent C, round 4 — Z profile

## Conclusion
**Yes, the Z is produced end to end in Webots: 6 parts, bends at 89.99°, 0 faults, 0 contacts**, 102.7 s per part. No
step is impossible in simulation. The non-regression of the U passes with the same code (6 parts, 78.5 s, 0 faults,
0 contacts).

**But bend 2 of the Z would not be viable in a real cell**: the only possible grip engages just 4 cups, with a holding
safety factor of about 1.16. The simulation does not show this (the vacuum is not simulated).
**To be settled before presenting the Z (video included) as feasible.**

## Bend 2: what does not work, and the only grip that does
At bend 2 the part is turned over on the die and the first flange (62 mm) hangs below the web, on the robot side.

| Grip with the VGP20 | Result | Measurement |
|---|---|---|
| Web from above | impossible: the wrist meets the press during the following | 96 grip / IK branch combinations, at best **-51 mm** |
| Web from below | impossible: the hanging flange and the press | 96 combinations, at best **-31 mm** |
| Outer face of the flange | **works** (more than 100 mm of margin when following) | only one channel holds on the flange: 4 cups |

Holding on the flange, with the OnRobot datasheet (60 % vacuum, 450 mm² per cup, 108 N): peeling moment 1.81 Nm for
2.16 Nm available. Along the paths, **demand / capacity = 0.86 at worst** (safety factor 1.16); slip is at 0.35. I
slowed these moves down (0.95 before): the rest is static, slowing down further changes nothing.

## Options (none is verified, unless stated)
1. **Widen the Z web to about 235 mm** (blank of about 355 mm): the VGP20 would get back underneath, as for the U, with
   several channels flat. Geometric estimate; this is the option I recommend studying, with no new hardware.
2. **Z flange of about 120 mm**: two channels on the flange instead of one. Geometric estimate.
3. **Dedicated tool for the Z**: a gripper less than about 130 mm wide would pass under the web (order of magnitude,
   between the die holder and the flange).
4. **Bend 2 without following**: set down, let the press pinch, release, grip again after the bend. Needs a
   "pinch and wait" command on the press and a support for the sheet.
- A **turn-over station solves nothing**: it is the shape of the part on the die that blocks, not the way of turning it
  over.

## Verified facts
Final code: `cell_poses.py` `7214ecf1`, `cell_plc.py` `24bdc0a0`, `robot.py` `75feb511`, `check_reach.py` `fd9ae2ec`;
press `e7bfb016`, `bending.py` `5c9753c5`; worlds U `7ac89c65`, Z `0c54c8f1`.

- `CELL_PLC_QUIT=1 webots --batch --mode=fast --no-rendering --stdout --stderr worlds/bending_cell_Z.wbt`: 6 parts,
  cycle 102.2 / 102.7 / 103.2 s, `faults: none ; arm contacts: 0`.
- Same command on `bending_cell.wbt` (U): 6 parts, 78.2 / 78.5 / 78.9 s, `faults: none ; arm contacts: 0`.
- `BENDING_PART=U|Z uv run --no-project --with numpy --with scipy tools/check_reach.py`: `ALL CHECKS PASSED` for both
  parts (18 slots with the previous parts).
- The job list of the U is identical to the one before this round.
- `test_robot.wbt`: U 30 checks, Z 31 checks, 0 failures; following on the Z 0.64 mm / 0.45°.
- Faults and restart (U): 11 cases, 127 checks, 0 failures, including the new `wrong_part` (blank of another part
  → fault `wrong part: …`).
- The Z robot bench ran just before the stacking fix below, which only affects layers 2 and 3 of the Z (the fix was
  also made during the U fault cases, which it does not concern).

## Z sequence
Stack → centring → grip from below → bend 1 (as the U) → set down on the centring station, flange up → grip of the
flange from the side (channel A) → half-turn of the wrist, the part turns over → bend 2 with following → back to the
centring station, part turned over → grip of the web from above (channels C and D) → pallet.

**Placing**: web tilted by 18°, on the edge of the lower flange and the corner of the upper flange; layers 2 and 3
nest web on web (offset of one thickness in height and along the web).

## Modified files
`controllers/robot/cell_poses.py` (Z branch), `robot.py` (`--part`, `speed` field), `test_plc.py` (jobs of the part,
`worlds/test_robot_Z.wbt`), `controllers/cell_plc/cell_plc.py` (`--part`, check of the blanks),
`tools/check_reach.py`, `controllers/test_fault/test_fault.py` (`wrong_part`).

## Limits
- **No fault or restart was tried on the Z** (including the backwards return with the part held by the flange).
- Z stacking (layers 2 and 3) checked offline only; its stability is not simulated.
- The 6 parts produced all stay on the first layer.
- No rendering looked at: the Z sequence has never been seen on screen.
