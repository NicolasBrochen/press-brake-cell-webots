# Round 4 (master) — cycle video and new part (Z profile)

*French original: [brief_round4.fr.md](brief_round4.fr.md)*

`layout.py` now has a `PARTS` catalogue ("U" current, "Z" new); `BENDS = PARTS[PART]`, `PART` set by the environment
variable `BENDING_PART`. Each bend has a `dir` field (+1 = like the U, -1 = flange on the other side: the sheet must be
turned over between the bends). The U production must stay intact (no regression).

## Agent A — cycle video (U)
Make an MP4 video of one complete cycle of a U part in Webots for Windows with rendering (you are allowed to run Webots
for Windows for this, in your own build folder, without closing the window already opened by the user): recording
supervisor (`movieStartRecording`, 1920 x 1080, 25 fps — period a multiple of 8 ms —, quality 90) with 3 or 4 fixed or
gently moving camera shots (overview, press close-up during a bend with sheet following, pallet), discreet captions of
the steps. Output: `docs/cycle_U.mp4` (+ an image `docs/cycle_U.jpg`). Check the video (duration, size, a few frames
extracted and looked at). Report: docs/report_A4.md. Then, once B and C have finished the Z, the same for
`docs/cycle_Z.mp4`.

## Agent B — geometry and sheet for the Z
`bending.py`, `BentSheet.proto` (signed bend angles, or a `bendDirs` field), `follow_pose`/`sheet_pose_on_press` for a
bend of direction -1 (part turned over on the die), `flat_pattern`; tests extended to both parts; `gen_world.py`: also
generate `worlds/bending_cell_Z.wbt` (BENDING_PART=Z). Report: docs/report_B4.md.

## Agent C — robot and PLC for the Z
Robot sequence for the Z (`cell_poses.py`): turning the sheet over between the bends (through the centring station or a
regrip), gripping from below or above as the geometry allows; `check_reach.py` on both parts; `cell_plc.py` driven by
`layout.PART`. Full batch production of both worlds (6 parts each, 0 fault, 0 contact). Coordinate with B (interfaces
of `bending.py`). Report: docs/report_C4.md.
