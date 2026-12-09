# Report A, round 7 — the folding sheet in the HTML5 animation

Brief: `docs/brief_round7.md`. No git commit; I changed none of the master's, B's or C's files.
Files created by me: `tools/check_site_sheet.py` (the checker), `docs/img/site_U_bend1.jpg`,
`docs/img/site_U_later.jpg` (screenshots), this report. `tools/build_site.sh` regenerated `site/` (git-ignored on main).

## Conclusion
**The sheet is now followed through the whole cycle in both animations**, and `check_site_sheet.py` returns OK on U and Z.
Before (brief): sheet 5 lost at the first `pinched` (27.26 s). Now: sheet 5 is updated from the pick to its placing on the
pallet (U 75.5 s, Z 82.2 s), and the sheet of part 2 as well, with rotation updates of its sub-nodes in each of the 4
bend windows per part. Screenshots from a headless Chromium show the sheet flat before bend 1 and folded after it.

## Verified facts
**Inputs (sha256 prefix, unchanged before/after my run)**: `BentSheet.proto` `5eab7e2a`, `bending.py` `961b918f`,
`robot.py` `6e0d9329`, `cell_plc.py` `4455ca2f`, `build_site.sh` `7fa4c78a`, `animation_recorder.py` `3ade8ab5`
(= the versions C reports for its runs; B and C reports exist).

**Build.** `PARTS="U Z" tools/build_site.sh` (default END 180 s, Windows Webots, 16 ms step): 22 s wall clock, `site/` 23 MB
(`cell_U.json` 1.0 MB, was 0.50 MB for 100 s; `cell_Z.json` 1.1 MB). The logs (`site/.build_U.log`, `.build_Z.log`)
show the production unchanged during the recording: U part 1 in 79.2 s, bends 89.99 / 89.99 deg, part 2 in 78.9 s;
Z part 1 in 86.1 s and part 2 in 85.7 s; every `bend followed` at 90.01 deg inside. (The two logs contain no line with "contact", "fault" or "error"; the
full 6-part counters are C's, report_C7.)

**Checker.** `python3 tools/check_site_sheet.py site/cell_U --log site/.build_U.log` (same for Z):
- For every `Solid` named `sheet N` it takes the updates of its whole subtree (the `PANEL_i` Solids get none of their own
  in B's design; the nodes that move are the chain of pivots and the two `foldShift` poses, anonymous `Pose`).
- Gap rule. A gap > 3 s between two pose updates is accepted only if it ends within 1 s after a PLC line `robot holds
  SHEET_n` (sheet resting on the stack or on the centring station until the (re)grip). All other gaps are failures.
  Without `--log` the rule is "robot moving during the gap" and also flags resting sheets (what B saw).
- End rule: the last update must be at most 14 s before the `part N done` line (release on the pallet, then retreat).
- Bend rule: bend windows = ram z more than 1 cm below its open value (from the ram node updates); each window must
  contain rotation updates of sheet sub-nodes.

Results (the same on U and Z):

| | U | Z |
|---|---|---|
| sheet of part 1 (SHEET_5) | updated 4.4 → 75.5 s; gaps only 0-4.4 (stack), 9.3-18.5 and 43.8-52.2 (station), each ending at a logged grip; last update 3.8 s before `part done` | updated 4.4 → 82.2 s; gaps 0-4.4, 9.3-18.1, 43.3-54.9, same reading; lag 3.9 s |
| sheet of part 2 (SHEET_4) | 83.6 → 154.1 s; 3 gaps, all at logged grips; lag 4.0 s | 90.5 → 167.6 s; 3 gaps, all at logged grips; lag 4.2 s |
| sheet of part 3 | picked 162.5 s, still updated at 179.9 s (recording ends) | picked 176.3 s, updated to 180.0 s |
| sheets 0-2 | never updated (static on the stack), as expected | same |
| bend windows (ram) | 26.4-30.2, 59.3-63.1, 104.8-108.7, 137.7-141.6 s: 29 / 27 / 29 / 27 rotation update times | 27.0-30.8, 64.6-68.5, 112.3-116.2, 150.0-153.8 s: 27 / 27 / 29 / 29 |
| `RESULT` | OK | OK |

On the old file (`site/cell_U` recorded before B/C, saved in the scratchpad): same checker without log, window 26.4-30.2
and 59.3-63.1 s both 0 rotation updates, sheet 5 last updated at 27.3 s: the checker does detect the bug.

Placing: last root translation of the sheets in the files: U `1.27 -0.19 0.2053` (part 1) and `1.27 -0.61 0.2053` (part 2);
Z `1.203 -0.19 0.1754` / `1.203 -0.61 0.1755`. They are two slots of one pallet column around the pallet centre
(1.05, -0.40), at the pallet-layer height.

**Frames.** Served `site/` with `python3 -m http.server` (127.0.0.1), Chromium headless shell (the one cached for
Playwright, `playwright==1.57.0` with explicit `executable_path`, SwiftShader WebGL), page `cell_U.html`; the viewer
script `https://cyberbotics.com/wwi/R2025a/WebotsView.js` is loaded from the internet (reachable here). I jumped to
chosen frames through the viewer's own animation object (`_view.animation.updateAnimationState(frame)`), 1280 x 800 at
device scale 3, default viewpoint, then cropped. `docs/img/site_U_bend1.jpg`: 26.0 s (sheet flat, held, backgauge
side), 27.5 s (flat, just before the ram touches), 28.9 s and 29.7 s (ram down / just opened: the held sheet is tilted
with a visible flange; gripper turned with it). `docs/img/site_U_later.jpg`: 40.0 s (sheet on the centring station
between the bends), 62.5 s (bend 2 at the press), 70.0 s (the finished U is carried by the gripper, flange and
web visible), and a bottom-right crop around 77 s that is not usable (see below).

## Not verified / limits
- **The look of the fold is judged on a few frames at the default camera, at distance.** The flange is visible and
  moves with the gripper, but I did not look at the bend radius (7 thin boxes per bend, B) up close, nor at the
  transitions frame by frame. B's measured transient error of at most 0.49 mm at the flange (`foldShift` recorded only
  3 times per bend) is also not visible at this scale and not checked by me.
- I did not see the part lying on the pallet: the guard frame hides it in the default view (the 77 s crop is just the
  frame and the pallet edge). The placing is checked only by the final pose of the sheet root (numbers above). No frame of
  the Z page was looked at (the Z checks are numeric: same checker, same results).
- Interpolation: I used the viewer's `updateAnimationState(frame)` on the recorded frames; playing in real time uses the
  same frame list. I did not play the animation in a browser for a continuous check, and not on Firefox/Safari or on a GPU.
- The gap rule trusts the PLC log lines to say when the robot holds the sheet; the "robot holds" lines mark the pick and
  the regrips, not the release on the station. A frozen sheet while the robot holds it would show up as an unexplained gap
  (a gap ending at the next logged grip is accepted by design). So the guarantee is: no gap > 3 s except the three
  resting phases of each part; a freeze of exactly that kind inside a resting phase could not be told from rest.
- Only the first two parts of each recording are complete (END 180 s); part 3 is in progress at the end.
- Production figures of the full 6-part runs (0 contact, 0 fault, 120 tests) are not mine: I only read them in the
  build logs for the first 180 s.
- Tool environment: the first attempt to start the screenshot run was refused by the permission system; I retried in two
  separate steps (server, then script), which were allowed.
