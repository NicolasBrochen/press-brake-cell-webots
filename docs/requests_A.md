# Requests of agent A (press) to the master session

*French original: [requests_A.fr.md](requests_A.fr.md)*

**0. PRIORITY: `RAM_OPEN = 0.20` exceeds what the CAD allows.** With the 150 mm punch and the 46 mm die, the Amada ram
only opens cleanly up to **69 mm**; it enters the cylinder bodies from 74 mm and goes through the covers from 159 mm.
The simulation runs anyway (kinematic axes). Constraint that drives the choice: after each bend the rear flange (about
62 mm outer, request 6 of B) must pass back under the punch tip when the part is taken out, so 69 mm leaves only about
7 mm. To ask C: the margin needed for the clearance. Choices: (a) keep 0.20 and accept the penetrations; (b)
`RAM_OPEN = 0.068`, very small margin; (c) I shorten the punch (each mm removed from the punch or the die adds 1 mm of
clean opening; about 110 mm of punch would give 109 mm), with less room for the gripper (C will have to check again).
For (a) or (b) nothing to convert again: regeneration of point 6. For (c), full conversion from the STEP.

**1. Die height: `DIE_TOP_Z` to be decided.** With the Amada CAD, the top of the die holder is 1.047 m above the floor;
with the die (46 mm), the natural height of the die top is **1.0925 m**. With `DIE_TOP_Z = 1.00` (current value,
respected), the machine is sunk 93 mm into the floor, as in a pit. Either you keep 1.00, or you move to 1.0925 (to be
validated by C), then you regenerate the PROTO (point 6).

**2. Footprint for `gen_world.py` and the cell** (world frame, `DIE_TOP_Z = 1.00`): overall x -2.28 to +2.04,
y 0.02 to 2.47, z -0.09 to 2.93. The console (x -2.28 to -1.81, y 0.02 to 0.49, z 1.14 to 1.76) protrudes towards the
robot on the left side. The light bar (x -0.49 to +0.70, from y 0.34, z 2.09 to 2.93) overhangs the robot area: to be
passed on to C, with the front face of the table at y = 0.94 (below z = 0.89). The foot pedal of the STEP is removed
(it fell under the centring table).

**3. Minimum backgauge position for a bend: 60 mm.** The CAD heel of the fingers protrudes 50 mm in front of the stop
face. The press refuses a `bend` if `x < 0.060`. `BENDS.dist = 0.060` passes, just. If you accept request 6 of agent B
(`dist` ≈ 57.97 mm), **warn me first**: the heel will have to be shortened in the converter.

**4. Angle of the `bend` command (to be confirmed, CLAUDE.md to be made precise).**
`{"cmd": "bend", "k": n, "angle": a}`: `a` is the **interior** angle wanted after springback (pi = flat), as in
`bending.py`. The PLC sends `bending.interior_from_bend(BENDS[k]["angle"])`. `k`: the press returns it unchanged.

**5. Interface additions to write into CLAUDE.md.** Channel 4: `{"evt": "ready"}` at start-up,
`{"evt": "error", "cmd", "msg"}` for any refused command, `k` repeated in `pinched` / `bent` / `open`. Channel 3:
optional field `r` of `backgauge`. Channel 5: additional fields `phase` and `v`; the press also broadcasts on the way
up, every listener goes through `bending.BendTracker`. Interlocks: no `bend` during a cycle, a backgauge move or with
`x < 0.060`; no `backgauge` between `bend` and `bent`; `x < 0.060` only with the ram open and `r >= 0.012`.

**6. Regeneration.** After a change of `layout.py`, `press_geometry.py` or `bending.DIE_SHOULDER_RADIUS`:
`python3 tools/amada_to_meshes.py - protos/meshes/amada --proto protos/PressBrake.proto --from-json` (stdlib). This
command replaces `gen_proto.py`, which was removed (to be reported to B, who cites it). If the converter answers that a
dimension has changed (`finger_x`, `punch_h`, `die_body_h`), run the full conversion from the STEP again (see its
header).

**7. Licence: to be done before your commit.** `protos/meshes/amada/` derives from a community model with no known
licence. `.gitignore` excludes `cad/` but **not** this folder: without adding the line `protos/meshes/amada/`, the
meshes will be committed. Include them in no public repository or export.

**8. (Mission A2) Interlock to add to the "Master decisions".** With `RAM_OPEN = 0.105`, a raised finger under the
punch would touch it: for `x < 0.060`, the press requires `0.012 <= r <= 0.0897` and answers `error` otherwise.
Requests 0 and 1 are closed (applied, see `report_A2.md`).
