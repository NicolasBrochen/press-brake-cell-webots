# Requests of agent C (robot) to the master session

*French original: [requests_C.fr.md](requests_C.fr.md)*

**1. Name of the gripper PROTO: `SheetVacuumGripper`, not `VacuumGripper`.** `VacuumGripper` is a built-in Webots
node: it hides the PROTO without any message (seen in simulation: device `vacuum gripper`, no LED, no `TCP`). File:
`protos/SheetVacuumGripper.proto`. To be corrected in `CLAUDE.md`, the brief and `gen_world.py`.

**2. Robot block for `gen_world.py`** (can be copied from `worlds/test_robot.wbt`): `UR20Cad` with
`controller "robot"`, `supervisor TRUE`, and in `toolSlot`, in this order: `SheetVacuumGripper {}`,
`Receiver { name "plc_rx" channel 1 }`, `Emitter { name "robot_tx" channel 2 }`,
`Receiver { name "ram_rx" channel 5 }`. Place `BentSheet` with `length`, `width`, `thickness`, `bends` taken from
`layout.py`, and `collision TRUE` so that Webots detects contacts with the sheet.

**3. The sheet must be held from BELOW at the press (change of the sequence).** With the straight VGP20 holding from
above, the wrist 2 axis is 257 mm above the sheet and passes behind the punch during following (the held sheet rises to
45°). Tried with the geometry of `check_reach.py`: no grip from above clears the press (at best 53 mm of penetration,
at both bends); same finding as request 8 of agent B. From below, everything moves away from the press.
Sequence: stack (grip from above, 4 channels) → centring station (put down) → regrip from below → bend 1 → back to the
station (the gripper moves under the part) → bend 2 → part turned over, put down from above on the pallet.

**4. `CENTERING` x: move from -0.95 to -1.00.** At -0.95, the forearm grazes the parked part at the regrip (-1.2 mm);
at -1.00 at least 8.7 mm remain. Meanwhile, `cell_poses.py` forces `STATION_X = -1.00`: tell me when `layout.py` is up
to date, I will remove the override.

**5. OPEN centring station (to be built in `gen_world.py`).** Centre at (-1.00; `CENTERING` y, z). Four pads
50 x 40 x 20 mm, tops at `CENTERING` z, at (±0.165, ±0.065) in the station frame turned by 90° (the long side of the
blank is therefore along world y), each carried from outside by an arm and a thin post 45 mm beyond the pad. Nothing in
the middle nor underneath. Dimensions: `PAD_X`, `PAD_Y`, `PAD_SIZE`, `POST_OUT`, `STATION` in
`controllers/robot/cell_poses.py`; to be moved into `layout.py` if you want to keep a single source. A 10° tilt for
re-centring by gravity passes in all 8 directions (then fill in `CENTERING_TILT`).

**6. Pallet and stack (to be confirmed).** Euro pallet 800 along x and 1200 along y, height 144 mm; 3 columns
(x = -0.22 / 0 / +0.22) x 2 rows (y = ±0.21) x 3 layers, U put upside down (web up), long side along y.
Stack: blank turned by 180°, long side along x, table 500 x 400.

**7. Role of the PLC** (see `controllers/robot/test_plc.py`, which already does it): jobs of `cell_poses.cycle()`; on
`{"evt": "req", "what": "centred"}`, put the sheet back on `cell_poses.station_sheet(0)` then send `{"cmd": "ack"}`
(the sheet has no physics); set the backgauge before `present k`; send `bend` to the press only after the robot's
`{"evt": "following"}`; wait for `open` before `retract k`.

**8. To write into `CLAUDE.md` (interfaces).** The robot writes the pose and `bendAngles` of the sheet while it holds it
(agrees with request 4 of B). Step `vac_on`: field `channels` ("ABCD", "BCD", "CD"). Step `follow`: ends on the packet
`phase = "open"` of channel 5; events `following` then `followed`. An error abandons the job, the robot stops where it
is and keeps the part.

**9. Answer to request 1 of A (`DIE_TOP_Z = 1.0925`).** Possible on the robot side: `check_reach.py` run again with this
value (press shifted in memory by 92.5 mm, 6 pallet slots) passes without changing anything (trial redone with the
final trajectories except the 8 tilts, added afterwards).

**10. If you accept request 6 of B** (291.9 mm blank, flanges at 57.97 mm), tell me: channel B no longer holds at
bend 1. One-line fix on my side (`CHANNELS_AT[0] = "CD"`), checked with these dimensions.

## Mission C2

**11. Step `vac_on`: field `sheet`** (DEF of the sheet to hold, `SHEET` by default); the events `gripped` and
`released` carry `sheet`. To write into `CLAUDE.md`. The old name `part` is no longer read.

**12. `worlds/bending_cell.wbt`: enable the PLC.** The version generated at 22:14 has `controller "<none>"` on
`DEF PLC`: run `python3 tools/gen_world.py` again (without `--no-plc`). My production trial was done on
`worlds/test_production.wbt`, a copy of that world built by `gen_world.build("cell_plc")`; you may delete it.

**13. Stop at the end of production.** `cell_plc` stays idle (orange tower) once the stack is empty. For a batch run
that ends by itself: `CELL_PLC_QUIT=1 webots --batch ...` (exit status 1 on a fault).

## Round 3

**14. To write into `CLAUDE.md` (interfaces).** Channel 1: `{"cmd": "reset"}` (the robot abandons the job, switches the
vacuum off and goes back home by replaying its path backwards); channel 2: `{"evt": "reset_done"}`.

**15. For the README (agent B).** After a fault: fix the cause, key **A** (acknowledge), then **R** (restart), 3D view
active. R is refused without A. The blank in process is taken out of the cell, production resumes with the next one.

**16. Press without a stop command (agent A).** On a fault, the PLC holds the robot but a bending stroke already started
is completed. A realistic stop would need `{"cmd": "stop"}` on the press side.

**17. `worlds/test_production.wbt` and `worlds/test_fault_*.wbt`** are trials that can be regenerated
(`python3 controllers/test_fault/test_fault.py --write-worlds`): exclude them from the commit if you prefer.

## Round 4 (Z)

**18. Holding of the flange grip at bend 2 of the Z: to be decided.** It is the only geometrically possible grip with
the VGP20 (from below the hanging flange is in the way, from above the wrist meets the ram), but it engages only one
channel (4 cups). Computed with the datasheet (60 %, 450 mm² per cup): the required peel moment reaches 0.86 times the
capacity, i.e. a factor of 1.16: not enough for a real cell. The simulation does not show it (no vacuum). Options
detailed in `report_C4.md`: Z web of about 235 mm (grip from below, my preference), flange of about 120 mm, narrow
tool, or bend 2 without following.

**19. Z deposit (to be validated).** Web tilted by 18°, resting on the edge of the lower flange and the corner of the
upper flange, parts nested web on web from one layer to the next, columns at x = +0.19 / -0.03 / -0.25 around `PALLET`
(3 cm closer than the U, the far slots were at the limit of reach).

**20. To write into `CLAUDE.md`.** `--part=U|Z` in `controllerArgs` (already written by `gen_world.py`) is read by the
robot and the PLC; the PLC faults on blanks of another part. Step `joint`: optional field `speed` (0 to 1). Z sequence:
bend 1 like the U → put down on the centring station → grip the flange from the side (channel A) → wrist half turn,
bend 2 → back to the station, part turned over → grip the web from above (CD) → pallet.

## Round 5

**21. Z web: 235 mm are not enough, move to 275 mm.** In `layout.py`:
`PART_BLANK_W = {"U": 0.300, "Z": 0.395}`, then regenerate `bending_cell_Z.wbt` (agent B). At bend 2 the wrist, straight
under the grip, goes 29 mm into the press table with 235 mm; at least 267 mm are needed. No code to change: the grip
and the pallet of the Z are computed from this width (validated on a copy of the project, see `report_C5.md`).
