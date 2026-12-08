# Agent A report — press brake (Amada CAD)

*French original: [report_A.fr.md](report_A.fr.md). Historical report: the punch length, heights and opening were changed
later (see `report_A2.md`), and collision boxes were added (see `report_A3.md`).*

The `PressBrake` PROTO is now generated from the Amada STEP, with the same devices, fields, DEFs and origin. The
procedural frame is gone. The Webots test passes: 78 checks, 0 failures. To be decided by the master (see
`docs/requests_A.md`): **the opening `RAM_OPEN` (200 mm asked, 69 mm clean on this CAD)** and the height `DIE_TOP_Z`.

## Files
| File | Role |
|---|---|
| `tools/amada_to_meshes.py` | STEP → one OBJ per group × colour + `amada.json` + PROTO; `--check` = sweep of the axes |
| `protos/PressBrake.proto` | **generated**, do not edit |
| `protos/meshes/amada/` | 26 OBJ (228,000 triangles, 11 MB) and `amada.json` |
| `controllers/press_brake/press_brake.py` | controller: backgauge, one bend cycle, interlocks |
| `controllers/press_brake/press_geometry.py` | press-specific dimensions (also read by `check_reach.py` and `test_plc.py`) |
| `controllers/press_brake/motion.py` | motion profiles with half-cosine ramps |
| `controllers/press_brake/check_clearance.py` | sheet / press clearance on the meshes (stdlib) |
| `controllers/test_press/test_press.py`, `worlds/test_press.wbt` | test |

Removed (obsolete): `controllers/press_brake/gen_proto.py` and `check_interference.py`.

## What comes from the CAD and what is added
- Source: `cad/amada/Amada 100-3 Bending Machine.stp` (community model, no known licence: publish nothing).
  942 solids, 259 kept. Removed: foot pedal, fasteners, bearing balls, parts smaller than 25 mm.
- Rigid groups: frame, ram (with the cylinder rods), X carriage, R beam and fingers. Colours of the STEP (converted back
  to sRGB). Pivots, axes and travels of each group in `amada.json` (`groups`).
- No decimation, although the brief asked for it: instead, coarse tessellation of the parts that are hardly seen and the
  cable duct replaced by its box, i.e. 228,000 triangles with no risk of cracking the flat panels.
- The `Akas` parts of the STEP are an **AKAS laser guard**, not punch clamps (the brief says the opposite).
- **Procedural**: punch (150 mm, radius `PUNCH_RADIUS`) and V16 88° die, 3.10 m long. The die has a narrow nose
  (±9.5 mm over 13 mm of height) to let the finger ledge pass.
- **CAD pose changed** (adjustable parts): the two fingers are brought to x = ±140 mm and extended 70 mm on their slide
  (otherwise the carriage hits the end plates of the rails below X = 90 mm); the laser heads are lowered to just below
  the punch tip.

## Interfaces (unchanged unless stated)
- Placement: `PressBrake { translation PRESS_X PRESS_BEND_Y 0 }`; fields `translation`, `rotation`, `name`,
  `controller`.
- Devices: `ram motor` / `ram sensor`, `backgauge x motor` / `sensor`, `backgauge r motor` / `sensor`, `press_tx`
  (channel 4), `ram_tx` (channel 5), `press_rx` (channel 3).
- DEFs: `BEND_ORIGIN`, `DIE`, `RAM`, `PUNCH_TIP`, `BACKGAUGE_X`, `BACKGAUGE_R`, `FINGER_STOP_L`, `FINGER_STOP_R`.
- Channel 3: `{"cmd":"backgauge","x":m[,"r":m]}`; `{"cmd":"bend","k":n,"angle":a}`, `a` = **interior** angle after
  springback.
- Channel 4: `ready`, `backgauge_at {x, r}`, `pinched {k, ram}`, `bent {k, ram, angle}`, `open {k}`, `error {cmd, msg}`.
- Channel 5: at every step from `bend` to `open`: `{"ram","k","phase","v"}`; phases `approach, pinch, bend, hold,
  release, return, open`. Listeners go through `bending.BendTracker`.
- **New interlocks**: `x < 0.060` requires `r >= 0.012` (the ledge would run into the die), is allowed only with the ram
  open, and forbids any `bend` (fingers under the punch). The R axis rises before entering this zone and comes down after
  leaving it.

## Verified facts
Inputs: `bending.py` sha256 `4fe3ba72…c1472ca8`, `layout.py` `f3ab6fca…3a17b` (blank 400 × 300, flanges 60 mm).

- `webots --batch --mode=fast --no-rendering --stdout --stderr worlds/test_press.wbt`: 78 checks, 0 failures, exit
  status 0 at 8, 16 and 32 ms. No warning; counter-test with one OBJ removed: Webots reports it, so the meshes really are
  loaded.
- `ram` at the lowest point: -4.196 mm (90°) and -1.116 mm (135° interior). `BendTracker` gets back 90.011° and
  135.007°. Cycle: 5.71 s and 5.39 s at 16 ms.
- `python3 controllers/press_brake/check_clearance.py`: 0 crossing on both bends and on the return stroke; CAD ram at
  least 50 mm from the sheet (bend 2); back edge of the blank at 60.00 mm, on the stop.
- Opening of the CAD ram (`... tools/amada_to_meshes.py <step> protos/meshes/amada --ram-top`, 5 mm step):
  **clean only up to `ram` = 69 mm, while `RAM_OPEN` = 200 mm**. Above that, real penetrations, not corrected:
  - from 74 mm, the ram body enters the cylinder bodies and their rings (mechanical top of this CAD);
  - from 159 mm, parts of the ram cross the red cylinder covers.
  Motions being kinematic, the simulation works anyway. In my offline render at 200 mm (one view only, left end),
  nothing visibly shows through.
- Sweep of the three axes (`--check`, 33 poses, OpenCascade booleans, threshold 500 mm³ above the CAD pose): 30 pairs.
  - Ram against cylinders and covers: see above.
  - Cylinder rods against bodies and fittings: modelling artefact (no bore deep enough), inside the cylinder.
  - Punch against a finger head at `x = 0.030`, `ram` at the lowest point: state forbidden by the interlock (tested).
  - No collision between the backgauge and the frame over its travels.

## Envelope (world frame, `DIE_TOP_Z` = 1.00)
- Overall: x -2.28 to +2.04, y 0.02 to 2.47, z -0.09 to 2.93 (feet 93 mm below the floor).
- Side frames at x = ±1.25 to ±1.60; front face of the table y = 0.94 below z = 0.89.
- Control pendant: x -2.28 to -1.81, y 0.02 to 0.49, z 1.14 to 1.76. Lamp bar: x -0.49 to +0.70, from y 0.34, z ≥ 2.09.
- For the gripper (|x| < 0.6, in front of the bend line): punch ±10 mm up to 150 mm above the tip; then CAD ram 25 mm
  (150–170 mm), 34 mm (170–190 mm) and 51 mm (190–300 mm) in front of the bend line.

## Assumptions and limits
- **Never seen in the Webots renderer**: the appearance was only checked with an offline software render of the same
  meshes. To be looked at by the master (colours, transparency of the guards, shadows).
- The bend line (STEP x = 7.75 mm) is deduced from the centring of the punch-holder tongue and of the die-holder slot:
  no manufacturer dimension.
- Stroke, speeds, accelerations and dwells: plausible choices, not taken from Amada.
- No `Physics`. `boundingObject` on: frame, table, die holder, die, cabinet, pendant. **Nothing on the ram, the punch or
  the backgauge**: Webots does not detect a collision of the robot with them (`check_reach.py` checks them offline on the
  meshes).
- The AKAS guard is decorative, no safety function.

## Open points
- Smallest backgauge distance to bend: 60 mm, exactly the current value of `BENDS.dist` (request 3).
- `check_reach.py` (agent C) reads the structure of the PROTO: run it again after any regeneration.
- Sheet following: extrapolating with `ram + v * delay` avoids about 0.3 mm of error on `ram`.
