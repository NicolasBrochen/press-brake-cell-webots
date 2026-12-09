# Robotised press-brake bending cell (Webots R2025a)

*[Version française](README.fr.md)*

A UR20 robot with an OnRobot VGP20 vacuum gripper tends an Amada 100 t / 3 m press brake. It picks 2 mm steel blanks
from a stack, presents them against the backgauge, **follows the sheet during each bend** and puts the finished
profiles on a Euro pallet. The cell produces two parts: a U channel and a Z profile.

> **Third-party CAD.** The cell is built around manufacturer and community CAD models that are *not* covered by any
> licence granted here. Read
> [Credits and licences](#credits-and-licences) before reusing or redistributing anything.

## Videos

**Interactive 3D animation (no install needed):** <https://nicolasbrochen.github.io/press-brake-cell-webots/>
(U channel and Z profile, built by `tools/build_site.sh`).

| U channel | Z profile |
|---|---|
| [![One U cycle](docs/cycle_U.jpg)](docs/cycle_U.mp4) | [![One Z cycle](docs/cycle_Z.jpg)](docs/cycle_Z.mp4) |

## The two parts

Both have two 90° bends, with 60 mm flanges, in a 400 mm long blank.

| | `U` | `Z` |
|---|---|---|
| Blank | 400 x 300 x 2 mm, 1.9 kg | 400 x 395 x 2 mm, 2.5 kg |
| Flanges | both on the same side | on opposite sides |
| Outer section (web x height) | 184 x 62 mm | 279 x 122 mm |
| World | `worlds/bending_cell.wbt` | `worlds/bending_cell_Z.wbt` |
| Simulated cycle time (mean of 6 parts) | 78.5 s (46 parts/h) | 85.3 s (42 parts/h) |
| Pallet pattern | 3 columns x 2 rows x 3 layers = 18 | 2 columns x 2 rows x 3 layers = 12 |

Both productions of 6 blanks ran with bends at 89.99°, no fault and no contact of the robot.

The Z web is wide (275 mm between bend lines) so that the gripper, and the wrist under it, can hold the web from below
at the second bend, between the die, the press table and the first flange hanging down.

The part catalogue is `PARTS` in `controllers/common/layout.py` and the blank width of each part is `PART_BLANK_W`.
Tools and tests select the part with the environment variable `BENDING_PART` (`U` by default). The Z world carries its
own part (`controllerArgs "--part=Z"`), read by the robot and the PLC; the PLC stops with a fault if the blanks of the
world do not match.

## Cycle

**U channel**

1. Pick the blank from the stack from above (vacuum channels ABCD).
2. Put it on the open centring station (4 pads); the PLC re-seats it.
3. Take it again from below (BCD), push it against the backgauge, **bend 1** with sheet following.
4. Back to the centring station; the gripper moves to the other side (CD).
5. Present it after a 180° turn, **bend 2** with sheet following.
6. Turn the part over (web up) and put it on the pallet.

**Z profile**

1. Same as the U up to the end of **bend 1**.
2. Put the part on the centring station, flange up, and take the web **from above** (ABCD).
3. Turn it over on the way to the press: the same grip is now underneath. **Bend 2** with sheet following.
4. Turn it over again and put it on the pallet.

The signal tower shows: green = producing; orange = waiting, stack empty, pallet full or fault acknowledged;
red = fault.

### Faults and restart

Monitored faults: robot or press error, timeout, blank missing or misplaced on the stack, blanks of the wrong part,
contact of the arm or gripper with the cell. The robot is then stopped where it is and the message appears in the
console and in the 3D view. The press has no stop command: a stroke already started is completed.

Click in the 3D view, fix the cause, then press **A** (acknowledge) and **R** (restart). R is refused before A. The
part in process is taken out of the cell (unless it is untouched on the stack or already on the pallet), the robot goes
back home and production continues with the next blank. Faults and restart have been exercised on the U only.

## Requirements

- Webots R2025a and Python 3 (the controllers only use the standard library).
- [`uv`](https://docs.astral.sh/uv/) for the tests, the offline checks and the CAD conversions.
- The two STEP files below, to regenerate the meshes that are not in git.
- Under WSL, for `tools/run_windows.sh`: Webots and Python installed on Windows.

### Regenerate the meshes (optional)

The Amada and OnRobot meshes are in the repository. To regenerate them, get the STEP files yourself, under their own
terms:

- `cad/amada/Amada 100-3 Bending Machine.stp`: community model of an Amada 100-3 press brake;
- `cad/onrobot/315_vgp20_tool.step`: VGP20 model from OnRobot.

```bash
uv run --no-project --python 3.12 --with cadquery-ocp python -I tools/amada_to_meshes.py \
    "cad/amada/Amada 100-3 Bending Machine.stp" protos/meshes/amada --proto protos/PressBrake.proto

uv run --no-project --python 3.12 --with cadquery-ocp --with numpy --with fast-simplification \
    python -I tools/onrobot_vgp20_to_meshes.py cad/onrobot/315_vgp20_tool.step
```

## Run the cell

```bash
webots worlds/bending_cell.wbt                 # U, Linux, with window
webots worlds/bending_cell_Z.wbt               # Z
CELL_PLC_QUIT=1 webots --batch --mode=fast --no-rendering --stdout --stderr worlds/bending_cell.wbt
```

`CELL_PLC_QUIT=1` closes Webots at the end of the production or at the first fault (exit status 0 without fault, 1
otherwise).

From WSL with Webots for Windows:

```bash
tools/run_windows.sh                           # window, real time
tools/run_windows.sh --batch                   # no rendering; fails on any fault or contact
BENDING_PART=Z tools/run_windows.sh            # Z profile
```

The script copies the project to `%LOCALAPPDATA%\Temp\plieuse-build` (`plieuse-build-Z` for the Z) before each run:
changes made in that copy are lost.

## Generate

```bash
python3 tools/gen_world.py                     # worlds/bending_cell.wbt (--no-plc: without the PLC)
BENDING_PART=Z python3 tools/gen_world.py      # worlds/bending_cell_Z.wbt: regenerate both

# press PROTO only, from existing meshes, after a change of dimensions
python3 tools/amada_to_meshes.py - protos/meshes/amada --proto protos/PressBrake.proto --from-json
```

Generated files (`bending_cell*.wbt`, `PressBrake.proto`, `SheetVacuumGripper.proto`) are not edited by hand.

## Check

```bash
uv run --no-project --with pytest pytest tests/test_bending.py -q       # bending geometry, both parts
python3 controllers/robot/ur20_kin.py                                   # UR20 kinematics
python3 controllers/press_brake/check_clearance.py                      # sheet against the tooling
uv run --no-project --with numpy --with scipy tools/check_reach.py      # trajectories and clearances
webots --batch --mode=fast --no-rendering --stdout --stderr worlds/test_sheet.wbt   # or test_press, test_robot
```

Prefix `check_clearance.py` and `check_reach.py` with `BENDING_PART=Z` for the Z. After any change of `layout.py`, of
the press or of the stations: regenerate the worlds, then run `check_reach.py` and both productions again.

## Files

| Path | Role |
|---|---|
| `controllers/common/layout.py` | **all the dimensions of the cell** (single source) and the part catalogue |
| `controllers/common/bending.py` | air bending, flat pattern, sheet following |
| `controllers/cell_plc/` | production PLC (supervisor, signal tower, faults) |
| `controllers/robot/` | kinematics, trajectories, stations and jobs (`cell_poses.py`), vacuum channels |
| `controllers/press_brake/` | press cycle, backgauge, tooling dimensions |
| `controllers/test_*/`, `controllers/video_recorder/` | test supervisors, video recording |
| `protos/` | press, robot, gripper, bendable sheet (`BentSheet`), workshop equipment |
| `worlds/` | `bending_cell*.wbt` (generated) and `test_*.wbt` |
| `tools/` | world generator, CAD conversions, trajectory checks, Windows launcher, video recording |
| `tests/` | tests of the bending geometry |
| `docs/` | videos, briefs, reports and requests of the development (French originals as `*.fr.md`) |

Interfaces between controllers (radio channels, messages, DEF names, angle conventions): [`CLAUDE.md`](CLAUDE.md).

## Process model and limits of the simulation

- Air bending in a V16, 88° die with a R0.8 punch; formed inside radius 2.56 mm, K factor 0.33, springback factor
  0.99. These are workshop orders of magnitude, **not measured** on a machine: real dimensions would need a test bend.
- Vacuum is not simulated: the sheet is attached to the gripper by the supervisor when the cups lie on a flat face.
  Holding capacity was only estimated offline.
- The sheet has no physics (no gravity, no real stacking): its poses on the stack and the pallet are exact by
  construction.
- The laser scanner is decorative. Nothing here is a safety assessment.

## Credits and licences

No licence has been chosen yet for the project's own code. The third-party material below keeps the terms of its
owners.

| Item | Origin | Terms |
|---|---|---|
| Amada 100-3 press brake (`PressBrake.proto`, `meshes/amada`) | community CAD model (Autodesk Inventor, 2013); punch and die added | **no known licence**; meshes included as converted by this project |
| OnRobot VGP20 gripper (`SheetVacuumGripper.proto`, `meshes/onrobot_vgp20`) | manufacturer CAD | manufacturer terms; meshes included as converted by this project |
| UR20 robot (`UR20Cad.proto`, `meshes/ur20`) | official STEP © Universal Robots A/S; official DH parameters | Universal Robots terms for use of graphical documentation (copy next to the meshes) |
| SICK microScan3 scanner | manufacturer CAD (SICK AG) | no redistribution without the owner's permission |
| Werma KombiSIGN 71 signal tower | TraceParts / RS Components export | no redistribution without the owner's permission |
| Rittal TS 8 enclosure | CADENAS PARTcommunity (STEP header: CC BY-ND 4.0) | CADENAS terms of use (copy next to the meshes) |
| Workshop textures and background | Webots R2025a projects (Cyberbotics), loaded by URL | Webots terms |

Trademarks and logos belong to their owners. The videos show these CAD models.
