# Report, agent C — UR20 robot and OnRobot VGP20 gripper

The robot runs the full cycle of one part in Webots with agent A's Amada press: 30 checks, 0 failures. Two departures
from the specification, detailed in `docs/requests_C.md` (read it before `gen_world.py`):
- the PROTO is called `SheetVacuumGripper` (`VacuumGripper` is a built-in Webots node);
- the sheet is held **from below** at the press, with an open centring station with 4 pads, offset to x = -1.00.

## Verified facts

**Kinematics** — `python3 controllers/robot/ur20_kin.py`
- Official UR20 DH parameters (`Universal_Robots_ROS2_Description`, `config/ur20/default_kinematics.yaml`, downloaded
  and compared): identical to the header of `UR20Cad.proto`.
- FK against the `HingeJoint` chain read from the PROTO, 2000 configurations: max deviation 6.5e-7.
- Analytic IK, 2000 poses: original configuration found again 2000/2000, 14,248 solutions, max error 1.8e-12;
  wrist singularity handled.

**Gripper** — `tools/onrobot_vgp20_to_meshes.py` (command in its header)
- 16 suction cups recognised on the 4 x 4 grid (pitch 48 mm x 74.7 mm), lips 103.0 mm from the flange, centre of the
  field offset by 36 mm from the flange axis; 30,282 rendered triangles; checked on an offline projection.
- OnRobot datasheet v1.7: 2.55 kg, 40 mm cups, channels A to D = four lines of 4 cups spread along the long side
  (figure on page 3).
- Channel A at the -x end of the `TCP` (deduced: on the datasheet figure the end fitting is on the A side, and its
  parts in the STEP are at z = -115 to -136 mm).
- The cups of the STEP go down to y = -77 mm, not -49 mm as the brief says (-49 = the fittings). The real field is
  187 x 267 mm.

**Offline** — `uv run --no-project --with numpy --with scipy tools/check_reach.py`: `ALL CHECKS PASSED`
- Scope: nominal cycle, stack of 0, 50 and 100 blanks, station tilted by 10° (8 directions), 18 pallet slots.
- Obstacles: press, furniture, the arm itself, held sheet **and resting sheet** (stack, station, pallet).
- Press read from `PressBrake.proto` (sha256 `11f11c86…`): collision boxes and surfaces of the Amada meshes, ram
  included.
- Joint limit margin 0.34 rad; on the Cartesian moves |sin q5| ≥ 0.30, |sin q3| ≥ 0.46, smallest singular value 0.20;
  following: at most 66 % of the max speed (wrist 1, 2.42 rad/s).
- Sealing channels: stack ABCD, bend 1 BCD, bend 2 CD, on a flat zone during the whole following.
- Smallest clearances (excluding intended support contacts): sheet / press frame 4.0 mm, gripper / arm 4.5 mm,
  gripper / die holder 7.0 mm, arm / pad 7.6 mm, sheet / arm 8.7 mm.
- Motion time for one part: 69.5 s.
- Grip from above at the bend (throwaway script on the geometry of `check_reach.py`, 192 grip / IK branch
  combinations): at best 53 mm of penetration into the press, at both bends.

**In Webots** — `webots --batch --mode=fast --no-rendering --stdout --stderr worlds/test_robot.wbt`
- 30 checks, 0 failures, 83.9 s simulated. The sheet of the test world has `collision TRUE`.
- Following, at both bends: max deviation of the sheet 0.67 mm and 0.47°, of the TCP 1.98 mm (relative to
  `bending.sheet_pose_on_press` at the actual punch position).
- Placement at the backgauge and on the pallet: matches the setpoint **by construction** (the sheet follows the
  commanded `TCP`); this is not an accuracy measurement, the sag below does not show in it.
- Blank offset by 7.2 mm / 1.5° on the stack: set down on the centring station with that offset, then realigned by the
  test.
- `TCP` node against the kinematics: 0.14 mm horizontal, 1.35 mm vertical (sag of the physical joints under load).
- No physical contact of the arm or gripper.
- Refusals verified: `vac_on` in the air, impossible `lin`, unknown step, `follow` off the die, job during a job.
  `hold`, `speed` and `joint` given as `q` verified.

## Assumptions and limits
- **Appearance never seen in Webots** (runs without rendering). LEDs never looked at.
- Vacuum not simulated: the sheet is attached by the supervisor as soon as the cups of the requested channels are on a
  flat face. The holding force with 8 cups is not calculated in detail (1.9 kg for a 2.55 kg gripper).
- Centring station, stack table and pallet: provisional geometry chosen by me.
- Clearances computed with the arm as capsules, not with its meshes. Parts already placed on the pallet not taken into
  account (placing from above, layer by layer).
- The ram and the punch have no `boundingObject`: Webots detects nothing there, only `check_reach.py` covers them.
- In Webots, only pallet slot 0 was run.

## Files
| File | Role |
|---|---|
| `controllers/robot/ur20_kin.py` | analytic FK / IK, Jacobian, self-test |
| `controllers/robot/planner.py` | `joint` / `lin` / following trajectories, sealing per channel (shared by robot / check) |
| `controllers/robot/cell_poses.py` | grips, stations, waypoints, jobs of one part (usable by the PLC) |
| `controllers/robot/vacuum_gripper.py` | VGP20 geometry, read from `vgp20.json` |
| `controllers/robot/robot.py` | job executor |
| `controllers/robot/test_plc.py` | test bench and generator of `test_robot.wbt` |
| `protos/SheetVacuumGripper.proto`, `protos/meshes/onrobot_vgp20/` | gripper, **generated**; manufacturer CAD, do not publish |
| `tools/onrobot_vgp20_to_meshes.py` | STEP conversion |
| `tools/check_reach.py` | offline check |
| `worlds/test_robot.wbt` | test world (UR20, VGP20, sheet, A's press) |

## Exposed interfaces
- **Robot devices**: `plc_rx` (channel 1), `robot_tx` (channel 2), `ram_rx` (channel 5), LEDs `vacuum led` and
  `vacuum led A` to `D`. `DEF TCP` in the PROTO: z = suction, x = long side of the field.
- **Steps**: `joint` (`p`/`a`/`x` + `seed`, `conf`, or `q`), `lin` (`v`), `home`, `vac_on` (`part`, `channels`),
  `vac_off`, `follow` (`bend`, `sheet`), `req`, `evt`. Commands: `job`, `ack`, `hold`, `release_hold`, `speed`.
- **Events**: `ready`, `gripped` (`channels`), `released`, `following`, `followed` (`angle_deg`), `req`,
  `job_done` (`q`, `tcp_err_mm`), `error` (`id`, `step`, `msg`).
- **Jobs** (`cell_poses.cycle()`): `load`, `present0`, `retract0`, `regrip`, `present1`, `retract1`, `deposit`.
- `ROBOT_YAW` left at 0.

## Open points
- Requests 3 to 6 of `requests_C.md` await your validation (sequence, `CENTERING`, centring station, pallet).
- Several paths pass within a few millimetres (list above), computed on envelopes: to be looked at with rendering
  before considering the cell validated.
- The waypoints were found by automatic search for the current geometry: run `check_reach.py` again after any change of
  `layout.py`, the press or the stations.
- The cycle time is not optimised; the regrip (18.5 s) is the longest item.
