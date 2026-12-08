"""Single source of the press-brake cell layout (shared by the world generator, the PLC, the press brake, the robot
and the offline checks). No Webots import here. Owner: master session (ask before changing a value).

World frame: origin on the floor under the robot base, z up, x along the press brake (bend lines parallel to x),
+y towards the press brake (the robot faces +y). Lengths in metres, angles in radians.
"""
import math

# ---------------------------------------------------------------- robot
ROBOT_BASE = (0.0, 0.0, 0.60)          # UR20 base flange on a 0.60 m pedestal
ROBOT_YAW = 0.0                        # UR20Cad rotation about z (adjusted by the robot agent if needed, then reported)

# ---------------------------------------------------------------- press brake (placeholder until the real CAD)
PRESS_BEND_Y = 1.05                    # bend line (die V centre, punch tip) in world y
PRESS_X = 0.0                          # middle of the bending length in world x
DIE_TOP_Z = 1.0925                     # top of the die (sheet support plane) in world z: natural height of the Amada CAD
BEND_LENGTH = 3.10                     # usable bending length (m): Amada 100 t / 3 m (HFE 100-3 type) CAD
DIE_V = 0.016                          # die V opening (m), 88 deg die
DIE_ANGLE = math.radians(88)
PUNCH_RADIUS = 0.0008                  # punch tip radius (m)
RAM_OPEN = 0.105                       # punch tip above the die top when open (m): punch shortened so the Amada ram opens cleanly
RAM_FAST, RAM_BEND, RAM_RETURN = 0.15, 0.010, 0.15   # m/s: fast approach, bending speed (sheet following), return
BACKGAUGE_RANGE = (0.03, 0.50)         # backgauge finger stop position behind the bend line (m, +y)

# ---------------------------------------------------------------- part: U channel from a flat blank
SHEET_L, SHEET_W, SHEET_T = 0.400, None, 0.002     # SHEET_W: set per part below (PART_BLANK_W)     # blank length (along x), width (along y when laid), thickness
                                                   # (web 180 mm: the VGP20 cup field, 159 x 239 mm, fits on it)
SHEET_DENSITY = 7850.0                             # steel S235, kg/m3 -> 1.88 kg
# Part catalogue: each bend = distance of its line from a long edge of the blank, target angle (deg of bend, 90 = right
# angle) and direction (+1 = flange rises towards the punch side as in the U channel, -1 = opposite direction, the
# sheet must be turned over between the bends). The cell produces PARTS[PART]; PART can be overridden by the
# environment variable BENDING_PART ("U" or "Z") for tests.
PARTS = {
    "U": [dict(dist=0.060, angle=math.radians(90), dir=+1),     # U channel: web 180 mm, flanges 60 mm, same side
          dict(dist=0.060, angle=math.radians(90), dir=+1)],
    "Z": [dict(dist=0.060, angle=math.radians(90), dir=+1),     # Z profile: same flanges, bent to opposite sides
          dict(dist=0.060, angle=math.radians(90), dir=-1)],
}
import os as _os                                                 # noqa: E402
PART = _os.environ.get("BENDING_PART", "U")
BENDS = PARTS[PART]
# blank width per part: U 300 mm (web 180 mm) ; Z 395 mm (web 275 mm: 235 mm let wrist 2 hit the press table, report_C5; so that the VGP20 holds the web from below at
# bend 2 with several channels, as for the U - master decision 2026-12-08, option 1 of report_C4)
PART_BLANK_W = {"U": 0.300, "Z": 0.395}
SHEET_W = PART_BLANK_W[PART]

# ---------------------------------------------------------------- stations
STACK = (-1.00, -0.35, 0.75)           # blank stack: x, y of its centre, z of the table top
CENTERING = (-1.00, 0.45, 0.85)        # centring station (4 pads, open in the middle): x, y, z of the pad tops
PALLET = (1.05, -0.40, 0.0)            # output Euro pallet 1200 x 800: x, y of its centre on the floor

# ---------------------------------------------------------------- gripper
GRIPPER = "OnRobot VGP20"          # CAD: cad/onrobot/315_vgp20_tool.step; cup field ~159 x 239 mm, flange to cup lips ~103 mm
