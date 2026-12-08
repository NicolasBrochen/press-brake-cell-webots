"""Press-brake dimensions and interface constants (owner: agent A).

Cell dimensions come from controllers/common/layout.py (single source); only what is specific to the press itself is
defined here. Used by the press_brake controller and by tools/amada_to_meshes.py (writes protos/PressBrake.proto).
No Webots import.

PROTO frame: origin on the floor, middle of the bending length, x along the bend line, +y towards the back of the
press (backgauge side), z up. Bend line at y = 0, die top at z = DIE_TOP_Z.
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "common"))
import layout as L  # noqa: E402

# ---------------------------------------------------------------- radio channels (CLAUDE.md "Interfaces")
CH_PRESS_RX = 3          # PLC -> press
CH_PRESS_TX = 4          # press -> PLC
CH_RAM_TX = 5            # press -> robot and sheet (broadcast during a bend)

# ---------------------------------------------------------------- die and punch (not in the CAD: procedural)
DIE_DEPTH = (L.DIE_V / 2) / math.tan(L.DIE_ANGLE / 2)     # depth of the sharp V groove (m)
DIE_W = 0.030            # die body width (y)
DIE_TOP_HALF = 0.0095    # half width of the narrow die nose (relief for the backgauge finger ledge)
DIE_NOSE_H = 0.013       # height of the narrow nose below the die top (more than FINGER_UNDER)
DIE_BODY_H = 0.046       # die top above the top of the CAD die holder
PUNCH_H = 0.110          # punch tip to the CAD punch seat: short enough for the CAD ram to open to RAM_MAX (--ram-top)
PUNCH_HALF_W = 0.010     # half thickness of the punch body (y)
PUNCH_ANGLE = math.radians(86)                            # included angle of the punch tip

# ---------------------------------------------------------------- ram axis ("position" = punch tip above the die top)
RAM_MIN = L.SHEET_T - DIE_DEPTH       # deepest allowed tip: below it the sheet would reach the V apex
RAM_MAX = L.RAM_OPEN + 0.005
RAM_ACC_FAST = 0.5                    # peak acceleration, approach and return (m/s2)
RAM_ACC_BEND = 0.05                   # peak acceleration, bending and decompression (m/s2)
PINCH_DWELL = 0.30                    # standstill at the pinch point before bending (s)
BOTTOM_DWELL = 0.30                   # standstill at the bottom before decompression (s)
DECOMPRESSION = 0.002                 # slow lift before the fast return (m)

# ---------------------------------------------------------------- backgauge (finger dimensions measured on the CAD)
BG_X0 = 0.20                          # initial X: finger stop face behind the bend line (m)
BG_R_RANGE = (0.0, 0.12)              # R: height of the finger support ledge above the die top (m)
BG_R0 = 0.0
BG_VMAX_X, BG_ACC_X = 0.40, 1.5       # m/s, m/s2
BG_VMAX_R, BG_ACC_R = 0.10, 0.5
FINGER_X = L.SHEET_L * 0.35           # the two fingers sit at x = +/- FINGER_X
FINGER_LEDGE = 0.050                  # support ledge protruding in front of the stop face (m)
FINGER_UNDER = 0.0102                 # underside of the finger below its support ledge (m)
FINGER_STOP_H = 0.0123                # top of the finger stop block above its support ledge (m)
# The ledge reaches over the die when the stop face is close to the bend line: below X_CLEAR the finger must be raised
# by at least R_CLEAR. The controller refuses other targets and orders the two axes accordingly.
X_CLEAR = DIE_TOP_HALF + FINGER_LEDGE + 0.0005          # 60 mm = the flange of the U channel
R_CLEAR = FINGER_UNDER + 0.0018
R_MAX_NEAR = L.RAM_OPEN - FINGER_STOP_H - 0.003         # below X_CLEAR the finger must also pass under the open punch
