"""OnRobot VGP20 on the UR20 flange (protos/SheetVacuumGripper.proto), shared by the robot controller and the offline
checks. Everything comes from protos/meshes/onrobot_vgp20/vgp20.json, written by tools/onrobot_vgp20_to_meshes.py from
the manufacturer STEP.

toolSlot frame: +y out of the flange = suction direction (in-line gripper), lips 103 mm out of the flange.
TCP frame (middle of the cup field, plane of the lips): z = suction, x = long side of the field (= toolSlot x),
y = z x x. The flange axis is at TCP x = -36 mm.
Four vacuum channels A..D, each a line of 4 cups across the short side, at TCP x = -112, -37.3, +37.3, +112 mm
(datasheet v1.7, page 3).
"""
import json
import os

_META = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "protos", "meshes",
                                    "onrobot_vgp20", "vgp20.json")))

MASS = _META["mass"]
CUP_D = _META["cup_diameter"]
CHANNELS = {name: [tuple(p) for p in cups] for name, cups in _META["channels"].items()}   # TCP (x, y) of each cup
FLANGE_TO_TCP = tuple(_META["tcp"])

# 4x4 pose of the TCP in the toolSlot frame (rotation of -90 deg about x)
TCP_MATRIX = [[1, 0, 0, FLANGE_TO_TCP[0]], [0, 0, 1, FLANGE_TO_TCP[1]], [0, -1, 0, FLANGE_TO_TCP[2]], [0, 0, 0, 1]]


def boxes():
    """Collision envelope in the TCP frame: (name, (xmin, xmax), (ymin, ymax), (zmin, zmax))."""
    tx, ty, tz = FLANGE_TO_TCP
    out = []
    for name, lo, hi in _META["boxes"]:
        out.append((name, (lo[0] - tx, hi[0] - tx), (-(hi[2] - tz), -(lo[2] - tz)), (lo[1] - ty, hi[1] - ty)))
    return out
