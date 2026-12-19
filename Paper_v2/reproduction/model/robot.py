"""Kinematic model of the KUKA KR 240-2 C (ceiling variant) and KR 240-2 (floor variant)
with the side-mounted extruder: dimensions, joint limits, forbidden zones, forward kinematics.
Reads nothing, writes nothing; every other module takes its numbers from here.

Units: millimetres and degrees. Joint angles use the controller convention (A1..A6, same zero
and sign as the teach pendant; home = {0, -90, 90, 0, 0, 0}).

Sources cited below:
  [SPEC]  KUKA, Specification KR 150-2, 180-2, 210-2, 240-2, KR 240-2 C, 270-2, 04.2004.10
          (public KUKA document; cited by page/figure, nothing reproduced).
  [CELL]  configuration of the installed KR 240-2 C (values the robot is set up with).
  [ASSUMPTION] a modelling choice of this study, with no external source.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

# ------------------------------------------------------------------ link dimensions (both variants)
BASE_TO_A2 = 750.0        # base plate -> A2 axis, along A1.          [SPEC] Fig. 3-21, p. 66
A1_TO_A2 = 350.0          # A1 axis -> A2 axis, horizontal offset.     [SPEC] Fig. 3-21, p. 66
UPPER_ARM = 1250.0        # A2 -> A3.                                  [CELL]; [SPEC] Fig. 3-21, p. 66
FOREARM_OFFSET = 55.0     # offset of the A4 axis from A3.             [SPEC] Fig. 3-21, p. 66
FOREARM_OFFSET_SIGN = -1  # sign of that offset in the robot frame.    [CELL]
FOREARM = 1100.0          # A3 -> wrist centre (A4/A5 intersection).   [CELL]; [SPEC] arm length 1100 mm
WRIST_TO_FLANGE = 230.0   # wrist centre -> flange face.               [CELL]

# ------------------------------------------------------------------ extruder (representative geometry)
# Mounted sideways: its axis is perpendicular to the flange axis and passes through the flange
# centre. The nozzle points along +x of the flange, the motor end along -x.
NOZZLE_OFFSET = 723.0     # flange centre -> nozzle tip.               [ASSUMPTION] representative extruder
EXTRUDER_BACK = 605.0     # flange centre -> back end of the extruder. [ASSUMPTION] representative extruder
EXTRUDER_RADIUS = 75.0    # radius of the extruder collision cylinder. [ASSUMPTION] representative extruder
NOZZLE_TIP_LENGTH = 60.0  # last part of the extruder modelled as a thin tip (allowed to touch the
                          # layer being printed).                     [ASSUMPTION]

# ------------------------------------------------------------------ joint limits, per variant
# Rows A1..A6: (min, max) in degrees.
_LIMITS_CEILING = np.array([
    [-185.0, 185.0],      # A1  [SPEC] Fig. 3-21, p. 66
    [-133.0, 0.0],        # A2  [SPEC] Fig. 3-21, p. 66 (the installed robot is set to -140; the stricter value is used)
    [-119.0, 155.0],      # A3  [SPEC] Fig. 3-21, p. 66
    [-350.0, 350.0],      # A4  [SPEC] p. 14 (KR 240-2 C axis data)
    [-125.0, 125.0],      # A5  [SPEC] p. 14 (KR 240-2 C axis data)
    [-350.0, 350.0]])     # A6  [SPEC] p. 14 (KR 240-2 C axis data)
_LIMITS_FLOOR = _LIMITS_CEILING.copy()
_LIMITS_FLOOR[1] = (-146.0, 0.0)   # A2 of the floor variant KR 240-2: [SPEC] Fig. 3-20, p. 65

# Forbidden A2/A3 zones of the ceiling variant: the controller stops the robot if A2 AND A3 are
# both inside one row (edges included). Rows: A2 min, A2 max, A3 min, A3 max.
# [CELL]. The floor variant has none.
_ZONES_CEILING = np.array([[-10.0, 10.0, -65.0, 65.0],
                           [-20.0, -10.0, -45.0, 65.0],
                           [-30.0, -20.0, -25.0, 65.0],
                           [-40.0, -30.0, 10.0, 50.0]])

# Wrist-reach limit: largest distance from the wrist centre to the A1 axis.
_REACH_CEILING = 2335.0   # [SPEC] Fig. 3-21, p. 66, dimension C (KR 240-2 C)
_REACH_FLOOR = 2700.0     # [SPEC] Fig. 3-20, p. 65, dimension C (KR 240-2)

# ------------------------------------------------------------------ study constants
ELBOW_DOWN, ELBOW_UP = 2, 0   # KUKA "Status" bit 1 of the arm configuration (2 = elbow down)
A5_MARGIN = 15.0          # minimum A5 (wrist singularity at A5 = 0).        [ASSUMPTION]
A3_MARGIN = 10.0          # minimum distance of the elbow from stretched.    [ASSUMPTION]


@dataclass(frozen=True)
class Robot:
    """One robot variant on one mounting.

    mounting: "ceiling" (robot hanging, robot z axis points down) or "floor" (standing).
    limits / zones / reach: joint limits, forbidden A2/A3 zones and wrist-reach limit."""
    name: str
    mounting: str
    limits: np.ndarray = field(repr=False)
    zones: np.ndarray = field(repr=False)
    reach: float

    # -------------------------------------------------------------- constraints
    def in_forbidden_zone(self, q):
        """True where A2 and A3 of q (deg; (6,) or (N,6)) fall in a forbidden zone."""
        q = np.asarray(q, float)
        a2, a3 = q[..., 1, None], q[..., 2, None]
        z = self.zones
        return ((a2 >= z[:, 0]) & (a2 <= z[:, 1]) & (a3 >= z[:, 2]) & (a3 <= z[:, 3])).any(-1)

    def forbidden(self, q):
        """True where the pose is not allowed: forbidden A2/A3 zone or wrist beyond reach."""
        return self.in_forbidden_zone(q) | (wrist_radius(q) > self.reach + 1e-6)

    # -------------------------------------------------------------- placement
    def base_in_world(self):
        """4x4 pose of the robot frame (KUKA convention, z out of the base) in the world (z up).
        Ceiling: upside down (rotation of 180 deg about x, as in [CELL])."""
        T = np.eye(4)
        T[:3, :3] = rx(np.pi) if self.mounting == "ceiling" else np.eye(3)
        T[:3, 3] = BASE_XYZ
        return T


# Arbitrary world position of the robot base (mm). Kept from the original study's scene so that the
# floating-point rounding of the shadow rectangles, and hence every block, is bit-identical.
BASE_XYZ = (1950.0, 5350.0, 0.0)

CEILING_VARIANT = Robot("KR 240-2 C (ceiling variant), suspended", "ceiling",
                        _LIMITS_CEILING, _ZONES_CEILING, _REACH_CEILING)
FLOOR_VARIANT = Robot("KR 240-2 (floor variant), standing", "floor",
                      _LIMITS_FLOOR, np.zeros((0, 4)), _REACH_FLOOR)
# Hypothetical control case: suspended mounting with the floor variant's limits (no forbidden
# zones, A2 down to -146, reach 2700). Not a catalogue robot.
CONTROL_VARIANT = Robot("hypothetical: suspended with floor-variant limits", "ceiling",
                        _LIMITS_FLOOR, np.zeros((0, 4)), _REACH_FLOOR)


# ------------------------------------------------------------------ rotations and frames
def rx(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def ry(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def kuka_frame(x, y, z, a, b, c):
    """KUKA frame {X,Y,Z,A,B,C} -> 4x4, R = Rz(A) Ry(B) Rx(C), angles in degrees."""
    T = np.eye(4)
    T[:3, :3] = rz(np.radians(a)) @ ry(np.radians(b)) @ rx(np.radians(c))
    T[:3, 3] = (x, y, z)
    return T


# Flange orientation with all joints at zero: flange z forward (+x of the robot), flange x down.
R_FLANGE_ZERO = np.array([[0.0, 0, 1], [0, 1, 0], [-1, 0, 0]])
# Nozzle tool frame relative to the flange: tool z = nozzle direction (along flange x).
NOZZLE_TOOL = kuka_frame(NOZZLE_OFFSET, 0.0, 0.0, 0.0, 90.0, 0.0)


# ------------------------------------------------------------------ forward kinematics
def wrist_radius(q):
    """Distance (mm) from the wrist centre to the A1 axis; q in degrees, (6,) or (N,6)."""
    q = np.asarray(q, float)
    t2, t23 = np.radians(q[..., 1]), np.radians(q[..., 1] + q[..., 2])
    return np.abs(A1_TO_A2 + UPPER_ARM * np.cos(t2) + FOREARM * np.cos(t23)
                  + FOREARM_OFFSET_SIGN * FOREARM_OFFSET * np.sin(t23))


def _r03(q):
    return rz(-np.radians(q[0])) @ ry(np.radians(q[1] + q[2]))


def wrist_centre(q):
    """Wrist centre (A4/A5 intersection) in the robot frame, mm."""
    q = np.asarray(q, float)
    R1 = rz(-np.radians(q[0]))
    shoulder = R1 @ np.array([A1_TO_A2, 0, BASE_TO_A2])
    elbow = shoulder + R1 @ ry(np.radians(q[1])) @ np.array([UPPER_ARM, 0, 0])
    return elbow + _r03(q) @ np.array([FOREARM, 0, FOREARM_OFFSET_SIGN * FOREARM_OFFSET])


def fk_flange(q):
    """Joints (deg) -> flange 4x4 in the robot frame."""
    q = np.asarray(q, float)
    R = (_r03(q) @ rx(-np.radians(q[3])) @ ry(np.radians(q[4])) @ rx(-np.radians(q[5])) @ R_FLANGE_ZERO)
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = wrist_centre(q) + WRIST_TO_FLANGE * R[:, 2]
    return T


def fk_nozzle(q):
    """Joints (deg) -> nozzle tool 4x4 in the robot frame."""
    return fk_flange(q) @ NOZZLE_TOOL
