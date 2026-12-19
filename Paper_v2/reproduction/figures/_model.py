"""The one place where the figures reach the robot model (kinematics, MuJoCo scene, IK).
Imports only from this package: model/robot.py, model/scene.py and study/ik.py."""
from __future__ import annotations

import os
import sys
from pathlib import Path

import numpy as np

REPRO = Path(__file__).resolve().parents[1]          # paper/v2/reproduction
if str(REPRO) not in sys.path:
    sys.path.insert(0, str(REPRO))

from model import robot as R      # noqa: E402
from model import scene as SC     # noqa: E402
from study import ik as IK        # noqa: E402

# Robot variant of each mounting: the ceiling variant (KR 240-2 C) hangs; the floor variant
# (KR 240-2) stands on the floor or on a pedestal.
VARIANT = {"suspended": R.CEILING_VARIANT, "floor": R.FLOOR_VARIANT, "pedestal": R.FLOOR_VARIANT}
# Extruder rotations about the nozzle tried when choosing a pose for a figure (finer than the
# 15 deg grid of the block search, so the drawn pose is the clearest one available).
PSI = np.radians(np.arange(-180.0, 180.0, 5.0))


def env(mounting):
    """Environment for a subprocess that draws this mounting (no model switches are needed)."""
    return dict(os.environ, PYTHONDONTWRITEBYTECODE="1")


def python():
    """Interpreter for the subprocesses: the one running now."""
    return sys.executable


class Model:
    """Robot of one mounting."""

    def __init__(self, mounting):
        self.mounting = mounting
        self.robot = VARIANT[mounting]
        self.T_wr = self.robot.base_in_world()
        self.base = self.T_wr[:3, 3].copy()   # world position of the base (A1 axis at the mounting face), mm
        self.psi = PSI

    # ------------------------------------------------------------ kinematics
    def ik(self, p_world, psi, config):
        """Nozzle vertical (down) at p_world (N,3, mm); config 2 = elbow down, 0 = elbow up.
        Returns q (N,6) in degrees and valid (N,) bool (limits, A2/A3 zones, reach, margins)."""
        return IK.ik_vertical_nozzle(self.robot, np.atleast_2d(np.asarray(p_world, float)), psi, config)

    def skeleton(self, q):
        """World points (mm) of base, A1 top, shoulder (A2), elbow (A3), wrist centre,
        flange centre, nozzle tip and extruder tail, for pose q (degrees)."""
        q = np.asarray(q, float)
        R1 = R.rz(-np.radians(q[0]))
        shoulder = R1 @ np.array([R.A1_TO_A2, 0, R.BASE_TO_A2])
        elbow = shoulder + R1 @ R.ry(np.radians(q[1])) @ np.array([R.UPPER_ARM, 0, 0])
        Tf = R.fk_flange(q)
        tail = (Tf @ np.array([-R.EXTRUDER_BACK, 0, 0, 1]))[:3]
        pts = {"base": np.zeros(3), "a1top": np.array([0, 0, R.BASE_TO_A2]), "shoulder": shoulder,
               "elbow": elbow, "wrist": R.wrist_centre(q), "flange": Tf[:3, 3], "nozzle": R.fk_nozzle(q)[:3, 3],
               "tail": tail}
        return {k: (self.T_wr @ np.append(v, 1))[:3] for k, v in pts.items()}

    # ------------------------------------------------------------ MuJoCo scene
    def spec(self):
        """MjSpec of the robot alone, nothing around it."""
        return SC.build(self.robot)

    def robot_geoms(self, m):
        """Geom ids of the robot and extruder, without the nozzle tip (which touches the layer)."""
        import mujoco
        return SC.shadow_geoms(m), mujoco

    def arm_geoms(self, m):
        """robot_geoms without the extruder body (it always ends 60 mm above the tip)."""
        ids = SC.shadow_geoms(m)
        return ids[ids != m.geom("extruder").id]

    def self_collides(self, m, d, q):
        """Pose q (degrees) not allowed or in penetrating contact (robot with itself or with the
        obstacles added with contype 16)."""
        return bool(self.robot.forbidden(q)) or SC.in_collision(m, d, q)
