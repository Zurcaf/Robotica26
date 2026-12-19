"""Kinematic checks: MuJoCo forward kinematics against the closed-form model (random poses), and
inverse kinematics against forward kinematics (nozzle position and direction) on random targets.
Reads/writes nothing; returns a dict (stored in results/validation.json).
"""
from __future__ import annotations

import numpy as np

from model import robot as R
from model import scene
from study.ik import ik_vertical_nozzle


def run(n=2000, seed=0):
    out = {}
    for name, rob in (("ceiling_variant", R.CEILING_VARIANT), ("floor_variant", R.FLOOR_VARIANT)):
        f, p, o = scene.check_against_formulas(rob)
        rng = np.random.default_rng(seed)
        bx, by, bz = R.BASE_XYZ
        sgn = -1 if rob.mounting == "ceiling" else 1
        tgt = np.column_stack([bx + rng.uniform(-3000, 3000, n), by + rng.uniform(-3000, 3000, n),
                               bz + sgn * rng.uniform(-500, 3000, n)])
        T_wr = rob.base_in_world()
        err_p = err_d = 0.0
        valid = 0
        for conf in (R.ELBOW_DOWN, R.ELBOW_UP):
            for psi in np.radians([-150.0, -45.0, 0.0, 60.0, 135.0]):
                q, ok = ik_vertical_nozzle(rob, tgt, psi, conf)
                for i in np.flatnonzero(ok):
                    T = T_wr @ R.fk_nozzle(q[i])
                    err_p = max(err_p, float(np.linalg.norm(T[:3, 3] - tgt[i])))
                    err_d = max(err_d, float(np.linalg.norm(T[:3, 2] - [0, 0, -1])))
                    valid += 1
        out[name] = dict(mujoco_vs_formulas_flange_mm=float(f), mujoco_vs_formulas_nozzle_mm=float(p),
                         mujoco_vs_formulas_orientation=float(o), ik_fk_solutions=valid,
                         ik_fk_position_error_mm=err_p, ik_fk_direction_error=err_d)
    return out
