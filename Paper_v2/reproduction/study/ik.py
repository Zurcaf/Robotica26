"""Vectorised inverse kinematics for a vertical nozzle (pointing straight down), one arm
configuration at a time, with the validity mask of the printability rule (limits, forbidden zones,
reach, singularity margins). Reads and writes nothing.
"""
from __future__ import annotations

import numpy as np

from model import robot as R

# Rotations psi of the extruder about the vertical nozzle used by the block search: 15 deg steps.
PSI_STEP_DEG = 15.0
PSI_GRID = np.radians(np.arange(-180.0, 180.0, PSI_STEP_DEG))   # 24 values


def ik_vertical_nozzle(robot: R.Robot, nozzle_world, psi, config):
    """Joint solution with the nozzle tip at nozzle_world (N,3 mm, world frame) pointing straight
    down, the extruder rotated by psi (rad, measured from world x) about the nozzle, and the arm in
    configuration `config` (R.ELBOW_DOWN = 2 or R.ELBOW_UP = 0; A5 > 0 always).

    Returns q (N,6) in degrees, each in (-180, 180], and valid (N,) bool: reachable, inside the
    joint limits, outside the forbidden A2/A3 zones, wrist within reach, A5 >= A5_MARGIN and elbow
    at least A3_MARGIN from stretched."""
    T_rw = np.linalg.inv(robot.base_in_world())
    nozzle_dir = np.array([0.0, 0, -1])
    u, v = np.array([1.0, 0, 0]), np.array([0.0, 1, 0])
    zf = np.cos(psi) * u + np.sin(psi) * v                  # flange z axis (horizontal)
    Rw = np.column_stack([nozzle_dir, np.cross(zf, nozzle_dir), zf])   # flange orientation, world
    Rr = T_rw[:3, :3] @ Rw
    p_flange = (nozzle_world - Rw @ R.NOZZLE_TOOL[:3, 3]) @ T_rw[:3, :3].T + T_rw[:3, 3]
    pw = p_flange - R.WRIST_TO_FLANGE * Rr[:, 2]              # wrist centre, robot frame
    L3e = np.hypot(R.FOREARM, R.FOREARM_OFFSET)
    delta = np.arctan2(R.FOREARM_OFFSET_SIGN * R.FOREARM_OFFSET, R.FOREARM)
    rho = np.hypot(pw[:, 0], pw[:, 1])
    a1 = -np.arctan2(pw[:, 1], pw[:, 0])
    r, h = rho - R.A1_TO_A2, pw[:, 2] - R.BASE_TO_A2
    D = (r * r + h * h - R.UPPER_ARM ** 2 - L3e ** 2) / (2 * R.UPPER_ARM * L3e)
    g = np.arccos(np.clip(D, -1, 1))
    if config & 2:                                            # elbow down
        g = -g
    e2 = np.arctan2(h, r) - np.arctan2(L3e * np.sin(g), R.UPPER_ARM + L3e * np.cos(g))
    a2 = (-e2 + np.pi) % (2 * np.pi) - np.pi
    a3 = (delta - g + np.pi) % (2 * np.pi) - np.pi
    c1, s1 = np.cos(-a1), np.sin(-a1)
    c23, s23 = np.cos(a2 + a3), np.sin(a2 + a3)
    R03 = np.zeros((len(pw), 3, 3))
    R03[:, 0] = np.stack([c1 * c23, -s1, c1 * s23], 1)
    R03[:, 1] = np.stack([s1 * c23, c1, s1 * s23], 1)
    R03[:, 2] = np.stack([-s23, np.zeros_like(s23), c23], 1)
    M = np.einsum("nji,jk->nik", R03, Rr @ R.R_FLANGE_ZERO.T)
    a5 = np.arccos(np.clip(M[:, 0, 0], -1, 1))
    a = np.arctan2(M[:, 1, 0], -M[:, 2, 0])
    c = np.arctan2(M[:, 0, 1], M[:, 0, 2])
    q = np.degrees(np.stack([a1, a2, a3, -a, a5, -c], 1))
    q = (q + 180) % 360 - 180
    lim = robot.limits
    ok = ((np.abs(D) <= 1) & (q[:, 1] >= lim[1, 0]) & (q[:, 1] <= lim[1, 1])
          & (q[:, 2] >= lim[2, 0]) & (q[:, 2] <= lim[2, 1])
          & (np.abs(np.degrees(g)) >= R.A3_MARGIN) & (q[:, 4] >= R.A5_MARGIN) & (q[:, 4] <= lim[4, 1])
          & ~robot.forbidden(q))
    return q, ok
