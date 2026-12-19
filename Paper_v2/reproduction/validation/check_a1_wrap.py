"""A1 joint-limit wrap: explicit straight deposition lines across the best suspended block
(top, middle and bottom layer; every grid line along y and along x), points every 10 mm, psi every
2.5 deg, part compiled at its true size in MuJoCo. A dynamic programme picks, per line, the pose
sequence with the smallest largest joint step (A1 may use its +-360 variants inside +-185; A4/A6
modulo 360). Reports the A1 "unwind": the largest single A1 step on a line. Reads best_blocks.json;
returns a dict (stored in results/validation.json).
"""
from __future__ import annotations

import os
from multiprocessing import get_context

import numpy as np

from model import robot as R
from model import scene
from study import layers as Ly
from study.cases import CASES, DATASETS
from study.ik import ik_vertical_nozzle
from validation import common as C

POINT_STEP = 10.0
PSI_FINE = np.radians(np.arange(-180.0, 180.0, 2.5))
UNWIND_DEG = 90.0      # an A1 step larger than this between two points 10 mm apart is an unwind


def line(case, block_mm, depth, conf, along, coord):
    ds = DATASETS[CASES[case].dataset]
    robot = ds.robot
    _, a, L, W, _ = block_mm
    m, d = C.part_model(robot, block_mm, depth)
    bx, by, bz = R.BASE_XYZ
    if along == "y":       # line along y at x = coord
        s = np.arange(-W / 2 + 50.0, W / 2 - 49.0, POINT_STEP)
        p3 = np.column_stack([np.full(len(s), bx + coord), by + s, np.full(len(s), bz - depth)])
    else:                  # line along x at y = coord
        s = np.arange(a + 50.0, a + L - 49.0, POINT_STEP)
        p3 = np.column_stack([bx + s, np.full(len(s), by + coord), np.full(len(s), bz - depth)])
    states = [[] for _ in s]
    for psi in PSI_FINE:
        q, ok = ik_vertical_nozzle(robot, p3, psi, conf)
        for i in np.flatnonzero(ok):
            if not scene.in_collision(m, d, q[i]):
                for k in (-360.0, 0.0, 360.0):
                    if abs(q[i, 0] + k) <= robot.limits[0, 1]:
                        states[i].append(q[i] + [k, 0, 0, 0, 0, 0])
    if any(len(x) == 0 for x in states):
        return dict(along=along, coord=coord, depth_mm=depth, possible=False)
    est = [np.array(x) for x in states]
    cost = np.zeros(len(est[0]))
    back = [None]
    for i in range(1, len(est)):
        dq = np.abs(est[i][:, None, :] - est[i - 1][None, :, :])
        dq[..., [3, 5]] = np.minimum(dq[..., [3, 5]], 360 - dq[..., [3, 5]])
        t = np.maximum(cost[None, :], dq.max(2))
        k = np.argmin(t + 1e-6 * dq.sum(2), axis=1)
        back.append(k)
        cost = t[np.arange(len(est[i])), k]
    e = int(np.argmin(cost))
    q = np.zeros((len(est), 6))
    for i in range(len(est) - 1, -1, -1):
        q[i] = est[i][e]
        if i:
            e = int(back[i][e])
    dA1 = np.abs(np.diff(q[:, 0]))
    dall = np.abs(np.diff(q, axis=0))
    dall[:, [3, 5]] = np.minimum(dall[:, [3, 5]], 360 - dall[:, [3, 5]])
    k = int(np.argmax(dA1))
    return dict(along=along, coord=float(coord), depth_mm=depth, possible=True, points=len(s),
                largest_A1_step=float(dA1.max()), at=float(s[k]),
                largest_step_other_joints=float(dall[:, 1:].max()),
                A1_total_travel=float(dA1.sum()), has_unwind=bool(dA1.max() > UNWIND_DEG))


def _job(args):
    return line(*args)


def run(results):
    b = C.best_blocks(results)["suspended"]
    block = b["block_mm"]
    _, a, L, W, _ = block
    lays = b["layers_bottom_up"]
    sel = [lays[0], lays[len(lays) // 2], lays[-1]]
    xs = np.arange(a + 50.0, a + L, Ly.STEP)
    ys = np.arange(-W / 2 + 50.0, W / 2, Ly.STEP)
    jobs = [("suspended", block, lay["depth_mm"], lay["config"], "y", float(x)) for lay in sel for x in xs]
    jobs += [("suspended", block, lay["depth_mm"], lay["config"], "x", float(y)) for lay in sel for y in ys]
    with get_context("fork").Pool(max(1, (os.cpu_count() or 2) - 1)) as pool:
        res = pool.map(_job, jobs, chunksize=1)
    ly = [r for r in res if r["along"] == "y" and r["possible"]]
    lx = [r for r in res if r["along"] == "x" and r["possible"]]
    unw = [r for r in ly if r["has_unwind"]]
    return dict(block=b["block"], height_m=b["height_m"], layers_mm=[l["depth_mm"] for l in sel],
                lines_along_y=len([r for r in res if r["along"] == "y"]), lines_along_y_possible=len(ly),
                lines_along_y_with_unwind=len(unw),
                unwind_x_range_m=[min(r["coord"] for r in unw) / 1000, max(r["coord"] for r in unw) / 1000] if unw else None,
                unwind_min_deg=min(r["largest_A1_step"] for r in unw) if unw else None,
                unwind_max_deg=max(r["largest_A1_step"] for r in unw) if unw else None,
                lines_along_x=len([r for r in res if r["along"] == "x"]), lines_along_x_possible=len(lx),
                lines_along_x_with_unwind=len([r for r in lx if r["has_unwind"]]),
                lines_along_x_largest_step_deg=max(max(r["largest_A1_step"], r["largest_step_other_joints"]) for r in lx) if lx else None,
                lines=res)
