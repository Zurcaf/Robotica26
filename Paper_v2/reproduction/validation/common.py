"""Helpers shared by the validation scripts: the best blocks to check, the part compiled at its
true size in MuJoCo for one layer, and the accepted poses of a layer. Reads results/best_blocks.json
and the layer data in the work directory; writes nothing.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from model import robot as R
from model import scene
from study import layers as Ly
from study import search as Se
from study.cases import CASES, DATASETS
from study.ik import PSI_GRID, ik_vertical_nozzle

PART_DEPTH_BELOW = 6000.0   # mm, the part box goes this far below the layer (part + table)
CHECKED = ("suspended", "suspended_one_side", "floor", "pedestal")


def best_blocks(results: Path):
    bb = json.load(open(results / "best_blocks.json"))
    return {m: bb[m] for m in CHECKED}


def part_model(robot: R.Robot, block_mm, depth):
    """MuJoCo model with the printed part compiled at its true size for the layer at `depth`:
    a box over the block outline from 1 mm below the layer down PART_DEPTH_BELOW."""
    _, a, L, W, _ = block_mm
    bx, by, bz = R.BASE_XYZ
    top = bz - depth - 1.0
    return scene.compile_model(robot, part=(bx + a, by - W / 2, bx + a + L, by + W / 2, top, top - PART_DEPTH_BELOW))


def layer_index(grid, depth):
    return int(np.argmin(np.abs(grid.depths - depth)))


def accepted(case, block_mm, depth, conf, data):
    """Accepted poses of one layer: list of (point index in grid.points, psi index, q)."""
    ds = DATASETS[CASES[case].dataset]
    ok, inside = Se.accepted_poses(ds.grid, block_mm, layer_index(ds.grid, depth), conf, data,
                                   floor=CASES[case].floor)
    bx, by, bz = R.BASE_XYZ
    pts = ds.grid.points[inside]
    p3 = np.column_stack([bx + pts[:, 0], by + pts[:, 1], np.full(len(pts), bz - depth)])
    out = []
    for g in np.flatnonzero(ok.any(0)):
        q, valid = ik_vertical_nozzle(ds.robot, p3, PSI_GRID[g], conf)
        for i in np.flatnonzero(ok[:, g]):
            out.append((i, g, q[i], bool(valid[i])))
    return out, inside, p3


def lowest_point_ok(m, d):
    """Floor case: no movable robot geom below the base plane (1 mm tolerance), at the current pose."""
    ids = scene.shadow_geoms(m)
    movable = ids[m.geom_bodyid[ids] != m.body("base").id]
    pos = d.geom_xpos[movable][None] * 1000
    mat = d.geom_xmat[movable].reshape(-1, 3, 3)[None]
    _, low = Ly._shadows_and_lowest(m.geom_size[movable] * 1000, m.geom_type[movable], pos, mat, 0.0,
                                    np.ones(len(movable), bool))
    return np.floor(low[0] - R.BASE_XYZ[2]) >= -1
