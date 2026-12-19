"""Per-layer pose data for the block search: for every grid point of a horizontal layer, every
extruder rotation psi and one arm configuration, whether a valid collision-free pose exists, the
"shadows" of the robot parts below the layer, and the lowest point of the robot.
Writes one .npz/.npy pair per (layer, configuration) into a work directory (recomputed each run).

Printability rule (identical to the original study): a layer point is printable with a pose if the
pose is valid (study.ik), the robot does not collide with itself (MuJoCo), and no part of the robot
or extruder goes below the layer inside the block outline. "Below the layer inside the outline" is
tested with shadows: for each robot geom, the axis-aligned xy rectangle enclosing the part of it
that lies below the layer (conservative: rectangles are larger than the parts).
"""
from __future__ import annotations

import os
from dataclasses import dataclass
from multiprocessing import get_context
from pathlib import Path

import mujoco
import numpy as np

from model import robot as R
from model import scene
from study.ik import PSI_GRID, ik_vertical_nozzle

STEP = 100.0                 # mm, grid step in plan and between layers        [ASSUMPTION]
X_MAX, Y_MAX = 3400.0, 2400.0  # mm, search extent from the A1 axis (x) and half-width (y)
EMPTY = -32768               # int16 marker: no shadow / no pose
CONFIGS = (R.ELBOW_DOWN, R.ELBOW_UP)


@dataclass(frozen=True)
class Grid:
    """Layer grid of one study: cell centres xs (distance from the A1 axis, along the block depth),
    ys (across), and layer depths below the robot base (mm, negative = above the base)."""
    x_min: float
    depths: np.ndarray

    @property
    def xs(self):
        return np.arange(self.x_min + STEP / 2, X_MAX, STEP)

    @property
    def ys(self):
        return np.arange(-Y_MAX + STEP / 2, Y_MAX, STEP)

    @property
    def points(self):
        """(P,2) cell centres, y outer and x inner (index = iy * nx + ix)."""
        return np.array([(x, y) for y in self.ys for x in self.xs])


# Layer depths: from above the base down to beyond the reach of each variant.
DEPTHS_CEILING = np.arange(-800.0, 3901.0, STEP)
DEPTHS_FLOOR = np.arange(-2600.0, 2801.0, STEP)


def _shadows_and_lowest(sizes, types, pos, mat, z, movable):
    """Vectorised shadow rectangles and lowest point.
    pos (K,n,3) mm, mat (K,n,3,3), sizes (n,3) mm, types (n,), layer height z (mm, world).
    Returns rect (K,n,4) [x0,x1,y0,y1] with NaN where the geom is entirely above z, and the
    lowest point (K,) of the movable geoms (mm, world)."""
    K, n = pos.shape[:2]
    rect = np.full((K, n, 4), np.nan)
    low = np.full((K, n), np.inf)
    absR = np.abs(mat)
    for k in range(n):
        p, Rm, sz, t = pos[:, k], mat[:, k], sizes[k], types[k]
        if t == mujoco.mjtGeom.mjGEOM_BOX:
            half = absR[:, k, :, 0] * sz[0] + absR[:, k, :, 1] * sz[1] + absR[:, k, :, 2] * sz[2]
            below = p[:, 2] - half[:, 2] < z
            r4 = np.stack([p[:, 0] - half[:, 0], p[:, 0] + half[:, 0], p[:, 1] - half[:, 1], p[:, 1] + half[:, 1]], 1)
            rect[below, k] = r4[below]
            low[:, k] = p[:, 2] - half[:, 2]
            continue
        r, h = sz[0], sz[1]
        ax = Rm[:, :, 2]
        a, b = p - ax * h, p + ax * h
        capsule = t == mujoco.mjtGeom.mjGEOM_CAPSULE
        rz = np.full(K, r) if capsule else r * np.sqrt(np.maximum(0.0, 1 - ax[:, 2] ** 2))
        lim = z + rz
        below = ~(np.minimum(a[:, 2], b[:, 2]) >= lim)
        flat = np.abs(b[:, 2] - a[:, 2]) < 1e-9
        with np.errstate(divide="ignore", invalid="ignore"):
            tl = (lim - a[:, 2]) / (b[:, 2] - a[:, 2])
        up = b[:, 2] > a[:, 2]
        t0 = np.where(flat, 0.0, np.where(up, 0.0, np.maximum(0.0, tl)))
        t1 = np.where(flat, 1.0, np.where(up, np.minimum(1.0, tl), 1.0))
        q0 = a + (b - a) * t0[:, None]
        q1 = a + (b - a) * t1[:, None]
        r4 = np.stack([np.minimum(q0[:, 0], q1[:, 0]) - r, np.maximum(q0[:, 0], q1[:, 0]) + r,
                       np.minimum(q0[:, 1], q1[:, 1]) - r, np.maximum(q0[:, 1], q1[:, 1]) + r], 1)
        rect[below, k] = r4[below]
        az = Rm[:, 2, 2]
        rzl = np.full(K, r) if capsule else r * np.sqrt(np.maximum(0.0, 1 - az ** 2))
        low[:, k] = p[:, 2] - np.abs(az) * h - rzl
    return rect, low[:, movable].min(1)


def compute_layer(robot: R.Robot, grid: Grid, depth: float, config: int):
    """V (P,G) valid collision-free pose; S (P,G,n,4) int16 shadows in mm relative to the A1 axis
    (EMPTY where none); Z (P,G) int16 lowest robot point in mm above the base plane."""
    m, d = scene.compile_model(robot)
    ids = scene.shadow_geoms(m)
    movable = m.geom_bodyid[ids] != m.body("base").id
    sizes = m.geom_size[ids] * 1000
    types = m.geom_type[ids]
    bx, by, bz = R.BASE_XYZ
    z = bz - depth
    pts = grid.points
    p3 = np.column_stack([bx + pts[:, 0], by + pts[:, 1], np.full(len(pts), z)])
    P, G, n = len(pts), len(PSI_GRID), len(ids)
    V = np.zeros((P, G), bool)
    S = np.full((P, G, n, 4), EMPTY, np.int16)
    Z = np.full((P, G), EMPTY, np.int16)
    shift = np.array([bx, bx, by, by])
    for g, psi in enumerate(PSI_GRID):
        Q, ok = ik_vertical_nozzle(robot, p3, psi, config)
        idx, pos, mat = [], [], []
        for i in np.flatnonzero(ok):
            if robot.forbidden(Q[i]) or scene.in_collision(m, d, Q[i]):
                continue
            idx.append(i)
            pos.append(d.geom_xpos[ids] * 1000)
            mat.append(d.geom_xmat[ids].reshape(-1, 3, 3))
        if not idx:
            continue
        idx = np.array(idx)
        rect, low = _shadows_and_lowest(sizes, types, np.array(pos), np.array(mat), z, movable)
        V[idx, g] = True
        Z[idx, g] = np.floor(low - bz).astype(np.int16)
        s = rect - shift
        s[..., [0, 2]] = np.floor(s[..., [0, 2]])
        s[..., [1, 3]] = np.ceil(s[..., [1, 3]])
        S[idx, g] = np.where(np.isnan(s), EMPTY, np.clip(s, -30000, 30000)).astype(np.int16)
    return V, S, Z


def _job(args):
    robot, grid, depth, config, folder = args
    f = Path(folder) / f"d{int(depth)}_c{config}"
    V, S, Z = compute_layer(robot, grid, depth, config)
    np.savez(f.with_suffix(".npz"), V=V, Z=Z)
    if V.any():
        np.save(f.with_suffix(".S.npy"), S)
    return float(V.sum())


def compute_all(robot: R.Robot, grid: Grid, folder: Path, processes=None):
    """Compute every (layer, configuration) of a study into folder (in parallel). Returns the
    number of valid collision-free poses."""
    folder.mkdir(parents=True, exist_ok=True)
    jobs = [(robot, grid, float(dp), c, str(folder)) for c in CONFIGS for dp in grid.depths]
    processes = processes or max(1, (os.cpu_count() or 2) - 1)
    with get_context("fork").Pool(processes) as pool:
        counts = pool.map(_job, jobs, chunksize=1)
    return int(sum(counts))


def load_all(grid: Grid, folder: Path):
    """{config: [(V, S or None, Z) per layer]} with S memory-mapped (read lazily)."""
    out = {}
    for c in CONFIGS:
        lst = []
        for dp in grid.depths:
            f = Path(folder) / f"d{int(dp)}_c{c}"
            a = np.load(f.with_suffix(".npz"))
            fs = f.with_suffix(".S.npy")
            lst.append((a["V"], np.load(fs, mmap_mode="r") if fs.exists() else None, a["Z"]))
        out[c] = lst
    return out
