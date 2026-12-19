"""Largest printable block search (same rule and search as the original study), on the layer
data of study.layers. Reads the layer files through study.layers.load_all; writes nothing.

The part is a solid box of width W (along y, centred on the robot's x axis), depth L (along x, from
a to a + L, distance from the A1 axis) and height H, printed bottom-up in layers STEP apart. A block
is printable if every grid point of every layer has a valid pose whose shadows do not overlap the
block outline, each layer with a single arm configuration (it may change between layers). The
largest block of a given height is the one with the largest table area W x L.
"""
from __future__ import annotations

import numpy as np

from study.layers import CONFIGS, EMPTY, STEP, Grid


def floor_filter(data):
    """Same data with only the poses whose lowest point is not below the base plane (floor at
    the level of the robot base; 1 mm tolerance as in the original study)."""
    return {c: [(V & (Z >= -1), S, Z) for V, S, Z in lst] for c, lst in data.items()}


def block_fits(grid: Grid, a, L, W, layers, data, configs=CONFIGS):
    """True if the block x in [a, a+L], |y| < W/2 is printable in all these layer indices."""
    pts = grid.points
    x0, x1, hy = a, a + L, W / 2
    inside = np.flatnonzero((pts[:, 0] > x0) & (pts[:, 0] < x1) & (np.abs(pts[:, 1]) < hy))
    for c in layers:
        for conf in configs:
            V, S = data[conf][c][:2]
            if S is None:
                continue
            Si = np.asarray(S[inside[0]:inside[-1] + 1])[inside - inside[0]]
            touches = ((Si[..., 0] != EMPTY) & (Si[..., 1] > x0) & (Si[..., 0] < x1)
                       & (Si[..., 3] > -hy) & (Si[..., 2] < hy)).any(-1)
            if (V[inside] & ~touches).any(1).all():
                break
        else:
            return False
    return True


def largest_block(grid: Grid, H, data, printable=True, max_table_depth=None, a_min=None, configs=CONFIGS):
    """Largest block of height H (mm).

    printable: True = the printed part is an obstacle (shadow test); False = reach only.
    max_table_depth: the table (bottom layer) may not be deeper than this below the base (mm).
    a_min: the block may not start closer than this to the A1 axis (mm, may be negative).
    Returns (area mm2, a, L, W, top-layer depth below base) or None."""
    xs, ys, depths = grid.xs, grid.ys, grid.depths
    n = int(round(H / STEP))
    reach = np.array([np.any([data[c][k][0].any(1) for c in configs], 0).reshape(len(ys), len(xs))
                      for k in range(len(depths))])
    best = None
    cands = []
    for i in range(len(depths) - n):
        if max_table_depth is not None and depths[i + n] > max_table_depth:
            continue
        N = reach[i:i + n + 1].all(0)                      # (y, x) reachable in every layer
        N = (N & N[::-1])[len(ys) // 2:]                   # both sides; row 0 = next to the mid plane
        for ia in range(len(xs)):
            if a_min is not None and xs[ia] - STEP / 2 < a_min - 1e-6:
                continue
            for ib in range(ia + 2, len(xs) + 1):          # depth of at least 200 mm
                col = N[:, ia:ib].all(1)
                ny = len(col) if col.all() else int(np.argmin(col))
                if ny:
                    cands.append((2 * ny * STEP * (ib - ia) * STEP, i, ia, ib, ny))
    cands.sort(reverse=True)
    for area_max, i, ia, ib, ny in cands:
        if best is not None and area_max <= best[0]:
            break
        a, L = xs[ia] - STEP / 2, (ib - ia) * STEP
        if not printable:
            best = (area_max, a, L, 2 * ny * STEP, depths[i])
            break
        lo, hi = 0, ny                                      # largest half-width (cells) that fits
        while lo < hi:
            k = (lo + hi + 1) // 2
            if block_fits(grid, a, L, 2 * k * STEP, range(i, i + n + 1), data, configs):
                lo = k
            else:
                hi = k - 1
        if lo and (best is None or 2 * lo * STEP * L > best[0]):
            best = (2 * lo * STEP * L, a, L, 2 * lo * STEP, depths[i])
    return best


def accepted_poses(grid: Grid, block, layer_index, conf, data, floor=False):
    """(P_in, G) mask of the poses accepted by the rule at the block's grid points in one layer,
    and the indices of those points in grid.points."""
    _, a, L, W, _ = block
    pts = grid.points
    inside = np.flatnonzero((pts[:, 0] > a) & (pts[:, 0] < a + L) & (np.abs(pts[:, 1]) < W / 2))
    V, S, Z = data[conf][layer_index]
    if S is None:
        return np.zeros((len(inside), V.shape[1]), bool), inside
    x0, x1, hy = a, a + L, W / 2
    Si = np.asarray(S[inside[0]:inside[-1] + 1])[inside - inside[0]]
    touches = ((Si[..., 0] != EMPTY) & (Si[..., 1] > x0) & (Si[..., 0] < x1)
               & (Si[..., 3] > -hy) & (Si[..., 2] < hy)).any(-1)
    ok = V[inside] & ~touches
    if floor:
        ok &= Z[inside] >= -1
    return ok, inside
