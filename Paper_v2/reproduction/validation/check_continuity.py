"""Continuity check (a necessary condition, not a full deposition path): for every layer of the
best block of each mounting, in the arm configuration the rule uses, the wrist-to-A1-axis distance
of the accepted poses and the connectivity of the poses across the layer.
Reads best_blocks.json and the layer data; returns a dict (stored in results/validation.json).

Graph: nodes are (grid point, pose); poses = the rule's accepted poses (24 psi values) plus refined
poses with psi every 2.5 deg (valid IK, no collision in MuJoCo with the part compiled at its true
size, floor case: nothing below the base). Poses with |A1| >= 175 also enter with A1 -/+ 360 when
that stays inside +-185. Edges join poses of the same point or of 4-neighbour points (100 mm apart)
whose largest joint change is below a threshold (10/20/30 deg). Two variants for A4 and A6:
"mod" = difference modulo 360 (a full turn of A4/A6 is free); "abs" = absolute angles in (-180, 180]
(A4/A6 never pass through +-180). A layer is "connected" if one component covers every point.
"""
from __future__ import annotations

import os
from multiprocessing import get_context

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from model import robot as R
from model import scene
from study import layers as Ly
from study.cases import CASES, DATASETS
from study.ik import ik_vertical_nozzle
from validation import common as C

THRESHOLDS = (10.0, 20.0, 30.0)
MARGINS = (0.0, 200.0)
PSI_FINE = np.radians(np.arange(-180.0, 180.0, 2.5))
_CTX = {}


def nodes(case, block_mm, depth, conf):
    data = _CTX["data"](case)
    ds = DATASETS[CASES[case].dataset]
    floor = CASES[case].floor
    acc, inside, p3 = C.accepted(case, block_mm, depth, conf, data)
    m, d = C.part_model(ds.robot, block_mm, depth)
    pt = [i for i, _, _, v in acc if v]
    Q = [q for _, _, q, v in acc if v]
    orig = [True] * len(pt)
    acc_pts = np.zeros(len(inside), bool)
    acc_pts[pt] = True
    for psi in PSI_FINE:
        q, ok = ik_vertical_nozzle(ds.robot, p3, psi, conf)
        for i in np.flatnonzero(ok):
            if scene.in_collision(m, d, q[i]):
                continue
            if floor and not C.lowest_point_ok(m, d):
                continue
            pt.append(i); Q.append(q[i]); orig.append(False)
    pt, Q, orig = np.array(pt, int), np.array(Q).reshape(-1, 6), np.array(orig, bool)
    for sign in (1, -1):
        k = np.flatnonzero(sign * Q[:, 0] >= 175.0)
        k = k[np.abs(Q[k, 0] - sign * 360.0) <= ds.robot.limits[0, 1]]
        if len(k):
            q2 = Q[k].copy()
            q2[:, 0] -= sign * 360.0
            pt, Q, orig = np.concatenate([pt, pt[k]]), np.vstack([Q, q2]), np.concatenate([orig, orig[k]])
    o = np.argsort(pt, kind="stable")
    _, a, L, W, _ = block_mm
    shape = (int(round(W / Ly.STEP)), int(round(L / Ly.STEP)))
    return dict(pt=pt[o], Q=Q[o], orig=orig[o], rho=R.wrist_radius(Q[o]), P=len(inside), shape=shape,
                rule_covers=bool(acc_pts.all()))


def edges(N, dmax):
    pt, Q = N["pt"], N["Q"].astype(np.float32)
    ny, nx = N["shape"]
    start = np.searchsorted(pt, np.arange(N["P"] + 1))
    I, J, DM, DA = [], [], [], []
    for iy in range(ny):
        for ix in range(nx):
            p = iy * nx + ix
            a0, a1 = start[p], start[p + 1]
            if a1 == a0:
                continue
            qa = Q[a0:a1]
            for vy, vx in ((iy, ix), (iy, ix + 1), (iy + 1, ix)):
                if vy >= ny or vx >= nx:
                    continue
                pv = vy * nx + vx
                b0, b1 = start[pv], start[pv + 1]
                if b1 == b0:
                    continue
                dif = np.abs(qa[:, None, :] - Q[None, b0:b1, :])
                dabs = dif.max(2)
                dif[..., 3] = np.minimum(dif[..., 3], 360 - dif[..., 3])
                dif[..., 5] = np.minimum(dif[..., 5], 360 - dif[..., 5])
                dmod = dif.max(2)
                ok = dmod < dmax
                if pv == p:
                    ok &= np.triu(np.ones_like(ok), 1)
                i, j = np.nonzero(ok)
                I.append(a0 + i); J.append(b0 + j); DM.append(dmod[i, j]); DA.append(dabs[i, j])
    if not I:
        return [np.zeros(0, int)] * 2 + [np.zeros(0)] * 2
    return np.concatenate(I), np.concatenate(J), np.concatenate(DM), np.concatenate(DA)


def coverage(N, E, node_ok, thr, mode):
    """(fraction of points covered by the largest component, number of components)."""
    I, J, DM, DA = E
    D = DM if mode == "mod" else DA
    n = len(N["pt"])
    e = (D < thr) & node_ok[I] & node_ok[J]
    g = coo_matrix((np.ones(e.sum(), np.int8), (I[e], J[e])), shape=(n, n))
    _, lab = connected_components(g, directed=False)
    val = np.flatnonzero(node_ok)
    if len(val) == 0:
        return 0.0, 0
    pairs = np.unique(np.stack([lab[val], N["pt"][val]], 1), axis=0)
    _, cnt = np.unique(pairs[:, 0], return_counts=True)
    return float(cnt.max() / N["P"]), int(len(cnt))


def _layer(args):
    case, block_mm, depth, conf = args
    N = nodes(case, block_mm, depth, conf)
    E = edges(N, max(THRESHOLDS))
    res = dict(case=case, depth_mm=depth, config=conf, points=N["P"], rule_covers=N["rule_covers"],
               nodes=int(len(N["pt"])), nodes_rule=int(N["orig"].sum()))
    for setname, base in (("rule", N["orig"]), ("refined", np.ones(len(N["pt"]), bool))):
        rho, pt = N["rho"][base], N["pt"][base]
        rmax = np.full(N["P"], -1.0)
        np.maximum.at(rmax, pt, rho)
        res[f"{setname}_wrist_axis_min_mm"] = float(rho.min()) if len(rho) else None
        res[f"{setname}_points_without_pose_at_200mm"] = int((rmax < 200.0).sum())
        for marg in MARGINS:
            node_ok = base & (N["rho"] >= marg)
            for mode in ("mod", "abs"):
                for thr in THRESHOLDS:
                    cov, ncomp = coverage(N, E, node_ok, thr, mode)
                    res[f"{setname}_m{int(marg)}_{mode}_{int(thr)}"] = dict(coverage=cov, components=ncomp)
    return res


def run(results, case_data):
    _CTX["data"] = case_data
    blocks = C.best_blocks(results)
    jobs = []
    for case, b in blocks.items():
        for lay in b["layers_bottom_up"]:
            jobs.append((case, b["block_mm"], lay["depth_mm"], lay["config"]))
    with get_context("fork").Pool(max(1, (os.cpu_count() or 2) - 1)) as pool:
        res = pool.map(_layer, sorted(jobs, key=lambda j: -j[1][0]), chunksize=1)
    out = dict(layers=res, summary={})
    for case in blocks:
        r = [x for x in res if x["case"] == case]
        s = dict(layers=len(r), rule_covers_all_layers=all(x["rule_covers"] for x in r),
                 wrist_axis_min_mm_rule=min(x["rule_wrist_axis_min_mm"] for x in r),
                 wrist_axis_min_mm_refined=min(x["refined_wrist_axis_min_mm"] for x in r),
                 points_without_pose_at_200mm_rule=sum(x["rule_points_without_pose_at_200mm"] for x in r),
                 points_without_pose_at_200mm_refined=sum(x["refined_points_without_pose_at_200mm"] for x in r))
        for setname in ("rule", "refined"):
            for marg in MARGINS:
                for mode in ("mod", "abs"):
                    key = f"{setname}_m{int(marg)}_{mode}"
                    s[f"{key}_all_layers_single_component_at"] = {
                        str(int(t)): all(x[f"{key}_{int(t)}"]["coverage"] >= 1.0 for x in r) for t in THRESHOLDS}
                    s[f"{key}_worst_coverage"] = {
                        str(int(t)): min(x[f"{key}_{int(t)}"]["coverage"] for x in r) for t in THRESHOLDS}
        out["summary"][case] = s
    return out
