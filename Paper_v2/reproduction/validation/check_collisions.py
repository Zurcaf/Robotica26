"""Exact collision re-check: every pose accepted by the shadow rule in every layer of the best
block of each mounting (both arm configurations), tested in MuJoCo with the printed part compiled
at its true size for that layer. Reads best_blocks.json and the layer data; returns a dict
(stored by validation/run_all.py in results/validation.json).
"""
from __future__ import annotations

import os
from multiprocessing import get_context

from model import scene
from study import layers as Ly
from study.cases import CASES, DATASETS
from validation import common as C

_CTX = {}


def _layer(args):
    case, block_mm, depth, conf = args
    data = _CTX["data"](case)
    poses, _, _ = C.accepted(case, block_mm, depth, conf, data)
    robot = DATASETS[CASES[case].dataset].robot
    m, d = C.part_model(robot, block_mm, depth)
    n = bad = ik_fail = 0
    for _, _, q, valid in poses:
        n += 1
        if not valid:
            ik_fail += 1
            continue
        if scene.in_collision(m, d, q):
            bad += 1
    return case, depth, conf, n, bad, ik_fail


def run(results, case_data):
    _CTX["data"] = case_data
    blocks = C.best_blocks(results)
    jobs = []
    for case, b in blocks.items():
        top, H = b["block_mm"][4], b["height_m"] * 1000
        for depth in [top + k * Ly.STEP for k in range(int(round(H / Ly.STEP)) + 1)]:
            for conf in Ly.CONFIGS:
                jobs.append((case, b["block_mm"], float(depth), conf))
    with get_context("fork").Pool(max(1, (os.cpu_count() or 2) - 1)) as pool:
        res = pool.map(_layer, jobs, chunksize=1)
    out = {}
    for case in blocks:
        r = [x for x in res if x[0] == case]
        out[case] = dict(height_m=blocks[case]["height_m"], block=blocks[case]["block"],
                         layers=len({x[1] for x in r}), poses_checked=sum(x[3] for x in r),
                         collisions=sum(x[4] for x in r), ik_mismatch=sum(x[5] for x in r))
    out["total_poses_checked"] = sum(v["poses_checked"] for k, v in out.items() if isinstance(v, dict))
    out["total_collisions"] = sum(v["collisions"] for k, v in out.items() if isinstance(v, dict))
    return out
