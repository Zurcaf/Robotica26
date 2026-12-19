"""Runs the block study: computes the layer data of every dataset (study.layers) into a work
directory, then the largest reach-only and printable block for every mounting and height.
Writes results/curves.json, results/curves_old_domain.json, results/best_blocks.json and
results/reference_points.json (extra points used only by the test against the original study).
"""
from __future__ import annotations

import json
import os
import time
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from study import layers as Ly
from study import search as Se
from study.cases import CASES, DATASETS, HEIGHTS, OLD_DOMAIN, OLD_X_MIN_SUSPENDED

NEAR_TIE = 0.01      # report other heights whose printable volume is within 1 % of the best
_DATA = {}          # dataset name -> layer data (filled before forking the worker pool)

# Extra points of the original study used by the test (heights not on the 0.2 m grid of the curves).
REFERENCE_POINTS = (
    # (label, case, H mm, a_min override)
    *[(f"control_H{int(h)}", "control", h, OLD_X_MIN_SUSPENDED) for h in (500.0, 1000.0, 1500.0, 2000.0, 2500.0, 3000.0, 3500.0)],
    ("suspended_H500", "suspended", 500.0, OLD_X_MIN_SUSPENDED),
    ("suspended_H600", "suspended", 600.0, OLD_X_MIN_SUSPENDED),
    ("suspended_H700", "suspended", 700.0, OLD_X_MIN_SUSPENDED),
    ("suspended_one_side_H500", "suspended_one_side", 500.0, 0.0),
    ("suspended_one_side_H1000", "suspended_one_side", 1000.0, 0.0),
    ("pedestal_H1500", "pedestal", 1500.0, None),
    ("floor_H1000", "floor", 1000.0, None),
)


def case_data(case):
    d = _DATA[CASES[case].dataset]
    return Se.floor_filter(d) if CASES[case].floor else d


def search(case, H, printable, a_min):
    c = CASES[case]
    ds = DATASETS[c.dataset]
    return Se.largest_block(ds.grid, H, case_data(case), printable=printable,
                            max_table_depth=0.0 if c.floor else None, a_min=a_min)


def _job(args):
    key, case, H, printable, a_min = args
    t = time.time()
    b = search(case, H, printable, a_min)
    return key, case, H, printable, None if b is None else [float(v) for v in b], time.time() - t


def block_record(b, H):
    """BLOCK record of curves.json from (area, a, L, W, top depth) in mm."""
    if b is None:
        return None
    area, a, L, W, top = b
    return dict(width_m=round(W / 1000, 4), depth_m=round(L / 1000, 4), area_m2=round(area / 1e6, 4),
                volume_m3=round(area * H / 1e9, 4), start_from_axis_m=round(a / 1000, 4),
                top_below_base_m=round(top / 1000, 4), table_below_base_m=round((top + H) / 1000, 4))


def layer_configs(case, b, H):
    """Arm configuration the rule uses in each layer of block b, bottom-up (elbow down first)."""
    ds = DATASETS[CASES[case].dataset]
    data = case_data(case)
    _, a, L, W, top = b
    out = []
    for depth in np.arange(top + H, top - 1, -Ly.STEP):
        k = int(np.argmin(np.abs(ds.grid.depths - depth)))
        cover = {c: Se.block_fits(ds.grid, a, L, W, [k], data, configs=(c,)) for c in Ly.CONFIGS}
        out.append(dict(depth_mm=float(ds.grid.depths[k]),
                        config=2 if cover[2] else (0 if cover[0] else None),
                        elbow_down_covers=cover[2], elbow_up_covers=cover[0]))
    return out


def compute_layers(work: Path, log=print):
    info = {}
    for name, ds in DATASETS.items():
        t = time.time()
        n = Ly.compute_all(ds.robot, ds.grid, work / name)
        info[name] = dict(valid_poses=n, layers=len(ds.grid.depths), points_per_layer=len(ds.grid.points),
                          psi_values=len(Ly.PSI_GRID), seconds=round(time.time() - t, 1))
        log(f"  layers {name}: {len(ds.grid.depths)} depths x 2 configs x {len(ds.grid.points)} points x "
            f"{len(Ly.PSI_GRID)} psi, {n} valid poses, {time.time() - t:.0f} s")
    return info


def load(work: Path):
    for name, ds in DATASETS.items():
        _DATA[name] = Ly.load_all(ds.grid, work / name)


def main(work: Path, results: Path, log=print):
    results.mkdir(parents=True, exist_ok=True)
    timing = dict(layers=compute_layers(work, log))
    load(work)
    jobs = []
    for case, c in CASES.items():
        for H in HEIGHTS:
            for pr in (False, True):
                jobs.append(("main", case, float(H), pr, c.a_min))
                if case in OLD_DOMAIN:
                    jobs.append(("old", case, float(H), pr, OLD_DOMAIN[case]))
    for label, case, H, a_min in REFERENCE_POINTS:
        jobs.append((label, case, H, True, a_min))
    t = time.time()
    with get_context("fork").Pool(max(1, (os.cpu_count() or 2) - 1)) as pool:
        res = pool.map(_job, sorted(jobs, key=lambda j: -j[2]), chunksize=1)
    timing["search_s"] = round(time.time() - t, 1)
    log(f"  block search: {len(jobs)} searches, {time.time() - t:.0f} s")
    R = {(k, c, H, p): b for k, c, H, p, b, _ in res}

    def curves(key, cases):
        return [dict(mounting=case, height_m=round(H / 1000, 4),
                     reach_only=block_record(R[(key, case, float(H), False)], H),
                     printable=block_record(R[(key, case, float(H), True)], H))
                for case in cases for H in HEIGHTS]

    main_curves = curves("main", list(CASES))
    old_curves = curves("old", list(OLD_DOMAIN))
    json.dump(main_curves, open(results / "curves.json", "w"), indent=1)
    json.dump(old_curves, open(results / "curves_old_domain.json", "w"), indent=1)
    ref = {label: dict(case=case, H_mm=H, a_min_mm=a_min, block_mm=R[(label, case, H, True)])
           for label, case, H, a_min in REFERENCE_POINTS}
    json.dump(ref, open(results / "reference_points.json", "w"), indent=1)

    best = {}
    for key, cases in (("main", list(CASES)), ("old", list(OLD_DOMAIN))):
        for case in cases:
            top = None
            for H in HEIGHTS:
                b = R[(key, case, float(H), True)]
                # largest volume; on an exact tie the taller block wins
                if b is not None and (top is None or b[0] * H >= top[0][0] * top[1]):
                    top = (b, float(H))
            b, H = top
            vbest = b[0] * H
            near = []
            for H2 in HEIGHTS:
                b2 = R[(key, case, float(H2), True)]
                if b2 is not None and float(H2) != H and b2[0] * H2 >= (1 - NEAR_TIE) * vbest:
                    near.append(dict(height_m=float(H2) / 1000, block=block_record(b2, float(H2))))
            name = case if key == "main" else f"{case}_old_domain"
            best[name] = dict(mounting=case, domain="x from -3.4 m" if CASES[case].dataset != "floor_variant" else "x from 0",
                              height_m=H / 1000, block=block_record(b, H), block_mm=b,
                              layers_bottom_up=layer_configs(case, b, H),
                              within_1pct_of_best_volume=near)
            if key == "old":
                best[name]["domain"] = f"x from {OLD_DOMAIN[case] / 1000:.1f} m (original study)"
    json.dump(best, open(results / "best_blocks.json", "w"), indent=1)
    return timing


def load_for_validation(work: Path):
    """Load layer data already computed in work (used by the validation scripts)."""
    load(work)
    return _DATA
