"""Computes every number macro of the paper from the results and writes paper/v2/numbers.tex.
Reads results/curves.json, best_blocks.json and validation.json (if present); writes numbers.tex.
The test (validation/test_numbers.py) recomputes the macros with macros() and compares.
"""
from __future__ import annotations

import json
from pathlib import Path

from model import robot as R
from study.cases import HEIGHT_STEP
from study.layers import STEP

LOW_H, TWO_H = 0.2, 2.0
SPLIT_TOL = 0.02           # relative area difference that counts as "separated"
NAMES = {"suspended": "Suspended", "floor": "Floor", "pedestal": "Pedestal",
         "suspended_one_side": "SuspendedOneSide"}


def _f1(x):
    return f"{x:.1f}"


def _curve(curves, mounting):
    return sorted([c for c in curves if c["mounting"] == mounting], key=lambda c: c["height_m"])


def _at(curves, mounting, H, kind="printable"):
    c = [c for c in curves if c["mounting"] == mounting and abs(c["height_m"] - H) < 1e-6]
    return c[0][kind] if c else None


def _area(b):
    return b["area_m2"] if b else 0.0


def _vol(b):
    return b["volume_m3"] if b else 0.0


def macros(results: Path):
    """{macro name: string value} computed from the result files."""
    curves = json.load(open(results / "curves.json"))
    best = json.load(open(results / "best_blocks.json"))
    vpath = results / "validation.json"
    val = json.load(open(vpath)) if vpath.exists() else None
    m = {}
    for key, nm in NAMES.items():
        b = best[key]["block"]
        m[f"Vol{nm}"] = _f1(b["volume_m3"])
        m[f"Area{nm}"] = _f1(b["area_m2"])
        m[f"Height{nm}"] = _f1(best[key]["height_m"])
        m[f"Width{nm}"] = _f1(b["width_m"])
        m[f"Depth{nm}"] = _f1(b["depth_m"])
        m[f"TableBelowBase{nm}"] = _f1(abs(b["table_below_base_m"]) if abs(b["table_below_base_m"]) < 1e-9 else b["table_below_base_m"])
    m["TopBelowBaseSuspended"] = _f1(best["suspended"]["block"]["top_below_base_m"])
    m["LowHeight"] = _f1(LOW_H)
    for key in ("suspended", "floor", "pedestal"):
        nm = NAMES[key]
        m[f"Area{nm}AtLow"] = _f1(_area(_at(curves, key, LOW_H)))
        m[f"Area{nm}AtTwo"] = _f1(_area(_at(curves, key, TWO_H)))
        # split height: lowest height at which the printable area is more than SPLIT_TOL below the
        # reach-only area, both at that height and at the next height of the grid (separated for
        # good, not a one-cell grid effect)
        cur = _curve(curves, key)
        sep = [_area(c["printable"]) < (1 - SPLIT_TOL) * _area(c["reach_only"]) for c in cur]
        split = next((cur[i]["height_m"] for i in range(len(cur) - 1) if sep[i] and sep[i + 1]), None)
        m[f"SplitHeight{nm}"] = _f1(split) if split is not None else "--"
    for key in ("suspended", "pedestal"):
        nm = NAMES[key]
        m[f"ReachVol{nm}AtTwo"] = _f1(_vol(_at(curves, key, TWO_H, "reach_only")))
        m[f"PrintVol{nm}AtTwo"] = _f1(_vol(_at(curves, key, TWO_H)))
    # crossover: midway between the last height where the suspended printable area is the largest
    # of the three mountings and the next height of the grid
    last = None
    for c in _curve(curves, "suspended"):
        if _area(c["printable"]) > max(_area(_at(curves, k, c["height_m"])) for k in ("floor", "pedestal")):
            last = c["height_m"]
        else:
            break
    m["CrossoverHeight"] = f"{last + HEIGHT_STEP / 2000:.2f}".rstrip("0").rstrip(".") if last is not None else "--"
    tall = [c for c in _curve(curves, "suspended") if c["printable"]]
    m["WallHeightSuspended"] = _f1(tall[-1]["height_m"])
    m["WallDepthSuspended"] = _f1(tall[-1]["printable"]["depth_m"])
    centred = [c["height_m"] for c in _curve(curves, "suspended")
               if c["reach_only"] and c["reach_only"]["start_from_axis_m"] < 0]
    m["CentredMaxHeightSuspended"] = _f1(max(centred))
    m["MaxHeightFloor"] = _f1(max(c["height_m"] for c in _curve(curves, "floor") if c["printable"]))
    # constants of the model
    m["WristAxisMargin"] = "200"
    m["WristOffset"] = f"{R.WRIST_TO_FLANGE:.0f}"
    m["AOneRange"] = f"{R.CEILING_VARIANT.limits[0, 1]:.0f}"
    m["GridStep"] = f"{STEP:.0f}"
    m["NozzleOffset"] = f"{R.NOZZLE_OFFSET:.0f}"
    m["ExtruderRadius"] = f"{R.EXTRUDER_RADIUS:.0f}"
    if val:
        n = val["collision_recheck"]["total_poses_checked"]
        m["PosesChecked"] = f"{n:,}".replace(",", "\\,")
        m["CollisionsFound"] = str(val["collision_recheck"]["total_collisions"])
        summ = val["continuity"]["summary"]
        thr = None
        for t in ("10", "20", "30"):
            if all(s["refined_m0_mod_all_layers_single_component_at"][t] for s in summ.values()):
                thr = t
                break
        m["MaxJointStepPerTenCm"] = thr if thr else "--"
        thr_abs = next((t for t in ("10", "20", "30")
                        if all(s["refined_m0_abs_all_layers_single_component_at"][t] for s in summ.values())), None)
        m["MaxJointStepPerTenCmAbs"] = thr_abs if thr_abs else "--"
        m["WristAxisMinRule"] = f"{min(s['wrist_axis_min_mm_rule'] for s in summ.values()):.0f}"
        w = val["a1_wrap"]
        m["AOneUnwind"] = f"{w['unwind_min_deg']:.0f}" if w["unwind_min_deg"] is not None else "--"
        m["AOneUnwindMax"] = f"{w['unwind_max_deg']:.0f}" if w["unwind_max_deg"] is not None else "--"
    return m


def write(results: Path, target: Path):
    m = macros(results)
    lines = ["% numbers.tex -- GENERATED by reproduction/reproduce.py (study/numbers.py). Do not edit by hand.",
             "% Every result number of the paper comes from here. Lengths in m, areas in m^2, volumes in m^3,",
             "% heights in m, angles in degrees, distances in mm where noted in the macro use.",
             "\\providecommand{\\m}{\\,\\mathrm{m}}"]
    lines += [f"\\newcommand{{\\{k}}}{{{v}}}" for k, v in m.items()]
    target.write_text("\n".join(lines) + "\n")
    return m
