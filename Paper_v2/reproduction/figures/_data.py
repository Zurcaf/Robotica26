"""Study results for the figures, read from this package's results/: the largest-block curves
of the three mountings (curves.json) and the best block of each (best_blocks.json).
Both are written by study/run_blocks.py (python reproduce.py)."""
from __future__ import annotations

import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
RESULTS = HERE.parent / "results"
CURVES = RESULTS / "curves.json"
BEST = RESULTS / "best_blocks.json"

MOUNTINGS = ("suspended", "floor", "pedestal")


def _need(f):
    if not f.exists():
        raise SystemExit(f"{f} not found: run python reproduce.py (or study/run_blocks.py) first")
    return json.loads(f.read_text())


def curves():
    """List of {"mounting", "height_m", "reach_only": BLOCK|None, "printable": BLOCK|None}."""
    return _need(CURVES)


def source():
    return CURVES


def series(mounting, kind):
    """(heights m, areas m2) for one mounting and kind ("printable" or "reach_only"),
    sorted by height; heights where no block fits are left out."""
    rows = sorted((r for r in curves() if r["mounting"] == mounting), key=lambda r: r["height_m"])
    pts = [(r["height_m"], r[kind]["area_m2"]) for r in rows if r[kind] is not None]
    return [p[0] for p in pts], [p[1] for p in pts]


def best(mounting):
    """(height m, BLOCK) of the largest-volume printable block of this mounting (best_blocks.json)."""
    b = _need(BEST)[mounting]
    return b["height_m"], b["block"]


def at(mounting, height_m, kind):
    """BLOCK of this mounting at this height (None if nothing fits)."""
    for r in curves():
        if r["mounting"] == mounting and abs(r["height_m"] - height_m) < 1e-6:
            return r[kind]
    return None
