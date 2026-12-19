"""Runs every validation (kinematics, exact collision re-check, continuity, A1 joint-limit wrap)
on the results of study/run_blocks.py. Reads results/best_blocks.json and the layer data in the
work directory; writes results/validation.json.
"""
from __future__ import annotations

import json
import time
from pathlib import Path

from study import run_blocks
from validation import check_a1_wrap, check_collisions, check_continuity, check_kinematics


def main(work: Path, results: Path, log=print):
    run_blocks.load_for_validation(work)
    out, timing = {}, {}
    for name, fn in (("kinematics", lambda: check_kinematics.run()),
                     ("collision_recheck", lambda: check_collisions.run(results, run_blocks.case_data)),
                     ("continuity", lambda: check_continuity.run(results, run_blocks.case_data)),
                     ("a1_wrap", lambda: check_a1_wrap.run(results))):
        t = time.time()
        out[name] = fn()
        timing[name] = round(time.time() - t, 1)
        log(f"  validation {name}: {timing[name]:.0f} s")
    out["seconds"] = timing
    json.dump(out, open(results / "validation.json", "w"), indent=1)
    return out
