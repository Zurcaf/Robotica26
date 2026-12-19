"""One command that reproduces every result of the paper from scratch: layer data, block curves,
best blocks, validations, numbers.tex, the test against the original study, and the figures
(figures/make_all.py, if present). Writes results/*, a temporary work directory and ../numbers.tex.

    python reproduce.py [--work DIR] [--numbers PATH] [--keep-work]
"""
from __future__ import annotations

import argparse
import json
import platform
import shutil
import subprocess
import sys
import time
from pathlib import Path

PKG = Path(__file__).resolve().parent
sys.path.insert(0, str(PKG))

from study import numbers, run_blocks  # noqa: E402
from validation import run_all, test_numbers  # noqa: E402


def main():
    sys.stdout.reconfigure(line_buffering=True)
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--work", type=Path, default=PKG / "work", help="temporary layer data (about 2 GB)")
    ap.add_argument("--numbers", type=Path, default=PKG.parent / "numbers.tex", help="numbers.tex to write")
    ap.add_argument("--keep-work", action="store_true", help="keep the layer data after the run")
    args = ap.parse_args()
    results = PKG / "results"
    if args.work.exists():
        shutil.rmtree(args.work)                      # never reuse old data
    t0 = time.time()
    times = {}
    print("1/5 layer data and block search")
    t = time.time()
    times["study"] = run_blocks.main(args.work, results)
    times["study"]["total_s"] = round(time.time() - t, 1)
    print("2/5 validation")
    t = time.time()
    run_all.main(args.work, results)
    times["validation_s"] = round(time.time() - t, 1)
    print(f"3/5 numbers.tex -> {args.numbers}")
    numbers.write(results, args.numbers)
    print("4/5 test against the original study\n")
    ok = test_numbers.main(results, args.numbers)
    print("\n5/5 figures")
    mk = PKG / "figures" / "make_all.py"
    if mk.exists():
        t = time.time()
        sys.stdout.flush()
        r = subprocess.run([sys.executable, str(mk)], cwd=PKG / "figures")
        times["figures_s"] = round(time.time() - t, 1)
        print(f"  figures/make_all.py exit code {r.returncode}")
    else:
        print("  figures/make_all.py not found: figures skipped")
    if not args.keep_work:
        shutil.rmtree(args.work, ignore_errors=True)
    times["total_s"] = round(time.time() - t0, 1)
    import mujoco, numpy, scipy  # noqa: E401
    times["environment"] = dict(python=platform.python_version(), platform=platform.platform(),
                                mujoco=mujoco.__version__, numpy=numpy.__version__, scipy=scipy.__version__)
    json.dump(times, open(results / "run_info.json", "w"), indent=1)
    print(f"\nTotal time {times['total_s'] / 60:.1f} min. Test: {'PASS' if ok else 'FAIL'}")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
