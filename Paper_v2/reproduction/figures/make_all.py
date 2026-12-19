"""Makes the three paper figures in paper/v2/figs/: fig_area_height.pdf, fig_mountings.png
and fig_side_view.pdf. Reads results/curves.json (or the 19 Dec data) and the robot model.
    python make_all.py            (from any directory; the MuJoCo panels run in subprocesses)"""
from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SCRIPTS = ("fig_area_height.py", "fig_mountings.py", "fig_side_view.py")


def main():
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
    for s in SCRIPTS:
        print(f"== {s}", flush=True)
        subprocess.run([sys.executable, str(HERE / s)], cwd=HERE, env=env, check=True)


if __name__ == "__main__":
    main()
