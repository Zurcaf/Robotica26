"""Definitions of the layer datasets (robot variant + grid) and of the five mounting cases of the
paper (suspended, suspended one-side, floor, pedestal, hypothetical control). Reads/writes nothing.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from model import robot as R
from study.layers import DEPTHS_CEILING, DEPTHS_FLOOR, X_MAX, Grid

# x_min of the ORIGINAL study's grid for the suspended robot: 1.5 m behind the A1 axis. The best
# low suspended blocks touch it, so the reproduction searches from -X_MAX (no truncation) and also
# reports the result restricted to the old domain.
OLD_X_MIN_SUSPENDED = -1500.0


@dataclass(frozen=True)
class Dataset:
    name: str
    robot: R.Robot
    grid: Grid


DATASETS = {
    # ceiling variant hanging from the ceiling; grid from -X_MAX (block may sit under the robot)
    "ceiling": Dataset("ceiling", R.CEILING_VARIANT, Grid(-X_MAX, DEPTHS_CEILING)),
    # floor variant standing; the block starts in front of the A1 axis (x >= 0), as in the original
    # study (behind/under a standing robot there is the robot base or the pedestal)
    "floor_variant": Dataset("floor_variant", R.FLOOR_VARIANT, Grid(0.0, DEPTHS_FLOOR)),
    # hypothetical: suspended mounting with the floor variant's limits
    "control": Dataset("control", R.CONTROL_VARIANT, Grid(-X_MAX, DEPTHS_CEILING)),
}


@dataclass(frozen=True)
class Case:
    """A mounting case: which dataset, whether the floor is at base level (no robot part below
    the base and the table at or above base level), and the smallest allowed block start a_min."""
    mounting: str
    dataset: str
    floor: bool = False
    a_min: float | None = None
    description: str = ""


CASES = {
    "suspended": Case("suspended", "ceiling", description="KR 240-2 C hanging; table anywhere below; block may sit under the robot"),
    "suspended_one_side": Case("suspended_one_side", "ceiling", a_min=0.0,
                               description="as suspended, block entirely on one side of the A1 axis (start >= 0)"),
    "floor": Case("floor", "floor_variant", floor=True,
                  description="KR 240-2 standing on the floor; table at base level or above; robot never below its base"),
    "pedestal": Case("pedestal", "floor_variant",
                     description="KR 240-2 on a pedestal; table height free (reported as distance below the base)"),
    "control": Case("control", "control",
                    description="hypothetical: suspended mounting with the floor variant's joint limits"),
}

# Cases also run on the original (truncated) search domain, for comparison.
OLD_DOMAIN = {"suspended": OLD_X_MIN_SUSPENDED, "control": OLD_X_MIN_SUSPENDED}

HEIGHT_STEP = 100.0                             # mm, = layer step: every height the layer grid allows
HEIGHTS = np.arange(200.0, 3401.0, HEIGHT_STEP)   # mm, block heights of the curves
