"""Shared look of the paper figures: IEEEtran sizes, Times text, and one colour and
marker per mounting (colour-blind safe; the marker keeps the mountings apart in greyscale)."""
from __future__ import annotations

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = Path(__file__).resolve().parent
FIGS = HERE.parent.parent / "figs"          # paper/v2/figs

COL_W = 3.5      # in, IEEEtran column width
FULL_W = 7.16    # in, IEEEtran text width

NAME = {"suspended": "Suspended", "floor": "Floor", "pedestal": "Pedestal"}
COLOR = {"suspended": "#257de0", "floor": "#f47230", "pedestal": "#00b894"}   # validated categorical slots 1-3
DARK = {"suspended": "#1757ac", "floor": "#b8501b", "pedestal": "#00806a"}    # same hues, darker, for thin outlines
MARKER = {"suspended": "o", "floor": "s", "pedestal": "^"}
INK = "#191919"
INK2 = "#666666"
GRID = "#e4e4e4"


def setup():
    plt.rcParams.update({
        "font.family": "serif", "font.serif": ["Times New Roman", "Times"],
        "mathtext.fontset": "stix",
        "font.size": 8, "axes.labelsize": 8, "axes.titlesize": 8, "xtick.labelsize": 8,
        "ytick.labelsize": 8, "legend.fontsize": 8,
        "axes.edgecolor": INK2, "axes.labelcolor": INK, "xtick.color": INK2, "ytick.color": INK2,
        "text.color": INK, "axes.linewidth": 0.6, "xtick.major.width": 0.6, "ytick.major.width": 0.6,
        "xtick.major.size": 2.5, "ytick.major.size": 2.5,
        "axes.spines.top": False, "axes.spines.right": False,
        "pdf.fonttype": 42, "ps.fonttype": 42, "savefig.dpi": 300,
    })
