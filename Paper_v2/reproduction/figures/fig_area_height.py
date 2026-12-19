"""Fig. (central): largest printable table area vs part height, one line per mounting;
solid = printable (part as obstacle), dashed = reach only. Reads the curves through
_data.py (results/curves.json, or the 19 Dec data). Writes figs/fig_area_height.pdf."""
from __future__ import annotations

import numpy as np
from matplotlib.lines import Line2D

import _data as D
import _style as S

OUT = S.FIGS / "fig_area_height.pdf"


def crossover():
    """Heights (m) of the last grid height where the suspended mounting still prints the
    larger area than the pedestal and the first where it no longer does."""
    hs, a_s = D.series("suspended", "printable")
    hp, a_p = D.series("pedestal", "printable")
    p = dict(zip(hp, a_p))
    prev = None
    for h, a in zip(hs, a_s):
        if h in p and a < p[h]:
            return prev, h
        prev = h
    return None, None


def main():
    S.setup()
    fig, ax = S.plt.subplots(figsize=(S.COL_W, 2.45))
    lo, hi = crossover()
    if lo is not None:
        ax.axvspan(lo, hi, color="#f1f1f1", lw=0, zorder=0)
        ax.text((lo + hi) / 2, 0.985, "crossover", transform=ax.get_xaxis_transform(), ha="center",
                va="top", color=S.INK2, fontsize=8)
    for m in D.MOUNTINGS:
        h, a = D.series(m, "reach_only")
        ax.plot(h, a, ls=(0, (4, 2)), lw=1.0, color=S.COLOR[m], marker=S.MARKER[m], ms=3.0,
                mfc="white", mec=S.COLOR[m], mew=0.8, zorder=2)
        h, a = D.series(m, "printable")
        ax.plot(h, a, ls="-", lw=1.6, color=S.COLOR[m], marker=S.MARKER[m], ms=4.2,
                mfc=S.COLOR[m], mec="white", mew=0.6, zorder=3)
    ax.set_xlabel("Part height (m)")
    ax.set_ylabel("Largest printable table area (m$^2$)")
    hmax = max(r["height_m"] for r in D.curves())
    ax.set_xlim(0, hmax + 0.1)
    amax = max(b["area_m2"] for r in D.curves() for b in (r["printable"], r["reach_only"]) if b)
    ax.set_ylim(0, 2 * np.ceil(amax / 2 + 0.05))
    ax.set_xticks(np.arange(0, hmax + 0.01, 0.5))
    ax.grid(axis="y", color=S.GRID, lw=0.6)
    ax.set_axisbelow(True)
    hand = [Line2D([], [], color=S.COLOR[m], marker=S.MARKER[m], ms=4.2, mec="white", mew=0.6, lw=1.6,
                   label=S.NAME[m]) for m in D.MOUNTINGS]
    hand += [Line2D([], [], color=S.INK2, lw=1.6, label="Printable (part as obstacle)"),
             Line2D([], [], color=S.INK2, lw=1.0, ls=(0, (4, 2)), marker="o", ms=3.0, mfc="white",
                    mew=0.8, label="Reach only (part ignored)")]
    ax.legend(handles=hand, loc="upper right", frameon=False, handlelength=2.4, borderaxespad=0.2,
              labelspacing=0.3)
    fig.tight_layout(pad=0.2)
    S.FIGS.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT)
    print("wrote", OUT, "from", D.source(), "| crossover between", lo, "and", hi, "m")


if __name__ == "__main__":
    main()
