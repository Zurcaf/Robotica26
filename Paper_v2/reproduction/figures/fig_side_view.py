"""Fig.: vertical section through the A1 axis of each mounting with its best printable block,
and the arm skeleton printing the left (nearer) and right edges of the top layer. Reads the curves (_data.py) and the robot model (_model.py, via _poses.py subprocesses).
Writes figs/fig_side_view.pdf."""
from __future__ import annotations

import json
import shutil
import subprocess
import tempfile
from pathlib import Path

import numpy as np
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle

import _data as D
import _model
import _style as S

OUT = S.FIGS / "fig_side_view.pdf"
HERE = Path(__file__).resolve().parent
TINT = {"suspended": "#cfe2f8", "floor": "#fcdcc9", "pedestal": "#c4ede3"}   # light fills of the mounting hues
XLIM = (-1.75, 3.35)          # m from the A1 axis, same in every panel
SPAN = 4.0                    # m of height shown in every panel (same scale)
POSE_STYLE = {"near": dict(color="#8a8a8a", lw=1.5, z=4), "far": dict(color="#262626", lw=1.5, z=5)}


def cases():
    """(mounting, height) of each panel: the best block of each mounting, plus the suspended
    mounting at the pedestal's best height (the same part, printed from the ceiling)."""
    c = [(m, D.best(m)[0]) for m in D.MOUNTINGS]
    return c + [("suspended", D.best("pedestal")[0])]


def run(tmp):
    procs, files = [], []
    for m, H in cases():
        f = tmp / f"{m}_{H:.1f}.json"
        procs.append(subprocess.Popen([_model.python(), str(HERE / "_poses.py"), m, f"{H}", "printable", str(f)],
                                      env=_model.env(m), cwd=HERE))
        files.append(f)
    assert all(p.wait() == 0 for p in procs)
    return [json.loads(f.read_text()) for f in files]


def in_plane(pose, base):
    """Largest distance (mm) of a skeleton point from the section plane."""
    return max(abs(v[1] - base[1]) for v in pose["skeleton"].values())


def choose(poses, base):
    """Pose that stays closest to the section plane (ties: larger clearance)."""
    return min(poses, key=lambda p: (round(in_plane(p, base) / 50), -p["clearance_mm"]))


def draw(ax, r, letter):
    m = r["mounting"]
    bx, by, bz = r["base_mm"]
    X = lambda x: (np.asarray(x) - bx) / 1000            # noqa: E731  m from the A1 axis
    Z = lambda z: (np.asarray(z) - bz) / 1000            # noqa: E731  m above the base
    x0, x1, _, _, z0, z1 = r["box_mm"]
    gz = Z(r["ground_z_mm"])
    dark = S.DARK[m]
    # ground, table, support
    ax.axhline(gz, color=S.INK2, lw=0.8, zorder=1)
    ax.add_patch(Rectangle((XLIM[0] - 1, gz - 0.12), 8, 0.12, facecolor="none", edgecolor=S.INK2,
                           hatch="////", lw=0, zorder=1))
    if m != "floor":
        ax.add_patch(Rectangle((X(x0) - 0.15, Z(z0) - 0.06), X(x1) - X(x0) + 0.3, 0.06, color="#9a9a9a",
                               lw=0, zorder=2))
    if m == "suspended":
        ax.add_patch(Rectangle((-0.65, 0), 1.3, 0.06, color="#6b6b6b", lw=0, zorder=2))
        ax.add_patch(Rectangle((XLIM[0] - 1, 0.06), 8, 0.12, facecolor="none", edgecolor=S.INK2,
                               hatch="////", lw=0, zorder=1))
        ax.axhline(0.06, color=S.INK2, lw=0.8, zorder=1)
    if m == "pedestal":
        ax.add_patch(Rectangle((-0.4, gz), 0.8, -gz, color="#6b6b6b", lw=0, zorder=2))
    sgn = -1 if m == "suspended" else 1
    ax.add_patch(Rectangle((-0.45, 0), 0.9, sgn * 0.24, color="#3d3d3d", lw=0, zorder=6))   # robot base
    # blocks
    ax.add_patch(Rectangle((X(x0), Z(z0)), X(x1) - X(x0), Z(z1) - Z(z0), facecolor=TINT[m],
                           edgecolor=dark, lw=0.9, zorder=3))
    ax.plot([XLIM[0], XLIM[1]], [0, 0], color=S.INK2, lw=0.5, ls=(0, (1, 2)), zorder=0.5)   # base level
    ax.plot([0, 0], [-5, 5], color=S.INK2, lw=0.5, ls=(0, (6, 2, 1, 2)), zorder=0.5)         # A1 axis
    # arm at the near and far edge of the top layer
    chosen = {}
    for name in ("near", "far"):
        poses = r["points"][name]["poses"]
        if not poses:
            continue
        p = choose(poses, r["base_mm"])
        chosen[name] = p
        sk = {k: np.array(v) for k, v in p["skeleton"].items()}
        st = POSE_STYLE[name]
        ext = np.array([sk["tail"], sk["nozzle"]])
        ax.plot(X(ext[:, 0]), Z(ext[:, 2]), color="#b5b5b5", lw=3.2, solid_capstyle="butt", zorder=st["z"] - 0.5)
        chain = np.array([sk[k] for k in ("a1top", "shoulder", "elbow", "wrist", "flange")])
        ax.plot(X(chain[:, 0]), Z(chain[:, 2]), color=st["color"], lw=st["lw"], zorder=st["z"],
                solid_joinstyle="round")
        ax.plot([0, X(sk["a1top"][0])], [0, Z(sk["a1top"][2])], color=st["color"], lw=st["lw"] + 1, zorder=st["z"])
        j = np.array([sk[k] for k in ("shoulder", "elbow", "wrist")])
        ax.plot(X(j[:, 0]), Z(j[:, 2]), "o", ms=3.2, mfc="white", mec=st["color"], mew=0.9, zorder=st["z"] + 0.1)
        ax.plot(X(sk["nozzle"][0]), Z(sk["nozzle"][2]), marker="v", ms=3.5, color=st["color"], zorder=st["z"] + 0.1)
    # part top extended toward the axis where an elbow drops below it (suspended, tall part)
    low = [p["skeleton"]["elbow"] for p in chosen.values() if p["skeleton"]["elbow"][2] < z1]
    if low:
        xe = min(X(e[0]) for e in low)
        ax.plot([min(0.0, xe - 0.3), X(x0)], [Z(z1), Z(z1)], color=dark, lw=0.8, ls=(0, (1, 1.5)), zorder=3)
    # window: same width and height (same scale) in every panel
    zs = [gz, 0.3 if m == "suspended" else 0.0] + [Z(v[2]) for p in chosen.values() for v in p["skeleton"].values()]
    zc = (min(zs) + max(zs)) / 2
    ax.set_xlim(*XLIM)
    ax.set_ylim(zc - SPAN / 2, zc + SPAN / 2)
    ax.set_aspect("equal")
    b = r["block"]
    ax.set_title(f"({letter}) {S.NAME[m]}, {b['width_m']:.1f} × {b['depth_m']:.1f} × {r['height_m']:.1f} m",
                 loc="left", pad=3)
    ax.set_xticks(np.arange(-1, 3.1, 1))
    ax.grid(False)
    return {k: {"q": v["q"], "psi_deg": v["psi_deg"], "config": v["config"], "clearance_mm": v["clearance_mm"],
                "max_out_of_plane_mm": in_plane(v, r["base_mm"])} for k, v in chosen.items()}


def main():
    tmp = Path(tempfile.mkdtemp(prefix="fig_side_view_"))
    res = run(tmp)
    S.setup()
    fig, axs = S.plt.subplots(1, len(res), figsize=(S.FULL_W, 2.15))
    used = {}
    for k, (ax, r) in enumerate(zip(axs, res)):
        used[f"{r['mounting']}_{r['height_m']:.1f}"] = {"block": r["block"], "poses": draw(ax, r, "abcd"[k])}
        if k:
            ax.tick_params(labelleft=True)
    axs[0].set_ylabel("Height above robot base (m)")
    fig.text(0.5, 0.115, "Distance from the A1 axis (m)", ha="center", va="bottom")
    hand = [Rectangle((0, 0), 1, 1, facecolor="#e6e6e6", edgecolor=S.INK2, lw=0.9, label="Printable block"),
            Line2D([], [], color=POSE_STYLE["near"]["color"], lw=1.5, marker="o", ms=3.2, mfc="white",
                   label="Arm printing the left edge of the top layer"),
            Line2D([], [], color=POSE_STYLE["far"]["color"], lw=1.5, marker="o", ms=3.2, mfc="white",
                   label="Arm printing the right edge"),
            Line2D([], [], color="#b5b5b5", lw=3.2, label="Extruder")]
    fig.legend(handles=hand, loc="lower center", ncol=4, frameon=False, bbox_to_anchor=(0.5, 0.0),
               handlelength=2.0, columnspacing=1.4)
    fig.tight_layout(pad=0.2, w_pad=0.6, rect=(0, 0.16, 1, 1))
    fig.savefig(OUT)
    (HERE / "fig_side_view_poses.json").write_text(json.dumps(used, indent=1))
    for k, v in used.items():
        for n, p in v["poses"].items():
            print(k, n, np.round(p["q"], 1), "clearance", round(p["clearance_mm"]), "out of plane",
                  round(p["max_out_of_plane_mm"]))
    shutil.rmtree(tmp, ignore_errors=True)
    print("wrote", OUT)


if __name__ == "__main__":
    main()
