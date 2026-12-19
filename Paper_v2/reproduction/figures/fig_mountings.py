"""Fig.: MuJoCo renders of the three mountings, each with its largest-volume printable
block and the robot in a collision-free pose printing a point of the top layer. Reads the
curves (_data.py) and the robot model (_model.py). Writes figs/fig_mountings.png."""
from __future__ import annotations

import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

import _data as D
import _style as S

OUT = S.FIGS / "fig_mountings.png"
SIZE = 1200                                # px, square render of one panel
CAM = dict(azimuth=62.0, elevation=-20.0)  # same camera direction for the three panels
POINT = "far"                              # top-layer point being printed (see _poses.top_points)
DIST = 10.5                                # m, same camera distance (same scale) for the three


def choose(poses):
    """Pose with the largest clearance between the arm and the part."""
    return max(poses, key=lambda p: p["clearance_mm"])


def panel(mounting, outdir):
    """Runs in a subprocess with the mounting's environment (see _model.env)."""
    import mujoco
    import _poses as P
    from _model import Model
    model = Model(mounting)
    H, b = D.best(mounting)
    box = P.block_box(model, b, H)
    p = P.top_points(box)[POINT]
    poses = P.candidates(model, box, p)
    best = choose(poses)
    s = model.spec()
    s.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT,
                  rgb1=[1, 1, 1], rgb2=[1, 1, 1], width=32, height=192)
    P.add_scene(model, s, box, visual=True)
    for light in s.lights:
        light.castshadow = False
    s.visual.global_.offwidth = s.visual.global_.offheight = SIZE
    s.visual.headlight.ambient = [0.35, 0.35, 0.35]
    s.visual.headlight.diffuse = [0.45, 0.45, 0.45]
    m = s.compile()
    d = mujoco.MjData(m)
    d.qpos[:] = np.radians(best["q"])
    mujoco.mj_forward(m, d)
    assert not model.self_collides(m, d, best["q"])
    x0, x1, y0, y1, z0, z1 = box
    bx, by, bz = model.base
    zs = [bz, z0, z1] + [v[2] for v in best["skeleton"].values()]
    c = mujoco.MjvCamera()
    c.lookat[:] = np.array([(min(bx, x0) + max(bx, x1)) / 2, (y0 + y1) / 2, (min(zs) + max(zs)) / 2]) * 1e-3
    c.distance, c.azimuth, c.elevation = DIST, CAM["azimuth"], CAM["elevation"]
    r = mujoco.Renderer(m, SIZE, SIZE)
    r.update_scene(d, c)
    img = r.render()
    r.close()
    np.save(Path(outdir) / f"{mounting}.npy", img)
    info = {"mounting": mounting, "height_m": H, "block": b, "point_mm": list(p), "pose": best,
            "n_collision_free_poses": len(poses)}
    (Path(outdir) / f"{mounting}.json").write_text(json.dumps(info, indent=1))


def crop(img, pad=12):
    nz = np.argwhere((img < 250).any(-1))
    (r0, c0), (r1, c1) = nz.min(0), nz.max(0)
    return r0 - pad, r1 + pad, c0 - pad, c1 + pad


def main():
    import _model
    tmp = Path(tempfile.mkdtemp(prefix="fig_mountings_"))
    procs = [subprocess.Popen([_model.python(), __file__, "--panel", m, str(tmp)], env=_model.env(m),
                              cwd=Path(__file__).parent) for m in D.MOUNTINGS]
    assert all(p.wait() == 0 for p in procs)
    imgs = {m: np.load(tmp / f"{m}.npy") for m in D.MOUNTINGS}
    infos = {m: json.loads((tmp / f"{m}.json").read_text()) for m in D.MOUNTINGS}
    # one common crop height (same scale in all panels), each panel cropped to its own width
    boxes = {m: crop(i) for m, i in imgs.items()}
    r0 = min(b[0] for b in boxes.values())
    r1 = max(b[1] for b in boxes.values())
    S.setup()
    widths = [boxes[m][3] - boxes[m][2] for m in D.MOUNTINGS]
    fig = S.plt.figure(figsize=(S.FULL_W, 2.5))
    gs = fig.add_gridspec(1, 3, width_ratios=widths, wspace=0.04, left=0.005, right=0.995, top=0.995, bottom=0.13)
    variant = {"suspended": "KR 240-2 C", "floor": "KR 240-2", "pedestal": "KR 240-2"}
    for k, m in enumerate(D.MOUNTINGS):
        ax = fig.add_subplot(gs[k])
        _, _, c0, c1 = boxes[m]
        ax.imshow(imgs[m][max(r0, 0):r1, max(c0, 0):c1], interpolation="lanczos")
        ax.set_axis_off()
        b, H = infos[m]["block"], infos[m]["height_m"]
        ax.text(0.5, -0.02, f"({'abc'[k]}) {S.NAME[m]}, {variant[m]}\n"
                f"block {b['width_m']:.1f} × {b['depth_m']:.1f} × {H:.1f} m",
                transform=ax.transAxes, ha="center", va="top", fontsize=8)
    fig.savefig(OUT, dpi=300)
    (S.HERE / "fig_mountings_poses.json").write_text(json.dumps(infos, indent=1))
    for m in D.MOUNTINGS:
        i = infos[m]
        print(m, "H", i["height_m"], "q", np.round(i["pose"]["q"], 1), "clearance", round(i["pose"]["clearance_mm"]),
              "mm, of", i["n_collision_free_poses"], "poses")
    shutil.rmtree(tmp, ignore_errors=True)
    print("wrote", OUT)


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--panel":
        panel(sys.argv[2], sys.argv[3])
    else:
        main()
