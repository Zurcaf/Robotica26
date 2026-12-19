"""Scene of one mounting (robot, block, table, support) and collision-free poses that print
points of the block's top layer. Run in a subprocess with the mounting's environment:
    python _poses.py <mounting> <height_m> <kind> <out.json>"""
from __future__ import annotations

import json
import sys

import numpy as np

import _data as D
from _model import Model

mm = 1e-3
TABLE_T = 60.0       # mm, table slab thickness (drawing only)
COLUMN_HALF = 400.0  # mm, half width of the pedestal column (drawing and pose choice)


def block_box(model, b, H):
    """World box of the block, mm: (x0, x1, y0, y1, z0, z1); x = distance from the A1 axis."""
    x, y, z = model.base
    a, L, W, top = (b[k] * 1000 for k in ("start_from_axis_m", "depth_m", "width_m", "top_below_base_m"))
    return (x + a, x + a + L, y - W / 2, y + W / 2, z - top - H * 1000, z - top)


def ground_z(model, box):
    """Height of the floor the cell stands on, mm (world)."""
    if model.mounting == "floor":
        return model.base[2]
    return box[4] - TABLE_T


def add_scene(model, s, box, visual=False):
    """Add block (obstacle, true size), floor (floor mounting) and pedestal column to the
    MjSpec s. With visual=True also add the table, the ground and the ceiling plate."""
    import mujoco
    x0, x1, y0, y1, z0, z1 = (v * mm for v in box)
    w = s.worldbody
    G = mujoco.mjtGeom.mjGEOM_BOX
    obst = dict(contype=16, conaffinity=0)
    none = dict(contype=0, conaffinity=0)
    w.add_geom(name="part", type=G, size=[(x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2],
               pos=[(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2], rgba=[0.62, 0.72, 0.86, 1], **obst)
    bx, by, bz = model.base * mm
    gz = ground_z(model, box) * mm
    if model.mounting == "floor":                    # obstacle: the robot may not go below its base
        w.add_geom(name="ground", type=G, size=[6, 6, 0.5], pos=[bx, by, bz - 0.001 - 0.5],
                   rgba=[0, 0, 0, 0], **obst)
        if visual:
            _ground(w, G, none, box, model.base, gz)
    if model.mounting == "pedestal":
        h = (bz - gz) / 2
        w.add_geom(name="column", type=G, size=[COLUMN_HALF * mm, COLUMN_HALF * mm, h - 0.0005],
                   pos=[bx, by, gz + h - 0.0005], rgba=[0.42, 0.42, 0.45, 1], **obst)
    if not visual:
        return
    if model.mounting != "floor":
        t = TABLE_T * mm
        w.add_geom(type=G, size=[(x1 - x0) / 2 + 0.15, (y1 - y0) / 2 + 0.15, t / 2],
                   pos=[(x0 + x1) / 2, (y0 + y1) / 2, z0 - t / 2], rgba=[0.45, 0.45, 0.47, 1], **none)
        _ground(w, G, none, box, model.base, gz)
    if model.mounting == "suspended":
        w.add_geom(type=G, size=[0.65, 0.65, 0.03], pos=[bx, by, bz + 0.03], rgba=[0.42, 0.42, 0.45, 1], **none)
        w.add_geom(type=G, size=[0.2, 1.6, 0.15], pos=[bx, by, bz + 0.21], rgba=[0.42, 0.42, 0.45, 1], **none)


def _ground(w, G, none, box, base, gz, margin=0.7):
    """Visible patch of ground around the robot and the block (m in the MjSpec)."""
    xs = [box[0] * mm, box[1] * mm, base[0] * mm - 0.5, base[0] * mm + 0.5]
    ys = [box[2] * mm, box[3] * mm, base[1] * mm - 0.5, base[1] * mm + 0.5]
    lo_x, hi_x, lo_y, hi_y = min(xs) - margin, max(xs) + margin, min(ys) - margin, max(ys) + margin
    w.add_geom(type=G, size=[(hi_x - lo_x) / 2, (hi_y - lo_y) / 2, 0.005],
               pos=[(lo_x + hi_x) / 2, (lo_y + hi_y) / 2, gz - 0.006], rgba=[0.88, 0.88, 0.86, 1], **none)


def top_points(box):
    """Grid points (100 mm cells, centres) of the top layer: dict name -> (x, y, z), mm."""
    x0, x1, y0, y1, _, z1 = box
    yc = (y0 + y1) / 2
    return {"near": (x0 + 50, yc, z1), "far": (x1 - 50, yc, z1), "centre": ((x0 + x1) / 2, yc, z1),
            "far_corner": (x1 - 50, y0 + 50, z1), "near_corner": (x0 + 50, y0 + 50, z1)}


def candidates(model, box, p):
    """Every collision-free pose printing p with the nozzle vertical: list of dicts with
    q (deg), config, psi (deg), clearance of the arm (without the extruder) to the part (mm) and skeleton (world mm)."""
    import mujoco
    s = model.spec()
    add_scene(model, s, box)
    m = s.compile()
    d = mujoco.MjData(m)
    ids, _ = model.robot_geoms(m)
    arm = model.arm_geoms(m)                          # clearance of the arm (the extruder body always ends 60 mm above the tip)
    part = m.geom("part").id
    out = []
    for config in (2, 0):
        for psi in model.psi:
            Q, ok = model.ik([p], psi, config)
            if not ok[0]:
                continue
            q = Q[0]
            if model.self_collides(m, d, q):
                continue
            ft = np.zeros(6)
            clr = min(mujoco.mj_geomDistance(m, d, int(g), part, 2.0, ft) for g in arm) / mm
            sk = model.skeleton(q)
            out.append({"q": q.tolist(), "config": config, "psi_deg": float(np.degrees(psi)),
                        "clearance_mm": float(clr), "skeleton": {k: v.tolist() for k, v in sk.items()}})
    return out


def main():
    mounting, H, kind, out = sys.argv[1], float(sys.argv[2]), sys.argv[3], sys.argv[4]
    model = Model(mounting)
    b = D.at(mounting, H, kind)
    box = block_box(model, b, H)
    res = {"mounting": mounting, "height_m": H, "kind": kind, "block": b, "box_mm": list(box),
           "base_mm": model.base.tolist(), "ground_z_mm": ground_z(model, box), "points": {}}
    for name, p in top_points(box).items():
        res["points"][name] = {"p_mm": list(p), "poses": candidates(model, box, p)}
    rb = D.at(mounting, H, "reach_only")
    res["reach_box_mm"] = list(block_box(model, rb, H)) if rb else None
    json.dump(res, open(out, "w"))


if __name__ == "__main__":
    main()
