"""MuJoCo scene: the robot (ceiling or floor mounting) with the side-mounted extruder and,
optionally, the printed part as a solid box obstacle. Builds models in memory; writes nothing
unless run as a script (then writes results/scene_<mounting>.xml and checks MuJoCo against model.robot).

Robot collision shapes (cylinders, capsules, boxes) are APPROXIMATE SHAPES, AN ASSUMPTION: there is
no documented source for the link envelopes. Joints are in radians in MuJoCo but with the KUKA
zero and sign: qpos = radians(controller angle).
"""
from __future__ import annotations

import sys
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from model import robot as R  # noqa: E402

mm = 1e-3
ORANGE = [0.95, 0.45, 0.05, 1]
GREY = [0.25, 0.25, 0.27, 1]
STEEL = [0.75, 0.75, 0.78, 1]
PART_RGBA = [0.9, 0.8, 0.3, 0.6]
ROBOT_BODIES = ("base", "A1", "A2", "A3", "A4", "A5", "A6", "flange")

# Collision bits: robot and extruder 2, nozzle tip 8 (collides with nothing), printed part 16.
ROBOT_BIT, TIP_BIT, PART_BIT = 2, 8, 16


def _quat(Rm):
    x, y, z, w = Rotation.from_matrix(Rm).as_quat()
    return [w, x, y, z]


def build(robot: R.Robot, part=None):
    """MjSpec of the robot on its mounting, nothing around it (no floor, walls or ceiling).

    part = (x0, y0, x1, y1, z_top, z_bottom) in mm, world frame: printed part as a solid box
    obstacle (the robot and extruder may not touch it; the nozzle tip may)."""
    s = mujoco.MjSpec()
    s.modelname = "kr240_extruder"
    s.compiler.degree = False
    s.option.gravity = [0, 0, 0]
    s.visual.global_.offwidth, s.visual.global_.offheight = 1600, 1200
    w = s.worldbody
    w.add_light(pos=[2, 5, 6], dir=[0, 0, -1], diffuse=[0.7, 0.7, 0.7])
    w.add_light(pos=[7, -3, 4], dir=[-1, 1, -0.8], diffuse=[0.4, 0.4, 0.4])

    T_wr = robot.base_in_world()
    base = w.add_body(name="base", pos=T_wr[:3, 3] * mm, quat=_quat(T_wr[:3, :3]))
    # ---- approximate shapes, assumption (no documented source) ----
    base.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.45, 0.12], pos=[0, 0, 0.12], rgba=GREY)
    base.add_site(name="robot_base", size=[0.02] * 3)

    def joint(body, name, axis, i):
        body.add_joint(name=name, axis=axis, range=np.radians(robot.limits[i]), limited=True,
                       armature=1.0, damping=50.0)

    l1 = base.add_body(name="A1", pos=[0, 0, 0])
    joint(l1, "A1", [0, 0, -1], 0)
    l1.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.38, 0.17], pos=[0, 0, 0.41], rgba=ORANGE)
    l1.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.25, 0.30, 0.18], pos=[0.25, 0, 0.70], rgba=ORANGE)

    l2 = l1.add_body(name="A2", pos=[R.A1_TO_A2 * mm, 0, R.BASE_TO_A2 * mm])
    joint(l2, "A2", [0, 1, 0], 1)
    l2.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.22, 0.12], pos=[0, -0.32, 0],
                quat=_quat(R.rx(np.pi / 2)), rgba=GREY)
    l2.add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, size=[0.14],
                fromto=[0, -0.32, 0, R.UPPER_ARM * mm, -0.32, 0], rgba=ORANGE)

    l3 = l2.add_body(name="A3", pos=[R.UPPER_ARM * mm, 0, 0])
    joint(l3, "A3", [0, 1, 0], 2)
    z4 = R.FOREARM_OFFSET_SIGN * R.FOREARM_OFFSET * mm
    l3.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.2, 0.2], quat=_quat(R.rx(np.pi / 2)), rgba=ORANGE)
    l3.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.22, 0.17, 0.17], pos=[-0.05, 0, z4], rgba=ORANGE)

    l4 = l3.add_body(name="A4", pos=[0.2, 0, z4])
    joint(l4, "A4", [-1, 0, 0], 3)
    l4.add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, size=[0.12],
                fromto=[0, 0, 0, R.FOREARM * mm - 0.55, 0, 0], rgba=ORANGE)
    l4.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.12, 0.17, 0.06],
                pos=[R.FOREARM * mm - 0.32, 0, 0], rgba=ORANGE)

    l5 = l4.add_body(name="A5", pos=[R.FOREARM * mm - 0.2, 0, 0])      # wrist centre
    joint(l5, "A5", [0, 1, 0], 4)
    l5.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.11, 0.12], quat=_quat(R.rx(np.pi / 2)), rgba=ORANGE)
    l5.add_site(name="wrist", size=[0.015] * 3, rgba=[0, 0.6, 1, 1])

    l6 = l5.add_body(name="A6", pos=[0.12, 0, 0])
    joint(l6, "A6", [-1, 0, 0], 5)
    l6.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.1, (R.WRIST_TO_FLANGE * mm - 0.12) / 2],
                pos=[(R.WRIST_TO_FLANGE * mm - 0.12) / 2, 0, 0], quat=_quat(R.ry(np.pi / 2)), rgba=GREY)

    fl = l6.add_body(name="flange", pos=[R.WRIST_TO_FLANGE * mm - 0.12, 0, 0], quat=_quat(R.R_FLANGE_ZERO))
    fl.add_site(name="flange", size=[0.02] * 3, rgba=[1, 1, 0, 1])
    # extruder along flange x (representative geometry)
    fl.add_geom(name="extruder", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[R.EXTRUDER_RADIUS * mm],
                fromto=[-R.EXTRUDER_BACK * mm, 0, 0, (R.NOZZLE_OFFSET - R.NOZZLE_TIP_LENGTH) * mm, 0, 0], rgba=STEEL)
    fl.add_geom(name="nozzle_tip", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.02],
                fromto=[(R.NOZZLE_OFFSET - R.NOZZLE_TIP_LENGTH) * mm, 0, 0, R.NOZZLE_OFFSET * mm, 0, 0], rgba=GREY)
    fl.add_site(name="nozzle", pos=R.NOZZLE_TOOL[:3, 3] * mm, quat=_quat(R.NOZZLE_TOOL[:3, :3]),
                size=[0.015] * 3, rgba=[1, 0, 0, 1])

    # collisions: the robot and extruder collide with themselves and with the part; the nozzle tip
    # with nothing (it sits on the layer on purpose). Parent-child pairs are excluded by MuJoCo;
    # flange-A5 is excluded too (the extruder passes through the simplified wrist).
    for g in s.geoms:
        g.contype, g.conaffinity = 0, 0
    for b in s.bodies:
        if b.name in ROBOT_BODIES:
            for g in b.geoms:
                g.contype, g.conaffinity = ROBOT_BIT, ROBOT_BIT | PART_BIT
    s.geom("nozzle_tip").contype, s.geom("nozzle_tip").conaffinity = TIP_BIT, 0
    if part is not None:
        x0, y0, x1, y1, zt, zb = part
        w.add_geom(name="part", type=mujoco.mjtGeom.mjGEOM_BOX,
                   size=[(x1 - x0) / 2 * mm, (y1 - y0) / 2 * mm, (zt - zb) / 2 * mm],
                   pos=[(x0 + x1) / 2 * mm, (y0 + y1) / 2 * mm, (zt + zb) / 2 * mm],
                   rgba=PART_RGBA, contype=PART_BIT, conaffinity=0)
    s.add_exclude(bodyname1="flange", bodyname2="A5")
    s.add_exclude(bodyname1="base", bodyname2="world")
    return s


def compile_model(robot: R.Robot, part=None):
    """(model, data) compiled from build(). Recompile for every part size: changing geom_size
    after compiling leaves MuJoCo's bounding boxes stale."""
    m = build(robot, part).compile()
    return m, mujoco.MjData(m)


def in_collision(m, d, q_deg) -> bool:
    """True if any pair of geoms is in penetrating contact at pose q (degrees)."""
    d.qpos[:] = np.radians(q_deg)
    mujoco.mj_kinematics(m, d)
    mujoco.mj_collision(m, d)
    return bool(d.ncon) and bool((d.contact.dist[:d.ncon] < 0).any())


def shadow_geoms(m):
    """Ids of the robot and extruder geoms that cast shadows (all robot geoms except the nozzle tip)."""
    ids = np.flatnonzero(np.isin(m.geom_bodyid, [m.body(n).id for n in ROBOT_BODIES]))
    return ids[ids != m.geom("nozzle_tip").id]


def check_against_formulas(robot: R.Robot, n=500, seed=1):
    """Largest difference between MuJoCo and model.robot forward kinematics over n random poses:
    (flange position mm, nozzle position mm, nozzle orientation)."""
    m, d = compile_model(robot)
    rng = np.random.default_rng(seed)
    T_wr = robot.base_in_world()
    worst = np.zeros(3)
    for _ in range(n):
        q = rng.uniform(robot.limits[:, 0], robot.limits[:, 1])
        d.qpos[:] = np.radians(q)
        mujoco.mj_kinematics(m, d)
        Tf, Tn = T_wr @ R.fk_flange(q), T_wr @ R.fk_nozzle(q)
        worst = np.maximum(worst, [np.linalg.norm(d.site("flange").xpos / mm - Tf[:3, 3]),
                                   np.linalg.norm(d.site("nozzle").xpos / mm - Tn[:3, 3]),
                                   np.abs(d.site("nozzle").xmat.reshape(3, 3) - Tn[:3, :3]).max()])
    return worst


if __name__ == "__main__":
    out = Path(__file__).resolve().parents[1] / "results"
    out.mkdir(exist_ok=True)
    for rob, tag in ((R.CEILING_VARIANT, "suspended"), (R.FLOOR_VARIANT, "floor")):
        (out / f"scene_{tag}.xml").write_text(build(rob).to_xml())
        print(tag, "MuJoCo vs formulas (flange mm, nozzle mm, orientation):", check_against_formulas(rob))
