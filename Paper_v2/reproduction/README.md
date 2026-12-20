# Reproduction package — Ceiling, Floor or Pedestal? Robot Mounting for Large-Format Additive Manufacturing with the Printed Part as an Obstacle

## The study in five lines

A 6-axis industrial robot (KUKA KR 240-2 family) carries a pellet extruder mounted sideways on its flange.
Three mountings are compared: the ceiling variant KR 240-2 C hanging from the ceiling (**suspended**), the floor
variant KR 240-2 standing on the floor with the table at base level (**floor**), and the floor variant raised on a
pedestal with the table anywhere below the base (**pedestal**). For each part height (0.2–3.4 m, every 0.1 m = every layer) the package finds the
largest solid rectangular block the robot can print with a vertical nozzle when the already printed part is an
obstacle ("printable"), and the largest block it merely reaches ("reach only"), then validates the best blocks.

## Relation to the original study

The results were first computed with the authors' research code, which also contains material that cannot be
shared (manufacturer documents, configuration of the installed robot) and is not included. This package is a clean
rewrite of the parts the paper uses; "the original study" below means that research code. `validation/reference/`
holds the values it produced (19 Dec 2026), and the test checks that this package recomputes them exactly
(173 checks).

## Install

Python 3.12 (tested with 3.12.15 on macOS arm64). In a fresh virtual environment:

```
python3.12 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

`requirements.txt` pins exactly what the package imports (mujoco 3.13.0, numpy 2.5.3, scipy 1.18.1; matplotlib
3.11.2 for the figures).

## Run

```
.venv/bin/python reproduce.py
```

Everything is recomputed from scratch (nothing is read from the original study; the temporary layer data, about
2 GB, is written to `work/` and deleted at the end; `--work DIR` puts it elsewhere, `--keep-work` keeps it). The run
prints a pass/fail table and exits with code 0 only if every check passes.

**Expected time:** about 2 minutes on an 8-core laptop (Apple M-series): layer data ≈ 11 s, block search ≈ 30 s,
validation ≈ 1 min, figures extra. Measured times are written to `results/run_info.json`.

## Folder map

| Path | What it is |
|---|---|
| `reproduce.py` | the one command |
| `model/robot.py` | robot variants: dimensions, joint limits, forbidden A2/A3 zones, wrist reach, extruder; forward kinematics. Every constant cites its source |
| `model/scene.py` | MuJoCo scene (robot collision shapes, extruder, optional part box); `python model/scene.py` writes `results/scene_*.xml` |
| `study/ik.py` | closed-form inverse kinematics for a vertical nozzle, with the validity mask of the rule |
| `study/layers.py` | per-layer pose data: valid collision-free poses, shadows of the robot below the layer, lowest robot point |
| `study/search.py` | the largest-block search (printability rule) |
| `study/cases.py` | datasets (robot variant + grid) and the five mounting cases |
| `study/run_blocks.py` | runs layers + searches; writes the curves and best blocks |
| `study/numbers.py` | computes every number macro and writes `../numbers.tex` |
| `validation/check_kinematics.py` | MuJoCo vs closed-form kinematics; IK vs FK |
| `validation/check_collisions.py` | exact MuJoCo re-check of all accepted poses with the part compiled at its true size |
| `validation/check_continuity.py` | wrist-to-A1-axis distance and connectivity of the poses in every layer of the best blocks |
| `validation/check_a1_wrap.py` | straight deposition lines across the suspended block; size of the A1 unwind |
| `validation/run_all.py` | runs the four checks; writes `results/validation.json` |
| `validation/test_numbers.py` | the test: recomputed blocks vs the original study; numbers.tex vs results |
| `validation/reference/` | reference values of the original study (19 Dec 2026) and the provisional numbers.tex |
| `figures/` | figure scripts (`make_all.py` is called by `reproduce.py` if present) |
| `results/` | all outputs (see below) |

### Outputs (`results/`)

| File | Content |
|---|---|
| `curves.json` | list of `{"mounting", "height_m", "reach_only": BLOCK or null, "printable": BLOCK or null}` for the mountings `suspended`, `suspended_one_side`, `floor`, `pedestal`, `control`, heights 0.2–3.4 m every 0.1 m. BLOCK = `{width_m (along y), depth_m (along x, away from the axis), area_m2, volume_m3, start_from_axis_m, top_below_base_m, table_below_base_m}`; distances below the base are positive downwards (negative = above the base) |
| `curves_old_domain.json` | the same for `suspended` and `control` on the original study's search domain (x ≥ −1.5 m) |
| `best_blocks.json` | best printable block (largest volume over the heights; exact ties go to the taller block) of every mounting, with the arm configuration used in each layer and every other height within 1 % of the best volume (near-ties) |
| `reference_points.json` | extra blocks at heights off the 0.2 m grid, only for the test |
| `validation.json` | results of the four validation checks |
| `test_report.json` | every test row and the expected differences |
| `run_info.json` | timings and library versions |

## Paper item → script → output

| Paper item | Script | Output |
|---|---|---|
| Fig. (table area vs part height) | `figures/fig_area_height.py` | `results/curves.json` → `figs/fig_area_height.pdf` |
| Fig. (MuJoCo render of the three mountings) | `figures/fig_mountings.py` | `results/best_blocks.json` → `figs/fig_mountings.png` |
| Fig. (side view, block and arm) | `figures/fig_side_view.py` | `figs/fig_side_view.pdf` |
| Table I (model parameters) | `model/robot.py` | constants and their sources |
| Table II (assumptions) | `model/robot.py`, `study/layers.py`, `study/ik.py` | constants marked ASSUMPTION |
| Table III (best block per mounting) | `study/run_blocks.py` | `results/best_blocks.json`; macros `\Vol*`, `\Area*`, `\Height*`, `\Width*`, `\Depth*`, `\TableBelowBase*` |
| `\AreaXAtLow`, `\AreaXAtTwo`, `\ReachVol*AtTwo`, `\PrintVol*AtTwo`, `\SplitHeight*`, `\CrossoverHeight`, `\WallHeightSuspended`, `\WallDepthSuspended`, `\CentredMaxHeightSuspended`, `\MaxHeightFloor`, `\TopBelowBaseSuspended` | `study/numbers.py` | from `results/curves.json` |
| `\PosesChecked`, `\CollisionsFound` | `validation/check_collisions.py` | `results/validation.json` → `collision_recheck` |
| `\MaxJointStepPerTenCm`, `\MaxJointStepPerTenCmAbs`, `\WristAxisMinRule`, `\WristAxisMargin` | `validation/check_continuity.py` | `results/validation.json` → `continuity` |
| `\AOneUnwind`, `\AOneUnwindMax`, `\AOneRange` | `validation/check_a1_wrap.py` | `results/validation.json` → `a1_wrap` |
| `\GridStep`, `\NozzleOffset`, `\ExtruderRadius`, `\WristOffset` | `model/robot.py`, `study/layers.py` | constants |

Definitions used by `study/numbers.py`: *split height* = lowest height at which the printable area is more than 2 %
below the reach-only area at that height and at the next grid height; *crossover height* = midway between the last
height at which the suspended printable area is the largest of the three mountings and the next height (0.1 m step);
*centred max height* = largest height whose reach-only suspended block starts behind the A1 axis.

## Method in brief (identical to the original study)

- Grid of 100 mm in plan and between layers; block symmetric about the robot's x axis, x from `a` to `a+L`.
- For every grid point of every layer: 24 rotations ψ of the extruder about the vertical nozzle (15° steps) × 2 arm
  configurations (elbow down / up; A5 > 0). A pose is valid if the closed-form IK lies inside the joint limits, outside
  the forbidden A2/A3 zones (ceiling variant), within the wrist reach, with A5 ≥ 15° and the elbow ≥ 10° from
  stretched, and MuJoCo finds no self-collision.
- Printed part as obstacle: a pose may be used at a point if no robot or extruder part lies below the current layer
  inside the block outline (tested with the axis-aligned "shadow" rectangle of the part of each geom below the layer).
- A block is printable if every point of every layer has such a pose, with one arm configuration per layer.
- Floor mounting: additionally no robot part below the base plane and the table at or above base level.
- Search domain: x from −3.4 m (suspended, control: the block may sit under the robot) or from 0 (floor variant),
  x up to 3.4 m, |y| up to 2.4 m. No best block touches the outer limits.

## Assumptions

- Extruder: representative geometry, cylinder of radius 75 mm from 605 mm behind to 723 mm in front of the flange
  centre, mounted sideways (axis perpendicular to the flange axis); the last 60 mm (nozzle tip) may touch the layer.
- Robot collision shapes are approximate (cylinders, capsules, boxes): no documented source.
- Zero clearance between robot and part; the part is a solid box (shape of a mould or tool on a table).
- Nozzle always vertical; extruder rotation ψ free per point (24 values for the search, 2.5° steps for validation).
- Singularity margins A5 ≥ 15°, elbow ≥ 10° from stretched (choices of the study).
- No payload, dynamics, cables, speeds or room; the table height is free per mounting (reported as a requirement).
- The A2 limit of the ceiling variant is −133° (specification) although the installed robot is set to −140°.
- The rule is point-wise; continuity is checked separately (necessary condition only).
- The robot base sits at the same world position as in the original study's MuJoCo scene, (1.95, 5.35, 0) m. The
  position changes nothing in the study; it is kept only so that floating-point rounding, and hence every block, is
  bit-identical to the original study.

## What is validated

- Kinematics: MuJoCo = closed form (≈3e-12 mm); IK → FK error ≈3e-12 mm.
- Every number of the original study on the same grid and domain is reproduced exactly (173 checks in the test).
- Exact collision re-check: all poses accepted by the shadow rule in every layer of the four best blocks (both arm
  configurations) are re-tested in MuJoCo with the part compiled at its true size for that layer (compiled per layer;
  the old script changed `geom_size` after compiling and MuJoCo kept stale bounding boxes): 0 collisions.
- Continuity (necessary condition): connectivity of the poses of each layer over 4-neighbour points, thresholds
  10/20/30° per 100 mm, A4/A6 modulo 360° and absolute, wrist-margin 0 and 200 mm; see `validation.json`.
- A1 joint-limit wrap: explicit straight lines (10 mm points) across the suspended block.

## What is not validated

- A complete deposition path (order of lines, transitions between lines and layers), speeds, accelerations, payload.
- The real robot cell, the real extruder geometry and the real link shapes.
- Nozzle orientations other than vertical; part shapes other than a solid box.
- The figures: `reproduce.py` regenerates them (`figures/`), but the test does not check them.
