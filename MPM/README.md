# mpm-sim — tearing bread with the YAM + Sharpa bench

A Material Point Method solver written in [NVIDIA Warp](https://nvidia.github.io/warp/),
coupled to a [Newton](https://github.com/newton-physics/newton)-simulated dual-arm
bench (two YAM arms with Sharpa hands). The demo: both hands pinch-grasp a loaf
of bread at its ends, lift it off the table and pull until it tears. The loaf
is a CD-MPM phase-field fracture solid; the hands drive it as moving boundary
conditions.

This repository ships

- the demo, `run_tear.py`, with the keyframe trajectory and the parameters of
  the reference run (`tear_fiber_hi8x_v2`: 384³ grid, 903k particles);
- the three-view renderer, `render_triview.py`, that produces the case video;
- the kinematics / IK tools: `yam_kin.py` (numpy FK + analytic Jacobians +
  bounded multi-start IK over arm and hand joints), `robot_scene.py` (the
  Newton bench, trajectories, end-effector tracker) and `pose_studio.py`
  (interactive keyframe authoring);
- the validation gates (`check_contact.py`, `check_ik_clearance.py`,
  `check_cdmpm_ref.py`) and the design documents in `docs/bread_tear/`.

For the method itself, see the [MPM course notes](https://www.math.ucla.edu/~cffjiang/research/mpmcourse/mpmcourse.pdf)
and Wolper et al., *CD-MPM* (SIGGRAPH 2019) for the fracture model.

## Prerequisites

- Linux, an NVIDIA GPU with a recent driver. The reference run (384³) took
  about an hour on an RTX 4090 and fits its 24 GB; a 128³ run takes about
  three minutes, 64³ about twenty seconds.
- Python >= 3.10.
- Headless OpenGL (EGL) for the renderers.

Verified with Python 3.12, Warp 1.16.0, PyTorch 2.13.0+cu130 and Newton 1.5.1
on Ubuntu 24.04 (RTX 4090 and RTX 5090).

## Installation

With [uv](https://docs.astral.sh/uv/) (recommended):
```
uv sync
```
This creates `.venv` with the versions pinned in `uv.lock` (`torch-backend =
"auto"` in `pyproject.toml` picks the CUDA wheel matching your driver). Run
everything with `uv run <command>`.

With plain pip, install the packages listed under `dependencies` in
`pyproject.toml` (Newton is pinned to 1.5.1: `render_triview.py` patches its
viewer's shaders and `roborender_sim/` builds on its 1.5 API; `trimesh` is
what Newton's URDF loader needs for the meshes).

## The bread demo

`run_tear.py` replays a recorded dual-arm keyframe trajectory on the Newton
bench, samples a capsule loaf on the table, and steps the MPM with the hands'
collider spheres as contact boundary conditions (`coupling.py`). The reference
run:

```
uv run python run_tear.py --traj-file calib/tear_keyframes.npz \
    --loaf-y 0.300 --loaf-r 0.048 --loaf-hl 0.13 --settle-s 1.5 \
    --n-grid 384 --dt 3.5e-5 --psi-cr 700 --damage-eta 0.02 \
    --out outputs/tear_fiber_hi8x_v2
```

- `calib/tear_keyframes.npz` is the trajectory the reference run used
  (authored with `pose_studio.py`, see below): four keyframes per arm —
  approach, pinch, lift, pull apart — with a grip flag per hand and keyframe
  that engages the hand/bread glue on replay. Interpolated at 30 Hz with
  `--settle-s 1.5` they give the run's 335 frames (1.5 s settle, 8.7 s
  motion, 1 s hold).
- `--loaf-y/-r/-hl`: the capsule loaf, in metres in the rig frame (Z up,
  table top at z = 0): centre 0.30 m in front of the robots, radius 4.8 cm,
  cylindrical half-length 13 cm. `--settle-s`: gravity settling before the
  trajectory starts.
- `--n-grid 384 --dt 3.5e-5`: 903k particles, 952 substeps per frame. Drop
  `--n-grid` to 128 (and omit `--dt`, it is then chosen from the CFL
  condition) for a few-minute run; 64 runs in under a minute.
- `--psi-cr`, `--damage-eta`: the tensile-energy threshold and the damage
  relaxation time of the fracture model. The material defaults are the
  CD-MPM paper's bread (E = 160 kPa, ν = 0.4, ρ = 250 kg/m³, pure PIC,
  softening scale α from the paper's recipe); `--help` documents every
  parameter, `docs/bread_tear/MATERIAL.md` the model.

The run writes `sim_<frame>.ply` (particle positions), `hand_<frame>.npz`
(collider spheres), `damage.npz` and `log.npz` into `--out` (20 MB at 64³,
about 8 GB at 384³), and ends with the V3 verdict table (exactly two
fragments, each carried by its hand, no pre-contact motion, no table or hand
interpenetration). The exit code is 0 only on a full pass.

Without `--traj-file`, `run_tear.py` runs its built-in scripted grasp on a
smaller default loaf (half-length 10.8 cm, radius 3.2 cm, 255 frames) — the
scene the V2/V3 gates use — so pass the keyframes and the loaf flags above
for the recorded demo.

## Rendering

The three-view case video — CAM2 (over the shoulder), HEAD (front, high) and
CAM1 (low, from the side) under a title bar with the simulation clock, black
background, white table, the robot in the viewer's per-link colours and the
bread as a crust/crumb surface reconstructed from the particles:

```
uv run python render_triview.py outputs/tear_fiber_hi8x_v2 --isolated
```

writes `triview.mp4` (the 1920×414 composite) and, with `--isolated`, one
stand-alone 1280×680 video per camera (`triview_CAM2.mp4`, `triview_HEAD.mp4`,
`triview_CAM1.mp4`) into the run directory; about two minutes for 335 frames.
`--frames 10,190,334` renders stills instead of a video (camera checks; into
`<run>/triview_png/` or `--png-dir <dir>`), `--cams <json>` overrides the
three cameras, `--title/--case-id/--caption` the labels. The reconstructed
bread surfaces are cached under `<run>/triview_cache/` (a few GB per run,
safe to delete), so a second pass with other cameras takes seconds.

Quick previews: `uv run python viz_coupling.py <run>` (matplotlib particle
video, `<run>/coupling.mp4`) and `EGL_DEVICE=0 uv run python render_mesh.py
<run> --cam-pos 0 130 50 --cam-target 0 30 8` (one camera, robot meshes +
bread surface, `<run>/mesh_render.mp4`; its surface reconstruction is sized
for 128³ and finer runs — add `--iso-frac 0.2` for a 64³ run).

Headless GL: the renderers open an off-screen EGL context through pyglet.
`EGL_DEVICE` selects the EGL device; `render_triview.py` defaults it to 0,
`render_mesh.py` to 1 (set `EGL_DEVICE=0` on a single-GPU machine). If EGL
picks a non-NVIDIA driver, point `__EGL_VENDOR_LIBRARY_FILENAMES` at the
NVIDIA vendor file (usually `/usr/share/glvnd/egl_vendor.d/10_nvidia.json`).

## Kinematics and IK

- `yam_kin.py` — `ArmKin(bench, side)` lifts one arm + hand (6 + 22 joints,
  43 links) out of the Newton model into numpy: forward kinematics in
  ~0.3 ms, analytic Jacobians for points and directions on any link, and a
  bounded, multi-start least-squares IK over any subset of the joints with
  `Point`, `Axis`, `Above` (half-space hinge) and `Posture` terms and joint
  ties. `Proxies` fits covering spheres to the link meshes for clearance
  checks; `exact_gap` / `exact_table` use the meshes themselves. Units are the
  rig's: centimetres, Z up, table at z = 0. The module docstring has the API;
  `uv run python yam_kin.py` runs the self-test (numpy FK vs Newton FK,
  Jacobians vs finite differences, the hand mirror map).
- `robot_scene.py` — `YamSharpaBench` (the two arms from
  `assets/yam_sharpa/*.urdf` via `roborender_sim/`), `EETracker` (damped
  least-squares end-effector tracking through `newton.eval_fk`), the scripted
  and keyframe trajectories, and the collider-sphere bookkeeping the demo uses.
- `pose_studio.py` — author keyframes interactively in a Newton ViewerGL
  window (needs a display): drag each hand with a 3D gizmo and the arm follows
  by live IK, or pose joints and finger curl with sliders; a grip flag per
  keyframe marks where the hand holds the bread; Play previews the
  interpolated trajectory; Save writes `outputs/keyframes.npz` (`--out`;
  `--load <npz>` resumes from a file), which `run_tear.py --traj-file`
  replays. `check_ik_clearance.py` replays the scripted tear trajectory
  kinematically and checks table clearance, hand separation and IK error
  (the V2 gate).

## Validation gates

The first three print a PASS/FAIL table and exit 0 only on a full pass
(their preview videos go to `outputs/check_contact/`, `outputs/check_ik/`;
`--no-video` skips them):

```
uv run python check_contact.py        # V1: contact BC on a soft block (one sphere, no robot)
uv run python check_ik_clearance.py   # V2: scripted trajectory feasibility / clearance
uv run python run_tear.py             # V3: the coupled demo on the scripted grasp (128³, ~3 min)
uv run python check_cdmpm_ref.py      # material kernels vs a NumPy transcription of ZIRAN
```

`check_cdmpm_ref.py` takes no arguments and prints the relative errors of
the Warp kernels against a NumPy transcription of ZIRAN's NeoHookeanBorden
energy and phase-field law (the official code,
https://github.com/penn-graphics-research/ziran2019, is only needed to
re-read that transcription; `docs/bread_tear/CDMPM_VERIFICATION.md` has the
element-by-element correspondence). `docs/bread_tear/` has the design (`DESIGN.md`), the contact
model (`CONTACT_BC.md`), the trajectory (`TRAJECTORY.md`), the material
(`MATERIAL.md`, `CDMPM_VERIFICATION.md`) and the demo write-up
(`TEAR_DEMO.md`).

## Pure-MPM scenes

`run_mpm.py` runs the robot-free scenes (the bread demo's capsule sampler,
`lattice_capsule`, lives here). List them with
```
uv run python run_mpm.py --list
```
then, for example,
```
uv run python run_mpm.py sand
uv run python run_mpm.py fluid --frames 200 --dt 0.001 --n-grid 150
uv run python run_mpm.py bread
```
Frames are written as `.ply` to `./outputs/<scene>/`; resolution, time step,
frame count, sampling and output are flags (`--help`).

A scene is one function `(solver, args)` registered with the `@scene`
decorator in `run_mpm.py`: it loads the particles (`load_cuboid` /
`load_cylinder` fill a primitive with a jittered lattice at `--n-grid`
resolution), sets the material and adds the boundary conditions; stepping and
output are shared.

## Layout

| file | role |
|---|---|
| `mpm_solver_warp.py`, `mpm_utils.py`, `warp_utils.py`, `engine_utils.py` | the MPM solver (materials incl. `cdmpm`, kernels, I/O) |
| `coupling.py` | hand-sphere contact boundary condition + rig-frame → MPM-domain mapping |
| `robot_scene.py`, `roborender_sim/`, `assets/yam_sharpa/` | the Newton bench: URDFs, meshes, trajectories, tracker |
| `run_tear.py`, `calib/tear_keyframes.npz` | the demo and its recorded trajectory |
| `render_triview.py`, `render_mesh.py`, `viz_coupling.py` | three-view video, single-camera mesh render, particle preview |
| `yam_kin.py`, `pose_studio.py`, `check_ik_clearance.py` | kinematics / IK tools |
| `check_contact.py`, `check_cdmpm_ref.py` | contact and material verification |
| `run_mpm.py` | pure-MPM scenes and the particle samplers |
| `calib/` | `home_joint_q.npz` (home pose), `piano_seed.npz` (the grasp basin), `tear_keyframes.npz` (the demo trajectory); the `env2_*` files are the rig calibration they came from |
| `docs/bread_tear/` | design and method documents |
