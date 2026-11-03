# cleave

Three simulation demos of the dual YAM arm + Sharpa hand rig, sharing one environment.

| folder | what | solver |
| --- | --- | --- |
| `FEM/` | riffle-shuffling 54 playing cards | C++/CUDA barrier-free augmented-Lagrangian contact solver (cards are shells) |
| `MPM/` | tearing a loaf of bread; making a snowball | Material Point Method in NVIDIA Warp (CD-MPM phase-field fracture; Stomakhin elastoplastic snow) |

Each folder has its own README with the details. In all of them, the hands replay a precomputed trajectory
and drive the simulated object one way (the object does not push back on the robot).

`FEM/` is a copy of https://github.com/ZiXuanVickyLu/sharpa_hand_demo (commit 442f7ef, MIT; third-party
parts keep their own licenses, see `FEM/THIRD_PARTY_NOTICES.md`). `MPM/` is a copy of the `mpm-sim` project
(bread tear and snowball demos, November 2026).

## Environment

One conda environment at `./env` holds the CUDA 13.0 toolkit and ninja (to build `FEM`) and the Python
packages of both projects. It is not in the repository; create it once:

```bash
conda create -y --prefix ./env -c nvidia -c conda-forge cuda-toolkit=13.0 ninja python=3.12
uv pip install --python env/bin/python -r requirements.txt --torch-backend cu130
```

Needs an NVIDIA driver that supports CUDA 13.0, CMake >= 3.24 and gcc 12 or 13 on the system.
`env.sh` activates it; edit the two absolute paths at its top if the checkout is not at `~/cleave`.

```bash
source env.sh
export CUDA_DEVICE_ORDER=PCI_BUS_ID      # make CUDA's GPU index match nvidia-smi
export CUDA_VISIBLE_DEVICES=5            # env.sh selects no GPU
export EGL_DEVICE=5                      # for the renderers, same index
```

Run the Python tools with `python`, not `uv run python`: `uv run` / `uv sync` would create a separate
`.venv` inside the project. Newton is pinned to 1.5.1 (required by `MPM`).

## FEM: card shuffle

```bash
cd FEM
CUDA_VISIBLE_DEVICES=0 cmake --preset release      # configure with the oldest GPU you want to run on visible
cmake --build --preset release -j
build/release/cs_run app/config/hand_shuffle_phys.json        # 3630 steps, about 15 min on an RTX A6000
build/release/cs_run app/config/hand_shuffle_mb.json          # 6660 steps, about 24 min
python tool/summarize_stats.py output/output/hand_shuffle_phys/stats.csv
python tool/render_hand_shuffle.py --run output/output/hand_shuffle_phys --config app/config/hand_shuffle_phys.json \
    --sim asset/hand_shuffle_phys/hand_shuffle_phys_sim.json --cams asset/hand_shuffle_phys/cams.json \
    --out output/video/hand_shuffle_phys.mp4 --isolated
```

## MPM: bread tear

```bash
cd MPM
python run_tear.py --traj-file calib/tear_keyframes.npz \
    --loaf-y 0.300 --loaf-r 0.048 --loaf-hl 0.13 --settle-s 1.5 \
    --n-grid 128 --psi-cr 700 --damage-eta 0.02 --out outputs/tear_128
python render_triview.py outputs/tear_128 --isolated
```

`--n-grid 64` runs in under a minute; the reference run is `--n-grid 384 --dt 3.5e-5` (about 24 GB of GPU memory).

## MPM: snowball

```bash
cd MPM
python run_snowball.py --gesture hold --n-grid 192 --per-cell 3 \
    --motion assets/snowball/motion.npz --theta-s-loose 6e-4 --sinter-j0 0.05 --sinter-dj 0.10 \
    --place-dx 0 --place-dy -0.10 --out outputs/snowball_192
python render_triview.py outputs/snowball_192 --out outputs/snowball_192/snowball_close.mp4 \
    --cams assets/snowball/cams_hold_close.json --snow --snow-look --voxel 0.15 --sigma 1.0 --iso-frac 0.5
```

This is the reference run (192³ grid, 27 particles per cell, 570k particles, 1977 frames = 65.9 s of motion):
about 2 h and 18 GB of output on an RTX 3090 Ti. `--n-grid 64` is a quick check (about 50 min; it runs through but fails the S3c/S3d ball gates, whose clamps are tuned for 192³). The high-resolution variant is
the same command with `--per-cell 6` (8x the particles, 4.56 M; 6.2 h and about 19 GB of GPU memory on the
3090 Ti, 147 GB of output; it passes the same 15 gates with a rounder ball, see `MPM/README.md`). The run ends with its verdict table and exits 0 only on a full pass. The motion
was planned by `snow_plan.py`; `MPM/README.md` has the planner command, the stills and the ball close-up.
