# pipette_pour: the pipette sequence's pour, re-simulated

**Task ID:** `pipette_pour` · **Maintainer:** ZiXuanVickyLu · **Backend:** Warp MPM
(`String_World_Solver/MPM`, pinned) with
[MPM extensions](../../../String_World_Solver/MPM/extensions/README.md) (surface tension,
cup and cone colliders) · **Renderer:** [Rendering/pipette_pour](../../../Rendering/pipette_pour/README.md)

The pipette object (`Objects/pipette`, asset `bomex250_guided_release_v6`) is a
recorded 96.8 s robot run. Around 70 to 77 s the left hand tilts a 50 mL tube to
105 degrees over a BOMEX 250 mL beaker and pours about 39 mL of water. The tube then
knocks the beaker, which rocks by up to 16 degrees, and the hand withdraws. The
recorded replay keeps its original water surfaces (`replay/animation/o0024`). This
task re-simulates that water with surface tension and glass adhesion. The bodies
follow their recorded poses unchanged. A 12.7 s slow-motion close-up is made of the
pour (source frames 2087 to 2373, 0.33 to 1.2 times real time).

Videos: [the whole clip](out/slow030_v8/pipette_pour_16x9.mp4) (12.7 s) and [5 to 8 s](out/slow030_v8/pipette_pour_5s-8s.mp4).

## Files

| Path | Role |
| --- | --- |
| `run_pipette.py` | Scene: the water in the tube, the three colliders (tube and beaker as cups, the tip as a cone) driven by the recorded poses, the aspiration sink, and the saving of particles and collider poses. |
| `mesh_pipette.py` | Water surfaces (splat, Gaussian, marching cubes at the volume-matched level). Also builds the renderer's replay folder (`--root`, links to `Objects/pipette/replay`). |
| `slowmo_pipette.py` | Slow motion: the clock, body splines, the water blend (mean-flow advection, acceleration limit, settle smoothing), wet contact, floor film and per-frame surfaces. |
| `run.sh` | The four stages (`simulate`, `slowmo`, `render`, `encode`) with the published settings. |
| `configs/slow030_v8.json` | The exact arguments of every stage of the published clip, and recorded summary values. |
| `render_presets/closeup_16x9.json` | Camera, exposure, water colour and backdrop of the close-up. |
| `out/run/` | The published run's `run.json` (setup and summary) and `log.csv` (per source frame timing and counts). |
| `out/slow030_v8/` | The clip's `timeline.json` (per output frame: source time, blend keys, fitted levels, beaker frame), `poses.npz` (123 body tracks) and the two videos. |

## Inputs and frames

- `Objects/pipette/replay` from the object payload (`python Objects/fetch_assets.py pipette`):
  `native_sources/scene.npz` and `scene.json` (body poses at 30 Hz of the native clock,
  collision geometry), `frames.json` (the 900-frame display and its source frames),
  `objects.json`, `materials.json`, `rendering/rig-*.blend` (Lab materials).
- The aspiration record, Event `edd4231d` in `../experience/events/`. Nothing is
  aspirated inside the pour window. The Event is read, not changed.
- Units are SI. Positions are in the replay's world frame (z up, the table at z = 0).
  Source frame `k` is `k / 30` s of the run clock. Output frame `k` of the clip sits at
  display position `726 + 0.3 k`.

## Model

Water: `run_mpm.WATER` (Tait, K = 4e5 Pa, gamma 7, FLIP 0.8 from 62 s), 1.25 mm cells,
8 particles per cell, 160,344 particles (39.15 mL), dt = 20.8 us. Surface tension is
0.072 N/m. The beaker's contact angle is modelled as 50 degrees, which matches the
30 degree glass meniscus at this resolution (extension gate C5); the tube's is 90. The
run starts at 61 s with the water at rest in the upright tube (it stands still in its
rack until 62.5 s) and ends at 83 s. Every source frame is saved.

## Commands

From the repository root, with the MPM environment (`SW_PY`: Warp 1.16, PyTorch, SciPy,
scikit-image), Blender 4.5 on `PATH` (or `BLENDER`) and ffmpeg:

```sh
source String_World_Solver/extensions_env.sh
python Objects/fetch_assets.py pipette                     # the object's replay payload

# render the published clip from the published surfaces (about 80 min on an RTX 5090)
python Objects/fetch_assets.py pipette_pour_slow030_v8
ROOT=Objects CLIP=Objects/pipette/pour/out/slow030_v8 bash Objects/pipette/pour/run.sh render encode

# rebuild the slow motion from the published run, then render
python Objects/fetch_assets.py pipette_pour_run
RUN=Objects/pipette/pour/run bash Objects/pipette/pour/run.sh slowmo render encode

# everything from the simulation on (about 40 min more on an RTX 5090)
bash Objects/pipette/pour/run.sh simulate slowmo render encode
```

Outputs go to `$SW_OUT/pipette/pour/` (`run/`, `root/`, `slow030_v8/` with
`frames/`, and the two mp4 files). The task payloads are not part of
`fetch_assets.py --all`; name them. `pipette_pour_run` (1.27 GB) installs into
`Objects/pipette/pour/run/`. `pipette_pour_slow030_v8` (1.09 GB, 381 surfaces and
their reports) installs into `Objects/pipette/replay/animation/o0024_slow030_v8/`,
next to the original water track, which stays unchanged. Both come from the release
`pipette-pour-20261207` and are SHA-256 checked against
`Objects/payload_manifests/pipette_pour_*-files.json`.

## Checks

- Solver extension gates: `python String_World_Solver/MPM/extensions/check_tension.py`
  (all PASS).
- Run: `out/run/run.json` summary. All 160,344 particles live, none removed, 39.12 mL in
  the beaker at 83 s, 0.03 mL elsewhere.
- Slow motion: one surface pitch (0.5 mm) for all 381 frames (`--max-cells` above the
  largest grid). `timeline.json` records `settle_until` 2328 (the frame before the knock)
  and each frame's blend keys and levels.
- Reproduction: a re-run is not bit-identical. The GPU's atomic sums change order from
  run to run, so after 0.5 s particles differ by up to 0.13 mm (99th percentile
  0.01 mm). That is the same for the original script run twice, and the splash's detail
  diverges further over the 22 s. The published run is therefore the payload. From it,
  `RUN=Objects/pipette/pour/run bash Objects/pipette/pour/run.sh slowmo` reproduces the
  published timeline, poses and all 381 surfaces byte for byte. A rendered frame matches
  the published one apart from Cycles sampling noise in the refracting water.

## Limits

- The bodies are kinematic. The recorded poses drive the colliders, and the water does
  not push back on the tube or the beaker. The knock and its slosh come from the
  recorded motion.
- No air phase. The 1.25 mm cells do not resolve the viscous layer of a thin film, so
  the film loses less energy than real water's, and the splash up the beaker wall
  (2 to 4.5 cm) may be somewhat high.
- At 1.25 mm cells the capillary length is about two cells. A falling sheet thinner
  than a cell tears into holes (output frames about 158 to 176). The cell next to the
  glass is not resolved, so the surface is carried to the glass for rendering
  (`--wet`, `--film`).
- The surfaces are smoothed for display. The mesh volume is 25 % above the particles'
  on average (44 % at most): the 1.5 mm blur, the surface carried into the glass
  (`--wet`) and the floor film. Use the particles, not the meshes, for volume.
- This is a visual re-simulation. Its acceptance is the gates above, not a comparison
  with measured water.
