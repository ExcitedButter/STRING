# Tactile sensing for String_World (plan)

Status: plan only. No code on this branch yet.

Goal: give every String_World run that uses the Sharpa hands a simulated tactile signal, in the same
representation Sharpa uses on the real Wave hand, so tactile can be studied next to video and audio.

## Background: Sharpa Tacmap

Sharpa's tactile simulator is Tacmap (Su et al., "Tacmap: Bridging the Tactile Sim-to-Real Gap via
Geometry-Consistent Penetration Depth Map", arXiv:2602.21625). Public code:
https://github.com/sharpa-robotics/sharpa-tacmap (Isaac Lab only; the paper also describes a MuJoCo
version built on `mj_ray`, which is not released).

Tacmap does not simulate the elastomer deforming. It computes how deep an object reaches into the
undeformed elastomer, per pixel. The output is a "deform map": one 240 x 240 uint8 image per fingertip.
On the real hand a learned encoder (sharpa-robotics/sharpawave-deform-encoder) maps the raw tactile
camera image to the same deform map, so simulation and hardware meet in that representation.

Per step, `tacmap_sensor/sharpa_tacmap_vbts.py` does four things:

1. Load the sensor map: `tactileSensor_map_{4F,TH}_point.npy` and `_normal.npy`, a 240 x 240 grid of
   points and outward normals on the elastomer surface, in millimetres, in the fingertip's elastomer frame
   (one map for the four fingers, one for the thumb).
2. Transform the points to the world and cast one ray from each point along the inward normal, up to
   15 mm. The hit distance is that pixel's penetration depth.
3. Inside test: cast a second ray back from just before the hit. A pixel is kept only if its start
   point really is inside the object; otherwise it is set to zero.
4. Quantise and blur: below 0.5 mm one level per 0.005 mm (0-100), above it one level per 0.03 mm, capped
   at 255 (about 5.15 mm), then a 9 x 9 Gaussian blur (sigma 1.5).

Usage in Isaac Lab: one `SharpaTacmapCfg` per fingertip in the environment config (sensor map files,
target meshes), read `vbts_deform` from the observations. `run.py` is a press test that drives a cylinder
or a square bar into a fingertip along a recorded trajectory (`assets/test_case`). Contact forces in that
example come from Isaac's contact sensor, not from Tacmap.

## Why this fits String_World

String_World is its own CUDA FEM solver, not MuJoCo or Isaac, so the sensor is written as a
post-process on the solver's saved state. The harp and hand-shuffle scenes already use the Sharpa hands
(keyframed colliders; link poses per frame in `asset/harp/motion.npz`), so Sharpa's sensor maps apply
to the geometry as it is.

## Plan

All new code lives in `tactile/`. Nothing under `String_World_Solver/`, `Objects/` or
`String_World_Harness/` is modified.

1. **Ray caster** (`tacmap_np.py`). A numpy port of the four steps above, reusing Sharpa's sensor maps
   and quantisation unchanged. Two kinds of target:
   - strings: a chain of capsules through the nodes of `strings_N.npy`, radius from
     `harp_layout.json`, intersected analytically;
   - FEM bodies: the triangle surface `x_N.npy` + `surface_faces.npy`.
2. **Sensor registration** (`register.py`). Per frame, the distal link's pose from `motion.npz`
   (`body_q`) times the fixed distal-link-to-elastomer transform of the official Wave URDF
   (sharpa-robotics/sharpa-urdf-usd-xml). Units need care: the robot tooling of this repo works in
   centimetres, the sensor maps in millimetres, the harp scene in metres.
3. **Depth definition** (open decision). The hands are rigid colliders and a string is pushed away by a
   penalty contact (stiffness 2e4 N/m, offset 0.5 mm), so it almost never enters the fingertip mesh
   and plain Tacmap would return zeros. Proposal: move the sensing surface outward along the normal by
   the contact offset. The depth is then contact force / contact stiffness, consistent with the
   solver (a 5 N pluck gives about 0.25 mm, level 50 of 255). This is not calibrated against the
   stiffness of the real elastomer.
4. **Pipeline** (`tactile_from_run.py`). First `harp_play`: the ten fingertips' deform maps for the
   whole clip. Then a single-string pluck with a Sharpa fingertip in place of the plectrum. Output
   per run: `tacmap.npz` (frames x fingertips x 240 x 240, uint8) and a clip with the render and the
   deform maps side by side.
5. **Time resolution.** Runs save every 20 ms, and a pluck is in contact for about 7 saved frames.
   Tactile runs lower `save_every`.

## Tests

- **Closed form.** A sphere and a cylinder pressed to a known depth into a flat sensor patch: the
  contact radius (or stripe width) and the peak depth have closed forms; compare per pixel.
- **Registration.** The sensor points, moved to the world, must lie on the hand collider's surface to
  well under a millimetre, with normals pointing out of the finger.
- **Against the solver.** Frames with a non-zero deform map must be the steps where `stats.csv` reports
  `strings_contact` > 0. The stripe's direction must equal the string's direction projected into the
  sensor frame, the stripe of C1 must be wider than that of A4, and the integrated depth must increase
  with the contact force.
- **Negative controls.** Fingers that take no part in a pluck read zero throughout; with the string
  moved away, the plucking finger reads zero too.
- **Against Sharpa's implementation** (optional, last). The Tacmap repository ships press trajectories
  but no reference output, so a pixel comparison needs one run of its `run.py --save_exit` in Isaac
  Lab, which is not installed on the development machine.

## Open questions

- The depth definition of step 3.
- Whether to do the Isaac Lab comparison.
