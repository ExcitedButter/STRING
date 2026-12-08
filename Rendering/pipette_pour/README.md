# Pipette pour close-up renderer

`render_pipette_closeup.py` renders the pipette pour's close-up in Blender Cycles.
It shows the tube, the BOMEX beaker, the left hand and the simulated water on a
curved studio backdrop. It reads a folder holding `pipette/replay/` (the object's
saved meshes, poses, materials and Lab rig) and, with `--timeline`, a
`slowmo_pipette.py` folder (per-frame poses and water surfaces). The meshes and
poses are used as they are. Only the scene around them differs from
[replay/blender_replay.py](../replay/README.md): the room, worktop and racks are left
out, three area lights and a top light replace the Lab rig's, and the water has its own
dyed or clear material. The Lab glass, metal and plastic materials are kept.

The task, its settings and the camera preset are in
[Objects/pipette/pour](../../Objects/pipette/pour/README.md). From the repository root,
after `python Objects/fetch_assets.py pipette pipette_pour_slow030_v8`:

```sh
blender -b --factory-startup -P Rendering/pipette_pour/render_pipette_closeup.py -- \
    --root Objects --timeline Objects/pipette/pour/out/slow030_v8 --frames all \
    --width 1920 --height 1080 --samples 256 --device GPU --water dyed \
    --water-color 0.10,0.55,0.90 --exposure -2 --backdrop 0.26,0.215,0.17 \
    --camera=-0.09,-0.257,0.328 --target=-0.09,0.77,0.11 \
    --wet-glass --round-heel 1.2 --ground-drop 0.1 --output /path/outside/the/checkout/frames
```

`bash Objects/pipette/pour/run.sh render encode` runs the same with the task's preset
and encodes the mp4 files. Each frame is written as `NNNN.png` with a `NNNN.json` note
of its setup (rig, camera, look, source frame).

Options that change the look, beyond the camera:

- `--water clear|dyed`, `--water-color`, `--water-density`: the water's absorption.
  Shadow rays pass through it, tinted, since Cycles without caustics would cast a black
  shadow.
- `--wet-glass`: water against glass. A ray leaving the glass into the water it touches
  refracts as glass to water (IOR 1.474 / 1.333) below the per-frame waterline, and the
  water's surface inside the glass wall is left transparent. Without it, Cycles treats
  the contact as glass to air, and the wetted wall shows a bright band. Needs a
  timeline whose rows carry `beaker_frame`.
- `--round-heel MM`: a render-time bevel on the beaker glass's edges sharper than 20
  degrees. The asset is unchanged.
- `--ground-drop MM`: the backdrop floor below z = 0. The beaker stands on z = 0
  within microns, and a shared plane flickers from frame to frame.

The default device is the GPU (CUDA). Use `--device CPU` where no GPU is available or
authorized. Cycles on a GPU is not bit-exact between runs: a re-rendered frame of the
published clip differs from the original only by sampling noise inside the refracting
water.
