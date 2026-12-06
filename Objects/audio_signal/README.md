# Audio tasks

Imported from wx83's `audio_signal_out` (which includes `audio_signal`); source
commits are recorded in [layout-migration.json](../layout-migration.json).

This directory owns the task definitions, configs, generators, labels, console,
ablations and curated outputs: harp plucks (`make_pluck.py`, 47 configs),
`shakebox/`, `basketball/`, `tabledrop/`, `selfdrop/` and `clutter/`.
Reusable physical acoustics and binaural filters are in
[String_World_Solver/Audio](../../String_World_Solver/Audio/README.md).

From the repository root, activate a suitable solver environment and use:

```sh
source String_World_Solver/extensions_env.sh
python Objects/audio_signal/make_pluck.py --help
bash Objects/audio_signal/run_pluck.sh A4 0
```

The actual run needs a built FEM `cs_run`, the harp assets and the dependencies
of the original scripts. Set SW_PY/SW_SOLVER/STRING_WORLD_FEM as required. The
scripts resolve the checkout instead of requiring the contributor's old home
folder. Keep new raw outputs outside the checkout (SW_OUT); imported out/ and
out_phys/ directories are recorded evidence. See the root README's data rules.

[Task design](Audio_for_Embodied_Manipulation.md), [prompts](PROMPTS.md) and
[physical sound notes](physaudio/README.md) retain the original assumptions,
controls and limitations. The low-cost modal-bank sound and the --phys model are
different models; do not describe both as calibrated ground truth. Directory
integration does not rerun or newly validate the archived experiments.
