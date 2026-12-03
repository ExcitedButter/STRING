# Bimanual robot tasks

These are the code folders for the 15 tasks on the "Bimanual Tactile Tasks" page. Each task was built from scratch on the String World FEM contact solver. Two YAM arms with Sharpa hands do the work, and the fingertips have no pads.

**Physical-contact rule.** Objects move only through contact with the hands:
- hand links are colliders;
- fingertip links are force-controlled bodies (`common/compliant_hand.py`);
- no object point is pinned to a scripted path.

**What is in the folders.** Each folder holds the code that reproduces the run shown on the page. Where a task has one, it also holds the open-loop control and the ground-truth check. Every folder also contains:
- a `run.sh` with the exact commands;
- a `README.md` with the result, the caveats and a file list.

**What is not in the folders.** Simulation outputs, captures, videos and solver binaries are not committed. Outputs are written outside the repository (see *Paths*).

## Tasks

**Closed loop** means the policy decides from fingertip force. **Open loop** means a fixed motion with no tactile decisions.

| Task | Folder | Loop | Run on the page | Open-loop control | Solver build |
|---|---|---|---|---|---|
| Pull Jenga blocks by feel | [jenga](jenga/README.md) | closed | `c9r` | `o9r` (fixed pushes) | spring |
| Fasten a button by feel | [button](button/README.md) | closed | `v51p3` | `ol_shift2` | spring |
| Turn one page by feel | [pageturn](pageturn/README.md) | closed | `pt-fD` | `pt-oD` | spring |
| Pick up exactly one sheet | [onesheet](onesheet/README.md) | closed | `f1` | `o1` | spring |
| Open a child-safety cap | [childcap](childcap/README.md) | closed | `f5` | `rr5` (replay of `c2`) | spring |
| Pick a pin-tumbler lock | [lockpick](lockpick/README.md) | closed | `f5` | `r15` (replay of `k1`) | spring |
| Release a backpack buckle by feel | [buckle](buckle/README.md) | closed | `r7_L135` | `r7_open_L135` (replay of `r6_L13g`) | spring + `buckle_patched` |
| Put a battery into a hand-held box by feel | [battery](battery/README.md) | closed | `v14s4` | `o14s4` | spring + `buckle_patched` |
| Stand two cards into an A-frame on the table | [cardtable](cardtable/README.md) | closed | `f0_c7u_hg45` | `f0_o5u_hg45` | spring + `ckpt` |
| Open a lock with a key | [keylock](keylock/README.md) | open | `f000` | — | stock |
| Screw a nut down a bolt | [nut](nut/README.md) | open | `screw8_i3` | — | stock |
| Put a letter into an envelope | [envelope](envelope/README.md) | open | `f2` | — | spring |
| Fasten a necklace | [necklace](necklace/README.md) | open | `f8` (restart chain f5 → f7 → f8) | — | spring |
| Sew a running stitch | [sewing](sewing/README.md) | open | `c4` | — | spring |
| Cat's cradle with an elastic band | [cats_cradle](cats_cradle/README.md) | open | `s2c` (stage 2, from stage-1 `fd1r`) | — | spring |

Caveats the page states, which are repeated in each task README:
- **Cat's cradle:** the loop is a soft elastic band, stretched about 2.5×. It is not a string success.
- **Card table:** only the first A-frame of the pyramid is built.
- **Button:** on a 5-start re-test the open loop did as well.
- **Buckle:** only the hands are simulated.

## Shared folders

- **`common/`**
  - `swpaths.py` and `env.sh` hold all paths.
  - `compliant_hand.py` (with `COMPLIANT_HAND.md`) implements the force-controlled fingertips.
  - The interpenetration and drawing helpers are `fcdraw.py`, `fixdraw.py`, `pen.py`, `pencheck.py`, `audit_core.py` and `fc_util.py`.
- **Code shared between tasks** is kept in the task that owns it and imported through `swpaths.task_dir()`:
  - `onesheet/tactile_loop.py` is the segmented closed-loop runner;
  - `childcap/` holds the cap and robot helpers;
  - `buckle/tools/` holds the interpenetration-audit driver and `fixcommon.py`.
- **`solver_patches/`**
  - `springs.diff`: capped springs that tie fingertip bodies to their commanded poses. Every task except keylock and nut needs it.
  - `buckle_patched.diff`: re-takes the friction snapshot on the first step after a restart. Used by buckle and battery.
  - `ckpt.diff`: saves and restores the contact state at checkpoints. Used by cardtable.
  - Both extra diffs stack on `springs.diff`. Each one was checked to reproduce the source tree of the binary that the page runs used.
- **`lab_render/`:** the Blender/Cycles "Lab look" pipeline that made every page video.
  - `capture.py` records a task renderer's geometry; `lab_render.py` renders it.
  - `tasks/` holds the camera and material files for every page view.
  - The lighting rig comes from `Objects/bread/replay` (`python Objects/fetch_assets.py bread`).

## Building the solver

The stock solver is built as described in [String_World_Solver/FEM/README.md](../String_World_Solver/FEM/README.md). For the spring build, copy `String_World_Solver/FEM` to a separate tree, apply the patches there and build:

```sh
cp -r String_World_Solver/FEM /path/to/fem_spring/src     # this tree is SW_SPRING_SRC
cd /path/to/fem_spring/src
patch -p1 < <repo>/Bimanual_Tasks/solver_patches/springs.diff
# build as in the FEM README -> build/release/cs_run  (SW_CS_RUN_SPRING)
# for buckle/battery or cardtable, build a second tree with buckle_patched.diff or ckpt.diff applied on top of springs.diff
```

## Paths

Every script reads its locations from `common/swpaths.py` (Python) or `common/env.sh` (shell). Every location can be overridden by an environment variable:

| Variable | Meaning | Default |
|---|---|---|
| `SW_SOLVER` | String_World_Solver checkout with its built env | `<repo>/String_World_Solver` |
| `SW_PY` | Python of the solver env | `$SW_SOLVER/env/bin/python` |
| `SW_CS_RUN` | stock FEM solver binary | `$SW_SOLVER/FEM/build/release/cs_run` |
| `SW_SPRING_SRC` | spring-build source tree (the solver's working directory) | `$SW_OUT/fem_spring/src` |
| `SW_CS_RUN_SPRING` | spring-build binary | `$SW_SPRING_SRC/build/release/cs_run` |
| `SW_CS_RUN_PATCHED` | spring + `buckle_patched` binary (buckle, battery) | `$SW_OUT/<task>/cs_run_patched` |
| `SW_CS_RUN_CKPT` | spring + `ckpt` binary (cardtable) | `$SW_OUT/cardpyr_table/cs_run_ckpt` |
| `SW_OUT` | root of all outputs; a task writes under `$SW_OUT/<its original folder>` | `<repo>/../String_World_runs` |

Some tasks also take a variable for their output sub-folder. The defaults are where the page runs were made:

| Variable | Default |
|---|---|
| `SW_ONESHEET_DIR` | `sweep/onesheet` |
| `SW_PAGETURN_DIR` | `pageturn` |
| `SW_BUTTON_DIR` | `button` |
| `SW_JENGA_DIR` | `render_audit/jenga/resim` |

With the defaults, outputs land in the same folders as the original runs.

## How this code was checked

No GPU was available while organizing, so the closed-loop and open-loop simulations and the Blender renders were **not** re-run. Every step that runs on CPU was re-run from these folders and compared with the original runs:

- **Generated inputs** (scene configs, meshes, hand motion and IK, command files, fingertip assets): equal to the originals, apart from path strings and a few metadata keys added to a script after the run. Each task README lists those keys.
- **Ground truth:** re-running every task's analysis on the original saved states reproduced the page's numbers and output files exactly.
- **Renderers:** short CPU Lab captures matched the original captures frame for frame, for the 11 tasks other than onesheet, pageturn, button and jenga. Those four renderers were checked only for import and `--help`.
- **Basic checks:** every `.py` compiles and imports on CPU, and every `run.sh` passes `bash -n`.

Each task README says what could not be regenerated. For example, button commits `hand/ik_p7/motion.npz`, because its generator changed after that run.
