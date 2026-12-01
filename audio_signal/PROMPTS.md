# Audio-signal scenes: prompts and examples

Four scenes where sound, not vision, carries the answer. Each was built from a short request (quoted below as written) and
simulated with the FEM solver in `String_World_Solver/FEM` (`cs_run`). The sound is not part of the solver: each scene's
`*_sound.py` derives contact impulses from the saved positions and synthesises the audio.

Every scene folder has the generator and sound scripts, `configs/` (the exact solver configs of the shipped examples) and
`out/` (the examples: video, audio, labels).

## 1. Shake the box (`shakebox/`)

Prompt:

> 我想用 string_world_audio 测试这几个比较难的 audio 有关的 task … 可以，先从摇盒开始

Scene: a closed opaque box is shaken. `loose` holds three free steel parts; `fixed` holds the same parts glued down (equal
mass). The two opaque videos are the same frames; only the sound differs.

| File | What it is |
|---|---|
| `out/shake_loose_opaque.mp4`, `out/shake_fixed_opaque.mp4` | the test pair (identical video, different audio) |
| `out/shake_loose_cut.mp4`, `out/shake_fixed_cut.mp4` | front wall removed, to see inside |
| `out/shake_*_sound.json` | impact list and levels |

## 2. Basketball behind you (`basketball/`)

Prompt:

> 还有我需要打篮球的 就是打球的人在你后面 你需要根据声音判断这个球在你的那个方位 至少是binaural的

Scene: a ball is dribbled on the spot 3 m from a listener, at seven bearings from right (90°) through directly behind
(180°) to left (270°). Audio is binaural (rigid spherical head).

| File | What it is |
|---|---|
| `out/bb_az090.wav` … `out/bb_az270.wav` | the binaural clips, one per bearing |
| `out/bb_labels.json` | bearing, distance, interaural time and level difference per clip |
| `out/bb_az120_view.mp4`, `bb_az180_view.mp4`, `bb_az240_view.mp4` | view from above and behind the listener, to check the bearing |

## 3. Dropped object in the blind spot (`tabledrop/`)

Prompts (the scene was revised twice):

> 还有一个场景是 我在桌子上操作物体 物体掉落了 然后我可以根据声音知道我应该往哪个方向捡

> 这个好像看不出audio得作用 应该是我操作的时候 物体掉落了 但是掉到哪个方向是我的视野盲区

> 为什么全白色的 你可以拍一个侧面的视角让我verify这个东西掉到了哪里 正面视角是东西掉了然后发出声音

Scene: the gripper carries a rubber ball past the far edge of a table; the ball slips and disappears behind the table. Out
of view it lands on a ramp that sends it bouncing left, right, or back under the table. Three seeds per direction.

| File | What it is |
|---|---|
| `out/drop_*_front.mp4` | head-camera view with binaural audio; the nine videos are the same frames |
| `out/drop_*_verify.mp4` | raised view from behind the robot: where the ball really went |
| `out/drop_*.wav`, `out/labels.json` | binaural audio; every bounce's position, bearing and time |

## 4. Latest accident on a cluttered table (`clutter/`)

Prompt:

> 我觉得还有一种是桌面有很多物体 但是你需要知道最新的accident发生在哪个地方

Scene: a table full of boxes. Three identical blocks sit on tall boxes (left, right, far) and fall off one after another
while the head camera is on the tray at the centre. Before and after, the camera shows the whole table; the end state is
the same for every order. The file name gives the order: `acc_LFR` = left first, far second, right last.

| File | What it is |
|---|---|
| `out/acc_*_front.mp4` | head-camera view with binaural audio; the six videos are the same frames |
| `out/acc_*_verify.mp4` | whole table all the time, with the order and time printed |
| `out/acc_*.wav`, `out/labels.json` | binaural audio; order, times, bearings, `answer_latest` |

## 5. Physically based sound and a room (`physaudio/`)

Prompt (after reading how a published sound simulator builds its audio):

> 我觉得你可以考虑给我的simultaor加上这个

`physaudio/physaudio.py` replaces the assumed mode values: finite-element modes of the object's mesh with the real
material's stiffness, Rayleigh damping per material, Hertz contact time from the simulated impact speed, floors, tables and
box walls as thin plates, and a shoebox room (image sources and ray tracing). Every scene's sound script takes `--phys` and
writes to `<scene>/out_phys/`; the videos there are the `out/` videos with the new audio (video stream copied). See
`physaudio/README.md` for how to run it and what is still assumed.

| File | What it is |
|---|---|
| `physaudio/physaudio.py` | the sound model |
| `physaudio/validate.py` | checks against closed-form results (sphere mode +0.7%, plate fundamental, room decay and level) |
| `physaudio/compare.py` | first version against the new audio: spectrum, measured arrival-time difference per impact |
| `<scene>/out_phys/` | the new audio, labels and videos |
| `make_ablations.sh`, `ablations.json` | muted, mono and left-right-swapped copies of the test clips, and the answer expected for each (`SRC=out_phys` for the new audio) |

Needs `pyroomacoustics` and `scikit-fem` (the scripts look for them in `string_world_audio/pydeps`).

## Limits

- Nobody has listened to these clips yet; the levels and timbres are unchecked by ear.
- In `out/`, mode frequencies, dampings and mix weights of the floor, table, box walls and objects are assumed values (only
  the basketball's cavity modes follow from its radius). `out_phys/` derives them; what it still assumes is listed in
  `physaudio/README.md`. Nobody has listened to either set.
- Binaural rendering uses a rigid spherical head without a pinna. In `out/` (no room) a source in front and its mirror
  image behind sound identical. In `out_phys/` they differ through the room's reflections only; whether a listener can use
  that is untested.
- Solver behaviour that shaped the scenes: a stiff body sliding on a triangle collider is braked even with friction off,
  and triangle colliders return almost no bounce, while analytic planes do. Hence the hold-then-release drops and the
  planar ramp in scene 3.
- The scripts use absolute paths from the machine they were written on (`/home/ubuntu/av_eval/string_world_audio/...`
  for outputs, `/home/ubuntu/String_World/...` for the solver). Change them before running elsewhere.
- Intermediate assets (meshes, keyframes) and solver logs are not included; the generator scripts recreate them.
