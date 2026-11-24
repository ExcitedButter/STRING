#!/usr/bin/env python
"""render_scene.py NAME --view front|side|top --out FILE.mp4 [--gpu 1] : coloured render of a drop_* run (silent).
  front  the robot's head camera (the camera of the config): gripper, ball, table; the floor behind the table is hidden by the table
  side   from the robot's right and behind, raised: under and behind the table, the ramp, the ball's whole path
  top    from above and behind the robot
Colours: ball orange, gripper blue, table wood, ramp red, floor dark grey."""
import argparse, json, os, sys
import numpy as np
ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--view", default="front"); ap.add_argument("--out", required=True)
ap.add_argument("--gpu", default="1"); ap.add_argument("--fps", type=float, default=50.0); ap.add_argument("--label", default=""); ap.add_argument("--frames", default=None)
a = ap.parse_args()
os.environ.update(CUDA_DEVICE_ORDER="PCI_BUS_ID", CUDA_VISIBLE_DEVICES=a.gpu, EGL_DEVICE=a.gpu)
HERE = os.path.dirname(os.path.abspath(__file__)); FEM = "/home/ubuntu/String_World/String_World_Solver/FEM"
sys.path[:0] = [f"{FEM}/tool/render", f"{FEM}/tool/robot"]
import render_triview as rt                                                    # noqa: E402 (sets up headless EGL)
from render_triview import look_at, read_frame_gl, disable_distance_fog        # noqa: E402
import imageio.v2 as iio, warp as wp, newton                                   # noqa: E402
from newton.viewer import ViewerGL                                             # noqa: E402
from PIL import Image, ImageDraw                                               # noqa: E402

cfg = json.load(open(f"{HERE}/configs/{a.name}.json")); d = cfg["_drop"]; dt = cfg["simulation"]["dt"]; n = cfg["simulation"]["frames"]; run = f"{FEM}/output/output/{a.name}"
F = np.load(f"{run}/surface_faces.npy").astype(np.int32); nb = d["n_ball_vertices"]
counts = [sum(1 for l in open(c["file"]) if l.startswith("v ")) for c in cfg["colliders"]]; starts = np.cumsum([nb] + counts)
COL = {"ball": (0.95, 0.45, 0.10), "gripper": (0.15, 0.35, 0.75), "table": (0.62, 0.44, 0.27), "ramp": (0.75, 0.20, 0.22)}
groups = [("ball", F[(F < nb).all(1)])] + [(c["name"], F[((F >= starts[i]) & (F < starts[i + 1])).all(1)]) for i, c in enumerate(cfg["colliders"])]
cam = d["camera"]
VIEWS = {"front": (cam["pos"], cam["target"], cam["fov_deg"], (720, 540)), "side": ([2.6, -1.3, 2.3], [0.0, 0.8, 0.2], 55.0, (960, 540)),
         "top": ([0.0, -2.4, 4.2], [0.0, 0.9, 0.0], 55.0, (960, 540))}
pos, tgt, fov, (W, H) = VIEWS[a.view]; ss = 2
disable_distance_fog()
viewer = ViewerGL(width=W * ss, height=H * ss, headless=True); viewer.set_model(newton.ModelBuilder().finalize()); rnd = viewer.renderer
rnd.draw_sky = False; rnd.sky_upper = rnd.sky_lower = rnd.background_color = (0.04, 0.045, 0.055); rnd.draw_shadows = True; rnd.spotlight_enabled = False
try: rnd.shadow_extents = 6.0
except AttributeError: rnd._shadow_extents = 6.0
garr = [(nm, wp.array(g.flatten(), dtype=wp.int32)) for nm, g in groups if len(g)]
s, z1 = 6.0, 0.0; z0 = -0.1
gv = wp.array(np.array([[sx * s, sy * s, z] for z in (z0, z1) for sy in (-1, 1) for sx in (-1, 1)], np.float32), dtype=wp.vec3)
gf = wp.array(np.array([[4, 5, 7], [4, 7, 6], [0, 1, 5], [0, 5, 4], [2, 6, 7], [2, 7, 3], [0, 4, 6], [0, 6, 2], [1, 3, 7], [1, 7, 5]], np.int32).flatten(), dtype=wp.int32)

def render(step):
    V = wp.array(np.ascontiguousarray(np.load(f"{run}/x_{step}.npy").astype(np.float32)), dtype=wp.vec3)
    viewer.set_camera(*look_at(list(pos), list(tgt))); viewer.camera.fov = fov; viewer.begin_frame(step * dt)
    viewer.log_mesh("/ground", gv, gf, color=(0.20, 0.22, 0.25), roughness=0.95, backface_culling=False)
    for nm, g in garr: viewer.log_mesh("/" + nm, V, g, color=COL[nm], roughness=0.6, backface_culling=False)
    viewer.end_frame(); im = Image.fromarray(read_frame_gl(viewer)).resize((W, H), Image.LANCZOS)
    if a.label: ImageDraw.Draw(im).text((14, H - 26), "%s   t = %.2f s" % (a.label, step * dt), fill=(235, 235, 235))
    return im

every = int(round(1 / a.fps / dt))
if a.frames:
    for t in [float(x) for x in a.frames.split(",")]: render(int(round(t / dt))).save("%s_%.2f.png" % (os.path.splitext(a.out)[0], t))
else:
    w = iio.get_writer(a.out, fps=a.fps, codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    for step in range(0, n + 1, every): w.append_data(np.asarray(render(step)))
    w.close()
viewer.close(); print("wrote", a.out)
