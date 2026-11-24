#!/usr/bin/env python
"""render_clutter.py NAME --view front|verify --out FILE.mp4 [--gpu 1] : coloured render of an acc_* run (silent).
  front   what the robot's head camera shows: the whole table until t_before, only the tray (narrow) while the accidents happen,
          the whole table again from t_after on
  verify  the whole table all the time, from a raised camera in front of the robot, with a time label: which block fell when"""
import argparse, json, os, sys
import numpy as np
ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--view", default="front"); ap.add_argument("--out", required=True)
ap.add_argument("--gpu", default="1"); ap.add_argument("--fps", type=float, default=50.0); ap.add_argument("--frames", default=None)
a = ap.parse_args()
os.environ.update(CUDA_DEVICE_ORDER="PCI_BUS_ID", CUDA_VISIBLE_DEVICES=a.gpu, EGL_DEVICE=a.gpu)
HERE = os.path.dirname(os.path.abspath(__file__)); FEM = "/home/ubuntu/String_World/String_World_Solver/FEM"
sys.path[:0] = [f"{FEM}/tool/render", f"{FEM}/tool/robot"]
import render_triview as rt                                                    # noqa: E402
from render_triview import look_at, read_frame_gl, disable_distance_fog        # noqa: E402
import imageio.v2 as iio, warp as wp, newton                                   # noqa: E402
from newton.viewer import ViewerGL                                             # noqa: E402
from PIL import Image, ImageDraw                                               # noqa: E402

cfg = json.load(open(f"{HERE}/configs/{a.name}.json")); S = cfg["_scene"]; dt = cfg["simulation"]["dt"]; n = cfg["simulation"]["frames"]; run = f"{FEM}/output/output/{a.name}"
F = np.load(f"{run}/surface_faces.npy").astype(np.int32); nb = S["n_block_vertices"]
names = S["bodies"] + [c["name"] for c in cfg["colliders"]]
counts = [nb] * len(S["bodies"]) + [sum(1 for l in open(c["file"]) if l.startswith("v ")) for c in cfg["colliders"]]; st = np.concatenate([[0], np.cumsum(counts)])
groups = [(nm, F[((F >= st[i]) & (F < st[i + 1])).all(1)]) for i, nm in enumerate(names)]
W, H, ss = 720, 540, 2
def cam_at(t):
    if a.view == "verify": return [0.0, -0.9, 2.3], [0.0, 0.55, 0.75], 42.0
    c = S["cameras"]["narrow" if S["t_before"] <= t < S["t_after"] else "wide"]; return c["pos"], c["target"], c["fov_deg"]
disable_distance_fog()
viewer = ViewerGL(width=W * ss, height=H * ss, headless=True); viewer.set_model(newton.ModelBuilder().finalize()); rnd = viewer.renderer
rnd.draw_sky = False; rnd.sky_upper = rnd.sky_lower = rnd.background_color = (0.04, 0.045, 0.055); rnd.draw_shadows = True; rnd.spotlight_enabled = False
try: rnd.shadow_extents = 4.0
except AttributeError: rnd._shadow_extents = 4.0
garr = [(nm, wp.array(g.flatten(), dtype=wp.int32)) for nm, g in groups if len(g)]
s_ = 5.0; gv = wp.array(np.array([[sx * s_, sy * s_, z] for z in (-0.1, 0.0) for sy in (-1, 1) for sx in (-1, 1)], np.float32), dtype=wp.vec3)
gf = wp.array(np.array([[4, 5, 7], [4, 7, 6], [0, 1, 5], [0, 5, 4], [2, 6, 7], [2, 7, 3], [0, 4, 6], [0, 6, 2], [1, 3, 7], [1, 7, 5]], np.int32).flatten(), dtype=wp.int32)

def render(step):
    t = step * dt; pos, tgt, fov = cam_at(t)
    V = wp.array(np.ascontiguousarray(np.load(f"{run}/x_{step}.npy").astype(np.float32)), dtype=wp.vec3)
    viewer.set_camera(*look_at(list(pos), list(tgt))); viewer.camera.fov = fov; viewer.begin_frame(t)
    viewer.log_mesh("/ground", gv, gf, color=(0.20, 0.22, 0.25), roughness=0.95, backface_culling=False)
    for nm, g in garr: viewer.log_mesh("/" + nm, V, g, color=tuple(S["colours"][nm]), roughness=0.6, backface_culling=False)
    viewer.end_frame(); im = Image.fromarray(read_frame_gl(viewer)).resize((W, H), Image.LANCZOS)
    if a.view == "verify": ImageDraw.Draw(im).text((14, H - 26), "%s   order: %s   t = %.2f s" % (a.name, " > ".join(S["order"]), t), fill=(240, 240, 240))
    return im

every = int(round(1 / a.fps / dt))
if a.frames:
    for t in [float(x) for x in a.frames.split(",")]: render(int(round(t / dt))).save("%s_%.2f.png" % (os.path.splitext(a.out)[0], t))
else:
    w = iio.get_writer(a.out, fps=a.fps, codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    for step in range(0, n + 1, every): w.append_data(np.asarray(render(step)))
    w.close()
viewer.close(); print("wrote", a.out)
