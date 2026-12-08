#!/usr/bin/env python
"""A slow-motion stretch of the pipette pour: the in-between frames are
interpolated, both for the bodies and for the water, so the video stays at
30 frames per second.

    python Objects/pipette/pour/slowmo_pipette.py $SW_OUT/pipette/pour/run \\
        --root $SW_OUT/pipette/pour/root --start 726 --end 840 --speed 0.3 \\
        --out $SW_OUT/pipette/pour/slow030 ...
    blender -b --factory-startup -P Rendering/pipette_pour/render_pipette_closeup.py -- \\
        --root $SW_OUT/pipette/pour/root --timeline $SW_OUT/pipette/pour/slow030 \\
        --frames all --output $SW_OUT/pipette/pour/slow030/frames ...

The exact settings of the published clip are in configs/slow030_v8.json; the
root is mesh_pipette.py's folder (--frames none builds it without meshing).

The display sequence (frames.json) plays display frames start..end at 30 fps;
here output frame k sits at display position start + k * speed, so the clip
plays `speed` times as fast as that stretch of the display. The display's
clock steps 1 to 4 source frames (1/30 s of the run each) per display frame,
in jumps; its step is smoothed over `--smooth` display frames (a Gaussian,
the total kept) so the slow motion ramps between speeds instead of jerking.

- the bodies: each display pose is a sample at its source time; a cubic
  spline through the positions and a rotation spline through the orientations
  give the pose at any source time.
- the water: the run's particles (run_pipette.py) keep their order once the
  aspiration is over (28.5 s), so each particle has a path through the saved
  source frames. It is interpolated per coordinate with a monotone cubic
  (PCHIP: C1, and between two samples each coordinate stays between their
  values, so no particle overshoots through a floor), and the interpolated
  particles are meshed as mesh_pipette.py meshes the saved ones.
- the water, --advect (what the pour needs): the film the jet spreads over
  the beaker's floor turns over within a frame (99 % of its particles leave
  it in two frames while it stays), so any path through a particle's own
  samples lifts it off the floor between them, and the floor looks dry. In
  place of the paths, the saved frames within 2.5 --water-smooth of an output
  frame are each carried to its time by their mean flow (velocity and
  acceleration averaged over about 2 mm, flow_job) and blended with Gaussian
  weights: every saved frame covers the floor, so the blend does, and what
  changes faster than the Gaussian (the run's frame-to-frame noise) averages
  out. Needs a run saved at every source frame (run_pipette.py --save all).
- --iso-smooth: the surface level fitted per frame jumps (0.24 to 0.37 from
  one frame to the next) and thin sheets flicker; the fitted levels are
  smoothed over the output frames instead. --wet: the run's walls hold the
  fluid about a cell off the glass; the surface is carried to the glass
  where water lies that close (wet_contact). --film: the film the jet first
  spreads over the beaker's floor is thinner than a particle (no surface
  level shows it, and the floor looks dry with the water beading on it); the
  water near the floor is laid on it as a film of its depth (floor_film).
  --smooth-particles: the particle centres of each saved frame are smoothed
  over about a cell before the blend (smooth_job), so the surface does not
  carry a bump for each particle; the water at the glass stays on it.
- --accel-limit: the jet meets the floor at about 1.4 m/s (5 cm per source
  frame) and its water turns aside within a frame. A later frame carried
  back by its mean flow does not climb the jet again, so the jet's foot lifts
  off the floor whenever the later frames weigh most (every third output
  frame); water accelerating past the limit (only there: 2 g is passed in
  the beaker during the first touchdown alone, free fall stays near 1 g) is
  carried proportionally less far.
- --settle-smooth narrows again before the beaker first moves after the pool
  settles (the tube knocks it as the hand withdraws), so the wide blend never
  mixes the still pool with the jolted one, and stays narrow after.
- --max-cells: past it a frame's grid coarsens (mesh_pipette.surface), and
  with it the blur; set above the sequence's largest grid, one pitch and one
  look hold throughout. --glass-on-collider: the beaker's glass and marks
  follow the run's collider (shells.npz) rather than the spline through the
  display's poses, which overshoots where the beaker is knocked and lands (up
  to 3.3 mm off the water's floor, into the table).

Writes <out>/timeline.json (per output frame: display position, source time,
nearest display frame, water file), <out>/poses.npz (object id -> (K, 4, 4)
world matrices), <out>/particles/KKKK.npy, and the surfaces into
<root>/pipette/replay/animation/o0024_<tag>/KKKK.npz.
"""
import argparse
import json
import os
from multiprocessing import Pool
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline, PchipInterpolator
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation, RotationSpline

from mesh_pipette import REPLAY, WATER_KEY, surface

MAX_CELLS = 40000000      # the surface grid's limit (--max-cells; set before the workers fork)


def pchip_slopes(t, X):
    """PCHIP (Fritsch-Carlson) slopes of samples X (n, ...) at times t (n,);
    the end slopes are the end secants (the ends are not evaluated)."""
    h = np.diff(t)
    shape = (-1,) + (1,) * (X.ndim - 1)
    delta = np.diff(X, axis=0) / h.reshape(shape)
    d = np.empty_like(X)
    d[0], d[-1] = delta[0], delta[-1]
    hk, hk1 = h[:-1].reshape(shape), h[1:].reshape(shape)
    mk, mk1 = delta[:-1], delta[1:]
    w1, w2 = 2 * hk1 + hk, hk1 + 2 * hk
    flat = (np.sign(mk) != np.sign(mk1)) | (mk == 0) | (mk1 == 0)
    with np.errstate(divide="ignore", invalid="ignore"):
        whmean = (w1 / mk + w2 / mk1) / (w1 + w2)
        d[1:-1] = np.where(flat, 0.0, 1.0 / whmean)
    return d


def hermite(t, X, D, tq):
    i = int(np.clip(np.searchsorted(t, tq, side="right") - 1, 0, len(t) - 2))
    h = t[i + 1] - t[i]
    u = (tq - t[i]) / h
    h00, h10, h01, h11 = 2 * u ** 3 - 3 * u ** 2 + 1, u ** 3 - 2 * u ** 2 + u, -2 * u ** 3 + 3 * u ** 2, u ** 3 - u ** 2
    return h00 * X[i] + h10 * h * D[i] + h01 * X[i + 1] + h11 * h * D[i + 1], i, u


def loess(tk, t, sigma, reach=3.5):
    """Weights c over the samples (indices sel) of a local quadratic fit in time with Gaussian
    weights of width sigma, evaluated at t: x(t) = sum c x[sel]. A quadratic is kept exactly,
    so a falling drop keeps its arc; what changes faster than sigma is averaged out."""
    sel = np.nonzero(np.abs(tk - t) <= reach * sigma)[0]
    dt = tk[sel] - t
    sw = np.exp(-0.25 * (dt / sigma) ** 2)            # the square root of the Gaussian weight
    c = np.linalg.pinv(np.vander(dt, 3, increasing=True) * sw[:, None])[0] * sw
    return sel, c


def cup_local(x, center, R):
    return (x - center) @ R


def clamp_cups(x, raw, cups, margin=3e-4):
    """Particles the smoothing carried into a cup's wall or floor (the tube, the beaker; their
    hollow is rho < r, z > 0 in the cup's frame) go back inside, if they were inside it at the
    nearest saved frame (`raw`). Returns how many moved."""
    moved = 0
    for (c, R, r, H, t), (c0, R0) in cups:
        q, q0 = cup_local(x, c, R), cup_local(raw, c0, R0)
        rho, rho0 = np.hypot(q[:, 0], q[:, 1]), np.hypot(q0[:, 0], q0[:, 1])
        was_in = (rho0 < r + 0.5e-3) & (q0[:, 2] > -0.5e-3) & (q0[:, 2] < H)
        out_r = was_in & (rho > r - margin) & (q[:, 2] < H)
        out_z = was_in & (q[:, 2] < margin)
        if not (out_r.any() or out_z.any()):
            continue
        s = np.where(out_r, (r - margin) / np.maximum(rho, 1e-12), 1.0)
        q[:, 0] *= s
        q[:, 1] *= s
        q[:, 2] = np.where(out_z, margin, q[:, 2])
        m = out_r | out_z
        x[m] = q[m] @ R.T + c
        moved += int(m.sum())
    return moved


def flow_job(job):
    """The mean flow at a saved frame f: each particle's velocity and acceleration (second-order
    differences over f-1, f, f+1, per source frame) averaged over its neighbourhood (cloud-in-cell
    on `cell`, a Gaussian of `blur` cells, mass-weighted), sampled back at the particles. Saved as
    (N, 6) float32: velocity (m/frame), acceleration (m/frame^2)."""
    from scipy.ndimage import gaussian_filter, map_coordinates
    run, f, fm, fp, dst, cell, blur = job
    ld = lambda g: np.load(Path(run) / "particles" / f"{g:04d}.npy").astype(np.float64)
    xm, x0, xp = ld(fm), ld(f), ld(fp)
    h0, h1 = f - fm, fp - f
    s0, s1 = (x0 - xm) / h0, (xp - x0) / h1
    vals = np.c_[np.ones(len(x0)), (s0 * h1 + s1 * h0) / (h0 + h1), 2 * (s1 - s0) / (h0 + h1)]
    lo = x0.min(0) - 6 * cell
    dims = np.ceil((x0.max(0) + 6 * cell - lo) / cell).astype(int) + 2
    c = (x0 - lo) / cell
    b = np.floor(c).astype(np.int64)
    fr = c - b
    size = int(np.prod(dims))
    G = np.zeros((7, size))
    for dx in (0, 1):
        for dy in (0, 1):
            for dz in (0, 1):
                w = (fr[:, 0] if dx else 1 - fr[:, 0]) * (fr[:, 1] if dy else 1 - fr[:, 1]) * \
                    (fr[:, 2] if dz else 1 - fr[:, 2])
                flat = np.ravel_multi_index((b[:, 0] + dx, b[:, 1] + dy, b[:, 2] + dz), dims)
                for ch in range(7):
                    G[ch] += np.bincount(flat, weights=w * vals[:, ch], minlength=size)
    s = np.empty((len(x0), 7))
    for ch in range(7):
        s[:, ch] = map_coordinates(gaussian_filter(G[ch].reshape(dims), blur, mode="constant"), c.T, order=1)
    np.save(dst, (s[:, 1:] / np.maximum(s[:, :1], 1e-12)).astype(np.float32))
    return f


def load_cloud(src, vp):
    """The particles of an output frame and their volumes: a saved cloud (a path), or (a dict)
    the saved frames near it, each carried to the frame's time by its mean flow (flow_job:
    x + v tau + a tau^2 / 2), put back in the cups if that carried it into a wall, and weighted."""
    if isinstance(src, str):
        x = np.load(src)
        return x, np.full(len(x), vp, np.float32)
    xs, vs = [], []
    alim = src.get("alim") or 0.0
    for f, w, tau, cups in src["keys"]:
        X = np.load(Path(src.get("particles") or Path(src["run"]) / "particles") / f"{f:04d}.npy").astype(np.float64)
        F = np.load(Path(src["flow"]) / f"{f:04d}.npy").astype(np.float64)
        tau_ = np.full(len(X), tau)
        if alim > 0:
            # where the jet meets the floor its water stops and turns aside within a frame (the mean flow's
            # acceleration there is many g): carried back, a later frame's turned water would not climb the
            # jet again (the jet's foot lifts off the floor), carried on, an earlier frame's would be flung;
            # water accelerating past `alim` is carried that much less far
            tau_ *= np.minimum(1.0, alim / np.maximum(np.linalg.norm(F[:, 3:], axis=1), 1e-12))
        x = X + F[:, :3] * tau_[:, None] + 0.5 * F[:, 3:] * (tau_ * tau_)[:, None]
        clamp_cups(x, X, cups)
        xs.append(x.astype(np.float32))
        vs.append(np.full(len(x), w * vp, np.float32))
    return np.concatenate(xs), np.concatenate(vs)


def smooth_job(job):
    """A saved frame's particles with their centres smoothed (Yu & Turk 2013, eq. 6):
    x <- (1 - lam) x + lam (weighted mean of the particles within h, weights 1 - (r / h)^3). The
    run resolves nothing finer than its 1.25 mm cells, but a surface over its particles, 0.625 mm
    apart and disordered, carries a bump for each one at the surface (the settled pool reads as
    pebbled); smoothing the centres over about a cell takes those out. Next to a cup's glass the
    part of a particle's move away from the glass is dropped (fading out over h), so the water
    stays against it and its meniscus is not pulled down into the pool."""
    from scipy.spatial import cKDTree
    run, f, dst, h, lam, cups = job
    X = np.load(Path(run) / "particles" / f"{f:04d}.npy").astype(np.float64)
    t = cKDTree(X)
    M = t.sparse_distance_matrix(t, h, output_type="coo_matrix")
    w = 1.0 - (M.data / h) ** 3
    den = 1.0 + np.bincount(M.row, weights=w, minlength=len(X))
    num = X.copy()
    for a_ in range(3):
        num[:, a_] += np.bincount(M.row, weights=w * X[M.col, a_], minlength=len(X))
    D = lam * (num / den[:, None] - X)
    for c, R, r, H in cups:
        q, dq = (X - c) @ R, D @ R
        rho = np.hypot(q[:, 0], q[:, 1])
        inside = (rho < r) & (q[:, 2] > -1e-3) & (q[:, 2] < H)
        er = np.c_[q[:, 0], q[:, 1], np.zeros(len(q))] / np.maximum(rho, 1e-12)[:, None]
        fade_s = np.clip(1.0 - (r - rho) / h, 0.0, 1.0) * inside
        fade_f = np.clip(1.0 - q[:, 2] / h, 0.0, 1.0) * inside
        toward = np.einsum("ij,ij->i", dq, er)                        # > 0: toward the side wall
        dq -= er * (np.minimum(toward, 0.0) * fade_s)[:, None]
        dq[:, 2] -= np.maximum(dq[:, 2], 0.0) * fade_f                 # up, off the floor
        D = dq @ R.T
    np.save(dst, (X + D).astype(np.float32))
    return f


def match_iso(job):
    src, dst, vp, pitch, sigma, iso = job[:6]
    x, vol = load_cloud(src, vp)
    return surface(x, vol, pitch, sigma, max_cells=MAX_CELLS)[5]


def wet_contact(field, lo, pitch, cups, gap, into):
    """Water against a cup's glass, not over a film of air. The run's walls stop the fluid at the
    grid nodes within 1.5 cells of a face, so its particles stand about a cell (`gap`) off the
    glass and the surface would float there. In a band from `gap` inside the hollow to `into`
    inside the wall the field takes the value it has `gap` inside, along the face's normal, and
    deeper in the wall it is zero: where water lies at the wall the surface now meets the glass
    (and ends `into` inside it, hidden), and where none does nothing changes."""
    from scipy.ndimage import map_coordinates
    src = field
    field = field.copy()
    shape = np.array(field.shape)
    for c, R, r, H in cups:
        corners = np.array([[sx * (r + gap + into), sy * (r + gap + into), sz]
                            for sx in (-1, 1) for sy in (-1, 1) for sz in (-gap - into, H)]) @ R.T + c
        i0 = np.clip(np.floor((corners.min(0) - lo) / pitch).astype(int), 0, shape - 1)
        i1 = np.clip(np.ceil((corners.max(0) - lo) / pitch).astype(int) + 1, 0, shape)
        if np.any(i1 <= i0):
            continue
        g = np.stack(np.meshgrid(*[np.arange(a_, b_) for a_, b_ in zip(i0, i1)], indexing="ij"), -1)
        p = g.reshape(-1, 3) * pitch + lo
        q = (p - c) @ R
        rho = np.hypot(q[:, 0], q[:, 1])
        dr, dz = rho - r, -q[:, 2]
        s = np.maximum(dr, dz)                       # the hollow's signed distance (> 0 in the glass)
        band = (s > -gap) & (s < into) & (q[:, 2] < H) & (dr < into)
        deep = (s >= into) & (q[:, 2] < H) & (dr < gap + into) & (dz < gap + into)
        idx = tuple(g.reshape(-1, 3)[deep].T)
        field[idx] = 0.0
        qb, sb, rb = q[band], s[band], np.maximum(rho[band], 1e-9)
        radial = dr[band] >= dz[band]
        n = np.where(radial[:, None], np.c_[qb[:, 0] / rb, qb[:, 1] / rb, np.zeros(len(qb))],
                     np.array([0.0, 0.0, -1.0]))
        qs = qb - n * (sb + gap)[:, None]
        coords = ((qs @ R.T + c - lo) / pitch).T
        val = map_coordinates(src, coords, order=1, mode="constant").astype(field.dtype)
        idx = tuple(g.reshape(-1, 3)[band].T)
        field[idx] = np.maximum(field[idx], val)
    return field


def floor_film(field, src, lo, pitch, cup, iso, band, into, blur, h0=5e-5):
    """The film over a cup's floor. Where the jet first spreads over the beaker's floor the run
    leaves less than a particle's layer there (a median of 0.25 to 0.5 mm of water per column,
    the particles 0.625 mm apart), and no level that keeps the rest of the water shows it: the
    floor looks dry and what is left on it beads. Per column of the floor, the water within
    `band` of it (the blurred field `src` summed along the cup's axis, then a Gaussian of `blur`
    over the floor) is laid on the glass as a film of that depth (less `h0`): the field rises to
    cross `iso` at the film's top and keeps that down to `into` inside the glass, where
    wet_contact ends it. Only the field below `iso` rises: where water already is (the pool,
    deeper than the film) nothing changes."""
    from scipy.ndimage import gaussian_filter, map_coordinates
    c, R, r, H = cup
    n = int(np.ceil((r + into) / pitch)) + 1
    u = np.arange(-n, n + 1) * pitch
    zs = np.arange(-band, band + 0.5 * pitch, pitch)
    q = np.stack(np.meshgrid(u, u, zs, indexing="ij"), -1).reshape(-1, 3)
    col = map_coordinates(src, ((q @ R.T + c - lo) / pitch).T, order=1, mode="constant")
    col = col.reshape(len(u), len(u), len(zs)).sum(-1) * pitch
    if blur > 0:
        col = gaussian_filter(col, blur / pitch, mode="constant")
    depth = np.maximum(col - h0, 0.0)
    shape = np.array(field.shape)
    corners = np.array([[sx * (r + into), sy * (r + into), sz] for sx in (-1, 1) for sy in (-1, 1)
                        for sz in (-into, band + pitch)]) @ R.T + c
    i0 = np.clip(np.floor((corners.min(0) - lo) / pitch).astype(int), 0, shape - 1)
    i1 = np.clip(np.ceil((corners.max(0) - lo) / pitch).astype(int) + 1, 0, shape)
    if np.any(i1 <= i0):
        return field
    g = np.stack(np.meshgrid(*[np.arange(a_, b_) for a_, b_ in zip(i0, i1)], indexing="ij"), -1).reshape(-1, 3)
    p = (g * pitch + lo - c) @ R
    m = (np.hypot(p[:, 0], p[:, 1]) < r + into) & (p[:, 2] >= -into) & (p[:, 2] <= band + pitch)
    g, p = g[m], p[m]
    t = map_coordinates(depth, ((p[:, :2] + n * pitch) / pitch).T, order=1, mode="constant")
    m = t > 0
    val = (iso * np.clip(1.0 + (t[m] - p[m, 2]) / pitch, 0.0, 2.0)).astype(field.dtype)
    idx = tuple(g[m].T)
    field = field.copy()
    cur = field[idx]
    field[idx] = np.where(cur < iso, np.maximum(cur, val), cur)   # where water already is, as it was
    return field


def work(job):
    src, dst, vp, pitch, sigma, iso = job[:6]
    wet = job[6] if len(job) > 6 else None
    fix = None
    if wet is not None:
        cups, gap, into = wet[:3]
        film = wet[3] if len(wet) > 3 else None

        def fix(fld, lo, pt):
            out_ = wet_contact(fld, lo, pt, cups, gap, into)
            if film is not None:
                band, blur, which = film
                out_ = floor_film(out_, fld, lo, pt, cups[which], iso, band, into, blur)
            return out_
    x, vol = load_cloud(src, vp)
    v, f, n, mv, dv, iso, pitch, err = surface(x, vol, pitch, sigma, iso, fix, max_cells=MAX_CELLS)
    f = f[:, ::-1]                       # outward faces, as in mesh_pipette.work
    np.savez(dst, v=v.astype(np.float32), f=f.astype(np.int32), n=n.astype(np.float32),
             uv=np.zeros((0, 2), np.float32))
    rep = dict(file=Path(dst).name, particles=len(x), particle_volume_ml=float(vol.sum()) * 1e6, iso=iso,
               mesh_volume_ml=mv * 1e6, relative_error=err, vertices=len(v), faces=len(f), pitch_m=pitch)
    Path(dst).with_suffix(".json").write_text(json.dumps(rep))
    return rep


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", help="run_pipette.py output folder")
    ap.add_argument("--root", required=True, help="the folder mesh_pipette.py built (the surfaces go in it)")
    ap.add_argument("--out", required=True)
    ap.add_argument("--start", type=int, default=726, help="first display frame")
    ap.add_argument("--end", type=int, default=840, help="last display frame")
    ap.add_argument("--speed", type=float, default=0.3, help="playback speed relative to the display")
    ap.add_argument("--smooth", type=float, default=4.0, help="Gaussian on the display clock's step (display frames)")
    ap.add_argument("--pitch", type=float, default=0.0005)
    ap.add_argument("--sigma", type=float, default=2.0)
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--margin", type=int, default=6, help="display frames of samples beyond each end")
    ap.add_argument("--water-smooth", type=float, default=0.0,
                    help="0: PCHIP through the saved frames; > 0: a local quadratic fit in time with "
                         "Gaussian weights this wide (source frames), the run's frame-to-frame noise averaged out")
    ap.add_argument("--iso-smooth", type=float, default=0.0,
                    help="0: each surface's level fitted to its volume; > 0: those levels smoothed over this "
                         "many output frames (a Gaussian) and used as given, so thin sheets do not flicker")
    ap.add_argument("--only", default=None, help="output frames a:b (inclusive) to build; default all")
    ap.add_argument("--advect", action="store_true",
                    help="in place of each particle's own path: the saved frames within 2.5 --water-smooth of an "
                         "output frame, each carried to its time by the mean flow and blended with Gaussian weights "
                         "(the floor's film, whose particles turn over within a frame, stays on the floor)")
    ap.add_argument("--flow-cell", type=float, default=0.00125, help="grid of the mean flow (m)")
    ap.add_argument("--flow-blur", type=float, default=1.5, help="Gaussian of the mean flow (cells)")
    ap.add_argument("--wet", default=None,
                    help="GAP,INTO (mm): the surface meets the tube's and the beaker's glass where water lies within "
                         "GAP of it, and ends INTO inside it (wet_contact; needs --iso-smooth)")
    ap.add_argument("--film", default=None,
                    help="BAND,BLUR (mm): the water within BAND of the beaker's floor, per column (a Gaussian of "
                         "BLUR over the floor), lies on it as a film of that depth (floor_film; needs --wet)")
    ap.add_argument("--smooth-particles", type=float, default=0.0,
                    help="H (mm; 0: off): with --advect, the saved frames' particle centres smoothed over H "
                         "first (smooth_job), the glass's water kept on it")
    ap.add_argument("--smooth-lambda", type=float, default=0.9)
    ap.add_argument("--settle-smooth", default=None,
                    help="SIGMA,FROM,TO: with --advect, the blend's width ramps from --water-smooth at source frame "
                         "FROM to SIGMA at TO (the settled pool, whose surface carries the run's grid-scale noise)")
    ap.add_argument("--accel-limit", type=float, default=0.0,
                    help="G (0: off): with --advect, water whose mean flow accelerates past G times gravity (a jet "
                         "stopped by the floor) is carried G/|a| as far; its frames, carried a whole frame, would "
                         "lift the jet's foot off the floor every third output frame")
    ap.add_argument("--max-cells", type=float, default=40e6,
                    help="the surface grid's cell limit; past it a frame's pitch coarsens (and its blur widens), "
                         "so a sequence that keeps one look sets it above its largest grid")
    ap.add_argument("--glass-on-collider", action="store_true",
                    help="the beaker's glass where the run's collider had it (shells.npz, as the water saw it), in "
                         "place of the spline through the display's samples, which overshoots where the beaker is "
                         "knocked and lands")
    a = ap.parse_args()
    global MAX_CELLS
    MAX_CELLS = int(a.max_cells)

    run, out = Path(a.run), Path(a.out)
    (out / "particles").mkdir(parents=True, exist_ok=True)
    tag = out.name
    wdir = Path(a.root) / "pipette" / "replay" / "animation" / f"o0024_{tag}"
    wdir.mkdir(parents=True, exist_ok=True)
    frames = json.loads((REPLAY / "frames.json").read_text())
    objects = json.loads((REPLAY / "objects.json").read_text())
    src_of = np.array([f["source_frame"] for f in frames], np.float64)

    # ---- the clock: output frame -> display position -> smoothed source time
    n_out = int(round((a.end - a.start) / a.speed)) + 1
    d_out = np.minimum(a.start + a.speed * np.arange(n_out), a.end)
    D = np.arange(a.start, a.end + 1)
    step = np.diff(src_of[D])
    sm = gaussian_filter1d(step, a.smooth, mode="nearest") if a.smooth > 0 else step.copy()
    sm *= step.sum() / sm.sum()
    S = src_of[a.start] + np.r_[0.0, np.cumsum(sm)]
    s_out = PchipInterpolator(D, S)(d_out)
    rate = np.gradient(s_out)                       # source frames per output frame = x real time
    near = np.clip(np.rint(d_out).astype(int), a.start, a.end)

    # ---- the bodies: splines through the display samples, in source time
    K = np.arange(a.start - a.margin, a.end + a.margin + 1)
    tk = src_of[K]
    if np.any(np.diff(tk) <= 0):
        raise RuntimeError("the display's source frames must increase over the samples")
    poses = {}
    for o in objects:
        if not set(K.tolist()) <= set(o["present_frames"]):
            continue
        P = np.load(REPLAY / o["pose_file"])[K].astype(np.float64)
        U, _, Vt = np.linalg.svd(P[:, :3, :3])
        R = U @ Vt                                   # the scale is 1 to 1e-6 (checked); keep the rotation
        if np.ptp(P, axis=0).max() < 1e-9:
            M = np.repeat(P[:1], n_out, 0)
        else:
            M = np.zeros((n_out, 4, 4))
            M[:, 3, 3] = 1
            M[:, :3, 3] = CubicSpline(tk, P[:, :3, 3], axis=0)(s_out)
            M[:, :3, :3] = RotationSpline(tk, Rotation.from_matrix(R))(s_out).as_matrix()
        poses[o["id"]] = M.astype(np.float32)
    np.savez(out / "poses.npz", **poses)

    # ---- the water: each particle's path through the saved source frames
    # every saved source frame over the samples' span (a run saved with --save all has them all)
    saved = sorted(int(p.stem) for p in (run / "particles").glob("*.npy"))
    tw = np.array([f for f in saved if tk[0] <= f <= tk[-1]], np.float64)
    if len({np.load(run / "particles" / f"{int(f):04d}.npy", mmap_mode="r").shape for f in tw}) != 1:
        raise RuntimeError("the particle count changes over the stretch (aspiration?): no paths")
    X = None if a.advect else np.stack([np.load(run / "particles" / f"{int(f):04d}.npy").astype(np.float64)
                                        for f in tw])
    tk_bodies, tk = tk, tw
    Dx = pchip_slopes(tk, X) if a.water_smooth <= 0 else None
    vp = json.loads((run / "run.json").read_text())["spacing"] ** 3
    # the cups as the run's colliders saw them (shells.npz: poses at the saved frames)
    sh = np.load(run / "shells.npz")
    rj = json.loads((run / "run.json").read_text())
    cup_dims = {"large_tube": (rj["tube"]["r"], rj["tube"]["H"]), "beaker": (rj["beaker"]["r"], rj["beaker"]["H"])}
    names = [str(n_) for n_ in sh["names"]]
    sh_t = sh["frames"].astype(np.float64)

    def cup_pose(j, t):
        P = sh["poses"][:, j]
        i = int(np.clip(np.searchsorted(sh_t, t, side="right") - 1, 0, len(sh_t) - 2))
        w = (t - sh_t[i]) / (sh_t[i + 1] - sh_t[i])
        c = (1 - w) * P[i, :3] + w * P[i + 1, :3]
        Rs = Rotation.from_matrix(np.stack([P[i, 3:].reshape(3, 3), P[i + 1, 3:].reshape(3, 3)]))
        R = Rotation.from_rotvec(w * (Rs[1] * Rs[0].inv()).as_rotvec()) * Rs[0]
        return c, R.as_matrix()

    lo_k, hi_k = (0, n_out - 1) if a.only is None else map(int, a.only.split(":"))
    pad = int(np.ceil(2 * a.iso_smooth))
    need = range(max(0, lo_k - pad), min(n_out - 1, hi_k + pad) + 1)
    rows, files, wet, flows = [], {}, {}, set()
    if a.smooth_particles > 0 and not a.advect:
        raise SystemExit("--smooth-particles works on the saved frames --advect blends")
    if a.advect and a.water_smooth <= 0:
        raise SystemExit("--advect needs --water-smooth (the Gaussian over the saved frames)")
    if a.wet and a.iso_smooth <= 0:
        raise SystemExit("--wet needs --iso-smooth (the levels are fitted without it)")
    if a.film and not a.wet:
        raise SystemExit("--film needs --wet (the film ends inside the glass as the wet band does)")
    film = None
    if a.film:
        band_, blur_ = (float(v_) * 1e-3 for v_ in a.film.split(","))
        film = (band_, blur_, list(cup_dims).index("beaker"))
    t_move = None
    if a.settle_smooth:
        # the first saved frame after the pool settles at which the beaker moves (knocked by the tube): the
        # wide blend would mix the pool from before the jolt with the pool sloshing after it
        f1_ = float(a.settle_smooth.split(",")[2])
        c0, R0 = cup_pose(names.index("beaker"), f1_)
        for f_ in tk[tk >= f1_]:
            c_, R_ = cup_pose(names.index("beaker"), float(f_))
            ang = np.degrees(Rotation.from_matrix(R_ @ R0.T).magnitude())
            if np.linalg.norm(c_ - c0) > 2e-5 or ang > 0.05:
                t_move = float(f_) - 1.0
                break
    for k in range(n_out):
        i = int(np.clip(np.searchsorted(tk, s_out[k], side="right") - 1, 0, len(tk) - 2))
        name = f"animation/o0024_{tag}/{k:04d}.npz"
        rows.append(dict(k=k, display=float(d_out[k]), source=float(s_out[k]), time_s=float(s_out[k]) / 30.0,
                         x_real_time=float(rate[k]), nearest_display=int(near[k]), water=name,
                         between_source=[int(tk[i]), int(tk[i + 1])]))
        cb, Rb = cup_pose(names.index("beaker"), s_out[k])           # the run's frame (the renderer's --wet-glass)
        Mb = np.eye(4)
        Mb[:3, :3], Mb[:3, 3] = Rb, cb
        rows[-1].update(beaker_frame=Mb.tolist())
        if k not in need:
            continue
        name_dst = str(Path(a.root) / "pipette" / "replay" / name)
        if a.wet:
            gap, into = (float(v_) * 1e-3 for v_ in a.wet.split(","))
            wet[k] = ([(*cup_pose(names.index(nm), s_out[k]), r_, H_) for nm, (r_, H_) in cup_dims.items()],
                      gap, into, film)
        if a.advect:
            t = s_out[k]
            sig = a.water_smooth
            if a.settle_smooth:
                # the settled pool: the run's grid-scale noise (FLIP transfers) keeps a still pool's surface
                # rippled by about a fifth of a cell; it changes from frame to frame, so a wider blend there
                # averages it out (the pour's own motion keeps the narrow one)
                s_late, f0, f1 = (float(v_) for v_ in a.settle_smooth.split(","))
                sig = sig + (s_late - sig) * float(np.clip((t - f0) / (f1 - f0), 0.0, 1.0))
                if t_move is not None:
                    # narrowed so the blend never reaches the beaker's jolt, and narrow from then on (the pool
                    # sloshes to the end)
                    sig = min(sig, max(a.water_smooth, (t_move - t) / 2.5))
            sel = np.nonzero(np.abs(tk - t) <= 2.5 * sig)[0]
            sel = np.union1d(sel, [i, i + 1])                # always the two around it
            w = np.exp(-0.5 * ((tk[sel] - t) / sig) ** 2)
            w /= w.sum()
            keys = []
            for j_, w_ in zip(sel, w):
                f = int(tk[j_])
                cups = [((*cup_pose(names.index(nm), t), r_, H_, 0.0), cup_pose(names.index(nm), float(f)))
                        for nm, (r_, H_) in cup_dims.items()]
                # carried by its mean flow at most as far as the narrow blend reaches: the wider settled-pool
                # blend averages its far frames where they are (extrapolating a near-still pool's noisy flow
                # over a third of a second only drifts and smears them)
                tau = float(np.clip(t - f, -2.5 * a.water_smooth, 2.5 * a.water_smooth))
                keys.append((f, float(w_), tau, cups))
                flows.add(f)
            files[k] = (dict(run=str(run), flow=str(out / "flow"), keys=keys, alim=a.accel_limit * 9.81 / 900.0,
                             particles=str(out / "smooth") if a.smooth_particles > 0 else None), name_dst)
            rows[-1].update(keys=[[kk[0], round(kk[1], 4)] for kk in keys])
            continue
        if a.water_smooth > 0:
            sel, c = loess(tk, s_out[k], a.water_smooth)
            x = np.tensordot(c, X[sel], axes=1)
            jn = int(np.argmin(np.abs(tk - s_out[k])))
            cups = []
            for nm, (r_, H_) in cup_dims.items():
                j = names.index(nm)
                cups.append(((*cup_pose(j, s_out[k]), r_, H_, 0.0), cup_pose(j, tk[jn])))
            moved = clamp_cups(x, X[jn], cups)
            rows[-1].update(samples=[int(tk[sel[0]]), int(tk[sel[-1]])], clamped=moved)
        else:
            x, i, u = hermite(tk, X, Dx, s_out[k])
            rows[-1].update(u=float(u))
        src = out / "particles" / f"{k:04d}.npy"
        np.save(src, x.astype(np.float32))
        files[k] = (str(src), name_dst)
    if a.glass_on_collider:
        # the beaker's glass and marks as the run's collider moved (linear between its saved frames, as the
        # water saw it): the display's spline through the same samples overshoots where the beaker is knocked
        # and lands (into the table, millimetres off the water's floor); each part keeps its offset from the
        # cup frame where the two agree (the beaker at rest)
        wat = next(o["id"] for o in objects if o["capture_key"] == WATER_KEY)
        cup = poses[wat].astype(np.float64) @ np.array([r["beaker_frame"] for r in rows])
        glass = [o["id"] for o in objects if o["name"].startswith("BOMEX250") and o["id"] in poses]
        off = np.linalg.inv(cup) @ poses[glass[0]].astype(np.float64)
        k0 = int(np.argmin(np.abs(off - np.median(off, axis=0)).sum(axis=(1, 2))))
        for id_ in glass:
            poses[id_] = (cup @ (np.linalg.inv(cup[k0]) @ poses[id_][k0].astype(np.float64))).astype(np.float32)
        np.savez(out / "poses.npz", **poses)
        print(f"[slowmo] {len(glass)} glass parts on the run's beaker collider (offsets from output frame {k0}); "
              f"the spline was up to {1e3 * np.abs(off[:, :3, 3] - off[k0, :3, 3]).max():.2f} mm off it", flush=True)
    print(f"[slowmo] {n_out} frames ({n_out / 30:.2f} s at 30 fps), source {s_out[0]:.1f}..{s_out[-1]:.1f}, "
          f"x real time {rate.min():.2f}..{rate.max():.2f}; {len(poses)} body tracks; building {lo_k}..{hi_k}"
          + (f", water smoothed over {a.water_smooth} source frames, "
             f"{sum(r.get('clamped', 0) for r in rows)} particle-frames put back in a cup" if a.water_smooth > 0 else ""),
          flush=True)

    os.environ.setdefault("OMP_NUM_THREADS", "1")
    iso = {k: None for k in files}
    with Pool(a.jobs) as pool:
        if flows:
            (out / "flow").mkdir(exist_ok=True)
            fj = []
            for f in sorted(flows):
                if (out / "flow" / f"{f:04d}.npy").exists():
                    continue
                j_ = int(np.searchsorted(saved, f))
                fj.append((str(run), f, saved[max(j_ - 1, 0)], saved[min(j_ + 1, len(saved) - 1)],
                           str(out / "flow" / f"{f:04d}.npy"), a.flow_cell, a.flow_blur))
            pool.map(flow_job, fj)
            print(f"[slowmo] mean flow at {len(flows)} saved frames ({len(fj)} new)", flush=True)
            if a.smooth_particles > 0:
                (out / "smooth").mkdir(exist_ok=True)
                sj = [(str(run), f, str(out / "smooth" / f"{f:04d}.npy"), a.smooth_particles * 1e-3, a.smooth_lambda,
                       [(*cup_pose(names.index(nm), float(f)), r_, H_) for nm, (r_, H_) in cup_dims.items()])
                      for f in sorted(flows) if not (out / "smooth" / f"{f:04d}.npy").exists()]
                pool.map(smooth_job, sj)
                print(f"[slowmo] particle centres smoothed over {a.smooth_particles} mm at {len(flows)} saved frames "
                      f"({len(sj)} new)", flush=True)
        if a.iso_smooth > 0:
            ks = sorted(files)
            fit = pool.map(match_iso, [(*files[k], vp, a.pitch, a.sigma, None) for k in ks])
            curve = gaussian_filter1d(np.array(fit), a.iso_smooth, mode="nearest")
            iso = dict(zip(ks, curve.tolist()))
            for k, f_, c_ in zip(ks, fit, curve):
                rows[k].update(iso_fit=float(f_), iso=float(c_))
            print(f"[slowmo] levels fitted {min(fit):.3f}..{max(fit):.3f}, smoothed {curve.min():.3f}..{curve.max():.3f}",
                  flush=True)
        (out / "timeline.json").write_text(json.dumps(dict(
            start=a.start, end=a.end, speed=a.speed, smooth=a.smooth, water_smooth=a.water_smooth,
            iso_smooth=a.iso_smooth, wet=a.wet, film=a.film, smooth_particles=a.smooth_particles,
            smooth_lambda=a.smooth_lambda, settle_smooth=a.settle_smooth, settle_until=t_move,
            accel_limit=a.accel_limit, sigma=a.sigma, pitch=a.pitch, max_cells=a.max_cells,
            glass_on_collider=a.glass_on_collider, built=[lo_k, hi_k], fps=30, frames=rows,
            note="output frame k: display position start + k*speed; source = the run's 30 Hz frame (fractional)"),
            indent=1))
        jobs = [(*files[k], vp, a.pitch, a.sigma, iso[k], wet.get(k)) for k in range(lo_k, hi_k + 1)]
        reps = []
        for c, r in enumerate(pool.imap_unordered(work, jobs)):
            reps.append(r)
            if c % 50 == 0:
                print(f"[slowmo] mesh {c + 1}/{n_out} {r['file']}: {r['mesh_volume_ml']:.2f} / "
                      f"{r['particle_volume_ml']:.2f} mL", flush=True)
    errs = np.array([r["relative_error"] for r in reps])
    print(f"[slowmo] done: {len(reps)} surfaces, volume error max {100 * errs.max():.2f} %, mean {100 * errs.mean():.2f} %")


if __name__ == "__main__":
    main()
