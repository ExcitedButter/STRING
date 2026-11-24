#!/usr/bin/env python
"""Binaural sound of the acc_* runs at the robot's head, and the labels.   accident_sound.py [NAME ...]

Per block: impacts from the saved positions (impulse J = m (dv - g dt) of its centre of mass, above a running median, merged over
neighbouring steps, only after its release), each a half-sine force pulse driving the table top's modal bank plus the wooden
block's own clack (assumed mode values, as in tabledrop/drop_sound.py), rendered at the impact point for a rigid spherical head
(Woodworth delay + Brown & Duda head shadow, 1 / r, r / c; no pinna, no room, no shadowing by the clutter).
The three blocks are identical and fall the same height: only where (and when) the sound comes from tells them apart.
Written: out/NAME.wav (stereo, channel 0 = left ear), out/labels.json (order, each accident's time, place, azimuth clockwise
from straight ahead, arrival-time difference; the answer = the place of the latest one; whether any accident was inside the
narrow camera view)."""
import argparse, glob, json, os, sys, wave
import numpy as np
from scipy.signal import lfilter
HERE = os.path.dirname(os.path.abspath(__file__)); FEM = "/home/ubuntu/String_World/String_World_Solver/FEM"
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "basketball"))
from dribble_sound import ear_filter, resonator
BANKS = {"table": dict(f=[210, 330, 470, 650, 900, 1250, 1750, 2400], zeta=0.035), "block": dict(f=[2600, 4300, 6200], zeta=0.025)}


def template(kind, tau, fs, n):
    npulse = max(2, int(round(tau * fs))); x = np.zeros(n); x[:npulse] = np.sin(np.pi * (np.arange(npulse) + 0.5) / npulse); x[:npulse] /= x[:npulse].sum() / fs
    b = BANKS[kind]; return sum(resonator(x, f, b["zeta"], fs) * (2 * np.pi * f) / (1 + i * 0.35) for i, f in enumerate(b["f"]))


def one(name, a):
    c = json.load(open(f"{HERE}/configs/{name}.json")); S = c["_scene"]; dt = c["simulation"]["dt"]; n = c["simulation"]["frames"]; fs = a.fs
    m = np.load(S["block_mass_file"]); nb = len(m); M = m.sum(); head = np.array(S["head"]); T = S["table"]
    Xall = np.array([np.load(f"{FEM}/output/output/{name}/x_{k}.npy")[: 3 * nb] for k in range(n + 1)]).astype(np.float64)
    ns = int(round(n * dt * fs)); y = np.zeros((2, ns)); nt = int(0.5 * fs); tpl = {k: template(k, a.tau, fs, nt) for k in BANKS}; ref = np.abs(tpl["table"]).max()
    for k in tpl: tpl[k] *= ref / np.abs(tpl[k]).max()
    cam = S["cameras"]["narrow"]; cp = np.array(cam["pos"]); fwd = np.array(cam["target"]) - cp; fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, [0, 0, 1.0]); right /= np.linalg.norm(right); up = np.cross(right, fwd); th = np.tan(np.deg2rad(cam["fov_deg"]) / 2)
    def in_narrow(P):
        q = P - cp; z = q @ fwd; return bool(((z > 0.05) & (np.abs(q @ up) < z * th * 1.03) & (np.abs(q @ right) < z * th * cam["aspect"] * 1.03)).any())
    acc = []
    for bi, body in enumerate(S["bodies"]):
        key = body[6:]; E = S["events"][key]; X = Xall[:, bi * nb:(bi + 1) * nb]; com = (X * m[None, :, None]).sum(1) / M; low = X[np.arange(n + 1), X[:, :, 2].argmin(1)]
        v = np.diff(com, axis=0) / dt; J = M * (np.diff(v, axis=0) - np.array([0, 0, -9.81]) * dt)
        w = 7; pad = np.pad(J, ((w, w), (0, 0)), mode="edge"); base = np.median(np.stack([pad[i: i + len(J)] for i in range(2 * w + 1)]), axis=0)
        mag = np.linalg.norm(J - base, axis=1); rel = int(E["release_s"] / dt) + 4; ev = []
        for k in np.nonzero(mag > M * a.v_thresh)[0]:
            s = k + 2
            if s < rel: continue
            if ev and (s - ev[-1]["s_last"]) * dt <= a.merge:
                e = ev[-1]; e["J"] += float(mag[k]); e["s_last"] = s
                if mag[k] > e["Jpk"]: e["Jpk"] = float(mag[k]); e["t"] = (s - 0.5) * dt; e["p"] = low[s].tolist()
            else: ev.append(dict(t=(s - 0.5) * dt, J=float(mag[k]), Jpk=float(mag[k]), s_last=s, p=low[s].tolist()))
        itd = []
        for e in ev:
            src = e["J"] * (tpl["table"] + a.w_block * tpl["block"]); vv = np.array(e["p"]) - head; r = float(np.linalg.norm(vv)); u = vv / r; dl = {}; i0 = int(round(e["t"] * fs))
            for ci, (en, ear) in enumerate((("L", np.array([-1.0, 0, 0])), ("R", np.array([1.0, 0, 0])))):
                seg, dl[en] = ear_filter(np.concatenate([src, np.zeros(fs // 20)]), u, r, ear, fs); k1 = min(ns, i0 + len(seg)); y[ci, i0:k1] += seg[: k1 - i0]
            itd.append((dl["L"] - dl["R"]) * 1000)
        rest = com[-1]; i0, i1 = int(E["slide_start_s"] / dt), min(n, int((ev[-1]["t"] if ev else E["release_s"]) / dt) + 400)
        acc.append(dict(place=key, release_s=round(E["release_s"], 3), first_impact_s=round(ev[0]["t"], 3) if ev else None, n_impacts=len(ev),
                        impulse_mNs=round(sum(e["J"] for e in ev) * 1000, 1), rest_xy=[round(float(rest[0]), 3), round(float(rest[1]), 3)],
                        azimuth_deg=round(float(np.rad2deg(np.arctan2(rest[0], rest[1])) % 360), 1), distance_m=round(float(np.hypot(rest[0], rest[1])), 2),
                        itd_ms_right_ear_leads=round(float(np.mean(itd)), 3) if itd else None,
                        seen_in_narrow_view=any(in_narrow(X[k]) for k in range(i0, i1, 20))))
    acc.sort(key=lambda q: q["release_s"])
    return y, dict(file=f"{name}.wav", video=f"{name}_front.mp4", verify_video=f"{name}_verify.mp4", order=[q["place"] for q in acc], answer_latest=acc[-1]["place"],
                   narrow_view_s=[S["t_before"], S["t_after"]], any_accident_seen_in_narrow_view=any(q["seen_in_narrow_view"] for q in acc), accidents=acc)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("names", nargs="*"); ap.add_argument("--fs", type=int, default=48000); ap.add_argument("--tau", type=float, default=4e-4)
    ap.add_argument("--v-thresh", type=float, default=0.03); ap.add_argument("--merge", type=float, default=0.003); ap.add_argument("--w-block", type=float, default=0.6)
    ap.add_argument("--peak-db", type=float, default=-3.0); ap.add_argument("--noise-db", type=float, default=-60.0)
    a = ap.parse_args(); names = a.names or sorted(os.path.basename(f)[:-5] for f in glob.glob(f"{HERE}/configs/acc_*.json"))
    res = {nm: one(nm, a) for nm in names}; gain = 10 ** (a.peak_db / 20) / max(np.abs(y).max() for y, _ in res.values())
    for nm, (y, lab) in res.items():
        nz = lfilter([0.05], [1, -0.95], np.random.default_rng(1234).standard_normal(y.shape), axis=1); x = y * gain + nz / nz.std() * 10 ** (a.noise_db / 20)
        with wave.open(f"{HERE}/out/{nm}.wav", "wb") as w:
            w.setnchannels(2); w.setsampwidth(2); w.setframerate(a.fs); w.writeframes((np.clip(x, -1, 1).T * 32767).astype("<i2").tobytes())
        print(nm, "| latest:", lab["answer_latest"], "|", " -> ".join("%s@%.2fs(az%.0f, ITD%+.2f ms, %d impacts, %.0f mNs)" % (q["place"], q["first_impact_s"], q["azimuth_deg"], q["itd_ms_right_ear_leads"], q["n_impacts"], q["impulse_mNs"]) for q in lab["accidents"]),
              "| seen in narrow view:", lab["any_accident_seen_in_narrow_view"])
    json.dump(dict(convention="robot at the origin facing +y; azimuth clockwise from straight ahead seen from above (90 = right, 270 = left); wav channel 0 = left ear",
                   gain=float(gain), clips=[lab for _, lab in res.values()]), open(f"{HERE}/out/labels.json", "w"), indent=1)


if __name__ == "__main__":
    main()
