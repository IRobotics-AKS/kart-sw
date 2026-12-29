"""Render labelled camera images of the kart at random poses on random tracks.

    python render.py --out DIR --seeds 0-11 --poses 85

Writes DIR/track_<seed>.npz: rgb, label, camera pose used, and the true track edges.
Existing files are skipped, so an interrupted job can simply be run again.
"""
import argparse
import os
import pathlib
import time

import mujoco
import numpy as np

from sim.cameras import CAMERAS, LabelledCameras, add_cameras, quat
from sim.tracks import generate, world

EDGES = ("mixed", "mixed", "mixed", "lines", "kerbs", "cones", "mixed", "none")


def make_track(seed):
    return generate(seed, edges=EDGES[seed % len(EDGES)], obstacles=8, moving=2,
                    zone=seed % 2 == 0, layout="flowing" if seed % 4 == 3 else "kart")


def vary_look(model, base, rng):
    """Random sun, exposure, paint wear and small camera mounting errors."""
    sun = model.light("sun").id
    az, el = rng.uniform(0, 2 * np.pi), np.radians(rng.uniform(20, 75))
    model.light_dir[sun] = [np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), -np.sin(el)]
    model.light_diffuse[sun] = base["sun"] * rng.uniform(0.5, 1.3) * rng.uniform(0.92, 1.08, 3)
    model.vis.headlight.ambient[:] = rng.uniform(0.2, 0.45)
    model.mat("trk_paint").rgba[:3] = rng.uniform(0.45, 0.95)
    for name in ("trk_grass", "trk_asphalt", "trk_concrete"):
        model.mat(name).rgba[:3] = np.clip(rng.uniform(0.7, 1.2) * rng.uniform(0.93, 1.07, 3), 0, 1.3)
    for name, (_, _, _, yaw, pitch, _) in CAMERAS.items():
        c = model.camera(name).id
        model.cam_pos[c] = base["cam_pos"][c] + rng.normal(0, 0.01, 3)
        model.cam_quat[c] = quat(yaw + rng.normal(0, 1), pitch + rng.normal(0, 1))


def place_kart(model, data, track, rng):
    """Random place on the track, clear of obstacles, slightly pitched and rolled."""
    mujoco.mj_resetData(model, data)
    data.time = rng.uniform(0, 60)
    world.update(model, data)
    mujoco.mj_kinematics(model, data)
    solid = [b for b in range(model.nbody) if model.body(b).name.startswith("obstacle")]
    for _ in range(200):
        i = rng.integers(track.n)
        half = min(track.half_left[i], track.half_right[i]) - 0.8
        xy = track.centre[i] + track.normal[i] * rng.uniform(-half, half)
        if not solid or np.linalg.norm(data.xpos[solid][:, :2] - xy, axis=1).min() > 2.0:
            break
    yaw = track.heading[i] + rng.normal(0, 0.2)
    q, tilt = np.zeros(4), np.zeros(4)
    mujoco.mju_euler2Quat(tilt, np.radians([rng.normal(0, 0.7), rng.normal(0, 1.0), 0]), "xyz")
    mujoco.mju_mulQuat(q, np.array(world.yaw_quat(yaw)), tilt)
    adr = model.jnt_qposadr[model.body("chassis").jntadr[0]]
    data.qpos[adr:adr + 2], data.qpos[adr + 3:adr + 7] = xy, q
    steer = np.clip(rng.normal(0, 0.2), -0.43, 0.43)
    for j in ("front_left_steer", "front_right_steer"):
        data.qpos[model.joint(j).qposadr[0]] = steer
    mujoco.mj_kinematics(model, data)
    mujoco.mj_comPos(model, data)
    mujoco.mj_camlight(model, data)


def render_track(seed, poses, width, height):
    track = make_track(seed)
    spec = world.build(track)
    add_cameras(spec)
    model = spec.compile()
    data = mujoco.MjData(model)
    rng = np.random.default_rng([seed, 1])
    base = {"sun": model.light("sun").diffuse.copy(), "cam_pos": model.cam_pos.copy()}
    out = {k: [] for k in ("rgb", "label", "cam_pos", "cam_mat", "camera")}
    with LabelledCameras(model, track, width, height) as cams:
        for _ in range(poses):
            vary_look(model, base, rng)
            place_kart(model, data, track, rng)
            for i, name in enumerate(CAMERAS):
                rgb, label = cams.render(data, name)
                c = model.camera(name).id
                for k, v in zip(out, (rgb, label, data.cam_xpos[c].copy(), data.cam_xmat[c].copy(), i)):
                    out[k].append(v)
    return {**{k: np.array(v) for k, v in out.items()}, "left_edge": track.left_edge,
            "right_edge": track.right_edge, "fovy": np.array([c[5] for c in CAMERAS.values()])}


def seeds(text):
    a, _, b = text.partition("-")
    return range(int(a), int(b or a) + 1)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=pathlib.Path, required=True)
    ap.add_argument("--seeds", type=seeds, default=seeds("0-11"))
    ap.add_argument("--poses", type=int, default=85)
    ap.add_argument("--width", type=int, default=320)
    ap.add_argument("--height", type=int, default=240)
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    for seed in a.seeds:
        path = a.out / f"track_{seed:04d}.npz"
        if path.exists():
            continue
        t = time.time()
        result = render_track(seed, a.poses, a.width, a.height)
        tmp = path.with_suffix(f".{os.getpid()}.tmp")
        with open(tmp, "wb") as f:
            np.savez(f, **result)
        tmp.rename(path)
        n = len(result["rgb"])
        print(f"{path.name}: {n} images, {n / (time.time() - t):.1f} images/s", flush=True)


if __name__ == "__main__":
    main()
