"""End-to-end check on held-out simulator track seed 10 with trained weights.

Skipped when `PERCEPTION_BEST_PT` is unset or missing, or when `mujoco`,
`torch`, `scipy`, or `pillow` is unavailable.

Run from the repository root:

    PERCEPTION_BEST_PT=/path/to/best.pt \
    PYTHONPATH=simulation/src:src/autonomy/perception \
    python3 -m pytest tests/integration/test_perception_sim.py -v
"""

import os
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[2]
SIM_SRC = REPO / "simulation" / "src"
STUDIES = REPO / "simulation" / "studies" / "perception"
PERCEPTION_SRC = REPO / "src" / "autonomy" / "perception"

for _p in (SIM_SRC, STUDIES, PERCEPTION_SRC):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

WEIGHTS_ENV = os.environ.get("PERCEPTION_BEST_PT", "")
BEST = Path(WEIGHTS_ENV) if WEIGHTS_ENV else None
SEED = 10
POSES = 20

pytestmark = [
    pytest.mark.skipif(
        BEST is None or not BEST.is_file(),
        reason="set PERCEPTION_BEST_PT to a trained best.pt checkpoint to run this test",
    ),
]

mujoco = pytest.importorskip("mujoco")
pytest.importorskip("torch")
pytest.importorskip("PIL")
cKDTree = pytest.importorskip("scipy.spatial").cKDTree

from render import make_track, place_kart, vary_look  # noqa: E402
from sim.cameras import CAMERAS, LabelledCameras, add_cameras  # noqa: E402
from sim.tracks import world  # noqa: E402
from perception.algorithms import (IGNORE, CameraModel, Segmenter,  # noqa: E402
                                   build_self_mask_from_labels,
                                   extract_boundary_points, extract_obstacles)


@pytest.fixture(scope="module")
def seed10():
    track = make_track(SEED)
    spec = world.build(track)
    add_cameras(spec)
    model = spec.compile()
    data = mujoco.MjData(model)
    rng = np.random.default_rng([SEED, 1])
    base = {"sun": model.light("sun").diffuse.copy(), "cam_pos": model.cam_pos.copy()}
    out = {k: [] for k in ("rgb", "label", "cam_pos", "cam_mat", "camera")}
    with LabelledCameras(model, track) as cams:
        for _ in range(POSES):
            vary_look(model, base, rng)
            place_kart(model, data, track, rng)
            for i, name in enumerate(CAMERAS):
                rgb, label = cams.render(data, name)
                c = model.camera(name).id
                for k, v in zip(out, (rgb, label, data.cam_xpos[c].copy(),
                                      data.cam_xmat[c].copy(), i)):
                    out[k].append(v)
    return {
        **{k: np.array(v) for k, v in out.items()},
        "left_edge": track.left_edge,
        "right_edge": track.right_edge,
        "fovy": np.array([c[5] for c in CAMERAS.values()]),
        "names": np.array(list(CAMERAS)),
    }


@pytest.fixture(scope="module")
def results(seed10):
    d = seed10
    names = [str(n) for n in d["names"]]
    masks = {i: build_self_mask_from_labels(d["label"][d["camera"] == i])
             for i in range(len(names))}
    seg = Segmenter(BEST)

    pts = []
    for name in ("left_edge", "right_edge"):
        e = d[name]
        for p, q in zip(e, np.roll(e, -1, 0)):
            n = max(int(np.linalg.norm(q - p) / 0.02), 1)
            pts.append(p + (q - p) * (np.arange(n) / n)[:, None])
    tree = cKDTree(np.concatenate(pts))

    errors, ranges = [], []
    kart_obstacles = 0
    kart_obstacles_unmasked = 0
    frames_with_objects = 0
    frames_with_detected_objects = 0
    flip = np.diag([1.0, -1.0, -1.0])
    for k in range(len(d["rgb"])):
        cam_i = int(d["camera"][k])
        h, w = d["label"][k].shape
        camera = CameraModel.from_fovy_and_pose(w, h, float(d["fovy"][cam_i]), d["cam_pos"][k],
                                                cam_rot=d["cam_mat"][k].reshape(3, 3) @ flip)
        pred = seg.predict(d["rgb"][k], self_mask=masks[cam_i])
        raw = seg.predict(d["rgb"][k])

        obs = extract_boundary_points(pred, camera, max_range_m=6.0)
        if len(obs):
            sel = obs.ranges_m < 6.0
            errors.append(tree.query(obs.points_m[sel])[0])
            ranges.append(obs.ranges_m[sel])

        kart = d["label"][k] == IGNORE
        for source, counter in ((pred, "masked"), (raw, "raw")):
            found = extract_obstacles(source, camera)
            hits = 0
            for o in found:
                u0, v0, u1, v1 = o.bbox_uv
                if kart[v0:v1 + 1, u0:u1 + 1].mean() > 0.5:
                    hits += 1
            if counter == "masked":
                kart_obstacles += hits
            else:
                kart_obstacles_unmasked += hits

        gt_objects = extract_obstacles(d["label"][k], camera)
        if gt_objects:
            frames_with_objects += 1
            detected = extract_obstacles(pred, camera)
            if any(np.hypot(o.x_m - g.x_m, o.y_m - g.y_m) < 1.0
                   for o in detected for g in gt_objects):
                frames_with_detected_objects += 1

    err = np.concatenate(errors)
    return {
        "device": str(seg.device),
        "frames": len(d["rgb"]),
        "boundary_points": len(err),
        "median_error_m": float(np.median(err)),
        "p95_error_m": float(np.percentile(err, 95)),
        "kart_obstacles": kart_obstacles,
        "kart_obstacles_unmasked": kart_obstacles_unmasked,
        "frames_with_objects": frames_with_objects,
        "frames_with_detected_objects": frames_with_detected_objects,
        "mask_pixels": {names[i]: int(m.sum()) for i, m in masks.items()},
    }


def test_boundary_median_error_within_6m_is_under_5cm(results):
    assert results["boundary_points"] > 100
    assert results["median_error_m"] < 0.05, results


def test_kart_body_produces_no_false_obstacles(results):
    assert results["kart_obstacles"] == 0, results


def test_real_obstacles_are_detected(results):
    assert results["frames_with_objects"] > 0, "seed 10 rendered no visible obstacles"
    recall = results["frames_with_detected_objects"] / results["frames_with_objects"]
    assert recall > 0.8, results
