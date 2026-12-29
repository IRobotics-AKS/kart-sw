"""Train a small U-Net to label off-track / track / object pixels, then score it.

    python train.py --data DIR --out DIR --val 8,9 --test 10,11

Saves a checkpoint after every epoch and resumes from it, so an interrupted cluster
job can be requeued. The best epoch is picked on the validation tracks; the test
tracks are only used for the final score, written to OUT/metrics.json.
"""
import argparse
import json
import os
import pathlib
import time

import numpy as np
import torch
import torch.nn.functional as F
from PIL import Image
from scipy.spatial import cKDTree
from torch import nn

from sim.cameras import CAMERAS, CLASSES, IGNORE, OFF_TRACK, TRACK, ground_points, pixel_rays

RANGES = ((0, 3), (3, 6), (6, 12))      # m from the camera, for the edge error
FOUND = 0.25                            # a true edge point counts as found within this (m)


def block(i, o):
    return nn.Sequential(nn.Conv2d(i, o, 3, padding=1, bias=False), nn.BatchNorm2d(o), nn.ReLU(True),
                         nn.Conv2d(o, o, 3, padding=1, bias=False), nn.BatchNorm2d(o), nn.ReLU(True))


class UNet(nn.Module):
    def __init__(self, ch=(16, 32, 64, 128, 192)):
        super().__init__()
        self.down = nn.ModuleList(block(i, o) for i, o in zip((3,) + ch[:-1], ch))
        self.up = nn.ModuleList(block(a + b, b) for a, b in zip(ch[:0:-1], ch[-2::-1]))
        self.head = nn.Conv2d(ch[0], len(CLASSES), 1)

    def forward(self, x):
        skips = []
        for i, d in enumerate(self.down):
            x = d(F.max_pool2d(x, 2) if i else x)
            skips.append(x)
        for u, s in zip(self.up, skips[-2::-1]):
            x = u(torch.cat([F.interpolate(x, scale_factor=2.0), s], 1))
        return self.head(x)


def augment(x, y):
    """Flip, exposure, contrast, colour cast, noise and blur. x: (B, 3, H, W) in 0..1."""
    b, dev = len(x), x.device
    r = lambda lo, hi, c=1: torch.rand(b, c, 1, 1, device=dev) * (hi - lo) + lo    # noqa: E731
    flip = torch.rand(b, device=dev) < 0.5
    x, y = torch.where(flip[:, None, None, None], x.flip(3), x), torch.where(flip[:, None, None], y.flip(2), y)
    x = x.clamp(1e-4, 1) ** r(0.6, 1.6)
    x = (x - 0.5) * r(0.7, 1.3) + 0.5 + r(-0.12, 0.12)
    x = x * r(0.92, 1.08, 3)
    x = torch.where(r(0, 1) < 0.3, F.avg_pool2d(x, 3, 1, 1, count_include_pad=False), x)
    return (x + torch.randn_like(x) * r(0, 0.05)).clamp(0, 1), y


def files(folder, seeds=None):
    out = {int(p.stem.split("_")[1]): p for p in sorted(folder.glob("track_*.npz"))}
    return [out[s] for s in seeds] if seeds is not None else out


def to_input(rgb, dev):
    return torch.from_numpy(rgb).to(dev).permute(0, 3, 1, 2).float() / 255


@torch.no_grad()
def predict(net, rgb, dev, batch=64):
    net.eval()
    return np.concatenate([net(to_input(rgb[i:i + batch], dev)).argmax(1).byte().cpu().numpy()
                           for i in range(0, len(rgb), batch)])


def confusion(pred, label):
    ok = label != IGNORE
    n = len(CLASSES)
    return np.bincount(label[ok].astype(int) * n + pred[ok], minlength=n * n).reshape(n, n)


def ious(c):
    """Per class; None when the class appears in neither the labels nor the prediction."""
    union = c.sum(0) + c.sum(1) - np.diag(c)
    return [float(i / u) if u else None for i, u in zip(np.diag(c), union)]


def edge_points(label, ignore, xy):
    """Ground points (N, 2) where track meets off-track between neighbouring pixels."""
    pts = []
    for a, b in (((slice(None, -1), slice(None)), (slice(1, None), slice(None))),
                 ((slice(None), slice(None, -1)), (slice(None), slice(1, None)))):
        la, lb = label[a], label[b]
        hit = ((la == TRACK) & (lb == OFF_TRACK)) | ((la == OFF_TRACK) & (lb == TRACK))
        hit &= ~ignore[a] & ~ignore[b]
        pts.append(((xy[a] + xy[b]) / 2)[hit])
    pts = np.concatenate(pts)
    return pts[np.isfinite(pts).all(1)]


def edge_tree(d, step=0.02):
    pts = []
    for name in ("left_edge", "right_edge"):
        e = d[name]
        for p, q in zip(e, np.roll(e, -1, 0)):
            n = max(int(np.linalg.norm(q - p) / step), 1)
            pts.append(p + (q - p) * (np.arange(n) / n)[:, None])
    return cKDTree(np.concatenate(pts))


def edge_error(d, pred):
    """Distance (m) from each predicted edge point to the true edge, and the share of
    visible true edge points that have a predicted one close by, per range band."""
    tree, h, w = edge_tree(d), *pred.shape[1:]
    rays = [pixel_rays(w, h, f) for f in d["fovy"]]
    err, found = [[] for _ in RANGES], [[] for _ in RANGES]
    for k, (label, cam) in enumerate(zip(d["label"], d["camera"])):
        pos = d["cam_pos"][k]
        xy = ground_points(pos, d["cam_mat"][k], rays[cam], max_range=RANGES[-1][1] + 1)
        ignore = label == IGNORE
        p, t = edge_points(pred[k], ignore, xy), edge_points(label, ignore, xy)
        dp = tree.query(p)[0] if len(p) else np.zeros(0)
        dt = cKDTree(p).query(t)[0] if len(p) and len(t) else np.full(len(t), np.inf)
        for vals, pts, out in ((dp, p, err), (dt < FOUND, t, found)):
            r = np.linalg.norm(pts - pos[:2], axis=1)
            for i, (lo, hi) in enumerate(RANGES):
                out[i].append(vals[(r >= lo) & (r < hi)])
    return [np.concatenate(e) for e in err], [np.concatenate(f) for f in found]


def score(paths, predictor):
    """predictor(rgb, label) -> labels. Returns metrics over all the given tracks."""
    total, per_cam = 0, {c: 0 for c in CAMERAS}
    err, found = [[] for _ in RANGES], [[] for _ in RANGES]
    for path in paths:
        d = dict(np.load(path))
        pred = predictor(d["rgb"], d["label"])
        total = total + confusion(pred, d["label"])
        for i, c in enumerate(CAMERAS):
            sel = d["camera"] == i
            per_cam[c] = per_cam[c] + confusion(pred[sel], d["label"][sel])
        for i, (e, f) in enumerate(zip(*edge_error(d, pred))):
            err[i].append(e)
            found[i].append(f)
    edges = {}
    for (lo, hi), e, f in zip(RANGES, err, found):
        e, f = np.concatenate(e), np.concatenate(f)
        edges[f"{lo}-{hi} m"] = {
            "median_m": float(np.median(e)) if len(e) else None,
            "p95_m": float(np.percentile(e, 95)) if len(e) else None,
            f"found_within_{FOUND}_m": float(f.mean()) if len(f) else None, "points": len(e)}
    return {"iou": dict(zip(CLASSES, ious(total))),
            "iou_per_camera": {c: dict(zip(CLASSES, ious(m))) for c, m in per_cam.items()}, "edges": edges}


def preview(net, paths, dev, out, n=4):
    """Rows of: image, true label, predicted label."""
    colours = np.zeros((256, 3))
    colours[:3] = [40, 120, 40], [60, 120, 255], [255, 120, 0]
    rows = []
    for path in paths:
        d = np.load(path)
        pick = np.linspace(0, len(d["rgb"]) - 1, n).astype(int)
        rgb, label = d["rgb"][pick], d["label"][pick]
        pred = np.where(label == IGNORE, IGNORE, predict(net, rgb, dev))
        for im, t, p in zip(rgb, label, pred):
            rows.append(np.hstack([im] + [(im * 0.5 + colours[m] * 0.5).astype(np.uint8) for m in (t, p)]))
    Image.fromarray(np.vstack(rows)).save(out)


def save(obj, path):
    tmp = path.with_suffix(f".{os.getpid()}.tmp")
    torch.save(obj, tmp)
    tmp.replace(path)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--data", type=pathlib.Path, required=True)
    ap.add_argument("--out", type=pathlib.Path, required=True)
    csv = lambda s: [int(v) for v in s.split(",")]      # noqa: E731
    ap.add_argument("--val", type=csv, default=[8, 9], help="track seeds used to pick the best epoch")
    ap.add_argument("--test", type=csv, default=[10, 11], help="track seeds used only for the final score")
    ap.add_argument("--epochs", type=int, default=60)
    ap.add_argument("--batch", type=int, default=32)
    ap.add_argument("--lr", type=float, default=2e-3)
    ap.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    torch.manual_seed(0)
    dev = torch.device(a.device)
    train_seeds = sorted(set(files(a.data)) - set(a.val) - set(a.test))
    if not train_seeds or set(a.val) & set(a.test):
        raise SystemExit("need training tracks, and val and test must not overlap")
    val, test = files(a.data, a.val), files(a.data, a.test)
    loaded = [np.load(p) for p in files(a.data, train_seeds)]
    rgb = torch.from_numpy(np.concatenate([d["rgb"] for d in loaded]))
    label = torch.from_numpy(np.concatenate([d["label"] for d in loaded]))
    net = UNet().to(dev)
    opt = torch.optim.AdamW(net.parameters(), a.lr, weight_decay=1e-2)
    steps = max(len(rgb) // a.batch, 1)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, a.lr, total_steps=a.epochs * steps)
    ckpt, start, best, log = a.out / "last.pt", 0, -1.0, []
    if ckpt.exists():
        s = torch.load(ckpt, map_location=dev)
        if s["epochs"] != a.epochs or s["train_seeds"] != train_seeds:
            raise SystemExit(f"{ckpt} is from a run with other settings; use a new --out")
        net.load_state_dict(s["net"]), opt.load_state_dict(s["opt"]), sched.load_state_dict(s["sched"])
        start, best, log = s["epoch"] + 1, s["best"], s["log"]
        print(f"resuming at epoch {start}")
    weight = torch.tensor([1.0, 1.0, 2.0], device=dev)
    print(f"{len(rgb)} training images from tracks {train_seeds}, device {dev}, "
          f"{sum(p.numel() for p in net.parameters()) / 1e6:.2f} M parameters", flush=True)
    for epoch in range(start, a.epochs):
        t = time.time()
        net.train()
        order, losses = torch.randperm(len(rgb)), []
        for i in range(steps):
            sel = order[i * a.batch:(i + 1) * a.batch]
            x, y = augment(rgb[sel].to(dev).permute(0, 3, 1, 2).float() / 255, label[sel].to(dev).long())
            loss = F.cross_entropy(net(x), y, weight=weight, ignore_index=IGNORE)
            opt.zero_grad()
            loss.backward()
            opt.step()
            sched.step()
            losses.append(loss.detach())
        c = 0
        for p in val:
            d = np.load(p)
            c = c + confusion(predict(net, d["rgb"], dev), d["label"])
        iou = ious(c)
        mean = float(np.mean([v for v in iou if v is not None]))
        log.append({"epoch": epoch, "loss": float(torch.stack(losses).mean()), "val_iou": iou,
                    "seconds": round(time.time() - t, 1)})
        print(json.dumps(log[-1]), flush=True)
        if mean > best:
            best = mean
            save({"net": net.state_dict(), "epoch": epoch}, a.out / "best.pt")
        save({"net": net.state_dict(), "opt": opt.state_dict(), "sched": sched.state_dict(), "epoch": epoch,
              "best": best, "log": log, "epochs": a.epochs, "train_seeds": train_seeds}, ckpt)
    s = torch.load(a.out / "best.pt", map_location=dev)
    net.load_state_dict(s["net"])
    result = {"train_tracks": train_seeds, "val_tracks": a.val, "test_tracks": a.test,
              "train_images": len(rgb), "best_epoch": s["epoch"],
              "test": score(test, lambda x, _: predict(net, x, dev)),
              "perfect_labels": score(test, lambda _, y: np.where(y == IGNORE, 0, y))["edges"], "log": log}
    (a.out / "metrics.json").write_text(json.dumps(result, indent=1))
    preview(net, test, dev, a.out / "preview.png")
    print(json.dumps({k: result[k] for k in ("best_epoch", "test", "perfect_labels")}, indent=1))


if __name__ == "__main__":
    main()
