"""Run the trained segmentation U-Net on camera images and return per-pixel labels.

No ROS, simulation, or driver imports, per the package README and enforced by
`tools/check_scaffold.py`. Images arrive as plain NumPy arrays; turning a
`sensor_msgs/Image` into one is the node layer's job.

PyTorch is optional at import time so that geometry modules and self-mask
utilities can be imported and tested on machines without PyTorch installed.

WHAT THIS DOES
--------------
`UNet` is the network from `simulation/studies/perception/train.py`, copied
layer for layer so that `best.pt` loads with `strict=True`. `Segmenter` wraps
a checkpoint: it picks a device, converts the image to the 320x240 RGB float
input the network was trained on, takes the argmax over the three classes, and
optionally stamps a static kart-body mask as `IGNORE`.

WHAT THIS DELIBERATELY DOES NOT DO
----------------------------------
It does not know where the image came from. It does not undistort; the caller
passes rectified images, or accepts the small error of treating a distorted
image as pinhole. It does not resize the labels back to the input resolution:
the output is always at the network resolution (320x240 by default), because
that is the resolution the camera model used downstream must describe.

COLOUR ORDER
------------
The network was trained on RGB. DepthAI cameras deliver BGR by default, so
`color_order="bgr"` swaps the channels before inference. Getting this wrong
does not crash; it quietly lowers accuracy, which is why it is an explicit
argument rather than something guessed from the data.

KART BODY
---------
The kart's own body was `IGNORE` in the training labels, so the network was
never taught what to call it and tends to call it `OBJECT`. A per-camera
boolean `self_mask` (True where the kart body is) marks those pixels `IGNORE`
after inference, so the chassis is never reported as an obstacle or as a track
edge. Build one from simulator labels with `build_self_mask_from_labels`, or
from a hand-drawn mask, and store it with `save_self_mask`.
"""

from __future__ import annotations

from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np

from perception.algorithms.labels import CLASSES, IGNORE

try:
    import torch
    import torch.nn.functional as F
    from torch import nn
    HAS_TORCH = True
except ImportError:  # pragma: no cover - exercised in no-torch environments
    torch = None  # type: ignore[assignment]
    F = None  # type: ignore[assignment]
    nn = None  # type: ignore[assignment]
    HAS_TORCH = False

if TYPE_CHECKING:
    import torch as _torch

#: (width, height) the network was trained at.
MODEL_SIZE = (320, 240)


def _require_torch() -> None:
    if not HAS_TORCH:
        raise ImportError(
            "PyTorch is required for UNet and Segmenter; install torch to run inference"
        )


def _block(i: int, o: int):
    _require_torch()
    return nn.Sequential(nn.Conv2d(i, o, 3, padding=1, bias=False), nn.BatchNorm2d(o), nn.ReLU(True),
                         nn.Conv2d(o, o, 3, padding=1, bias=False), nn.BatchNorm2d(o), nn.ReLU(True))


if HAS_TORCH:
    class UNet(nn.Module):
        """Small U-Net: five down stages, four up stages with skip connections.

        Identical to the training definition, so its `state_dict` keys and shapes
        match `best.pt` exactly. Input (B, 3, H, W) float in 0..1, with H and W
        divisible by 16; output (B, 3, H, W) logits in `CLASSES` order.
        """

        def __init__(self, ch: tuple[int, ...] = (16, 32, 64, 128, 192)):
            super().__init__()
            self.down = nn.ModuleList(_block(i, o) for i, o in zip((3,) + tuple(ch[:-1]), ch))
            self.up = nn.ModuleList(_block(a + b, b) for a, b in zip(ch[:0:-1], ch[-2::-1]))
            self.head = nn.Conv2d(ch[0], len(CLASSES), 1)

        def forward(self, x: _torch.Tensor) -> _torch.Tensor:
            skips = []
            for i, d in enumerate(self.down):
                x = d(F.max_pool2d(x, 2) if i else x)
                skips.append(x)
            for u, s in zip(self.up, skips[-2::-1]):
                x = u(torch.cat([F.interpolate(x, scale_factor=2.0), s], 1))
            return self.head(x)
else:  # pragma: no cover - exercised in no-torch environments
    class UNet:  # type: ignore[no-redef]
        """Placeholder raised when PyTorch is not installed."""

        def __init__(self, *args, **kwargs):
            _require_torch()


def select_device(device: str | _torch.device | None = None) -> _torch.device:
    """The requested device, or MPS, then CUDA, then CPU, whichever is available."""
    _require_torch()
    if device is not None:
        return torch.device(device)
    if torch.backends.mps.is_available():
        return torch.device("mps")
    if torch.cuda.is_available():
        return torch.device("cuda")
    return torch.device("cpu")


# ----------------------------------------------------------------- self masks

def build_self_mask_from_labels(gt_label: np.ndarray) -> np.ndarray:
    """Boolean (H, W) mask of pixels ever marked IGNORE in one or more label images.

    Pass a single (H, W) ground-truth label image or a (N, H, W) stack from
    one camera. Because the camera is rigidly mounted to the chassis, a single
    frame already covers the body; taking the union over several frames also
    covers small mount jitter.
    """
    arr = np.asarray(gt_label)
    if arr.ndim == 2:
        return arr == IGNORE
    if arr.ndim == 3:
        return np.any(arr == IGNORE, axis=0)
    raise ValueError(f"expected (H, W) or (N, H, W) labels, got shape {arr.shape}")


def save_self_mask(mask: np.ndarray, path: str | Path) -> None:
    """Write a boolean (H, W) self mask to .npy or .png (white = masked)."""
    mask = np.asarray(mask, dtype=bool)
    if mask.ndim != 2:
        raise ValueError(f"expected a 2D mask, got shape {mask.shape}")
    path = Path(path)
    if path.suffix.lower() == ".npy":
        np.save(path, mask)
    elif path.suffix.lower() == ".png":
        from PIL import Image
        Image.fromarray(mask.astype(np.uint8) * 255).save(path)
    else:
        raise ValueError(f"unsupported mask format {path.suffix!r}; use .npy or .png")


def load_self_mask(path: str | Path) -> np.ndarray:
    """Read a boolean (H, W) self mask written by `save_self_mask`."""
    path = Path(path)
    if path.suffix.lower() == ".npy":
        mask = np.load(path).astype(bool)
    elif path.suffix.lower() == ".png":
        from PIL import Image
        mask = np.asarray(Image.open(path).convert("L")) > 127
    else:
        raise ValueError(f"unsupported mask format {path.suffix!r}; use .npy or .png")
    if mask.ndim != 2:
        raise ValueError(f"expected a 2D mask in {path}, got shape {mask.shape}")
    return mask


# ----------------------------------------------------------------- segmenter

class Segmenter:
    """Loads a trained U-Net checkpoint and labels RGB or BGR uint8 images."""

    def __init__(self, checkpoint: str | Path, device: str | _torch.device | None = None,
                 input_size: tuple[int, int] = MODEL_SIZE, color_order: str = "rgb",
                 self_mask: np.ndarray | None = None):
        _require_torch()
        self.device = select_device(device)
        self.input_size = (int(input_size[0]), int(input_size[1]))
        self.color_order = _check_color_order(color_order)
        self.self_mask = None if self_mask is None else np.asarray(self_mask, dtype=bool)

        ckpt = torch.load(Path(checkpoint), map_location=self.device, weights_only=True)
        state = ckpt["net"] if isinstance(ckpt, dict) and "net" in ckpt else ckpt
        self.net = UNet().to(self.device)
        self.net.load_state_dict(state, strict=True)
        self.net.eval()

    def predict(self, images: np.ndarray, *, color_order: str | None = None,
                self_mask: np.ndarray | None = None) -> np.ndarray:
        """Return uint8 label image(s) at `input_size` with values in labels.py.

        Accepts one (H, W, 3) uint8 image and returns (H_net, W_net), or a batch
        (B, H, W, 3) and returns (B, H_net, W_net).

        `self_mask` overrides the constructor mask for this call. A (H, W) mask
        applies to every image in the batch; a (B, H, W) mask applies per image.
        Masks are given at the network resolution.
        """
        images = np.asarray(images)
        single = images.ndim == 3
        if single:
            images = images[None]
        if images.ndim != 4 or images.shape[-1] != 3:
            raise ValueError(f"expected (H, W, 3) or (B, H, W, 3) images, got shape {images.shape}")
        if images.dtype != np.uint8:
            raise ValueError(f"expected uint8 images, got dtype {images.dtype}")
        order = self.color_order if color_order is None else _check_color_order(color_order)
        if order == "bgr":
            images = images[..., ::-1]

        width, height = self.input_size
        x = torch.from_numpy(np.ascontiguousarray(images)).to(self.device)
        x = x.permute(0, 3, 1, 2).float() / 255.0
        if tuple(x.shape[-2:]) != (height, width):
            x = F.interpolate(x, size=(height, width), mode="bilinear", align_corners=False)
        with torch.no_grad():
            labels = self.net(x).argmax(1).to(torch.uint8).cpu().numpy()

        mask = self.self_mask if self_mask is None else np.asarray(self_mask, dtype=bool)
        if mask is not None:
            if mask.shape[-2:] != (height, width):
                raise ValueError(f"self mask shape {mask.shape} does not match network output "
                                 f"{(height, width)}")
            if mask.ndim == 3 and len(mask) != len(labels):
                raise ValueError("a batched self mask must have one mask per image")
            labels[np.broadcast_to(mask, labels.shape)] = IGNORE
        return labels[0] if single else labels


def _check_color_order(color_order: str) -> str:
    order = str(color_order).lower()
    if order not in ("rgb", "bgr"):
        raise ValueError(f"color_order must be 'rgb' or 'bgr', got {color_order!r}")
    return order
