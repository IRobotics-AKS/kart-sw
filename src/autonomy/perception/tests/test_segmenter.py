"""Segmenter, U-Net shape, colour order and self masks, without trained weights.

Self-mask tests run without PyTorch; model tests skip when torch is unavailable.
"""

import importlib.util

import numpy as np
import pytest

from perception.algorithms.labels import IGNORE
from perception.algorithms.segmenter import (HAS_TORCH, UNet, Segmenter,
                                             build_self_mask_from_labels, load_self_mask,
                                             save_self_mask, select_device)

HAS_PIL = importlib.util.find_spec("PIL") is not None
requires_torch = pytest.mark.skipif(not HAS_TORCH, reason="torch not installed")


@pytest.fixture(scope="module")
def checkpoint(tmp_path_factory):
    torch = pytest.importorskip("torch")
    torch.manual_seed(0)
    path = tmp_path_factory.mktemp("ckpt") / "random.pt"
    torch.save({"net": UNet().state_dict(), "epoch": 0}, path)
    return path


@requires_torch
def test_unet_outputs_three_classes_at_input_resolution():
    import torch
    net = UNet().eval()
    with torch.no_grad():
        y = net(torch.zeros(2, 3, 240, 320))
    assert y.shape == (2, 3, 240, 320)
    assert y.dtype == torch.float32


@requires_torch
def test_unet_parameter_count_is_the_trained_model():
    assert sum(p.numel() for p in UNet().parameters()) == 1_558_371


@requires_torch
def test_select_device_honours_an_explicit_choice():
    assert select_device("cpu").type == "cpu"


@requires_torch
def test_single_and_batched_images(checkpoint):
    seg = Segmenter(checkpoint, device="cpu")
    img = np.random.default_rng(0).integers(0, 255, (240, 320, 3), dtype=np.uint8)
    one = seg.predict(img)
    assert one.shape == (240, 320) and one.dtype == np.uint8
    batch = seg.predict(np.stack([img, img]))
    assert batch.shape == (2, 240, 320)
    assert np.array_equal(batch[0], one)


@requires_torch
def test_bgr_input_matches_rgb_input_with_channels_swapped(checkpoint):
    seg = Segmenter(checkpoint, device="cpu")
    rgb = np.random.default_rng(1).integers(0, 255, (240, 320, 3), dtype=np.uint8)
    bgr = np.ascontiguousarray(rgb[..., ::-1])
    assert np.array_equal(seg.predict(rgb), seg.predict(bgr, color_order="bgr"))
    assert np.array_equal(seg.predict(rgb), Segmenter(checkpoint, device="cpu",
                                                      color_order="bgr").predict(bgr))


@requires_torch
def test_other_resolutions_are_resized_to_the_network_size(checkpoint):
    seg = Segmenter(checkpoint, device="cpu")
    img = np.zeros((480, 640, 3), np.uint8)
    assert seg.predict(img).shape == (240, 320)


@requires_torch
def test_self_mask_marks_kart_pixels_ignore(checkpoint):
    mask = np.zeros((240, 320), bool)
    mask[210:, :] = True
    seg = Segmenter(checkpoint, device="cpu", self_mask=mask)
    img = np.random.default_rng(2).integers(0, 255, (240, 320, 3), dtype=np.uint8)
    out = seg.predict(img)
    assert np.all(out[210:] == IGNORE)
    assert np.all(out[:210] != IGNORE)
    plain = Segmenter(checkpoint, device="cpu").predict(img)
    assert np.array_equal(plain[:210], out[:210])
    assert np.array_equal(Segmenter(checkpoint, device="cpu").predict(img, self_mask=mask), out)


@requires_torch
def test_bad_inputs_are_refused(checkpoint):
    seg = Segmenter(checkpoint, device="cpu")
    with pytest.raises(ValueError, match="uint8"):
        seg.predict(np.zeros((240, 320, 3), np.float32))
    with pytest.raises(ValueError, match="color_order"):
        seg.predict(np.zeros((240, 320, 3), np.uint8), color_order="yuv")


def test_self_mask_from_labels_unions_a_stack():
    a = np.zeros((4, 4), np.uint8)
    b = np.zeros((4, 4), np.uint8)
    a[0, 0] = IGNORE
    b[3, 3] = IGNORE
    mask = build_self_mask_from_labels(np.stack([a, b]))
    assert mask.sum() == 2
    assert build_self_mask_from_labels(a).sum() == 1


@pytest.mark.parametrize("suffix", [".npy", ".png"])
def test_self_mask_round_trips(tmp_path, suffix):
    if suffix == ".png" and not HAS_PIL:
        pytest.skip("pillow not installed")
    mask = np.zeros((12, 16), bool)
    mask[8:, 3:9] = True
    path = tmp_path / f"mask{suffix}"
    save_self_mask(mask, path)
    assert np.array_equal(load_self_mask(path), mask)
