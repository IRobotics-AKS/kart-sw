# perception

Integrate explicitly selected camera/perception pipelines. Bind front, side_left, and side_right to stable device IDs. Vendor and Isaac ROS dependencies remain unselected; Coral is not required.

This is an installable `ament_python` package with no ROS executable yet. See
`docs/ros-structure.md` for target topics, ownership, timing, and frame
contracts. Add console entry points when the ROS node is implemented.

## Layout

`perception/algorithms/` holds the ROS-free algorithms, following the same
pattern as `control/algorithms/`. Nothing there imports ROS, MuJoCo, or a
camera SDK, and `tools/check_scaffold.py` enforces it.

- `labels.py` defines the class ids shared with the simulator and the trained
  model: `OFF_TRACK = 0`, `TRACK = 1`, `OBJECT = 2`, `IGNORE = 255`.
- `segmenter.py` holds `UNet`, identical to the training network in
  `simulation/studies/perception/train.py`, and `Segmenter`, which loads a
  checkpoint such as `best.pt`, picks MPS, CUDA or CPU, accepts one image or a
  batch of uint8 images in RGB or BGR order, resizes to 320x240, and optionally
  stamps a static kart-body `self_mask` as `IGNORE`.
  `build_self_mask_from_labels`, `save_self_mask` and `load_self_mask`
  create and store that mask (`.npy` or `.png`). PyTorch is optional at import
  time so geometry and mask helpers remain usable without it.
- `boundaries.py` holds `CameraModel` (pinhole intrinsics plus `cam_pos_m` and
  `cam_rot` in `base_link`, optical convention), `extract_boundary_pixels`, and
  `extract_boundary_points`, which projects track/off-track boundaries onto the
  ground and returns `BoundaryObservation` (`points_m`, `ranges_m`,
  `pixels_uv`) in `base_link`. Optional `roll_rad` and `pitch_rad` compensate
  for kart tilt.
- `obstacles.py` holds `extract_obstacles`, which groups `OBJECT` pixels into
  connected components and returns `ObstacleObservation`s (`x_m`, `y_m`, `z_m`,
  `width_m`, `height_m`, `distance_m`, `pixel_count`, `bbox_uv`, `source`).
  With an aligned depth map it uses the blob's median depth; otherwise it
  projects the blob's bottom centre onto the ground.

There is no ROS node yet. The message types for `perception/track_boundaries`
and `perception/obstacles` are not defined in `interfaces`, so the algorithms
return plain dataclasses.

## Conventions

Pixel coordinates are column and row indices of pixel centres, so a centred
principal point is `((width - 1) / 2, (height - 1) / 2)`. ROS `CameraInfo`
uses the corner convention, so subtract 0.5 from `k[2]` and `k[5]`.
`base_link` is X forward, Y left, Z up (SI metres). Positive `pitch_rad` is
nose down and positive `roll_rad` is right side down.

## Tests

Unit tests (no ROS or simulator required; PyTorch tests skip automatically if
`torch` is not installed):

```sh
PYTHONPATH=src/autonomy/perception python3 -m pytest src/autonomy/perception/tests -v
```

End-to-end simulator integration test on held-out track seed 10 (skips unless
`PERCEPTION_BEST_PT` points to a trained `best.pt` checkpoint and `mujoco`,
`torch`, `scipy`, and `pillow` are installed):

```sh
PERCEPTION_BEST_PT=/path/to/best.pt \
PYTHONPATH=simulation/src:src/autonomy/perception \
python3 -m pytest tests/integration/test_perception_sim.py -v
```
