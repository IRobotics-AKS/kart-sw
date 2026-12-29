# Perception simulation study

Renders labelled three-camera datasets on random tracks from `sim.tracks` and
trains a lightweight U-Net segmentation model (`OFF_TRACK = 0`, `TRACK = 1`,
`OBJECT = 2`, `IGNORE = 255` for the kart chassis).

## Camera layout

The three-camera crossbar layout in `simulation/src/sim/cameras.py` (`front`
OAK-D S2 and `side_left` / `side_right` OAK-1 Lite cameras) comes from the
camera placement study on branch `feat/camera-placement`. Fields of view use
datasheet values with no lens distortion, blur, or rolling shutter.

## Dependencies

Rendering needs `mujoco`, `numpy`, and `pillow`. Training and boundary scoring
also need `torch` and `scipy`.

## Render a dataset

From the repository root:

```sh
PYTHONPATH=simulation/src python3 simulation/studies/perception/render.py \
    --out /tmp/perception-data \
    --seeds 0-11 \
    --poses 85
```

Each track seed is written as `track_XXXX.npz` with RGB frames, per-pixel
labels, camera poses, and ground-truth track edges. On headless Linux machines,
set `MUJOCO_GL=egl`.

## Train and evaluate

```sh
python3 simulation/studies/perception/train.py \
    --data /tmp/perception-data \
    --out /tmp/perception-run \
    --val 8,9 \
    --test 10,11 \
    --device cuda
```

Use `--device mps` on Apple Silicon or `--device cpu` without a GPU. The script
saves `best.pt` (highest validation mean IoU) and `metrics.json` (per-class
IoU and projected boundary error on the held-out test tracks). Keep trained
weights and rendered datasets out of git.

## Campus cluster scripts

`cluster/` contains setup and Slurm scripts for running the study on the
Illinois Campus Cluster under the `campusclusterusers` account:

1. Run `cluster/setup.sh` once on a login node to build the scratch venv.
2. Submit a smoke check with `cluster/submit.sh cluster/test.sbatch`.
3. Submit the full 12-track trial with `cluster/submit.sh cluster/trial.sbatch`.
