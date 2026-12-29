#!/bin/bash
# Build the Python environment in scratch. Run once on a login node.
set -euo pipefail
ROOT=/scratch/$USER/kart-perception
mkdir -p "$ROOT/logs"
export UV_CACHE_DIR=$ROOT/uv-cache UV_PYTHON_INSTALL_DIR=$ROOT/python
[ -x "$ROOT/uv/bin/uv" ] || { ~/miniforge3/bin/python -m venv "$ROOT/uv"; "$ROOT/uv/bin/pip" install -q uv; }
UV=$ROOT/uv/bin/uv
[ -x "$ROOT/venv/bin/python" ] || "$UV" venv -q -p 3.12 "$ROOT/venv"
# CUDA 12.6 build: runs on every GPU in `secondary`, V100 included.
"$UV" pip install -q -p "$ROOT/venv/bin/python" torch==2.8.0 --index-url https://download.pytorch.org/whl/cu126
"$UV" pip install -q -p "$ROOT/venv/bin/python" numpy scipy pillow -e "$ROOT/kart-sw/simulation"
"$ROOT/venv/bin/python" -c "import torch, mujoco, scipy, sim.cameras; print('ok', torch.__version__, mujoco.__version__)"
