#!/bin/bash
#SBATCH --job-name=kart-test
#SBATCH --gres=gpu:1
#SBATCH --cpus-per-task=8
#SBATCH --mem=32G
#SBATCH --time=00:30:00
#SBATCH --requeue
#SBATCH --output=/scratch/%u/kart-perception/logs/%x-%j.out
# Does MuJoCo render without a display here, and do training and scoring run?
source /scratch/$USER/kart-perception/kart-sw/simulation/studies/perception/cluster/env.sh
T=$ROOT/test-$SLURM_JOB_ID
$PY "$STUDY/render.py" --out "$T/data" --seeds 0-3 --poses 10
$PY - "$T/data" <<'P'
import pathlib, sys, numpy as np
for p in sorted(pathlib.Path(sys.argv[1]).glob("*.npz")):
    d = np.load(p)
    share = {c: round(float((d["label"] == c).mean()), 3) for c in (0, 1, 2, 255)}
    print(p.name, share, "image std", round(float(d["rgb"].std()), 1))
    assert d["rgb"].std() > 20 and share[0] > .1 and share[1] > .2 and share[255] > .02, "bad render"
P
$PY "$STUDY/train.py" --data "$T/data" --out "$T/run" --val 2 --test 3 --epochs 3 --batch 16 --device cuda
echo TEST PASSED
