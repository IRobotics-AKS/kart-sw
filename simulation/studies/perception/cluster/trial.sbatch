#!/bin/bash
#SBATCH --job-name=kart-trial
#SBATCH --gres=gpu:1
#SBATCH --cpus-per-task=8
#SBATCH --mem=32G
#SBATCH --time=00:30:00
#SBATCH --requeue
#SBATCH --output=/scratch/%u/kart-perception/logs/%x-%j.out
#SBATCH --open-mode=append
# The trial: 12 tracks, about 3,000 images. Tracks 0-7 train, 8-9 validation, 10-11 test.
source /scratch/$USER/kart-perception/kart-sw/simulation/studies/perception/cluster/env.sh
for s in 0 3 6 9; do
  $PY "$STUDY/render.py" --out "$ROOT/trial/data" --seeds $s-$((s + 2)) --poses 85 & pids+=($!)
done
for p in "${pids[@]}"; do wait "$p"; done
$PY "$STUDY/train.py" --data "$ROOT/trial/data" --out "$ROOT/trial/run" --val 8,9 --test 10,11 --device cuda
echo TRIAL DONE
