# Sourced by the jobs.
set -euo pipefail
ROOT=/scratch/$USER/kart-perception
STUDY=$ROOT/kart-sw/simulation/studies/perception
PY=$ROOT/venv/bin/python
export MUJOCO_GL=egl PYTHONUNBUFFERED=1
[ "$SLURM_JOB_ACCOUNT" = campusclusterusers ] || { echo "wrong account: $SLURM_JOB_ACCOUNT" >&2; exit 1; }
echo "job $SLURM_JOB_ID account $SLURM_JOB_ACCOUNT partition $SLURM_JOB_PARTITION node $(hostname) $(date)"
nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv,noheader
