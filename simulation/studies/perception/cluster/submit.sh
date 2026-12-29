#!/bin/bash
# Submit a job to the Illinois Campus Cluster under the general account only.
#   cluster/submit.sh JOB.sbatch [secondary|scavenger] [more sbatch options]
set -euo pipefail
job=$1; part=${2:-secondary}; shift; [ $# -gt 0 ] && shift
case "$part" in secondary|scavenger) ;; *) echo "refused: partition $part" >&2; exit 1;; esac
for a in "$@"; do case "$a" in
  --dependency=*|--time=*|--parsable) ;;
  *) echo "refused: option $a (only --dependency=, --time=, --parsable)" >&2; exit 1;; esac; done
if grep -qE '^#SBATCH.*(-A|--account|-p |--partition)' "$job"; then
  echo "refused: $job sets its own account or partition" >&2; exit 1; fi
unset SBATCH_ACCOUNT SBATCH_PARTITION SLURM_ACCOUNT
exec sbatch --account=campusclusterusers --partition="$part" "$@" "$job"
