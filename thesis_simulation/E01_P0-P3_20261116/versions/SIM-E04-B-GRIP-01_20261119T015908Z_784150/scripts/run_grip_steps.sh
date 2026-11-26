#!/usr/bin/env bash
set -euo pipefail
root=${1:?provide the new GRIP release path}
shift
tree="$root/source_snapshot/.worktrees/protocol-v3-upgrade"
versions=$(dirname "$root")
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
for trial in "$@"; do
    if [[ ! -e "$root/runs/$trial" ]]; then
        python3 -B "$root/scripts/grip_release.py" --root "$root" plan --trial "$trial"
        python3 -B "$root/scripts/grip_release.py" --root "$root" run --trial "$trial"
    fi
    PYTHONPATH="$tree" /usr/bin/python3 -B -s -m simulation_validation.grip01_observer \
        --versions "$versions" --online "$root/runs/$trial/physics/research" \
        --output "$root/evaluation/offline_$trial" > "$root/logs/${trial}_offline_reconstruction.log" 2>&1
    python3 -B "$root/scripts/gate_trial.py" --root "$root" --trial "$trial"
done
