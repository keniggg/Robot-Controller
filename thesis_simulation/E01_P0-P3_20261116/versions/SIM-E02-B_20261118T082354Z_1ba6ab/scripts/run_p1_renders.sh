#!/usr/bin/env bash
set -euo pipefail
root=$1
phase=$2
jobs=$3
config="$root/configs/p1_$phase.json"
test "$jobs" -ge 1 && test "$jobs" -le 3
cd "$root/logs/SIM_E02_B"
stage_path="$root/logs/SIM_E02_B/render_$phase"
mkdir "$stage_path"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 LP_NUM_THREADS=1
python3 -B - "$root" "$config" <<'PY' > "$stage_path/declared_trials.txt"
import json,sys
from pathlib import Path
root=Path(sys.argv[1])
for spec in json.load(open(sys.argv[2],encoding="utf-8"))["trials"]:
    trial=spec["trial_id"]
    if (root/"datasets/SIM_E02_B/physics_truth"/trial/"sample_states.npz").is_file():
        print(trial)
PY
while IFS= read -r trial; do
  mkdir "$stage_path/$trial"
done < "$stage_path/declared_trials.txt"
xargs -r -P "$jobs" -I '{}' bash -c '
  set -euo pipefail
  cd "$2"
  python3 -B "$1/scripts/run_render_b.py" --root "$1" --trial "$3" > run.log 2>&1
' bash "$root" "$stage_path/{}" '{}' < "$stage_path/declared_trials.txt"
