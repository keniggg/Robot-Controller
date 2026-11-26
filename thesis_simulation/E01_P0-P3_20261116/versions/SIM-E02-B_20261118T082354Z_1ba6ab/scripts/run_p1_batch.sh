#!/usr/bin/env bash
set -euo pipefail
root=$1
phase=$2
jobs=$3
config="$root/configs/p1_$phase.json"
case "$phase" in pilot|refine|final|final_vision) ;; *) exit 2 ;; esac
test "$jobs" -ge 1 && test "$jobs" -le 4
cd "$root/logs/SIM_E02_B"
stage_path="$root/logs/SIM_E02_B/physics_$phase"
mkdir "$stage_path"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -B - "$config" <<'PY' > "$stage_path/declared_trials.txt"
import json,sys
for spec in json.load(open(sys.argv[1],encoding="utf-8"))["trials"]:
    print(spec["trial_id"])
PY
while IFS= read -r trial; do
  mkdir "$stage_path/$trial"
done < "$stage_path/declared_trials.txt"
xargs -P "$jobs" -I '{}' bash -c '
  set -euo pipefail
  root=$1
  config=$2
  phase=$3
  cd "$4"
  trial=$5
  args=(--root "$root" --config "$config" --trial "$trial")
  if [[ $phase == pilot || $phase == refine ]]; then args+=(--pilot); fi
  python3 -B "$root/scripts/run_physics_b.py" "${args[@]}" > run.log 2>&1
' bash "$root" "$config" "$phase" "$stage_path/{}" '{}' < "$stage_path/declared_trials.txt"
