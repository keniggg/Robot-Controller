#!/bin/bash
# Dispatch two separate zero-step jobs through the sealed original isolation backend.
set -euo pipefail
d=$(cd -- "$(dirname -- "$0")/.." && pwd -P)
cd -- "$d"
candidate=$1
case "$candidate" in
  candidate_01|candidate_02|candidate_03) ;;
  *) exit 2 ;;
esac
geom="$d/raw/p2_${candidate}_geometry"
python3 -B - "$geom" <<'PY'
from pathlib import Path
import sys,json
p=Path(sys.argv[1])
assert json.loads((p/'candidate_geometry_receipt.json').read_bytes())['status']=='CANDIDATE_GEOMETRY_PASS'
assert json.loads((p/'isolation_result.json').read_bytes())['passed']
PY
pin=(--pin "$geom/candidate_geometry_receipt.json" --pin "$geom/candidate_state.json" --pin raw/p1/p1_result.json)
while IFS= read -r dependency; do pin+=(--pin "$dependency"); done < <(
  python3 -B -c 'import json; print(*[s["path"] for s in json.load(open("configs/observation_vision.json"))["dependencies"].values()],sep="\n")'
)
generic=(--config "$d/configs/observation_vision.json" --model "$d/models/frozen_scene/model.xml"
 --snapshot "$geom/candidate_state.json" --geometry "$geom/candidate_geometry_receipt.json" --candidate-id "$candidate")
phase="p2_${candidate}_preview"
args=("$phase" --out "raw/$phase" --timeout 45 --cpus 0,1,2,3 "${pin[@]}")
child=("$d/source/anchor_candidate_visual.py" preview "${generic[@]}")
python3 -B source/launch_anchor_stage.py "${args[@]}" --mode plan -- "${child[@]}" > "audit/${phase}_plan.json"
python3 -B source/launch_anchor_stage.py "${args[@]}" --mode run -- "${child[@]}"
preview_dir="$d/raw/$phase"
phase="p2_${candidate}_score"
args=("$phase" --out "raw/$phase" --timeout 40 --cpus 0,1,2,3 "${pin[@]}"
 --pin "$preview_dir/candidate_preview_receipt.json" --pin "$preview_dir/vision/frames.jsonl" --pin "$preview_dir/vision/detections.jsonl")
child=("$d/source/anchor_candidate_visual.py" score "${generic[@]}" --preview-dir "$preview_dir")
python3 -B source/launch_anchor_stage.py "${args[@]}" --mode plan -- "${child[@]}" > "audit/${phase}_plan.json"
python3 -B source/launch_anchor_stage.py "${args[@]}" --mode run -- "${child[@]}"
cat "raw/$phase/candidate_qualification.json"
