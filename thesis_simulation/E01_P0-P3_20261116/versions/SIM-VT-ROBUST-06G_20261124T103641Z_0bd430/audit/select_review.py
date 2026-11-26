"""Select compact Windows evidence by explicit purpose. The full package carries all raw test ledgers."""
import json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
review=set()
for p in ROOT.rglob('*'):
    if not p.is_file():continue
    name=p.relative_to(ROOT).as_posix()
    if name.startswith(('handoff/','tests/runtime_development','tests/runtime_v1/','tests/observer_development')):
        continue
    include=False
    if name.startswith(('reports/','phase2_data/','admission/','authorization/','crash_protection/','post_step_audit/','pre_step_transaction/','stop_hold/','figures/')):
        include=True
    if name.startswith('source_inputs/') and not name.endswith('06F_WINDOWS_HANDOFF.zip'):
        include=True
    if name.startswith('one_shot_executor/') and not name.endswith('.o'):
        include=True
    if name.startswith('audit/') and name.count('/')==1 and p.name not in ('probe_fp','review_members.json'):
        include=True
    if name.startswith('tests/') and (name.count('/')==1 or name.startswith('tests/runtime_normal/') or name.endswith('/TEST_RECEIPT.json')):
        include=True
    if include:review.add(name)
review.add('SHA256SUMS')
review.add('audit/review_members.json')
(ROOT/'audit/review_members.json').write_text(json.dumps(sorted(review),ensure_ascii=False,indent=2)+'\n')
print('compact selection:',len(review))
