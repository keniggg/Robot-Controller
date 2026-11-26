"""Freeze one read-only metadata-correction audit plan; no services/physics."""
import hashlib,json,sys,time
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import checked_path,reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
PROPOSAL=Path(__file__).with_name('arrival_reaudit_plan_proposal_r1493.json')
raw=PROPOSAL.read_bytes();plan=json.loads(raw);target=Path(plan['target'])
assert target==C/'arrival_review_metadata_correction_r1493/criteria.json' and not target.parent.exists()
assert plan['new_helper']==reference(W/'.runtime/simulation_resume_r1017/review_arrival_capture_reaudit_r1494.py')
for item in plan['protected_originals']:checked_path(item)
old=json.loads(checked_path(plan['original_review']).read_bytes())
assert old['cleanup_complete'] is True and old['simulation_phase_success'] is False
storage,binding=_storage(target.parent,'ssd');assert binding==plan['storage_binding'];target.parent.mkdir()
with target.open('xb') as stream:assert stream.write(raw)==len(raw)
write_new(target.parent/'freeze_receipt.json',dict(schema=1,plan=reference(target),proposal=reference(PROPOSAL),helper=reference(__file__),
 frozen_utc_ns=time.time_ns(),storage_binding=binding,services_controlled=False,physics_advanced=False,original_records_modified=False))
storage.validate(target.parent,expected=binding)
print(json.dumps(dict(plan=reference(target),services_controlled=False,physics_advanced=False),ensure_ascii=False))
