"""Freeze only the reviewed absolute capacity policy; never start a task."""
import hashlib,json,shutil,sys,time
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W));sys.path.insert(0,str(Path(__file__).parent))
from simulation_validation.evidence import checked_path,reference,write_new
from simulation_validation.isolation import _storage
from codec_capacity_support_r1460 import component_evidence,capacity_evidence,CAPACITY_PLAN,BUDGET_PROPOSAL,SOURCE,RESUME,C
components=component_evidence();capacity=capacity_evidence(proposal_only=True)
control=json.loads((C/'checkpoint/PAUSED.json').read_bytes())
assert control.get('user_paused') is False and control.get('resume')==reference(RESUME)
assert control.get('new_user_deadline') is None and control.get('timed_pause_request') is None
source=json.loads(SOURCE.read_bytes());assert all(reference(p)['sha256']==h for p,h in source['canonical_source_sha256'].items())
assert capacity['current_start_admission'] and not capacity['budget_frozen']
raw=checked_path(reference(BUDGET_PROPOSAL)).read_bytes();proposal=json.loads(raw)
assert not CAPACITY_PLAN.parent.exists()
storage,binding=_storage(CAPACITY_PLAN.parent,'ssd');assert binding==proposal['storage_binding']
assert shutil.disk_usage(C).free>=proposal['minimum_available_before_start_bytes']
CAPACITY_PLAN.parent.mkdir()
with CAPACITY_PLAN.open('xb') as stream:assert stream.write(raw)==len(raw)
assert reference(CAPACITY_PLAN)['sha256']==reference(BUDGET_PROPOSAL)['sha256']
write_new(CAPACITY_PLAN.parent/'freeze_receipt.json',dict(schema=1,plan=reference(CAPACITY_PLAN),proposal=reference(BUDGET_PROPOSAL),
 helper=reference(__file__),frozen_utc_ns=time.time_ns(),source_manifest=reference(SOURCE),user_resume=reference(RESUME),
 available_bytes_at_freeze=shutil.disk_usage(C).free,storage_binding=binding,old_relative_gate_failure_preserved=True,
 services_started=False,physics_started=False,hardware_connected=False,lift_tested=False))
storage.validate(CAPACITY_PLAN.parent,expected=binding)
print(json.dumps(dict(absolute_budget_plan=reference(CAPACITY_PLAN),services_started=False,physics_started=False),ensure_ascii=False))
