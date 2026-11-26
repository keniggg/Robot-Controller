"""Derive small immutable endpoint fixtures from hash-verified original receipts."""
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import numpy as np
from probe_domain import load, OUTPUT, W, sha

from alicia_flexible_grasp.grasp.contact_evidence_wire import decode_contact_evidence_wire

rows=[]
model=None
for index in range(4):
    args, reference, receipt=load(index)
    if model is None:
        model=args['model_xml']
    assert model==args['model_xml']
    failure={key:args['failure'][key] for key in ('success','plan_id','scope',
        'execution_authorized','failed_stage','failure_code','reason','contact_terminal_failure',
        'source_sample','epoch_ns','model_sha256','opening_m')}
    evidence=json.loads(decode_contact_evidence_wire(receipt['plan_data']['contact_geometry_evidence']))
    evidence={key:value for key,value in evidence.items() if key!='box_model_evidence'}
    rows.append(dict(historical_row=index,failure=failure,scene=asdict(args['scene']),
        gripper=asdict(args['contact_geometry']['gripper']),
        goal_pose=args['goal_pose'], planned_opening_m=args['contact_geometry']['opening_width_m'],
        contact_geometry_evidence=evidence,
        maximum_translation_m=args['maximum_translation_m'],
        translation_evidence_limit_m=args['translation_evidence_limit_m'],source_receipt=reference))
fixture=dict(schema_version=1,model_xml=model,model_sha256=hashlib.sha256(model.encode()).hexdigest(),
    physical_result='failure / NEAR_FIELD_DIRECT_TIMEOUT', execution_authorized=False,
    source='20261027T063621.347872Z_643671ef9ebf4ad1863a74450508153a',
    derivation='Exact frozen evidence fields, with authenticated receipt references. No source record changed.',
    rows=rows)
path=W/'src/alicia_flexible_grasp_supervisor/tests/fixtures/contact_joint_terminal_r18_20261027.json'
with path.open('w') as stream:
    json.dump(fixture,stream,sort_keys=True,indent=2,allow_nan=False,
              default=lambda v:v.tolist() if isinstance(v,np.ndarray) else v.item())
    stream.write('\n')
with (OUTPUT/'fixture_manifest_v2.json').open('x') as stream:
    json.dump(dict(path=str(path),sha256=sha(path),size=path.stat().st_size,
                   source_receipts=[r['source_receipt'] for r in rows],script_sha256=sha(__file__)),stream,indent=2)
    stream.write('\n')
print(path,path.stat().st_size,sha(path))
